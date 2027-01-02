// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Copyright (C) 2016 Felix Fietkau <nbd@nbd.name>
 */

#include "mt76.h"

#define MT_TX_PS_GONE_TIMEOUT	HZ

static int
mt76_txq_get_qid(struct ieee80211_txq *txq)
{
	if (!txq->sta)
		return MT_TXQ_BE;

	return txq->ac;
}

void
mt76_tx_check_agg_ssn(struct ieee80211_sta *sta, struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct ieee80211_txq *txq;
	struct mt76_txq *mtxq;
	u8 tid;

	if (!sta || !ieee80211_is_data_qos(hdr->frame_control) ||
	    !ieee80211_is_data_present(hdr->frame_control))
		return;

	tid = skb->priority & IEEE80211_QOS_CTL_TAG1D_MASK;
	txq = sta->txq[tid];
	mtxq = (struct mt76_txq *)txq->drv_priv;
	if (!mtxq->aggr)
		return;

	mtxq->agg_ssn = le16_to_cpu(hdr->seq_ctrl) + 0x10;
}
EXPORT_SYMBOL_GPL(mt76_tx_check_agg_ssn);

void
mt76_tx_status_lock(struct mt76_dev *dev, struct sk_buff_head *list)
		   __acquires(&dev->status_lock)
{
	__skb_queue_head_init(list);
	spin_lock_bh(&dev->status_lock);
}
EXPORT_SYMBOL_GPL(mt76_tx_status_lock);

void
mt76_tx_status_unlock(struct mt76_dev *dev, struct sk_buff_head *list)
		      __releases(&dev->status_lock)
{
	struct ieee80211_hw *hw;
	struct sk_buff *skb;

	spin_unlock_bh(&dev->status_lock);

	rcu_read_lock();
	while ((skb = __skb_dequeue(list)) != NULL) {
		struct ieee80211_tx_status status = {
			.skb = skb,
			.info = IEEE80211_SKB_CB(skb),
		};
		struct ieee80211_rate_status rs = {};
		struct mt76_tx_cb *cb = mt76_tx_skb_cb(skb);
		struct mt76_wcid *wcid;

		wcid = __mt76_wcid_ptr(dev, cb->wcid);
		if (wcid) {
			status.sta = wcid_to_sta(wcid);
			if (status.sta && (wcid->rate.flags || wcid->rate.legacy)) {
				rs.rate_idx = wcid->rate;
				status.rates = &rs;
				status.n_rates = 1;
			} else {
				status.n_rates = 0;
			}
		}

		hw = mt76_tx_status_get_hw(dev, skb);
		spin_lock_bh(&dev->rx_lock);
		ieee80211_tx_status_ext(hw, &status);
		spin_unlock_bh(&dev->rx_lock);
	}
	rcu_read_unlock();
}
EXPORT_SYMBOL_GPL(mt76_tx_status_unlock);

/* Keep status.rates, which overlays the control.rates that TX status
 * handlers read, and status_driver_data, which holds struct mt76_tx_cb.
 */
static void
mt76_tx_status_clear(struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	size_t start = offsetofend(typeof(info->status), rates);
	size_t end = offsetof(typeof(info->status), status_driver_data);

	memset((u8 *)&info->status + start, 0, end - start);
}

static void
__mt76_tx_status_skb_done(struct mt76_dev *dev, struct sk_buff *skb, u8 flags,
			  struct sk_buff_head *list)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct mt76_tx_cb *cb = mt76_tx_skb_cb(skb);
	u8 done = MT_TX_CB_DMA_DONE | MT_TX_CB_TXS_DONE;

	flags |= cb->flags;
	cb->flags = flags;

	if ((flags & done) != done)
		return;

	/* Tx status can be unreliable. if it fails, mark the frame as ACKed */
	if (flags & MT_TX_CB_TXS_FAILED &&
	    (dev->drv->drv_flags & MT_DRV_IGNORE_TXS_FAILED)) {
		info->status.rates[0].count = 0;
		info->status.rates[0].idx = -1;
		info->flags |= IEEE80211_TX_STAT_ACK;
	}

	__skb_queue_tail(list, skb);
}

void
mt76_tx_status_skb_done(struct mt76_dev *dev, struct sk_buff *skb,
			struct sk_buff_head *list)
{
	__mt76_tx_status_skb_done(dev, skb, MT_TX_CB_TXS_DONE, list);
}
EXPORT_SYMBOL_GPL(mt76_tx_status_skb_done);

int
mt76_tx_status_skb_add(struct mt76_dev *dev, struct mt76_wcid *wcid,
		       struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct mt76_tx_cb *cb = mt76_tx_skb_cb(skb);
	int pid;

	memset(cb, 0, sizeof(*cb));

	if (!wcid)
		return MT_PACKET_ID_NO_ACK;

	if (info->flags & IEEE80211_TX_CTL_NO_ACK)
		return MT_PACKET_ID_NO_ACK;

	if (!(info->flags & (IEEE80211_TX_CTL_REQ_TX_STATUS |
			     IEEE80211_TX_CTL_RATE_CTRL_PROBE))) {
		if (mt76_is_mmio(dev) &&
		    mtk_wed_device_active(&dev->mmio.wed) &&
		    ((info->flags & IEEE80211_TX_CTL_HW_80211_ENCAP) ||
		     ieee80211_is_data(hdr->frame_control)))
			return MT_PACKET_ID_WED;

		return MT_PACKET_ID_NO_SKB;
	}

	spin_lock_bh(&dev->status_lock);

	if (rcu_access_pointer(dev->wcid[wcid->idx]) != wcid) {
		pid = MT_PACKET_ID_NO_ACK;
		goto out;
	}

	pid = idr_alloc(&wcid->pktid, skb, MT_PACKET_ID_FIRST,
			MT_PACKET_ID_MASK, GFP_ATOMIC);
	if (pid < 0) {
		pid = MT_PACKET_ID_NO_SKB;
		goto out;
	}

	cb->wcid = wcid->idx;
	cb->pktid = pid;

	if (list_empty(&wcid->list))
		list_add_tail(&wcid->list, &dev->wcid_list);

out:
	spin_unlock_bh(&dev->status_lock);

	return pid;
}
EXPORT_SYMBOL_GPL(mt76_tx_status_skb_add);

struct sk_buff *
mt76_tx_status_skb_get(struct mt76_dev *dev, struct mt76_wcid *wcid, int pktid,
		       struct sk_buff_head *list)
{
	struct sk_buff *skb;
	int id;

	lockdep_assert_held(&dev->status_lock);

	skb = idr_remove(&wcid->pktid, pktid);
	if (skb) {
		mt76_tx_status_clear(skb);
		goto out;
	}

	/* look for stale entries in the wcid idr queue */
	idr_for_each_entry(&wcid->pktid, skb, id) {
		struct mt76_tx_cb *cb = mt76_tx_skb_cb(skb);

		if (pktid >= 0) {
			unsigned long timeout = MT_TX_STATUS_SKB_TIMEOUT;

			if (!(cb->flags & MT_TX_CB_DMA_DONE))
				continue;

			/* A frame held to the NAN DW legitimately waits up to
			 * a full DW period (524ms) before it airs; timing its
			 * status out earlier reports a false no-ack to the
			 * one-shot NAN handshakes (PASN, NDP key install).
			 */
			if (wcid->nan_dw)
				timeout = HZ;

			if (time_is_after_jiffies(cb->jiffies + timeout))
				continue;
		}

		/* It has been too long since DMA_DONE, time out this packet
		 * and stop waiting for TXS callback.
		 */
		idr_remove(&wcid->pktid, cb->pktid);
		mt76_tx_status_clear(skb);
		__mt76_tx_status_skb_done(dev, skb, MT_TX_CB_TXS_FAILED |
						    MT_TX_CB_TXS_DONE, list);
	}

out:
	if (idr_is_empty(&wcid->pktid))
		list_del_init(&wcid->list);

	return skb;
}
EXPORT_SYMBOL_GPL(mt76_tx_status_skb_get);

void
mt76_tx_status_check(struct mt76_dev *dev, bool flush)
{
	struct mt76_wcid *wcid, *tmp;
	struct sk_buff_head list;

	mt76_tx_status_lock(dev, &list);
	list_for_each_entry_safe(wcid, tmp, &dev->wcid_list, list)
		mt76_tx_status_skb_get(dev, wcid, flush ? -1 : 0, &list);
	mt76_tx_status_unlock(dev, &list);
}
EXPORT_SYMBOL_GPL(mt76_tx_status_check);

static void
mt76_sta_txq_schedule(struct mt76_dev *dev, struct mt76_wcid *wcid)
{
	struct ieee80211_sta *sta = wcid_to_sta(wcid);
	struct ieee80211_hw *hw;
	int i;

	if (!sta)
		return;

	hw = mt76_phy_hw(dev, wcid->phy_idx);
	for (i = 0; i < ARRAY_SIZE(sta->txq); i++)
		if (sta->txq[i])
			ieee80211_schedule_txq(hw, sta->txq[i]);
	mt76_worker_schedule(&dev->tx_worker);
}

static void
mt76_tx_check_inflight(struct mt76_dev *dev, struct mt76_wcid *wcid)
{
	int pending;
	u16 limit;

	if (!wcid || !(dev->drv->drv_flags & MT_DRV_TX_INFLIGHT_LIMIT))
		return;

	wcid = mt76_wcid_primary(wcid);

	pending = atomic_dec_return(&wcid->tx_inflight);
	if (pending < 0)
		atomic_cmpxchg(&wcid->tx_inflight, pending, 0);

	limit = READ_ONCE(wcid->tx_inflight_limit);
	if (limit && pending == limit - 1)
		mt76_sta_txq_schedule(dev, wcid);
}

static void
mt76_tx_check_non_aql(struct mt76_dev *dev, struct mt76_wcid *wcid,
		      struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	int pending;

	if (!wcid || info->tx_time_est)
		return;

	wcid = mt76_wcid_primary(wcid);

	pending = atomic_dec_return(&wcid->non_aql_packets);
	if (pending < 0)
		atomic_cmpxchg(&wcid->non_aql_packets, pending, 0);

	if (pending == MT_MAX_NON_AQL_PKT - 1)
		mt76_sta_txq_schedule(dev, wcid);
}

void __mt76_tx_complete_skb(struct mt76_dev *dev, u16 wcid_idx, struct sk_buff *skb,
			    struct list_head *free_list)
{
	struct mt76_tx_cb *cb = mt76_tx_skb_cb(skb);
	struct ieee80211_tx_status status = {
		.skb = skb,
		.free_list = free_list,
	};
	struct mt76_wcid *wcid = NULL;
	struct ieee80211_hw *hw;
	struct sk_buff_head list;

	rcu_read_lock();

	wcid = __mt76_wcid_ptr(dev, wcid_idx);
	mt76_tx_check_non_aql(dev, wcid, skb);
	mt76_tx_check_inflight(dev, wcid);

	if (wcid && (dev->drv->drv_flags & MT_DRV_HW_PS_BUFFERING) &&
	    test_bit(MT_WCID_FLAG_PS, &wcid->flags))
		mt76_sta_txq_schedule(dev, wcid);

#ifdef CONFIG_NL80211_TESTMODE
	if (mt76_is_testmode_skb(dev, skb, &hw)) {
		struct mt76_phy *phy = hw->priv;

		if (skb == phy->test.tx_skb)
			phy->test.tx_done++;
		if (phy->test.tx_queued == phy->test.tx_done)
			wake_up(&dev->tx_wait);

		dev_kfree_skb_any(skb);
		goto out;
	}
#endif

	if (cb->pktid < MT_PACKET_ID_FIRST) {
		struct ieee80211_rate_status rs = {};

		mt76_tx_status_clear(skb);
		hw = mt76_tx_status_get_hw(dev, skb);
		status.sta = wcid_to_sta(wcid);
		if (status.sta && (wcid->rate.flags || wcid->rate.legacy)) {
			rs.rate_idx = wcid->rate;
			status.rates = &rs;
			status.n_rates = 1;
		}
		spin_lock_bh(&dev->rx_lock);
		ieee80211_tx_status_ext(hw, &status);
		spin_unlock_bh(&dev->rx_lock);
		goto out;
	}

	mt76_tx_status_lock(dev, &list);
	cb->jiffies = jiffies;
	__mt76_tx_status_skb_done(dev, skb, MT_TX_CB_DMA_DONE, &list);
	mt76_tx_status_unlock(dev, &list);

out:
	rcu_read_unlock();
}
EXPORT_SYMBOL_GPL(__mt76_tx_complete_skb);

static int
__mt76_tx_queue_skb(struct mt76_phy *phy, int qid, struct sk_buff *skb,
		    struct mt76_wcid *wcid, struct ieee80211_sta *sta,
		    bool *stop)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct mt76_queue *q = phy->q_tx[qid];
	struct mt76_dev *dev = phy->dev;
	struct mt76_wcid *primary;
	bool non_aql;
	int pending;
	u16 limit;
	int idx;

	non_aql = !info->tx_time_est;
	idx = dev->queue_ops->tx_queue_skb(phy, q, qid, skb, wcid, sta);
	if (idx < 0 || !sta)
		return idx;

	q->entry[idx].wcid = wcid->idx;

	/* the hardware can report the completion on a different link */
	primary = mt76_wcid_primary(wcid);

	if (dev->drv->drv_flags & MT_DRV_TX_INFLIGHT_LIMIT) {
		pending = atomic_inc_return(&primary->tx_inflight);
		limit = READ_ONCE(primary->tx_inflight_limit);
		if (stop && limit && pending >= limit)
			*stop = true;
	}

	if (!non_aql)
		return idx;

	pending = atomic_inc_return(&primary->non_aql_packets);
	if (stop && pending >= MT_MAX_NON_AQL_PKT)
		*stop = true;

	return idx;
}

void
mt76_tx(struct mt76_phy *phy, struct ieee80211_sta *sta,
	struct mt76_wcid *wcid, struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (void *)skb->data;
	struct mt76_dev *dev = phy->dev;
	struct sk_buff_head *head;

	if (WARN_ON_ONCE(!wcid) || mt76_testmode_enabled(phy)) {
		ieee80211_free_txskb(phy->hw, skb);
		return;
	}

	if (WARN_ON(skb_get_queue_mapping(skb) >= MT_TXQ_PSD))
		skb_set_queue_mapping(skb, MT_TXQ_BE);

	if (!(wcid->tx_info & MT_WCID_TX_INFO_SET))
		ieee80211_get_tx_rates(info->control.vif, sta, skb,
				       info->control.rates, 1);

	info->hw_queue |= FIELD_PREP(MT_TX_HW_QUEUE_PHY, phy->band_idx);

	if ((info->flags & IEEE80211_TX_CTL_TX_OFFCHAN) ||
	    ((info->control.flags & IEEE80211_TX_CTRL_DONT_USE_RATE_MASK) &&
	     ieee80211_is_probe_req(hdr->frame_control)))
		head = &wcid->tx_offchannel;
	else
		head = &wcid->tx_pending;

	spin_lock_bh(&dev->tx_lock);
	if (wcid != &dev->global_wcid &&
	    rcu_access_pointer(dev->wcid[wcid->idx]) != wcid) {
		spin_unlock_bh(&dev->tx_lock);
		ieee80211_free_txskb(phy->hw, skb);
		return;
	}

	spin_lock(&head->lock);
	__skb_queue_tail(head, skb);
	spin_unlock(&head->lock);

	if (list_empty(&wcid->tx_list))
		list_add_tail(&wcid->tx_list, &phy->tx_list);
	spin_unlock_bh(&dev->tx_lock);

	mt76_worker_schedule(&dev->tx_worker);
}
EXPORT_SYMBOL_GPL(mt76_tx);

static struct sk_buff *
mt76_txq_dequeue(struct mt76_phy *phy, struct mt76_txq *mtxq)
{
	struct ieee80211_txq *txq = mtxq_to_txq(mtxq);
	struct ieee80211_tx_info *info;
	struct sk_buff *skb;

	skb = ieee80211_tx_dequeue(phy->hw, txq);
	if (!skb)
		return NULL;

	info = IEEE80211_SKB_CB(skb);
	info->hw_queue |= FIELD_PREP(MT_TX_HW_QUEUE_PHY, phy->band_idx);

	return skb;
}

static void
mt76_queue_ps_skb(struct mt76_phy *phy, struct ieee80211_sta *sta,
		  struct sk_buff *skb, bool last, bool more_data,
		  enum ieee80211_frame_release_type reason)
{
	struct mt76_wcid *wcid = (struct mt76_wcid *)sta->drv_priv;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;

	info->control.flags |= IEEE80211_TX_CTRL_PS_RESPONSE;
	if (last) {
		info->flags |= IEEE80211_TX_STATUS_EOSP |
			       IEEE80211_TX_CTL_REQ_TX_STATUS;

		if (reason == IEEE80211_FRAME_RELEASE_UAPSD &&
		    ieee80211_is_data_qos(hdr->frame_control))
			*ieee80211_get_qos_ctl(hdr) |= IEEE80211_QOS_CTL_EOSP;
	}

	mt76_skb_set_moredata(skb, !last || more_data);
	__mt76_tx_queue_skb(phy, MT_TXQ_PSD, skb, wcid, sta, NULL);
}

static bool
mt76_ps_tids_pending(struct ieee80211_sta *sta, u16 tids)
{
	int i;

	for (i = 0; tids; i++, tids >>= 1) {
		unsigned long frames, bytes;

		if (!(tids & 1) || !sta->txq[i])
			continue;

		ieee80211_txq_get_depth(sta->txq[i], &frames, &bytes);
		if (frames)
			return true;
	}

	return false;
}

void
mt76_release_buffered_frames(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
			     u16 tids, int nframes,
			     enum ieee80211_frame_release_type reason,
			     bool more_data)
{
	struct mt76_phy *phy = hw->priv;
	struct mt76_dev *dev = phy->dev;
	struct sk_buff *last_skb = NULL;
	struct mt76_queue *hwq = phy->q_tx[MT_TXQ_PSD];
	u16 release_tids = tids;
	int i;

	spin_lock_bh(&hwq->lock);
	for (i = 0; tids && nframes; i++, tids >>= 1) {
		struct ieee80211_txq *txq = sta->txq[i];
		struct mt76_txq *mtxq = (struct mt76_txq *)txq->drv_priv;
		struct sk_buff *skb;

		if (!(tids & 1))
			continue;

		do {
			skb = mt76_txq_dequeue(phy, mtxq);
			if (!skb)
				break;

			nframes--;
			if (last_skb)
				mt76_queue_ps_skb(phy, sta, last_skb, false,
						  false, reason);

			last_skb = skb;
		} while (nframes);
	}

	if (last_skb) {
		more_data |= mt76_ps_tids_pending(sta, release_tids);
		mt76_queue_ps_skb(phy, sta, last_skb, true, more_data, reason);
		dev->queue_ops->kick(dev, hwq);
	} else {
		ieee80211_sta_eosp(sta);
	}

	spin_unlock_bh(&hwq->lock);
}
EXPORT_SYMBOL_GPL(mt76_release_buffered_frames);

static bool
mt76_txq_stopped(struct mt76_queue *q)
{
	return q->stopped || q->blocked ||
	       q->queued + MT_TXQ_FREE_THR >= q->ndesc;
}

static bool
mt76_wcid_tx_held(struct mt76_wcid *wcid)
{
	u16 limit;

	wcid = mt76_wcid_primary(wcid);
	if (test_bit(MT_WCID_FLAG_TX_HOLD, &wcid->flags) ||
	    atomic_read(&wcid->non_aql_packets) >= MT_MAX_NON_AQL_PKT)
		return true;

	limit = READ_ONCE(wcid->tx_inflight_limit);
	return limit && atomic_read(&wcid->tx_inflight) >= limit;
}

static int
mt76_txq_send_burst(struct mt76_phy *phy, struct mt76_queue *q,
		    struct mt76_txq *mtxq, struct mt76_wcid *wcid)
{
	struct mt76_dev *dev = phy->dev;
	struct ieee80211_txq *txq = mtxq_to_txq(mtxq);
	enum mt76_txq_id qid = mt76_txq_get_qid(txq);
	struct ieee80211_tx_info *info;
	struct sk_buff *skb;
	int n_frames = 1;
	bool stop = false;
	int idx;

	if (mt76_wcid_tx_held(wcid))
		return 0;

	skb = mt76_txq_dequeue(phy, mtxq);
	if (!skb)
		return 0;

	info = IEEE80211_SKB_CB(skb);
	if (!(wcid->tx_info & MT_WCID_TX_INFO_SET))
		ieee80211_get_tx_rates(txq->vif, txq->sta, skb,
				       info->control.rates, 1);

	spin_lock(&q->lock);
	idx = __mt76_tx_queue_skb(phy, qid, skb, wcid, txq->sta, &stop);
	spin_unlock(&q->lock);
	if (idx < 0 && idx != MT76_TX_DROPPED)
		return idx;

	do {
		if (test_bit(MT76_RESET, &phy->state) || phy->offchannel)
			break;

		if (stop || mt76_txq_stopped(q))
			break;

		skb = mt76_txq_dequeue(phy, mtxq);
		if (!skb)
			break;

		info = IEEE80211_SKB_CB(skb);
		if (!(wcid->tx_info & MT_WCID_TX_INFO_SET))
			ieee80211_get_tx_rates(txq->vif, txq->sta, skb,
					       info->control.rates, 1);

		spin_lock(&q->lock);
		idx = __mt76_tx_queue_skb(phy, qid, skb, wcid, txq->sta, &stop);
		spin_unlock(&q->lock);
		if (idx < 0 && idx != MT76_TX_DROPPED)
			break;

		n_frames++;
	} while (1);

	spin_lock(&q->lock);
	dev->queue_ops->kick(dev, q);
	spin_unlock(&q->lock);

	return n_frames;
}

static int
mt76_txq_schedule_list(struct mt76_phy *phy, enum mt76_txq_id qid)
{
	struct mt76_dev *dev = phy->dev;
	struct ieee80211_txq *txq;
	struct mt76_txq *mtxq;
	struct mt76_wcid *wcid;
	struct mt76_queue *q;
	int ret = 0;

	while (1) {
		int n_frames = 0;

		txq = ieee80211_next_txq(phy->hw, qid);
		if (!txq)
			break;

		mtxq = (struct mt76_txq *)txq->drv_priv;
		wcid = __mt76_wcid_ptr(dev, mtxq->wcid);
		if (!wcid)
			continue;

		phy = mt76_dev_phy(dev, wcid->phy_idx);
		if (test_bit(MT76_RESET, &phy->state) || phy->offchannel)
			continue;

		q = phy->q_tx[qid];

		if (test_bit(MT_WCID_FLAG_PS, &wcid->flags) &&
		    !(dev->drv->drv_flags & MT_DRV_HW_PS_BUFFERING))
			continue;

		if (mt76_wcid_tx_held(wcid))
			continue;
		if (dev->queue_ops->tx_cleanup &&
		    q->queued + 2 * MT_TXQ_FREE_THR >= q->ndesc) {
			dev->queue_ops->tx_cleanup(dev, q, false);
		}

		if (mtxq->send_bar && mtxq->aggr) {
			struct ieee80211_txq *txq = mtxq_to_txq(mtxq);
			struct ieee80211_sta *sta = txq->sta;
			struct ieee80211_vif *vif = txq->vif;
			u16 agg_ssn = mtxq->agg_ssn;
			u8 tid = txq->tid;

			mtxq->send_bar = false;
			ieee80211_send_bar(vif, sta->addr, tid, agg_ssn);
		}

		if (!mt76_txq_stopped(q))
			n_frames = mt76_txq_send_burst(phy, q, mtxq, wcid);

		ieee80211_return_txq(phy->hw, txq, false);

		if (unlikely(n_frames < 0))
			return n_frames;

		ret += n_frames;
	}

	return ret;
}

void mt76_txq_schedule(struct mt76_phy *phy, enum mt76_txq_id qid)
{
	int len;

	if (qid >= 4)
		return;

	local_bh_disable();
	rcu_read_lock();

	do {
		ieee80211_txq_schedule_start(phy->hw, qid);
		len = mt76_txq_schedule_list(phy, qid);
		ieee80211_txq_schedule_end(phy->hw, qid);
	} while (len > 0);

	rcu_read_unlock();
	local_bh_enable();
}
EXPORT_SYMBOL_GPL(mt76_txq_schedule);

static void
mt76_txq_return_phy(struct mt76_phy *phy, struct ieee80211_txq *txq)
{
	struct mt76_txq *mtxq;
	struct mt76_wcid *wcid;

	if (!txq)
		return;

	mtxq = (struct mt76_txq *)txq->drv_priv;
	wcid = __mt76_wcid_ptr(phy->dev, mtxq->wcid);
	if (wcid && mt76_dev_phy(phy->dev, wcid->phy_idx) == phy)
		ieee80211_return_txq(phy->hw, txq, false);
}

static void mt76_txq_return_sta(void *data, struct ieee80211_sta *sta)
{
	struct mt76_phy *phy = data;
	int i;

	for (i = 0; i < ARRAY_SIZE(sta->txq); i++)
		mt76_txq_return_phy(phy, sta->txq[i]);
}

static void
mt76_txq_return_vif(void *data, u8 *mac, struct ieee80211_vif *vif)
{
	struct mt76_phy *phy = data;

	mt76_txq_return_phy(phy, vif->txq);
	mt76_txq_return_phy(phy, vif->txq_mgmt);
}

void mt76_txq_return_all(struct mt76_phy *phy)
{
	ieee80211_iterate_stations_atomic(phy->hw, mt76_txq_return_sta, phy);
	ieee80211_iterate_active_interfaces_atomic(phy->hw,
						   IEEE80211_IFACE_ITER_NORMAL,
						   mt76_txq_return_vif, phy);
}

static bool
mt76_tx_ps_bufferable(struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_vif *vif = info->control.vif;

	if (ieee80211_is_any_nullfunc(hdr->frame_control))
		return vif && vif->type == NL80211_IFTYPE_AP;

	return ieee80211_is_bufferable_mmpdu(skb);
}

static bool
mt76_tx_disconnect_bufferable(struct mt76_dev *dev, struct mt76_wcid *wcid,
			      struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_vif *vif = info->control.vif;

	return (dev->drv->drv_flags & MT_DRV_HW_PS_BUFFERING) && wcid->sta &&
	       vif && vif->type == NL80211_IFTYPE_AP &&
	       is_unicast_ether_addr(hdr->addr1) &&
	       (ieee80211_is_deauth(hdr->frame_control) ||
		ieee80211_is_disassoc(hdr->frame_control));
}

static int
mt76_tx_disconnect_qid(struct mt76_wcid *wcid, struct sk_buff *skb)
{
	struct mt76_wcid *primary = mt76_wcid_primary(wcid);
	unsigned long ps_start = READ_ONCE(primary->ps_start);

	if (ps_start && time_after(jiffies, ps_start + MT_TX_PS_GONE_TIMEOUT) &&
	    mt76_wcid_tx_held(wcid))
		return MT_TXQ_PSD;

	skb_set_queue_mapping(skb, IEEE80211_AC_BE);

	return MT_TXQ_BE;
}

static int
mt76_txq_schedule_pending_wcid(struct mt76_phy *phy, struct mt76_wcid *wcid,
			       struct sk_buff_head *head)
{
	struct mt76_dev *dev = phy->dev;
	struct ieee80211_sta *sta;
	struct mt76_queue *q;
	struct sk_buff *skb;
	int ret = 0;

	spin_lock(&head->lock);
	while ((skb = skb_peek(head)) != NULL) {
		struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
		int qid = skb_get_queue_mapping(skb);

		if ((dev->drv->drv_flags & MT_DRV_HW_MGMT_TXQ) &&
		    !(info->flags & IEEE80211_TX_CTL_HW_80211_ENCAP) &&
		    !ieee80211_is_data_present(hdr->frame_control)) {
			if (!(wcid->tx_info & MT_WCID_TX_INFO_SET) ||
			    !mt76_tx_ps_bufferable(skb) ||
			    head == &wcid->tx_offchannel)
				qid = MT_TXQ_PSD;
			else if (mt76_tx_disconnect_bufferable(dev, wcid, skb))
				qid = mt76_tx_disconnect_qid(wcid, skb);
			else if (ieee80211_is_deauth(hdr->frame_control))
				qid = MT_TXQ_PSD;
		}

		/* NAN unicast mgmt (NAFs) must stay on its AC queue: the
		 * PSD path maps to the ALTX (force-TX) hardware queue,
		 * which escapes the per-peer STA_PAUSE availability gating
		 * and transmits regardless of the peer's committed bitmap.
		 */
		if (qid == MT_TXQ_PSD && (wcid->sta || wcid->nan_dw) &&
		    info->control.vif &&
		    (info->control.vif->type == NL80211_IFTYPE_NAN ||
		     info->control.vif->type == NL80211_IFTYPE_NAN_DATA) &&
		    head != &wcid->tx_offchannel)
			qid = skb_get_queue_mapping(skb);

		q = phy->q_tx[qid];
		if (mt76_txq_stopped(q) || test_bit(MT76_RESET, &phy->state)) {
			ret = -1;
			break;
		}

		__skb_unlink(skb, head);
		spin_unlock(&head->lock);

		sta = wcid_to_sta(wcid);
		spin_lock(&q->lock);
		__mt76_tx_queue_skb(phy, qid, skb, wcid, sta, NULL);
		dev->queue_ops->kick(dev, q);
		spin_unlock(&q->lock);

		spin_lock(&head->lock);
	}
	spin_unlock(&head->lock);

	return ret;
}

void mt76_txq_schedule_pending(struct mt76_phy *phy)
{
	struct mt76_dev *dev = phy->dev;
	LIST_HEAD(tx_list);
	int ret = 0;

	if (list_empty(&phy->tx_list))
		return;

	local_bh_disable();
	rcu_read_lock();

	spin_lock(&dev->tx_lock);
	list_splice_init(&phy->tx_list, &tx_list);
	while (!list_empty(&tx_list)) {
		struct mt76_wcid *wcid;

		wcid = list_first_entry(&tx_list, struct mt76_wcid, tx_list);
		list_del_init(&wcid->tx_list);

		spin_unlock(&dev->tx_lock);
		if (ret >= 0)
			ret = mt76_txq_schedule_pending_wcid(phy, wcid, &wcid->tx_offchannel);
		if (ret >= 0 && !phy->offchannel &&
		    !test_bit(MT_WCID_FLAG_TX_HOLD,
			      &mt76_wcid_primary(wcid)->flags))
			ret = mt76_txq_schedule_pending_wcid(phy, wcid, &wcid->tx_pending);
		spin_lock(&dev->tx_lock);

		if ((!skb_queue_empty(&wcid->tx_pending) ||
		     !skb_queue_empty(&wcid->tx_offchannel)) &&
		    list_empty(&wcid->tx_list))
			list_add_tail(&wcid->tx_list, &phy->tx_list);
	}
	spin_unlock(&dev->tx_lock);

	rcu_read_unlock();
	local_bh_enable();
}
EXPORT_SYMBOL_GPL(mt76_txq_schedule_pending);

void mt76_txq_purge_pending(struct mt76_phy *phy)
{
	struct mt76_dev *dev = phy->dev;
	struct sk_buff_head list;
	struct mt76_wcid *wcid;

	__skb_queue_head_init(&list);

	spin_lock_bh(&dev->tx_lock);
	list_for_each_entry(wcid, &phy->tx_list, tx_list) {
		spin_lock(&wcid->tx_pending.lock);
		skb_queue_splice_tail_init(&wcid->tx_pending, &list);
		spin_unlock(&wcid->tx_pending.lock);
	}
	spin_unlock_bh(&dev->tx_lock);

	ieee80211_purge_tx_queue(phy->hw, &list);
}
EXPORT_SYMBOL_GPL(mt76_txq_purge_pending);

void mt76_txq_schedule_all(struct mt76_phy *phy)
{
	struct mt76_phy *main_phy = &phy->dev->phy;
	int i;

	mt76_txq_schedule_pending(phy);

	if (phy != main_phy && phy->hw == main_phy->hw)
		return;

	for (i = 0; i <= MT_TXQ_BK; i++)
		mt76_txq_schedule(phy, i);
}
EXPORT_SYMBOL_GPL(mt76_txq_schedule_all);

void mt76_tx_worker_run(struct mt76_dev *dev)
{
	struct mt76_phy *phy;
	int i;

	mt76_txq_schedule_all(&dev->phy);
	for (i = 0; i < ARRAY_SIZE(dev->phys); i++) {
		phy = dev->phys[i];
		if (!phy)
			continue;

		mt76_txq_schedule_all(phy);
	}

#ifdef CONFIG_NL80211_TESTMODE
	for (i = 0; i < ARRAY_SIZE(dev->phys); i++) {
		phy = dev->phys[i];
		if (!phy || !phy->test.tx_pending)
			continue;

		mt76_testmode_tx_pending(phy);
	}
#endif
}
EXPORT_SYMBOL_GPL(mt76_tx_worker_run);

void mt76_tx_worker(struct mt76_worker *w)
{
	struct mt76_dev *dev = container_of(w, struct mt76_dev, tx_worker);

	mt76_tx_worker_run(dev);
}

void mt76_stop_tx_queues(struct mt76_phy *phy, struct ieee80211_sta *sta,
			 bool send_bar)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(sta->txq); i++) {
		struct ieee80211_txq *txq = sta->txq[i];
		struct mt76_queue *hwq;
		struct mt76_txq *mtxq;

		if (!txq)
			continue;

		hwq = phy->q_tx[mt76_txq_get_qid(txq)];
		mtxq = (struct mt76_txq *)txq->drv_priv;

		spin_lock_bh(&hwq->lock);
		mtxq->send_bar = mtxq->aggr && send_bar;
		spin_unlock_bh(&hwq->lock);
	}
}
EXPORT_SYMBOL_GPL(mt76_stop_tx_queues);

void mt76_sta_ps_transition(struct mt76_dev *dev, struct mt76_wcid *wcid,
			    bool ps)
{
	if (ps) {
		if (!test_and_set_bit(MT_WCID_FLAG_PS, &wcid->flags))
			WRITE_ONCE(wcid->ps_start, jiffies | 1);
		mt76_worker_schedule(&dev->tx_worker);
		return;
	}

	WRITE_ONCE(wcid->ps_start, 0);
	clear_bit(MT_WCID_FLAG_PS, &wcid->flags);
	mt76_sta_txq_schedule(dev, wcid);
}
EXPORT_SYMBOL_GPL(mt76_sta_ps_transition);

void mt76_wcid_tx_limit_set(struct mt76_dev *dev, struct mt76_wcid *wcid,
			    u16 limit)
{
	u16 prev;

	wcid = mt76_wcid_primary(wcid);
	prev = READ_ONCE(wcid->tx_inflight_limit);
	WRITE_ONCE(wcid->tx_inflight_limit, limit);

	if (prev && (!limit || limit > prev))
		mt76_sta_txq_schedule(dev, wcid);
}
EXPORT_SYMBOL_GPL(mt76_wcid_tx_limit_set);

void mt76_wcid_tx_hold_set(struct mt76_dev *dev, struct mt76_wcid *wcid,
			   bool hold)
{
	wcid = mt76_wcid_primary(wcid);
	if (hold) {
		set_bit(MT_WCID_FLAG_TX_HOLD, &wcid->flags);
		return;
	}

	if (test_and_clear_bit(MT_WCID_FLAG_TX_HOLD, &wcid->flags))
		mt76_sta_txq_schedule(dev, wcid);
}
EXPORT_SYMBOL_GPL(mt76_wcid_tx_hold_set);

void mt76_wake_tx_queue(struct ieee80211_hw *hw, struct ieee80211_txq *txq)
{
	struct mt76_phy *phy = hw->priv;
	struct mt76_dev *dev = phy->dev;

	mt76_worker_schedule(&dev->tx_worker);
}
EXPORT_SYMBOL_GPL(mt76_wake_tx_queue);

u8 mt76_ac_to_hwq(u8 ac)
{
	static const u8 wmm_queue_map[] = {
		[IEEE80211_AC_BE] = 0,
		[IEEE80211_AC_BK] = 1,
		[IEEE80211_AC_VI] = 2,
		[IEEE80211_AC_VO] = 3,
	};

	if (WARN_ON(ac >= IEEE80211_NUM_ACS))
		return 0;

	return wmm_queue_map[ac];
}
EXPORT_SYMBOL_GPL(mt76_ac_to_hwq);

int mt76_skb_adjust_pad(struct sk_buff *skb, int pad)
{
	struct sk_buff *iter, *last = skb;

	/* First packet of a A-MSDU burst keeps track of the whole burst
	 * length, need to update length of it and the last packet.
	 */
	skb_walk_frags(skb, iter) {
		last = iter;
		if (!iter->next) {
			skb->data_len += pad;
			skb->len += pad;
			break;
		}
	}

	if (__skb_pad(last, pad, false))
		return -ENOMEM;

	__skb_put(last, pad);

	return 0;
}
EXPORT_SYMBOL_GPL(mt76_skb_adjust_pad);

void mt76_queue_tx_complete(struct mt76_dev *dev, struct mt76_queue *q,
			    struct mt76_queue_entry *e)
{
	if (e->skb)
		dev->drv->tx_complete_skb(dev, e);

	spin_lock_bh(&q->lock);
	q->tail = (q->tail + 1) % q->ndesc;
	q->queued--;
	spin_unlock_bh(&q->lock);
}
EXPORT_SYMBOL_GPL(mt76_queue_tx_complete);

void __mt76_set_tx_blocked(struct mt76_dev *dev, bool blocked)
{
	struct mt76_phy *phy = &dev->phy;
	struct mt76_queue *q = phy->q_tx[0];

	if (blocked == q->blocked)
		return;

	q->blocked = blocked;

	phy = dev->phys[MT_BAND1];
	if (phy) {
		q = phy->q_tx[0];
		q->blocked = blocked;
	}
	phy = dev->phys[MT_BAND2];
	if (phy) {
		q = phy->q_tx[0];
		q->blocked = blocked;
	}

	if (!blocked)
		mt76_worker_schedule(&dev->tx_worker);
}
EXPORT_SYMBOL_GPL(__mt76_set_tx_blocked);

int mt76_token_consume(struct mt76_dev *dev, struct mt76_txwi_cache **ptxwi)
{
	int token;

	spin_lock_bh(&dev->token_lock);

	token = idr_alloc(&dev->token, *ptxwi, dev->token_start,
			  dev->token_start + dev->token_size,
			  GFP_ATOMIC);
	if (token >= dev->token_start) {
		dev->token_count++;

		if ((*ptxwi)->qid == MT_TXQ_PSD) {
			struct mt76_phy *mphy = mt76_dev_phy(dev, (*ptxwi)->phy_idx);
			atomic_inc(&mphy->mgmt_tx_pending);
		}
	}

#ifdef CONFIG_NET_MEDIATEK_SOC_WED
	if (mtk_wed_device_active(&dev->mmio.wed) &&
	    token >= dev->mmio.wed.wlan.token_start)
		dev->wed_token_count++;
#endif

	if (dev->token_count >= dev->token_size - MT76_TOKEN_FREE_THR)
		__mt76_set_tx_blocked(dev, true);

	spin_unlock_bh(&dev->token_lock);

	return token;
}
EXPORT_SYMBOL_GPL(mt76_token_consume);

int mt76_rx_token_consume(struct mt76_dev *dev, void *ptr,
			  struct mt76_txwi_cache *t, dma_addr_t phys)
{
	int token;

	spin_lock_bh(&dev->rx_token_lock);
	token = idr_alloc(&dev->rx_token, t, 0, dev->rx_token_size,
			  GFP_ATOMIC);
	if (token >= 0) {
		t->ptr = ptr;
		t->dma_addr = phys;
	}
	spin_unlock_bh(&dev->rx_token_lock);

	return token;
}
EXPORT_SYMBOL_GPL(mt76_rx_token_consume);

struct mt76_txwi_cache *
mt76_token_release(struct mt76_dev *dev, int token, bool *wake)
{
	struct mt76_txwi_cache *txwi;

	/* IDs below token_start belong to the NPU, so the IDR never has them.
	 * Look at the queues only if they are blocked: after a reset, no host
	 * token may be left to wake them.
	 */
	if (token < dev->token_start &&
	    !(wake && READ_ONCE(dev->phy.q_tx[0]->blocked)))
		return NULL;

	spin_lock_bh(&dev->token_lock);

	txwi = idr_remove(&dev->token, token);
	if (txwi) {
		dev->token_count--;

		if (txwi->qid == MT_TXQ_PSD) {
			struct mt76_phy *mphy = mt76_dev_phy(dev, txwi->phy_idx);
			if (atomic_dec_and_test(&mphy->mgmt_tx_pending))
				wake_up(&dev->tx_wait);
		}

#ifdef CONFIG_NET_MEDIATEK_SOC_WED
		if (mtk_wed_device_active(&dev->mmio.wed) &&
		    token >= dev->mmio.wed.wlan.token_start &&
		    --dev->wed_token_count == 0)
			wake_up(&dev->tx_wait);
#endif
	}

	if (wake && dev->token_count < dev->token_size - MT76_TOKEN_FREE_THR &&
	    dev->phy.q_tx[0]->blocked)
		*wake = true;

	spin_unlock_bh(&dev->token_lock);

	return txwi;
}
EXPORT_SYMBOL_GPL(mt76_token_release);

struct mt76_txwi_cache *
mt76_rx_token_release(struct mt76_dev *dev, int token)
{
	struct mt76_txwi_cache *t;

	spin_lock_bh(&dev->rx_token_lock);
	t = idr_remove(&dev->rx_token, token);
	spin_unlock_bh(&dev->rx_token_lock);

	return t;
}
EXPORT_SYMBOL_GPL(mt76_rx_token_release);

struct mt76_txwi_cache *
mt76_rx_token_release_addr(struct mt76_dev *dev, int token, u32 addr)
{
	struct mt76_txwi_cache *t;
	int id;

	spin_lock_bh(&dev->rx_token_lock);
	t = idr_find(&dev->rx_token, token);
	if (!t || lower_32_bits(t->dma_addr) != addr) {
		idr_for_each_entry(&dev->rx_token, t, id)
			if (lower_32_bits(t->dma_addr) == addr)
				break;
		token = id;
	}
	if (t)
		idr_remove(&dev->rx_token, token);
	spin_unlock_bh(&dev->rx_token_lock);

	return t;
}
EXPORT_SYMBOL_GPL(mt76_rx_token_release_addr);

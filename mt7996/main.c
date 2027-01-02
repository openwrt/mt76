// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Copyright (C) 2022 MediaTek Inc.
 */

#include "mt7996.h"
#include "mcu.h"
#include "mac.h"

static u32 mt7996_phy_rts_threshold(struct mt7996_phy *phy)
{
	struct wiphy *wiphy = phy->mt76->hw->wiphy;
	struct mt7996_dev *dev = phy->dev;
	int i;

	for (i = 0; i < wiphy->n_radio; i++)
		if (dev->radio_phy[i] == phy)
			return wiphy->radio_cfg[i].rts_threshold;

	return wiphy->rts_threshold;
}

int mt7996_run(struct mt7996_phy *phy)
{
	struct mt7996_dev *dev = phy->dev;
	int ret;

	mt7996_mac_enable_nf(dev, phy->mt76->band_idx);

	ret = mt7996_mcu_set_rts_thresh(phy, mt7996_phy_rts_threshold(phy));
	if (ret)
		return ret;

	ret = mt7996_mcu_set_radio_en(phy, true);
	if (ret)
		return ret;

	ret = mt7996_mcu_set_chan_info(phy, UNI_CHANNEL_RX_PATH);
	if (ret)
		goto disable_radio;

	/* the thermal core does not repeat a state that it has set before */
	ret = mt7996_mcu_set_thermal_throttling(phy,
						MT7996_THERMAL_THROTTLE_MAX -
						phy->cdev_state);
	if (ret)
		goto disable_radio;

	ret = mt7996_mcu_set_thermal_protect(phy, true);
	if (ret)
		goto disable_radio;

	ret = mt7996_mcu_set_tx_power_ctrl(phy, UNI_TXPOWER_SKU_POWER_LIMIT_CTRL,
					   true);
	if (ret)
		goto disable_radio;

	set_bit(MT76_STATE_RUNNING, &phy->mt76->state);
	mt7996_mac_set_coverage_class(phy);

	ieee80211_queue_delayed_work(dev->mphy.hw, &phy->mt76->mac_work,
				     MT7996_WATCHDOG_TIME);

	if (!phy->counter_reset) {
		mt7996_mac_reset_counters(phy);
		phy->counter_reset = true;
	}

	return 0;

disable_radio:
	mt7996_mcu_set_radio_en(phy, false);

	return ret;
}

static int mt7996_start(struct ieee80211_hw *hw)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	int ret;

	clear_bit(MT76_RESTART, &dev->mphy.state);

	mutex_lock(&dev->mt76.mutex);
	ret = mt7996_mcu_set_hdr_trans(dev, true);
	if (!ret && !is_mt7996(&dev->mt76)) {
		u8 queue = mt76_connac_lmac_mapping(IEEE80211_AC_VI);

		ret = mt7996_mcu_cp_support(dev, queue);
	}
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static void mt7996_stop_phy(struct mt7996_phy *phy)
{
	struct mt7996_dev *dev;

	if (!phy || !test_bit(MT76_STATE_RUNNING, &phy->mt76->state))
		return;

	dev = phy->dev;

	cancel_delayed_work_sync(&phy->mt76->mac_work);

	mutex_lock(&dev->mt76.mutex);

	mt7996_mcu_rdd_resume_tx(phy);
	mt7996_mcu_set_radio_en(phy, false);

	clear_bit(MT76_STATE_RUNNING, &phy->mt76->state);

	mutex_unlock(&dev->mt76.mutex);
}

static void mt7996_stop(struct ieee80211_hw *hw, bool suspend)
{
}

static inline int get_free_idx(u64 mask, u8 start, u8 end)
{
	if (~mask & GENMASK_ULL(end, start))
		return __ffs64(~mask & GENMASK_ULL(end, start)) + 1;
	return 0;
}

static int get_omac_idx(enum nl80211_iftype type, u64 mask)
{
	int i;

	switch (type) {
	case NL80211_IFTYPE_MESH_POINT:
	case NL80211_IFTYPE_ADHOC:
	case NL80211_IFTYPE_STATION:
		/* prefer hw bssid slot 1-3 */
		i = get_free_idx(mask, HW_BSSID_1, HW_BSSID_3);
		if (i)
			return i - 1;

		if (type != NL80211_IFTYPE_STATION)
			break;

		i = get_free_idx(mask, EXT_BSSID_1, EXT_BSSID_MAX);
		if (i)
			return i - 1;

		if (~mask & BIT(HW_BSSID_0))
			return HW_BSSID_0;

		break;
	case NL80211_IFTYPE_MONITOR:
	case NL80211_IFTYPE_AP:
		/* ap uses hw bssid 0 and ext bssid */
		if (~mask & BIT(HW_BSSID_0))
			return HW_BSSID_0;

		i = get_free_idx(mask, EXT_BSSID_1, EXT_BSSID_MAX);
		if (i)
			return i - 1;

		break;
	default:
		WARN_ON(1);
		break;
	}

	return -1;
}

static int get_own_mld_idx(u64 mask, bool group_mld)
{
	u8 start = group_mld ? 0 : 16;
	u8 end = group_mld ? 15 : 63;
	int idx;

	idx = get_free_idx(mask, start, end);
	if (idx)
		return idx - 1;

	/* If the 16-63 range is not available, perform another lookup in the
	 * range 0-15
	 */
	if (!group_mld) {
		idx = get_free_idx(mask, 0, 15);
		if (idx)
			return idx - 1;
	}

	return -EINVAL;
}

static void
mt7996_init_bitrate_mask(struct ieee80211_vif *vif, struct mt7996_vif_link *mlink)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mlink->bitrate_mask.control); i++) {
		mlink->bitrate_mask.control[i].gi = NL80211_TXRATE_DEFAULT_GI;
		mlink->bitrate_mask.control[i].he_gi = 0xff;
		mlink->bitrate_mask.control[i].he_ltf = 0xff;
		mlink->bitrate_mask.control[i].eht_gi = 0xff;
		mlink->bitrate_mask.control[i].eht_ltf = 0xff;
		mlink->bitrate_mask.control[i].legacy = GENMASK(31, 0);
		memset(mlink->bitrate_mask.control[i].ht_mcs, 0xff,
		       sizeof(mlink->bitrate_mask.control[i].ht_mcs));
		memset(mlink->bitrate_mask.control[i].vht_mcs, 0xff,
		       sizeof(mlink->bitrate_mask.control[i].vht_mcs));
		memset(mlink->bitrate_mask.control[i].he_mcs, 0xff,
		       sizeof(mlink->bitrate_mask.control[i].he_mcs));
	}
}

struct mt7996_group_cipher_data {
	unsigned int link_id;
	u8 cipher;
};

static void
mt7996_group_cipher_iter(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta,
			 struct ieee80211_key_conf *key, void *data)
{
	struct mt7996_group_cipher_data *gc = data;

	if (sta || key->keyidx > 3)
		return;

	if (key->link_id >= 0 && key->link_id != gc->link_id)
		return;

	gc->cipher = mt76_connac_mcu_get_cipher(key->cipher);
}

static void
mt7996_vif_link_cipher_update(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			      struct ieee80211_vif *vif,
			      struct ieee80211_bss_conf *link_conf,
			      unsigned int link_id,
			      struct mt7996_vif_link *link,
			      struct ieee80211_key_conf *key)
{
	struct mt7996_group_cipher_data gc = {
		.link_id = link_id,
	};
	struct mt7996_phy *phy;

	if (key->keyidx > 3)
		return;

	/* mac80211 clears the upload flag of a key before its DISABLE_KEY,
	 * so the walk sees only the group keys that stay on the link
	 */
	if (cmd == SET_KEY)
		gc.cipher = mt76_connac_mcu_get_cipher(key->cipher);
	else
		ieee80211_iter_keys(hw, vif, mt7996_group_cipher_iter, &gc);

	if (gc.cipher == link->mt76.cipher)
		return;

	link->mt76.cipher = gc.cipher;
	phy = mt7996_vif_link_phy(link);
	if (phy)
		mt7996_mcu_add_bss_info(phy, vif, link_conf, &link->mt76,
					&link->msta_link, true);
}

static bool
mt7996_sta_pair_link(struct mt7996_sta *msta, unsigned int link_id)
{
	return msta->peer_mld_links &&
	       (link_id == msta->fw_mld_link_id ||
		link_id == msta->fw_sec_link_id);
}

/* the firmware writes the pairwise key of any link also to the primary
 * and the secondary of the peer group
 */
static void
mt7996_sta_pair_key_idx_set(struct mt7996_dev *dev, struct mt7996_sta *msta,
			    enum set_key_cmd cmd, u8 idx)
{
	u8 pair[] = { msta->fw_mld_link_id, msta->fw_sec_link_id };
	int i;

	if (!msta->peer_mld_links)
		return;

	for (i = 0; i < ARRAY_SIZE(pair); i++) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link_protected(dev, msta, pair[i]);
		if (!msta_link)
			continue;

		if (cmd == SET_KEY)
			msta_link->wcid.hw_key_idx = idx;
		else if (msta_link->wcid.hw_key_idx == idx)
			msta_link->wcid.hw_key_idx = -1;
	}
}

static int
mt7996_vif_link_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			unsigned int link_id, struct mt7996_vif_link *link,
			struct ieee80211_key_conf *key)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct ieee80211_bss_conf *link_conf;
	struct mt7996_sta_link *msta_link;
	struct mt7996_sta *msta = NULL;
	int idx = key->keyidx;
	u8 *wcid_keyidx;
	bool is_bigtk, pairwise;
	int err;

	link_conf = link_conf_dereference_protected(vif, link_id);
	if (!link_conf)
		link_conf = &vif->bss_conf;

	if (sta) {
		msta = (struct mt7996_sta *)sta->drv_priv;
		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (!msta_link)
			return 0;

		if (!msta_link->wcid.sta)
			return -EOPNOTSUPP;
	} else {
		mt7996_vif_link_cipher_update(hw, cmd, vif, link_conf, link_id,
					      link, key);
		/* the link add or reuse installs a key that comes first */
		if (!mt7996_vif_link_phy(link))
			return 0;

		msta_link = &link->msta_link;
	}
	wcid_keyidx = &msta_link->wcid.hw_key_idx;

	is_bigtk = key->keyidx == 6 || key->keyidx == 7;
	switch (key->cipher) {
	case WLAN_CIPHER_SUITE_AES_CMAC:
	case WLAN_CIPHER_SUITE_BIP_CMAC_256:
	case WLAN_CIPHER_SUITE_BIP_GMAC_128:
	case WLAN_CIPHER_SUITE_BIP_GMAC_256:
		if (is_bigtk) {
			wcid_keyidx = &msta_link->wcid.hw_key_idx2;
			key->flags |= IEEE80211_KEY_FLAG_GENERATE_MMIE;
		}
		break;
	default:
		break;
	}

	pairwise = msta && (key->flags & IEEE80211_KEY_FLAG_PAIRWISE);
	if (cmd != SET_KEY && idx == *wcid_keyidx)
		*wcid_keyidx = -1;
	if (cmd != SET_KEY && pairwise)
		mt7996_sta_pair_key_idx_set(dev, msta, cmd, idx);

	/* only do remove key for BIGTK */
	if (cmd != SET_KEY && !is_bigtk)
		return 0;

	mt76_wcid_key_link_setup(&msta_link->wcid, key);

	err = mt7996_mcu_add_key(&dev->mt76, link, key,
				 MCU_WMWA_UNI_CMD(STA_REC_UPDATE),
				 &msta_link->wcid, cmd);
	if (!err && cmd == SET_KEY) {
		*wcid_keyidx = idx;
		if (pairwise)
			mt7996_sta_pair_key_idx_set(dev, msta, cmd, idx);
	}

	/* remove and add beacon in order to enable beacon protection */
	if (cmd == SET_KEY && is_bigtk && link_conf->enable_beacon) {
		mt7996_mcu_add_beacon(hw, vif, link_conf, false);
		mt7996_mcu_add_beacon(hw, vif, link_conf, true);
	}

	return err;
}

static int
mt7996_set_hw_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
		  struct ieee80211_vif *vif, struct ieee80211_sta *sta,
		  unsigned int link_id, struct ieee80211_key_conf *key)
{
	struct mt7996_vif_link *link;

	/* the link add installs a key that comes before its link */
	link = mt7996_vif_link(mt7996_hw_dev(hw), vif, link_id);
	if (!link)
		return 0;

	return mt7996_vif_link_set_key(hw, cmd, vif, sta, link_id, link, key);
}

struct mt7996_key_iter_data {
	enum set_key_cmd cmd;
	unsigned int link_id;
	struct mt7996_vif_link *link;
	struct ieee80211_sta *sta;
};

static void
mt7996_key_iter(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		struct ieee80211_sta *sta, struct ieee80211_key_conf *key,
		void *data)
{
	struct mt7996_key_iter_data *it = data;
	int err;

	if (sta != it->sta)
		return;

	if (key->link_id >= 0 && key->link_id != it->link_id)
		return;

	err = mt7996_vif_link_set_key(hw, it->cmd, vif, sta, it->link_id,
				      it->link, key);
	WARN(err, "key %d not installed on link %u: %d\n", key->keyidx,
	     it->link_id, err);
}

static void
mt7996_vif_link_keys_set(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			 unsigned int link_id, struct mt7996_vif_link *link)
{
	struct mt7996_key_iter_data it = {
		.cmd = SET_KEY,
		.link_id = link_id,
		.link = link,
	};

	ieee80211_iter_keys(hw, vif, mt7996_key_iter, &it);
}

static bool
mt7996_mcu_cmd_answered(int err)
{
	return !err || err == -EREMOTEIO;
}

static void mt7996_vif_link_bmc_add(struct mt7996_dev *dev,
				    struct ieee80211_bss_conf *link_conf,
				    struct mt7996_vif_link *link, bool newly)
{
	if (!mt7996_mcu_add_sta(dev, link_conf, NULL, link, NULL,
				CONN_STATE_PORT_SECURE, newly))
		link->bmc_sta_added = true;
}

static void mt7996_vif_link_bmc_remove(struct mt7996_dev *dev,
				       struct ieee80211_bss_conf *link_conf,
				       struct mt7996_vif_link *link)
{
	int err;

	if (!link->bmc_sta_added)
		return;

	err = mt7996_mcu_add_sta(dev, link_conf, NULL, link, NULL,
				 CONN_STATE_DISCONNECT, false);
	if (!mt7996_mcu_cmd_answered(err))
		return;

	link->bmc_sta_added = false;
	eth_zero_addr(link->bmc_bssid);
}

static void mt7996_vif_link_teardown(struct mt7996_phy *phy,
				     struct mt7996_vif_link *link,
				     struct ieee80211_vif *vif,
				     struct ieee80211_bss_conf *link_conf)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_sta_link *msta_link = &link->msta_link;
	unsigned int link_id = msta_link->wcid.link_id;
	struct mt76_vif_link *mlink = &link->mt76;
	struct mt7996_dev *dev = phy->dev;
	int idx = msta_link->wcid.idx;

	if (!link_conf)
		link_conf = &vif->bss_conf;

	if (phy->inband_discov_link == link)
		phy->inband_discov_link = NULL;

	mt7996_vif_link_bmc_remove(dev, link_conf, link);
	mt7996_mcu_add_bss_info(phy, vif, link_conf, mlink, msta_link, false);
	mt7996_mcu_add_dev_info(phy, vif, link_conf, mlink, false);

	rcu_assign_pointer(dev->mt76.wcid[idx], NULL);

	dev->mt76.vif_mask &= ~BIT_ULL(mlink->idx);
	dev->mld_idx_mask &= ~BIT_ULL(link->mld_idx);
	phy->omac_mask &= ~BIT_ULL(mlink->omac_idx);
	if (!mlink->wcid->offchannel)
		mvif->mt76.valid_links &= ~BIT(link_id);

	spin_lock_bh(&dev->mt76.sta_poll_lock);
	if (!list_empty(&msta_link->wcid.poll_list))
		list_del_init(&msta_link->wcid.poll_list);
	spin_unlock_bh(&dev->mt76.sta_poll_lock);

	mt76_wcid_cleanup(&dev->mt76, &msta_link->wcid);
}

static void mt7996_vif_link_free(struct mt7996_vif_link *link,
				 struct ieee80211_vif *vif)
{
	unsigned int link_id = link->msta_link.wcid.link_id;
	struct mt76_vif_link *mlink = &link->mt76;

	if (mlink == (struct mt76_vif_link *)vif->drv_priv ||
	    mlink->wcid->offchannel)
		return;

	rcu_assign_pointer(mlink->mvif->link[link_id], NULL);
	kfree_rcu(mlink, rcu_head);
}

static void mt7996_vif_deflink_init(struct ieee80211_vif *vif,
				    struct mt7996_vif_link *link)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt76_txq *mtxq;

	if (!vif->txq || mvif->mt76.deflink_id != IEEE80211_LINK_UNSPECIFIED)
		return;

	mtxq = (struct mt76_txq *)vif->txq->drv_priv;
	mvif->mt76.deflink_id = link->msta_link.wcid.link_id;
	mtxq->wcid = link->msta_link.wcid.idx;
}

static int mt7996_vif_link_reuse(struct mt7996_phy *phy,
				 struct ieee80211_vif *vif,
				 struct ieee80211_bss_conf *link_conf,
				 struct mt7996_vif_link *link)
{
	struct mt76_vif_link *mlink = &link->mt76;
	int ret;

	ret = mt7996_mcu_add_dev_info(phy, vif, link_conf, mlink, true);
	if (ret)
		return ret;

	if (vif->type == NL80211_IFTYPE_AP && ieee80211_vif_is_mld(vif))
		ret = mt7996_mcu_mld_link_oper(phy->dev, link_conf, link, true);
	else
		ret = mt7996_mcu_add_bss_info(phy, vif, link_conf, mlink,
					      &link->msta_link, true);
	if (ret)
		return ret;

	mt7996_vif_link_keys_set(phy->mt76->hw, vif, link_conf->link_id, link);
	mt7996_vif_deflink_init(vif, link);

	return 0;
}

int mt7996_vif_link_add(struct mt76_phy *mphy, struct ieee80211_vif *vif,
			struct ieee80211_bss_conf *link_conf,
			struct mt76_vif_link *mlink)
{
	struct mt7996_vif_link *link = container_of(mlink, struct mt7996_vif_link, mt76);
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_sta_link *msta_link = &link->msta_link;
	struct mt7996_phy *phy = mphy->priv;
	struct mt7996_dev *dev = phy->dev;
	u8 band_idx = phy->mt76->band_idx;
	int mld_idx, idx, ret;
	bool moved = false;

	if ((mvif->mt76.valid_links & BIT(link_conf->link_id)) &&
	    !mlink->offchannel) {
		struct mt7996_phy *old_phy;

		/* mt76_switch_vif_chanctx() sets the new chanctx only after
		 * the link moved
		 */
		if (mlink->band_idx == band_idx ||
		    mt76_vif_link_phy(mlink) != mphy)
			return mt7996_vif_link_reuse(phy, vif, link_conf, link);

		old_phy = __mt7996_phy(dev, msta_link->wcid.phy_idx);
		if (old_phy) {
			mt7996_vif_link_teardown(old_phy, link, vif, link_conf);
			moved = true;
		}
	}

	ret = -ENOSPC;
	mlink->idx = __ffs64(~dev->mt76.vif_mask);
	if (mlink->idx >= mt7996_max_interface_num(dev))
		goto error;

	idx = get_omac_idx(vif->type, phy->omac_mask);
	if (idx < 0)
		goto error;

	mld_idx = get_own_mld_idx(dev->mld_idx_mask, false);
	if (mld_idx < 0)
		goto error;

	link->mld_idx = mld_idx;
	link->bmc_sta_added = false;
	link->csa_bcn_uploaded = false;
	link->bcn_cntdwn = false;
	if (!mlink->offchannel)
		mt7996_mcu_mld_attlm_cntdwn_reset(dev, mvif,
						  BIT(link_conf->link_id));
	link->bcn_enabled = false;
	link->crit_update_id = 0;
	link->crit_update_time = 0;
	link->crit_update_active = false;
	link->crit_update_pending = false;
	link->crit_update_ambiguous = false;
	eth_zero_addr(link->bmc_bssid);
	mlink->omac_idx = idx;
	mlink->band_idx = band_idx;
	mlink->wmm_idx = vif->type == NL80211_IFTYPE_AP ? 0 : 3;
	mlink->wcid = &msta_link->wcid;
	mlink->wcid->offchannel = mlink->offchannel;

	ret = mt7996_mcu_add_dev_info(phy, vif, link_conf, mlink, true);
	if (ret)
		goto error;

	dev->mt76.vif_mask |= BIT_ULL(mlink->idx);
	dev->mld_idx_mask |= BIT_ULL(link->mld_idx);
	phy->omac_mask |= BIT_ULL(mlink->omac_idx);

	idx = MT7996_WTBL_RESERVED - mlink->idx;

	INIT_LIST_HEAD(&msta_link->rc_list);
	msta_link->wcid.idx = idx;
	msta_link->wcid.link_id = link_conf->link_id;
	msta_link->wcid.link_valid = ieee80211_vif_is_mld(vif);
	msta_link->wcid.tx_info |= MT_WCID_TX_INFO_SET;
	mt76_wcid_init(&msta_link->wcid, band_idx);
	mt76_wcid_rx_group_pn_set(&msta_link->wcid, vif, &mlink->rx_group_pn);

	if (vif->type != NL80211_IFTYPE_AP &&
	    (!mlink->omac_idx || mlink->omac_idx > 3))
		vif->offload_flags = 0;

	if (phy->mt76->chandef.chan->band != NL80211_BAND_2GHZ)
		mlink->basic_rates_idx = MT7996_BASIC_RATES_TBL_OFDM;
	else
		mlink->basic_rates_idx = MT7996_BASIC_RATES_TBL;

	if (link != &mvif->deflink)
		link->bitrate_mask = mvif->deflink.bitrate_mask;

	mt7996_mcu_add_bss_info(phy, vif, link_conf, mlink, msta_link, true);
	mt7996_mcu_set_qos_map(dev, mlink);
	/* defer the first STA_REC of BMC entry to BSS_CHANGED_BSSID for STA
	 * interface, since firmware only records BSSID when the entry is new
	 */
	if (vif->type != NL80211_IFTYPE_STATION)
		mt7996_vif_link_bmc_add(dev, link_conf, link, true);
	rcu_assign_pointer(dev->mt76.wcid[idx], &msta_link->wcid);

	if (!mlink->wcid->offchannel)
		mt7996_vif_link_keys_set(mphy->hw, vif, link_conf->link_id,
					 link);

	if (!mlink->wcid->offchannel) {
		mt7996_vif_deflink_init(vif, link);
		mvif->mt76.valid_links |= BIT(link_conf->link_id);
	}

	if (vif->type == NL80211_IFTYPE_STATION) {
		vif->driver_flags |= IEEE80211_VIF_BEACON_FILTER;

		if (vif->cfg.assoc && link_conf->beacon_int)
			mt76_vif_link_beacon_mon_start(mlink,
						       link_conf->beacon_int);
	}

	return 0;

error:
	if (moved)
		mt7996_vif_link_free(link, vif);

	return ret;
}

static void mt7996_vif_link_destroy(struct mt7996_phy *phy,
				    struct mt7996_vif_link *link,
				    struct ieee80211_vif *vif,
				    struct ieee80211_bss_conf *link_conf)
{
	mt7996_vif_link_teardown(phy, link, vif, link_conf);
	mt7996_vif_link_free(link, vif);
}

static void
mt7996_vif_links_destroy(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			 unsigned long links,
			 struct ieee80211_bss_conf **link_confs)
{
	unsigned int link_id;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_bss_conf *link_conf = NULL;
		struct mt7996_vif_link *link;
		struct mt7996_phy *phy;

		link = mt7996_vif_link(dev, vif, link_id);
		if (!link)
			continue;

		phy = __mt7996_phy(dev, link->msta_link.wcid.phy_idx);
		if (!phy)
			continue;

		if (link_confs)
			link_conf = link_confs[link_id];

		mt7996_vif_link_destroy(phy, link, vif, link_conf);
	}
}

struct mt7996_vif_quiet_data {
	struct mt7996_dev *dev;
	struct ieee80211_vif *vif;
	u16 changed;
	bool teardown;
};

static void mt7996_vif_quiet_sta_iter(void *priv, struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_vif_quiet_data *data = priv;
	struct ieee80211_vif *vif = data->vif;
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_dev *dev = data->dev;

	if (msta->vif != mvif)
		return;

	if (!sta->mlo) {
		if (vif->type == NL80211_IFTYPE_STATION &&
		    (data->changed & BIT(msta->deflink_id)))
			mt76_wcid_tx_hold_set(&dev->mt76, &msta->deflink.wcid,
					      mvif->quiet_links &
					      BIT(msta->deflink_id));
		return;
	}

	if (!data->teardown && msta->peer_mld_links &&
	    (mt7996_mac_sta_links(dev, vif, sta) & data->changed))
		mt7996_mcu_peer_mld_ttlm_req(dev, vif, sta, &msta->neg_ttlm);
}

/* The firmware has no TX stop for one BSS, so the MLD peers of a quiet link
 * are paused on its band. Of the other peers, only the AP of a station
 * interface is held.
 */
static void
__mt7996_vif_quiet_update(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			  bool teardown)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_vif_quiet_data data = {
		.dev = dev,
		.vif = vif,
		.teardown = teardown,
	};
	u16 quiet;

	lockdep_assert_held(&dev->mt76.mutex);

	quiet = mvif->csa_quiet_links | mvif->tx_blocked_links;
	data.changed = quiet ^ mvif->quiet_links;
	if (!data.changed)
		return;

	WRITE_ONCE(mvif->quiet_links, quiet);
	ieee80211_iterate_stations_mtx(mt76_hw(dev), mt7996_vif_quiet_sta_iter,
				       &data);
}

static void
mt7996_vif_quiet_update(struct mt7996_dev *dev, struct ieee80211_vif *vif)
{
	__mt7996_vif_quiet_update(dev, vif, false);
}

/* the MLD peers of the link are gone or go with it */
static void
mt7996_vif_quiet_link_clear(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			    unsigned int link_id)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;

	mvif->csa_quiet_links &= ~BIT(link_id);
	mvif->tx_blocked_links &= ~BIT(link_id);
	__mt7996_vif_quiet_update(dev, vif, true);
}

static void
mt7996_vif_csa_quiet_set(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			 unsigned int link_id, bool quiet)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;

	if (quiet)
		mvif->csa_quiet_links |= BIT(link_id);
	else
		mvif->csa_quiet_links &= ~BIT(link_id);

	mt7996_vif_quiet_update(dev, vif);
}

void mt7996_vif_link_remove(struct mt76_phy *mphy, struct ieee80211_vif *vif,
			    struct ieee80211_bss_conf *link_conf,
			    struct mt76_vif_link *mlink)
{
	struct mt7996_vif_link *link = container_of(mlink, struct mt7996_vif_link, mt76);
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_sta_link *msta_link = &link->msta_link;
	unsigned int link_id = msta_link->wcid.link_id;
	struct mt7996_phy *phy = mphy->priv;

	/* Hw requires to destroy active links tearing down the interface, so
	 * postpone it removing the interface.
	 */
	if (mlink->wcid->offchannel) {
		mt7996_vif_link_destroy(phy, link, vif, link_conf);
	} else {
		mt76_cntdwn_clear(&mvif->link_info[link_id].cntdwn);
		mt7996_vif_quiet_link_clear(phy->dev, vif, link_id);
		if (vif->type == NL80211_IFTYPE_AP)
			mt7996_mcu_beacon_reconf_stop(phy->dev, vif, link_id,
						      true);

		if (vif->type == NL80211_IFTYPE_AP && ieee80211_vif_is_mld(vif)) {
			mt7996_mcu_mld_reconf_stop_link(phy->dev, vif,
							BIT(link_id));
			mt7996_mcu_mld_link_oper(phy->dev, link_conf, link,
						 false);
		}

		if (vif->txq && mvif->mt76.deflink_id == link_id) {
			struct ieee80211_bss_conf *iter;

			mvif->mt76.deflink_id = IEEE80211_LINK_UNSPECIFIED;
			/* Primary link will be removed, look for a new one */
			for_each_vif_active_link(vif, iter, link_id) {
				if (link_id == msta_link->wcid.link_id)
					continue;

				link = mt7996_vif_link(phy->dev, vif, link_id);
				if (!link)
					continue;

				mt7996_vif_deflink_init(vif, link);
				break;
			}
		}
	}
}

static void mt7996_phy_set_rxfilter(struct mt7996_phy *phy)
{
	struct mt7996_dev *dev = phy->dev;
	u32 ctl_flags = MT_WF_RFCR1_DROP_ACK |
			MT_WF_RFCR1_DROP_BF_POLL |
			MT_WF_RFCR1_DROP_BA |
			MT_WF_RFCR1_DROP_CFEND |
			MT_WF_RFCR1_DROP_CFACK;
	u32 filter = phy->rxfilter;

	if (filter & MT_WF_RFCR_DROP_OTHER_UC) {
		filter |= MT_WF_RFCR_DROP_CTS |
			  MT_WF_RFCR_DROP_RTS |
			  MT_WF_RFCR_DROP_CTL_RSV |
			  MT_WF_RFCR_DROP_FCSFAIL;
	}

	mt76_wr(dev, MT_WF_RFCR(phy->mt76->band_idx), filter);
	if (filter & MT_WF_RFCR_DROP_CTL_RSV)
		mt76_set(dev, MT_WF_RFCR1(phy->mt76->band_idx), ctl_flags);
	else
		mt76_clear(dev, MT_WF_RFCR1(phy->mt76->band_idx), ctl_flags);

	/* Firmware sniffer mode clears the drop of trigger frames for other
	 * stations, and the band's RX stops where it accepts FCS-failed
	 * frames without it.
	 */
	if (!(filter & MT_WF_RFCR_DROP_FCSFAIL))
		mt76_set(dev, MT_WF_RFCR1(phy->mt76->band_idx),
			 MT_WF_RFCR1_DROP_NO2ME_TF);
	else if (!(filter & MT_WF_RFCR_DROP_OTHER_UC))
		mt76_clear(dev, MT_WF_RFCR1(phy->mt76->band_idx),
			   MT_WF_RFCR1_DROP_NO2ME_TF);
}

static bool mt7996_monitor_active(struct mt7996_dev *dev)
{
	struct mt7996_phy *phy;

	mt7996_for_each_phy(dev, phy)
		if (!(phy->rxfilter & MT_WF_RFCR_DROP_OTHER_UC))
			return true;

	return false;
}

static void mt7996_set_monitor(struct mt7996_phy *phy, bool enabled)
{
	struct mt7996_dev *dev;

	if (!phy)
		return;

	dev = phy->dev;

	if (enabled == !(phy->rxfilter & MT_WF_RFCR_DROP_OTHER_UC))
		return;

	if (!enabled)
		phy->rxfilter |= MT_WF_RFCR_DROP_OTHER_UC;
	else
		phy->rxfilter &= ~MT_WF_RFCR_DROP_OTHER_UC;

	mt76_rmw_field(dev, MT_DMA_DCR0(phy->mt76->band_idx),
		       MT_DMA_DCR0_RXD_G5_EN, enabled);
	mt76_rmw_field(dev, MT_MDP_DCR0,
		       MT_MDP_DCR0_RX_HDR_TRANS_EN, !mt7996_monitor_active(dev));
	mt7996_mcu_set_sniffer_mode(phy, enabled);
	mt7996_phy_set_rxfilter(phy);
}

static int mt7996_add_interface(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct wireless_dev *wdev = ieee80211_vif_to_wdev(vif);
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	unsigned long monitor_changed = 0;
	unsigned long started = 0;
	int i, err = 0;

	mutex_lock(&dev->mt76.mutex);

	for (i = 0; i < MT7996_MAX_RADIOS; i++) {
		struct mt7996_phy *phy = dev->radio_phy[i];

		if (!phy || !(wdev->radio_mask & BIT(i)))
			continue;

		if (!test_bit(MT76_STATE_RUNNING, &phy->mt76->state)) {
			err = mt7996_run(phy);
			if (err)
				goto out;
			set_bit(i, &started);
		}

		if (vif->type == NL80211_IFTYPE_MONITOR) {
			if (phy->rxfilter & MT_WF_RFCR_DROP_OTHER_UC)
				set_bit(i, &monitor_changed);
			mt7996_set_monitor(phy, true);
		}
	}

	mt76_vif_init(vif, &mvif->mt76);
	mt7996_init_bitrate_mask(vif, &mvif->deflink);

	vif->offload_flags |= IEEE80211_OFFLOAD_ENCAP_4ADDR;
	mvif->mt76.deflink_id = IEEE80211_LINK_UNSPECIFIED;

	/* a hardware restart adds the interface again without a remove */
	if (mvif->reconf_dev) {
		mt7996_mcu_beacon_reconf_reset(dev, vif);
	} else {
		mvif->reconf_dev = dev;
		hrtimer_setup(&mvif->reconf_timer, mt7996_mcu_mld_reconf_tbtt,
			      CLOCK_BOOTTIME, HRTIMER_MODE_ABS_SOFT);
		hrtimer_setup(&mvif->reconf_start_timer,
			      mt7996_mcu_mld_reconf_window, CLOCK_BOOTTIME,
			      HRTIMER_MODE_ABS_SOFT);
		hrtimer_setup(&mvif->attlm_end_timer, mt7996_mcu_mld_attlm_end,
			      CLOCK_BOOTTIME, HRTIMER_MODE_ABS_SOFT);
		hrtimer_setup(&mvif->attlm_cntdwn_timer,
			      mt7996_mcu_mld_attlm_cntdwn_end,
			      CLOCK_BOOTTIME, HRTIMER_MODE_ABS_SOFT);
	}

	/* the firmware of a hardware restart lost the mapping */
	mt7996_mcu_mld_adv_ttlm_reset(dev, vif);

out:
	mutex_unlock(&dev->mt76.mutex);
	if (err) {
		for_each_set_bit(i, &monitor_changed, MT7996_MAX_RADIOS) {
			struct mt7996_phy *phy = dev->radio_phy[i];

			mutex_lock(&dev->mt76.mutex);
			mt7996_set_monitor(phy, false);
			mutex_unlock(&dev->mt76.mutex);
		}

		for_each_set_bit(i, &started, MT7996_MAX_RADIOS)
			mt7996_stop_phy(dev->radio_phy[i]);
	}

	return err;
}

struct mt7996_radio_data {
	u32 active_mask;
	u32 monitor_mask;
};

static void mt7996_remove_iter(void *data, u8 *mac, struct ieee80211_vif *vif)
{
	struct wireless_dev *wdev = ieee80211_vif_to_wdev(vif);
	struct mt7996_radio_data *rdata = data;

	rdata->active_mask |= wdev->radio_mask;
	if (vif->type == NL80211_IFTYPE_MONITOR)
		rdata->monitor_mask |= wdev->radio_mask;
}

static void mt7996_remove_interface(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_radio_data rdata = {};
	int i;

	hrtimer_cancel(&mvif->reconf_timer);
	hrtimer_cancel(&mvif->reconf_start_timer);
	hrtimer_cancel(&mvif->attlm_end_timer);
	hrtimer_cancel(&mvif->attlm_cntdwn_timer);
	mt7996_mcu_mld_attlm_cntdwn_reset(dev, mvif, U16_MAX);

	mutex_lock(&dev->mt76.mutex);
	mt7996_vif_links_destroy(dev, vif, mvif->mt76.valid_links, NULL);
	mutex_unlock(&dev->mt76.mutex);

	ieee80211_iterate_active_interfaces_mtx(hw, 0, mt7996_remove_iter,
						&rdata);
	mt76_vif_cleanup(&dev->mt76, vif);

	for (i = 0; i < MT7996_MAX_RADIOS; i++) {
		struct mt7996_phy *phy = dev->radio_phy[i];

		if (!phy)
			continue;
		if (!(rdata.monitor_mask & BIT(i)))
			mt7996_set_monitor(phy, false);
		if (!(rdata.active_mask & BIT(i)))
			mt7996_stop_phy(phy);
	}
}

static bool mt7996_chan_unavailable(struct ieee80211_channel *chan)
{
	return chan && (chan->flags & IEEE80211_CHAN_RADAR) &&
	       chan->dfs_state == NL80211_DFS_UNAVAILABLE;
}

static bool
mt7996_chandef_unavailable(struct wiphy *wiphy,
			   const struct cfg80211_chan_def *chandef)
{
	int center[] = { chandef->center_freq1, chandef->center_freq2 };
	int width = cfg80211_chandef_get_width(chandef);
	int i, freq;

	for (i = 0; i < ARRAY_SIZE(center) && center[i]; i++) {
		for (freq = center[i] - width / 2 + 10;
		     freq < center[i] + width / 2; freq += 20) {
			if (mt7996_chan_unavailable(ieee80211_get_channel(wiphy,
									  freq)))
				return true;
		}
	}

	return false;
}

int mt7996_set_channel(struct mt76_phy *mphy)
{
	struct mt7996_phy *phy = mphy->priv;
	int ret;

	if (mphy->offchannel)
		mt7996_mac_update_beacons(phy);

	ret = mt7996_mcu_set_punct(phy);
	if (ret)
		goto out;

	ret = mt7996_mcu_set_chan_info(phy, UNI_CHANNEL_SWITCH);
	if (ret)
		goto out;

	ret = mt7996_mcu_set_chan_info(phy, UNI_CHANNEL_RX_PATH);
	if (ret)
		goto out;

	ret = mt7996_mcu_set_txpower_sku(phy);
	if (ret)
		goto out;

	mt7996_dfs_set_radar_required(phy);

	if (!mphy->offchannel && mphy->chanctx &&
	    !mt7996_chandef_unavailable(mphy->hw->wiphy, &mphy->chandef) &&
	    mt76_phy_dfs_state(mphy) != MT_DFS_STATE_CAC) {
		ret = mt7996_mcu_rdd_resume_tx(phy);
		if (ret)
			dev_warn_once(phy->dev->mt76.dev,
				      "failed to resume TX after radar: %d\n",
				      ret);
	}

	ret = mt7996_dfs_init_radar_detector(phy);
	mt7996_mac_cca_stats_reset(phy);

	mt7996_mac_reset_counters(phy);
	phy->noise = 0;
	if (!mphy->offchannel && phy->offchan_bcn_stopped)
		mt7996_mac_update_beacons(phy);

out:
	ieee80211_queue_delayed_work(mphy->hw, &mphy->mac_work,
				     MT7996_WATCHDOG_TIME);

	return ret;
}

static int mt7996_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			  struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			  struct ieee80211_key_conf *key)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	unsigned int link_id;
	unsigned long links;
	int err = 0;

	/* The hardware does not support per-STA RX GTK, fallback
	 * to software mode for these.
	 */
	if ((vif->type == NL80211_IFTYPE_ADHOC ||
	     vif->type == NL80211_IFTYPE_MESH_POINT) &&
	    (key->cipher == WLAN_CIPHER_SUITE_TKIP ||
	     key->cipher == WLAN_CIPHER_SUITE_CCMP) &&
	    !(key->flags & IEEE80211_KEY_FLAG_PAIRWISE))
		return -EOPNOTSUPP;

	/* fall back to sw encryption for unsupported ciphers */
	switch (key->cipher) {
	case WLAN_CIPHER_SUITE_TKIP:
	case WLAN_CIPHER_SUITE_CCMP:
	case WLAN_CIPHER_SUITE_CCMP_256:
	case WLAN_CIPHER_SUITE_GCMP:
	case WLAN_CIPHER_SUITE_GCMP_256:
	case WLAN_CIPHER_SUITE_SMS4:
		break;
	case WLAN_CIPHER_SUITE_AES_CMAC:
	case WLAN_CIPHER_SUITE_BIP_CMAC_256:
	case WLAN_CIPHER_SUITE_BIP_GMAC_128:
	case WLAN_CIPHER_SUITE_BIP_GMAC_256:
		if (key->keyidx == 6 || key->keyidx == 7)
			break;
		fallthrough;
	case WLAN_CIPHER_SUITE_WEP40:
	case WLAN_CIPHER_SUITE_WEP104:
	default:
		return -EOPNOTSUPP;
	}

	mutex_lock(&dev->mt76.mutex);

	if (key->link_id >= 0)
		links = BIT(key->link_id);
	else if (sta && sta->valid_links)
		links = sta->valid_links;
	else if (vif->valid_links)
		links = vif->valid_links;
	else
		links = BIT(0);

	/* the links of a station share one RX PN state, seeded before the
	 * key reaches any of them
	 */
	if (sta && cmd == SET_KEY) {
		struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;

		mt76_wcid_key_setup(&dev->mt76, &msta->deflink.wcid, key);
	}

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_vif_link *link = mt7996_vif_link(dev, vif, link_id);

		/* a replay of the key at a link add must keep the counters */
		if (!sta && link && cmd == SET_KEY)
			mt76_wcid_key_setup(&dev->mt76, &link->msta_link.wcid, key);

		err = mt7996_set_hw_key(hw, cmd, vif, sta, link_id, key);
		if (err)
			break;
	}
	mutex_unlock(&dev->mt76.mutex);

	return err;
}

static int mt7996_config(struct ieee80211_hw *hw, int radio_idx, u32 changed)
{
	return 0;
}

static const u8 mq_to_aci[] = {
	[IEEE80211_AC_VO] = 3,
	[IEEE80211_AC_VI] = 2,
	[IEEE80211_AC_BE] = 0,
	[IEEE80211_AC_BK] = 1,
};

static int
mt7996_conf_tx(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
	       unsigned int link_id, u16 queue,
	       const struct ieee80211_tx_queue_params *params)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_vif_link_info *link_info = &mvif->link_info[link_id];

	/* firmware uses access class index */
	link_info->queue_params[mq_to_aci[queue]] = *params;
	/* no need to update right away, we'll get BSS_CHANGED_QOS */

	return 0;
}

static void mt7996_configure_filter(struct ieee80211_hw *hw,
				    unsigned int changed_flags,
				    unsigned int *total_flags,
				    u64 multicast)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_phy *phy;
	u32 filter_mask = 0, filter_set = 0;
	u32 flags = 0;

#define MT76_FILTER(_flag, _hw) do {				\
		flags |= *total_flags & FIF_##_flag;		\
		filter_mask |= (_hw);				\
		filter_set |= !(flags & FIF_##_flag) * (_hw);	\
	} while (0)

	mutex_lock(&dev->mt76.mutex);

	MT76_FILTER(OTHER_BSS, MT_WF_RFCR_DROP_OTHER_TIM |
			       MT_WF_RFCR_DROP_A3_MAC |
			       MT_WF_RFCR_DROP_A3_BSSID);

	MT76_FILTER(FCSFAIL, MT_WF_RFCR_DROP_FCSFAIL);

	MT76_FILTER(CONTROL, MT_WF_RFCR_DROP_CTS |
			     MT_WF_RFCR_DROP_RTS |
			     MT_WF_RFCR_DROP_CTL_RSV);

	*total_flags = flags;

	mt7996_for_each_phy(dev, phy) {
		phy->rxfilter &= ~(MT_WF_RFCR_DROP_OTHER_BSS |
				   MT_WF_RFCR_DROP_OTHER_BEACON |
				   MT_WF_RFCR_DROP_FRAME_REPORT |
				   MT_WF_RFCR_DROP_PROBEREQ |
				   MT_WF_RFCR_DROP_MCAST_FILTERED |
				   MT_WF_RFCR_DROP_MCAST |
				   MT_WF_RFCR_DROP_BCAST |
				   MT_WF_RFCR_DROP_DUPLICATE |
				   MT_WF_RFCR_DROP_A2_BSSID |
				   MT_WF_RFCR_DROP_UNWANTED_CTL |
				   MT_WF_RFCR_DROP_STBC_MULTI |
				   filter_mask);
		phy->rxfilter |= filter_set;
		mt7996_phy_set_rxfilter(phy);
	}

	mutex_unlock(&dev->mt76.mutex);
}

static int
mt7996_get_txpower(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		   unsigned int link_id, int *dbm)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_phy *phy = NULL;
	struct mt76_vif_link *mlink;
	struct wireless_dev *wdev;
	int n_chains, delta, i;

	rcu_read_lock();
	mlink = link_id ? rcu_dereference(mvif->mt76.link[link_id]) :
			  &mvif->deflink.mt76;
	if (mlink)
		phy = mt7996_vif_link_phy(container_of(mlink,
						       struct mt7996_vif_link,
						       mt76));
	rcu_read_unlock();

	if (!phy) {
		wdev = ieee80211_vif_to_wdev(vif);
		for (i = 0; i < hw->wiphy->n_radio; i++)
			if (wdev->radio_mask & BIT(i))
				phy = dev->radio_phy[i];

		if (!phy)
			return -EINVAL;
	}

	n_chains = hweight16(phy->mt76->chainmask);
	delta = mt76_tx_power_path_delta(n_chains);
	*dbm = DIV_ROUND_UP(phy->mt76->txpower_cur + delta, 2);

	return 0;
}
static u8
mt7996_get_rates_table(struct mt7996_phy *phy, struct ieee80211_bss_conf *conf,
		       bool beacon, bool mcast)
{
	struct mt7996_dev *dev = phy->dev;
	struct mt76_vif_link *mvif = mt76_vif_conf_link(&dev->mt76, conf->vif, conf);
	u16 rate;
	u8 i, idx;

	rate = mt76_connac2_mac_tx_rate_val(phy->mt76, conf, beacon, mcast);

	if (beacon) {
		/* odd index for driver, even index for firmware */
		idx = MT7996_BEACON_RATES_TBL + 2 * phy->mt76->band_idx;
		if (phy->beacon_rate != rate)
			mt7996_mcu_set_fixed_rate_table(phy, idx, rate, beacon);

		return idx;
	}

	idx = FIELD_GET(MT_TX_RATE_IDX, rate);
	for (i = 0; i < ARRAY_SIZE(mt76_rates); i++)
		if ((mt76_rates[i].hw_value & GENMASK(7, 0)) == idx)
			return MT7996_BASIC_RATES_TBL + 2 * i;

	return mvif->basic_rates_idx;
}

static void
mt7996_update_mu_group(struct ieee80211_hw *hw, struct mt7996_vif_link *link,
		       struct ieee80211_bss_conf *info)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	u8 band = link->mt76.band_idx;
	u32 *mu;

	mu = (u32 *)info->mu_group.membership;
	mt76_wr(dev, MT_WF_PHYRX_BAND_GID_TAB_VLD0(band), mu[0]);
	mt76_wr(dev, MT_WF_PHYRX_BAND_GID_TAB_VLD1(band), mu[1]);

	mu = (u32 *)info->mu_group.position;
	mt76_wr(dev, MT_WF_PHYRX_BAND_GID_TAB_POS0(band), mu[0]);
	mt76_wr(dev, MT_WF_PHYRX_BAND_GID_TAB_POS1(band), mu[1]);
	mt76_wr(dev, MT_WF_PHYRX_BAND_GID_TAB_POS2(band), mu[2]);
	mt76_wr(dev, MT_WF_PHYRX_BAND_GID_TAB_POS3(band), mu[3]);
}

static bool
mt7996_vif_link_bmc_prepare(struct mt7996_dev *dev,
			    struct ieee80211_bss_conf *link_conf,
			    struct mt7996_vif_link *link, bool *newly)
{
	*newly = !link->bmc_sta_added ||
		 !ether_addr_equal_unaligned(link->bmc_bssid, link_conf->bssid);
	/* the firmware writes the peer address of a STA_REC only when it
	 * allocates the record
	 */
	if (*newly)
		mt7996_vif_link_bmc_remove(dev, link_conf, link);

	/* a record that the remove left in use keeps the old address */
	if (*newly && link->bmc_sta_added)
		return false;

	if (!link->bmc_sta_added)
		memcpy(link->bmc_bssid, link_conf->bssid, ETH_ALEN);

	return true;
}

static void
mt7996_vif_link_bss_add(struct mt7996_phy *phy, struct ieee80211_vif *vif,
			struct ieee80211_bss_conf *link_conf,
			struct mt7996_vif_link *link, bool newly)
{
	bool sta_rec = true;

	if (vif->type == NL80211_IFTYPE_STATION)
		sta_rec = mt7996_vif_link_bmc_prepare(phy->dev, link_conf, link,
						      &newly);

	mt7996_mcu_add_bss_info(phy, vif, link_conf, &link->mt76,
				&link->msta_link, true);
	if (sta_rec)
		mt7996_vif_link_bmc_add(phy->dev, link_conf, link, newly);
}

static void
mt7996_vif_cfg_changed(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		       u64 changed)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);

	mutex_lock(&dev->mt76.mutex);

	if ((changed & BSS_CHANGED_ASSOC) && vif->cfg.assoc) {
		struct ieee80211_bss_conf *link_conf;
		unsigned long link_id;

		for_each_vif_active_link(vif, link_conf, link_id) {
			struct mt7996_vif_link *link;
			struct mt7996_phy *phy;

			link = mt7996_vif_link(dev, vif, link_id);
			if (!link)
				continue;

			if (vif->type == NL80211_IFTYPE_STATION)
				mt76_vif_link_beacon_mon_start(&link->mt76,
							       link_conf->beacon_int);

			phy = mt7996_vif_link_phy(link);
			if (!phy)
				continue;

			mt7996_vif_link_bss_add(phy, vif, link_conf, link,
						!!(changed & BSS_CHANGED_BSSID));
		}
	}

	if ((changed & BSS_CHANGED_ASSOC) && !vif->cfg.assoc &&
	    vif->type == NL80211_IFTYPE_STATION) {
		struct ieee80211_bss_conf *link_conf;
		unsigned long link_id;

		for_each_vif_active_link(vif, link_conf, link_id) {
			struct mt7996_vif_link *link;

			link = mt7996_vif_link(dev, vif, link_id);
			if (link)
				mt76_vif_link_beacon_mon_stop(&link->mt76);
		}
	}

	mutex_unlock(&dev->mt76.mutex);
}

static void
mt7996_link_beacon_update(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_bss_conf *link_conf,
			  struct mt7996_vif_link *link, struct mt7996_phy *phy)
{
	if (!link_conf->enable_beacon || !link_conf->csa_active) {
		mt7996_mcu_add_beacon(hw, vif, link_conf,
				      link_conf->enable_beacon);
		return;
	}

	/* a CSA beacon upload in the last interval before the switch cancels
	 * it, and uploads after the switch start a new countdown
	 */
	if (link->csa_bcn_uploaded)
		return;

	/* Reset beacon when channel switch triggered during CAC to let
	 * FW correctly perform CSA countdown
	 */
	if (!cfg80211_reg_can_beacon(hw->wiphy, &phy->mt76->chandef, vif->type))
		mt7996_mcu_add_beacon(hw, vif, link_conf, false);

	mt7996_mcu_add_beacon(hw, vif, link_conf, true);
}

static void
mt7996_link_info_changed(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			 struct ieee80211_bss_conf *info, u64 changed)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_vif_link *link;
	struct mt7996_phy *phy;
	struct mt76_phy *mphy;

	mutex_lock(&dev->mt76.mutex);

	link = mt7996_vif_conf_link(dev, vif, info);
	if (!link)
		goto out;

	mphy = mt76_vif_link_phy(&link->mt76);
	if (!mphy)
		goto out;

	phy = mphy->priv;

	/* station mode uses BSSID to map the wlan entry to a peer,
	 * and then peer references bss_info_rfch to set bandwidth cap.
	 */
	if ((changed & BSS_CHANGED_BSSID && !is_zero_ether_addr(info->bssid)) ||
	    (changed & BSS_CHANGED_BEACON_ENABLED && info->enable_beacon))
		mt7996_vif_link_bss_add(phy, vif, info, link,
					!!(changed & BSS_CHANGED_BSSID));

	if (changed & BSS_CHANGED_HT || changed & BSS_CHANGED_ERP_CTS_PROT)
		mt7996_mcu_set_protection(phy, link, info->ht_operation_mode,
					  info->use_cts_prot);

	if (changed & BSS_CHANGED_ERP_SLOT) {
		int slottime = info->use_short_slot ? 9 : 20;

		if (slottime != phy->slottime) {
			phy->slottime = slottime;
			mt7996_mcu_set_timing(phy, vif, info);
		}
	}

	if (changed & BSS_CHANGED_MCAST_RATE)
		link->mt76.mcast_rates_idx =
			mt7996_get_rates_table(phy, info, false, true);

	if (changed & BSS_CHANGED_BASIC_RATES)
		link->mt76.basic_rates_idx =
			mt7996_get_rates_table(phy, info, false, false);

	/* ensure that enable txcmd_mode after bss_info */
	if (changed & (BSS_CHANGED_QOS | BSS_CHANGED_BEACON_ENABLED))
		mt7996_mcu_set_tx(dev, vif, info);

	/* mac80211 does not repeat these two when it replays its state after a
	 * restart, but the BSS starts to send its beacon again
	 */
	if (changed & BSS_CHANGED_BEACON_ENABLED && info->enable_beacon) {
		if (info->he_obss_pd.enable)
			changed |= BSS_CHANGED_HE_OBSS_PD;
		if (info->he_bss_color.enabled)
			changed |= BSS_CHANGED_HE_BSS_COLOR;
	}

	if (changed & BSS_CHANGED_HE_OBSS_PD)
		mt7996_mcu_add_obss_spr(phy, link, &info->he_obss_pd);

	if (changed & BSS_CHANGED_HE_BSS_COLOR) {
		if ((vif->type == NL80211_IFTYPE_AP &&
		    link->mt76.omac_idx <= HW_BSSID_MAX) ||
		   vif->type == NL80211_IFTYPE_STATION)
			mt7996_mcu_update_bss_color(dev, &link->mt76,
						    &info->he_bss_color);
	}

	if (changed & (BSS_CHANGED_BEACON |
		       BSS_CHANGED_BEACON_ENABLED)) {
		link->mt76.beacon_rates_idx =
			mt7996_get_rates_table(phy, info, true, false);

		mt7996_link_beacon_update(hw, vif, info, link, phy);
	}

	if (changed & (BSS_CHANGED_UNSOL_BCAST_PROBE_RESP |
		       BSS_CHANGED_FILS_DISCOVERY))
		mt7996_mcu_beacon_inband_discov(dev, info, link);

	if (changed & BSS_CHANGED_MU_GROUPS)
		mt7996_update_mu_group(hw, link, info);

	if (changed & BSS_CHANGED_TXPOWER &&
	    info->txpower != phy->txpower) {
		phy->txpower = info->txpower;
		mt7996_mcu_set_txpower_sku(phy);
	}

	if (changed & BSS_CHANGED_TX_BLOCKED) {
		if (info->tx_blocked)
			mvif->tx_blocked_links |= BIT(info->link_id);
		else
			mvif->tx_blocked_links &= ~BIT(info->link_id);

		mt7996_vif_quiet_update(dev, vif);
	}

out:
	mutex_unlock(&dev->mt76.mutex);
}

static int
mt7996_post_channel_switch(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			   struct ieee80211_bss_conf *link_conf)
{
	struct cfg80211_chan_def *chandef = &link_conf->chanreq.oper;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_phy *phy = mt7996_band_phy(dev, chandef->chan->band);
	struct mt7996_vif_link *link;
	int ret = -EINVAL;

	mutex_lock(&dev->mt76.mutex);

	link = mt7996_vif_conf_link(dev, vif, link_conf);
	if (!link)
		goto out;

	ret = mt7996_mcu_update_bss_rfch(phy, link);
	if (ret)
		goto out;

	ieee80211_iterate_stations_mtx(hw, mt7996_mcu_update_sta_rec_bw, link);

	/* a CAC after a channel switch ends with no new channel context */
	ret = mt7996_dfs_init_radar_detector(phy);
	if (ret)
		goto out;

	if (phy->mt76->dfs_state != MT_DFS_STATE_CAC)
		ret = mt7996_mcu_rdd_resume_tx(phy);

out:
	mt7996_vif_csa_quiet_set(dev, vif, link_conf->link_id, false);
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static int
mt7996_pre_channel_switch(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_channel_switch *ch_switch)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);

	/* mac80211 ends the switch of an inactive link with no driver call */
	if (!ieee80211_vif_link_active(vif, ch_switch->link_id))
		return 0;

	mutex_lock(&dev->mt76.mutex);
	mt7996_vif_csa_quiet_set(dev, vif, ch_switch->link_id,
				 ch_switch->block_tx);
	mutex_unlock(&dev->mt76.mutex);

	return 0;
}

static void
mt7996_channel_switch_rx_beacon(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif,
				struct ieee80211_channel_switch *ch_switch)
{
	mt7996_pre_channel_switch(hw, vif, ch_switch);
}

static void
mt7996_abort_channel_switch(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct ieee80211_bss_conf *link_conf)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);

	mutex_lock(&dev->mt76.mutex);
	mt7996_vif_csa_quiet_set(dev, vif, link_conf->link_id, false);
	mutex_unlock(&dev->mt76.mutex);
}

static void
mt7996_bss_rfch_update_iter(void *data, u8 *mac, struct ieee80211_vif *vif)
{
	struct ieee80211_bss_conf *link_conf;
	struct mt7996_phy *phy = data;
	unsigned int link_id;

	if (vif->type == NL80211_IFTYPE_MONITOR)
		return;

	for_each_vif_active_link(vif, link_conf, link_id) {
		struct mt7996_vif_link *link;

		link = mt7996_vif_link(phy->dev, vif, link_id);
		if (!link || mt7996_vif_link_phy(link) != phy)
			continue;

		mt7996_mcu_update_bss_rfch(phy, link);
	}
}

static void
mt7996_change_chanctx(struct ieee80211_hw *hw,
		      struct ieee80211_chanctx_conf *conf, u32 changed)
{
	struct mt76_chanctx *ctx = (struct mt76_chanctx *)conf->drv_priv;
	struct mt7996_phy *phy = ctx->phy->priv;
	struct mt7996_dev *dev = phy->dev;

	mt76_change_chanctx(hw, conf, changed);

	if (!(changed & IEEE80211_CHANCTX_CHANGE_WIDTH))
		return;

	mutex_lock(&dev->mt76.mutex);
	ieee80211_iterate_active_interfaces_mtx(hw, IEEE80211_IFACE_ITER_NORMAL,
						mt7996_bss_rfch_update_iter,
						phy);
	mutex_unlock(&dev->mt76.mutex);
}

static void
mt7996_sta_deflink_set(struct ieee80211_sta *sta, unsigned int link_id,
		       int idx)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;

	msta->deflink_id = link_id;
	if (msta->seclink_id == IEEE80211_LINK_UNSPECIFIED)
		msta->seclink_id = link_id;
	mt76_sta_txq_wcid_set(sta, idx);
}

static void
mt7996_sta_link_hdr_trans_set(struct mt7996_sta *msta,
			      struct mt7996_sta_link *msta_link)
{
	assign_bit(MT_WCID_FLAG_4ADDR, &msta_link->wcid.flags,
		   test_bit(MT_WCID_FLAG_4ADDR, &msta->wcid_flags));
	assign_bit(MT_WCID_FLAG_HDR_TRANS, &msta_link->wcid.flags,
		   test_bit(MT_WCID_FLAG_HDR_TRANS, &msta->wcid_flags));
}

static bool
mt7996_sta_deflink_busy(struct mt7996_dev *dev, struct mt7996_sta *msta)
{
	unsigned int link_id;

	for (link_id = 0; link_id < ARRAY_SIZE(msta->link); link_id++) {
		if (mt7996_sta_link_protected(dev, msta, link_id) ==
		    &msta->deflink)
			return true;
	}

	return false;
}

static u8
mt7996_sta_valid_link_get(struct mt7996_dev *dev, struct mt7996_sta *msta,
			  u16 skip_links)
{
	struct mt7996_sta_link *msta_link;
	unsigned int link_id;

	for (link_id = 0; link_id < ARRAY_SIZE(msta->link); link_id++) {
		if (skip_links & BIT(link_id))
			continue;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (msta_link && msta_link->wcid.link_valid)
			return link_id;
	}

	return IEEE80211_LINK_UNSPECIFIED;
}

static void
mt7996_sta_deflink_release(struct mt7996_dev *dev, struct ieee80211_sta *sta,
			   unsigned int link_id)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_sta_link *msta_seclink;
	u8 seclink_id = msta->seclink_id;

	if (msta->deflink_id != link_id)
		return;

	msta->deflink_id = IEEE80211_LINK_UNSPECIFIED;

	/* the TX stop of a link removal leaves the secondary link equal to
	 * the default link while other links are still valid
	 */
	if (seclink_id == link_id) {
		seclink_id = mt7996_sta_valid_link_get(dev, msta, BIT(link_id) |
						       msta->tx_released_links);
		if (seclink_id == IEEE80211_LINK_UNSPECIFIED)
			seclink_id = mt7996_sta_valid_link_get(dev, msta,
							       BIT(link_id));
		if (seclink_id == IEEE80211_LINK_UNSPECIFIED)
			return;
	}

	/* switch to the secondary link */
	msta_seclink = mt76_dereference(msta->link[seclink_id], &dev->mt76);
	if (msta_seclink)
		mt7996_sta_deflink_set(sta, seclink_id, msta_seclink->wcid.idx);
}

u8 mt7996_sta_seclink_get(struct mt7996_dev *dev, struct mt7996_sta *msta)
{
	struct mt7996_sta_link *msta_link;
	unsigned int link_id;

	if (msta->deflink_id == IEEE80211_LINK_UNSPECIFIED)
		return IEEE80211_LINK_UNSPECIFIED;

	msta_link = mt7996_sta_link_protected(dev, msta, msta->seclink_id);
	if (msta->seclink_id != msta->deflink_id && msta_link &&
	    msta_link->wcid.link_valid &&
	    !(msta->tx_released_links & BIT(msta->seclink_id)))
		return msta->seclink_id;

	link_id = mt7996_sta_valid_link_get(dev, msta,
					    BIT(msta->deflink_id) |
					    msta->tx_released_links);
	if (link_id == IEEE80211_LINK_UNSPECIFIED)
		return msta->deflink_id;

	return link_id;
}

/* A non-AP MLD drops a removed link at its removal TBTT (IEEE 802.11be-2024
 * 35.3.6.3), so the TX of the station leaves that link before it. A station
 * without another link keeps its TX link.
 *
 * The TXD of an MLD peer names a wcid of the PEER_MLD_INFO pair, whatever its
 * TX link. seclink_id and deflink_id choose the TX link of each TID parity,
 * so they move to a link that stays.
 */
void mt7996_sta_tx_links_release(struct mt7996_dev *dev,
				 struct ieee80211_sta *sta, u16 links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	u8 link_id;
	u16 pair;

	lockdep_assert_held(&dev->mt76.mutex);

	if (!sta->mlo)
		return;

	msta->tx_released_links |= links & sta->valid_links;

	pair = BIT(msta->deflink_id) | BIT(msta->seclink_id);
	if (!(pair & links))
		return;

	if (pair & ~links) {
		if (links & BIT(msta->deflink_id))
			mt7996_sta_deflink_release(dev, sta, msta->deflink_id);
		msta->seclink_id = msta->deflink_id;
		return;
	}

	link_id = mt7996_sta_seclink_get(dev, msta);
	if (link_id >= IEEE80211_MLD_MAX_NUM_LINKS || (links & BIT(link_id)))
		return;

	msta->seclink_id = link_id;
	if (links & BIT(msta->deflink_id))
		mt7996_sta_deflink_release(dev, sta, msta->deflink_id);
	msta->seclink_id = mt7996_sta_seclink_get(dev, msta);
}

static int
mt7996_mac_sta_init_link(struct mt7996_dev *dev,
			 struct ieee80211_link_sta *link_sta,
			 struct mt7996_vif_link *link, unsigned int link_id)
{
	struct ieee80211_sta *sta = link_sta->sta;
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_phy *phy = mt7996_vif_link_phy(link);
	struct mt7996_sta_link *msta_link;
	int idx;

	if (!phy)
		return -EINVAL;

	idx = mt76_wcid_alloc(dev->mt76.wcid_mask, mt7996_wtbl_sta_limit(dev));
	if (idx < 0)
		return -ENOSPC;

	if (mt7996_sta_deflink_busy(dev, msta)) {
		msta_link = kzalloc(sizeof(*msta_link), GFP_KERNEL);
		if (!msta_link) {
			mt76_wcid_mask_clear(dev->mt76.wcid_mask, idx);
			return -ENOMEM;
		}
	} else {
		msta_link = &msta->deflink;
	}

	if (msta->deflink_id == IEEE80211_LINK_UNSPECIFIED)
		mt7996_sta_deflink_set(sta, link_id, idx);

	INIT_LIST_HEAD(&msta_link->rc_list);
	INIT_LIST_HEAD(&msta_link->wcid.poll_list);
	msta_link->sta = msta;
	msta_link->connected = false;
	msta_link->wcid.tx_info = 0;
	msta_link->wcid.sta = 1;
	msta_link->wcid.idx = idx;
	msta_link->wcid.link_id = link_id;
	msta_link->wcid.link_valid = !!sta->valid_links;
	msta_link->wcid.def_wcid = &msta->deflink.wcid;
	clear_bit(MT_WCID_FLAG_PS, &msta_link->wcid.flags);

	if (link_sta->sta->tdls)
		set_bit(MT_WCID_FLAG_TDLS_PEER, &msta_link->wcid.flags);

	mt7996_sta_link_hdr_trans_set(msta, msta_link);

	ewma_avg_signal_init(&msta_link->avg_ack_signal);
	ewma_signal_init(&msta_link->wcid.rssi);
	msta_link->airtime_tx = 0;
	msta_link->airtime_rx = 0;

	rcu_assign_pointer(msta->link[link_id], msta_link);

	rcu_assign_pointer(dev->mt76.wcid[idx], &msta_link->wcid);
	mt76_wcid_init(&msta_link->wcid, phy->mt76->band_idx);
	mt7996_mac_sta_ps_update(dev, msta);

	return 0;
}

#define MT7996_EPCS_AIFSN_MIN	2

static void
mt7996_epcs_set_fill(struct ieee80211_vif *vif, unsigned int link_id,
		     const struct ieee80211_sta_epcs *epcs,
		     struct mt7996_epcs_set *set)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_vif_link_info *link_info = &mvif->link_info[link_id];
	int ac;

	memset(set, 0, sizeof(*set));
	set->flags = cpu_to_le16(EPCS_SET_FLAG_VALID);

	for (ac = 0; ac < IEEE80211_NUM_ACS; ac++) {
		const struct ieee80211_tx_queue_params *own, *p;
		struct mt7996_epcs_ac *e;
		u8 aifs;

		own = &link_info->queue_params[mq_to_aci[ac]];
		p = epcs->edca_valid ? &epcs->edca[ac] : own;

		/* the slot also paces the AP: where the station set carries the
		 * lowest AIFSN of a record, take the AP's own value if it is lower
		 */
		aifs = p->aifs;
		if (aifs == MT7996_EPCS_AIFSN_MIN)
			aifs = min(aifs, own->aifs);

		e = &set->ac[mt76_connac_lmac_mapping(ac)];
		e->txop = cpu_to_le16(p->txop);
		e->ecw_min = fls(p->cw_min);
		e->ecw_max = fls(p->cw_max);
		e->aifsn = aifs;
	}
}

static int
mt7996_epcs_slot_get(struct mt7996_dev *dev, const struct mt7996_epcs_set *set)
{
	int i, slot = -ENOSPC;

	for (i = 0; i < ARRAY_SIZE(dev->epcs_slot); i++) {
		if (!dev->epcs_slot[i].refs) {
			if (slot < 0)
				slot = i;
			continue;
		}

		if (!memcmp(&dev->epcs_slot[i].set, set, sizeof(*set))) {
			dev->epcs_slot[i].refs++;
			return i;
		}
	}

	if (slot >= 0) {
		dev->epcs_slot[slot].set = *set;
		dev->epcs_slot[slot].refs = 1;
	}

	return slot;
}

static void mt7996_epcs_slot_put(struct mt7996_dev *dev, u8 slot)
{
	dev->epcs_slot[slot].refs--;
}

static struct mt7996_sta_link *
mt7996_sta_epcs_link(struct mt7996_dev *dev, struct mt7996_sta *msta)
{
	unsigned int link_id;

	for (link_id = 0; link_id < IEEE80211_MLD_MAX_NUM_LINKS; link_id++) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (msta_link && msta_link->epcs)
			return msta_link;
	}

	return NULL;
}

static int
mt7996_sta_epcs_enable(struct mt7996_dev *dev, struct ieee80211_vif *vif,
		       struct mt7996_sta_link *msta_link, unsigned int link_id,
		       const struct ieee80211_sta_epcs *epcs)
{
	struct mt7996_epcs_set set;
	int slot, ret;

	mt7996_epcs_set_fill(vif, link_id, epcs, &set);
	slot = mt7996_epcs_slot_get(dev, &set);
	if (slot < 0)
		return slot;

	ret = mt7996_mcu_set_epcs(dev, msta_link->wcid.idx, slot, true, &set);
	if (ret) {
		mt7996_epcs_slot_put(dev, slot);
		return ret;
	}

	if (msta_link->epcs)
		mt7996_epcs_slot_put(dev, msta_link->epcs_slot);

	msta_link->epcs = true;
	msta_link->epcs_slot = slot;

	return 0;
}

static int
mt7996_sta_epcs_disable(struct mt7996_dev *dev, struct mt7996_sta *msta,
			struct mt7996_sta_link *msta_link)
{
	u8 slot = msta_link->epcs_slot;
	int ret;

	if (!msta_link->epcs)
		return 0;

	/* a disable writes the slot it names, so it carries the slot's set */
	ret = mt7996_mcu_set_epcs(dev, msta_link->wcid.idx, slot, false,
				  &dev->epcs_slot[slot].set);
	mt7996_epcs_slot_put(dev, slot);
	msta_link->epcs = false;
	msta->epcs_resync = !!mt7996_sta_epcs_link(dev, msta);

	return ret;
}

static void
mt7996_sta_epcs_sync(struct mt7996_dev *dev, struct mt7996_sta *msta)
{
	struct mt7996_sta_link *msta_link;
	u8 slot;

	if (!msta->epcs_resync)
		return;

	msta->epcs_resync = false;
	msta_link = mt7996_sta_epcs_link(dev, msta);
	if (!msta_link)
		return;

	slot = msta_link->epcs_slot;
	mt7996_mcu_set_epcs(dev, msta_link->wcid.idx, slot, true,
			    &dev->epcs_slot[slot].set);
}

void mt7996_mac_sta_remove_link(struct mt7996_dev *dev,
				struct ieee80211_sta *sta,
				unsigned int link_id, bool flush)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_sta_link *msta_link;

	msta_link = mt76_dereference(msta->link[link_id], &dev->mt76);
	if (!msta_link)
		return;

	/* mac80211 disables EPCS first, and the firmware keeps the priority
	 * of a wcid that leaves with it
	 */
	if (WARN_ON_ONCE(msta_link->epcs))
		mt7996_sta_epcs_disable(dev, msta, msta_link);

	if (flush) {
		rcu_assign_pointer(msta->link[link_id], NULL);
		rcu_assign_pointer(dev->mt76.wcid[msta_link->wcid.idx], NULL);
		mt7996_mac_sta_ps_update(dev, msta);
	}

	spin_lock_bh(&dev->mt76.sta_poll_lock);
	if (!list_empty(&msta_link->wcid.poll_list))
		list_del_init(&msta_link->wcid.poll_list);
	if (!list_empty(&msta_link->rc_list))
		list_del_init(&msta_link->rc_list);
	spin_unlock_bh(&dev->mt76.sta_poll_lock);

	mt76_wcid_cleanup(&dev->mt76, &msta_link->wcid);

	if (msta_link->wcid.link_valid) {
		mt7996_sta_deflink_release(dev, sta, link_id);
		msta_link->wcid.link_valid = false;
		/* odd TIDs leave on the default link until another link joins */
		if (msta->seclink_id == link_id)
			msta->seclink_id = msta->deflink_id;
	}
	msta->tx_released_links &= ~BIT(link_id);

	if (flush) {
		struct mt7996_phy *phy =
			__mt7996_phy(dev, msta_link->wcid.phy_idx);

		if (phy)
			phy->mt76->num_sta--;

		if (msta_link->sta_rec_active || msta_link->sta_rec_reserved)
			dev_warn(dev->mt76.dev,
				 "wcid %d kept: its STA_REC was not torn down\n",
				 msta_link->wcid.idx);
		else
			mt76_wcid_mask_clear(dev->mt76.wcid_mask,
					     msta_link->wcid.idx);
		if (msta_link != &msta->deflink)
			kfree_rcu(msta_link, rcu_head);
	}
}

u16 mt7996_mac_sta_links(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct ieee80211_link_sta *link_sta;
	unsigned int link_id;
	u16 links = 0;

	for_each_sta_active_link(vif, sta, link_sta, link_id) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (!msta_link)
			continue;

		if (sta->valid_links && !msta_link->wcid.link_valid)
			continue;

		if (!link_conf_dereference_protected(vif, link_id))
			continue;

		if (!mt7996_vif_link(dev, vif, link_id))
			continue;

		links |= BIT(link_id);
	}

	return links;
}

static void
mt7996_mac_sta_remove_links(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta, unsigned long links,
			    bool flush)
{
	unsigned int link_id;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS)
		mt7996_mac_sta_remove_link(dev, sta, link_id, flush);
}

static int
mt7996_mac_sta_add_links(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta, unsigned long new_links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	unsigned long created = 0, returned = 0;
	unsigned int link_id;
	int err = 0;

	for_each_set_bit(link_id, &new_links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_link_sta *link_sta;
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;
		struct mt76_phy *mphy;

		msta_link = mt76_dereference(msta->link[link_id], &dev->mt76);
		if (msta_link) {
			msta_link->wcid.link_valid = true;
			mt7996_sta_link_hdr_trans_set(msta, msta_link);
			if (msta->deflink_id == IEEE80211_LINK_UNSPECIFIED)
				mt7996_sta_deflink_set(sta, link_id,
						       msta_link->wcid.idx);
			returned |= BIT(link_id);
			continue;
		}

		if (!link_conf_dereference_protected(vif, link_id)) {
			err = -EINVAL;
			goto error_unlink;
		}

		link = mt7996_vif_link(dev, vif, link_id);
		if (!link) {
			err = -EINVAL;
			goto error_unlink;
		}

		link_sta = link_sta_dereference_protected(sta, link_id);
		if (!link_sta) {
			err = -EINVAL;
			goto error_unlink;
		}

		mphy = mt76_vif_link_phy(&link->mt76);
		if (!mphy) {
			err = -EINVAL;
			goto error_unlink;
		}

		err = mt7996_mac_sta_init_link(dev, link_sta, link, link_id);
		if (err)
			goto error_unlink;

		mphy->num_sta++;
		created |= BIT(link_id);
	}

	return 0;

error_unlink:
	mt7996_mac_sta_remove_links(dev, vif, sta, created, true);
	mt7996_mac_sta_remove_links(dev, vif, sta, returned, false);

	return err;
}

static int
mt7996_mac_sta_add(struct mt7996_dev *dev, struct ieee80211_vif *vif,
		   struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	unsigned long links = BIT(0);
	int err;

	if (sta->valid_links)
		links = sta->valid_links & vif->active_links;

	mutex_lock(&dev->mt76.mutex);

	msta->deflink_id = IEEE80211_LINK_UNSPECIFIED;
	msta->seclink_id = IEEE80211_LINK_UNSPECIFIED;
	msta->conn_state = CONN_STATE_DISCONNECT;
	msta->peer_mld_links = 0;
	msta->tx_released_links = 0;
	msta->ba_tx_mask = 0;
	msta->ba_rx_mask = 0;
	msta->vif = mvif;
	INIT_LIST_HEAD(&msta->scs_list);
	err = mt7996_mac_sta_add_links(dev, vif, sta, links);
	if (!err)
		msta->seclink_id = mt7996_sta_seclink_get(dev, msta);

	mutex_unlock(&dev->mt76.mutex);

	return err;
}

static struct mt7996_scs_stream *
mt7996_sta_scs_find(struct mt7996_sta *msta, u8 id)
{
	struct mt7996_scs_stream *stream;

	list_for_each_entry(stream, &msta->scs_list, list)
		if (stream->id == id)
			return stream;

	return NULL;
}

static bool
mt7996_sta_scs_tid_busy(struct mt7996_sta *msta, u8 id, u8 tid)
{
	struct mt7996_scs_stream *stream;

	list_for_each_entry(stream, &msta->scs_list, list)
		if (stream->id != id &&
		    mt7996_qos_char_tid((void *)stream->qos_char) == tid)
			return true;

	return false;
}

static u16
mt7996_sta_scs_tid_links(struct mt7996_sta *msta,
			 const struct mt7996_scs_stream *stream)
{
	u8 tid = mt7996_qos_char_tid((void *)stream->qos_char);

	if (!msta->neg_ttlm.valid)
		return U16_MAX;

	return msta->neg_ttlm.uplink[tid];
}

static bool
mt7996_sta_scs_link_ok(struct mt7996_dev *dev, struct ieee80211_sta *sta,
		       unsigned int link_id, u16 links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_sta_link *msta_link;

	if (!(links & BIT(link_id)))
		return false;

	msta_link = mt7996_sta_link_protected(dev, msta, link_id);

	return msta_link && msta_link->connected &&
	       (!sta->valid_links || msta_link->wcid.link_valid);
}

static u16
mt7996_sta_scs_wcid_links(struct mt7996_dev *dev, struct mt7996_sta *msta)
{
	struct mt7996_sta_link *msta_link;
	unsigned int link_id;
	u16 links = 0;

	for (link_id = 0; link_id < IEEE80211_MLD_MAX_NUM_LINKS; link_id++) {
		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (msta_link && msta_link->wcid.idx <= MT7996_SCS_WCID_MAX)
			links |= BIT(link_id);
	}

	return links;
}

/* The firmware keeps one SCS record per SCSID and schedules it on the
 * wcid of that record, so a stream goes to one of the given links: the
 * link of its Service Start Time where given, else the primary link,
 * else any link.
 */
static u8
mt7996_sta_scs_link(struct mt7996_dev *dev, struct ieee80211_sta *sta,
		    const struct mt7996_scs_stream *stream, u16 links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	int offset = mt7996_scs_stream_link_offset(stream);
	unsigned int link_id;

	if (msta->conn_state != CONN_STATE_PORT_SECURE)
		return IEEE80211_LINK_UNSPECIFIED;

	if (offset) {
		link_id = stream->qos_char[offset] & MT7996_SCS_LINK_ID;
		if (mt7996_sta_scs_link_ok(dev, sta, link_id, links))
			return link_id;
	}

	if (mt7996_sta_scs_link_ok(dev, sta, msta->deflink_id, links))
		return msta->deflink_id;

	for (link_id = 0; link_id < IEEE80211_MLD_MAX_NUM_LINKS; link_id++)
		if (mt7996_sta_scs_link_ok(dev, sta, link_id, links))
			return link_id;

	return IEEE80211_LINK_UNSPECIFIED;
}

static void
mt7996_sta_scs_unset(struct mt7996_dev *dev, struct mt7996_sta *msta,
		     struct mt7996_scs_stream *stream)
{
	struct mt7996_sta_link *msta_link;

	if (stream->link_id == IEEE80211_LINK_UNSPECIFIED)
		return;

	msta_link = mt7996_sta_link_protected(dev, msta, stream->link_id);
	if (msta_link)
		mt7996_mcu_set_scs(dev, msta_link, stream, true);
	stream->link_id = IEEE80211_LINK_UNSPECIFIED;
}

static int
mt7996_sta_scs_set(struct mt7996_dev *dev, struct ieee80211_sta *sta,
		   struct mt7996_scs_stream *stream)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	u16 wcid_links = mt7996_sta_scs_wcid_links(dev, msta);
	u16 links = mt7996_sta_scs_tid_links(msta, stream);
	struct mt7996_sta_link *msta_link;
	u8 link_id;

	link_id = mt7996_sta_scs_link(dev, sta, stream, links & wcid_links);
	if (link_id != IEEE80211_LINK_UNSPECIFIED &&
	    link_id == stream->link_id)
		return 0;

	mt7996_sta_scs_unset(dev, msta, stream);
	if (link_id == IEEE80211_LINK_UNSPECIFIED) {
		if (mt7996_sta_scs_link(dev, sta, stream, links) !=
		    IEEE80211_LINK_UNSPECIFIED)
			return -ENOSPC;

		return -ENOLINK;
	}

	msta_link = mt7996_sta_link_protected(dev, msta, link_id);
	stream->link_id = link_id;

	return mt7996_mcu_set_scs(dev, msta_link, stream, false);
}

/* A stream only adds scheduling, so a failure does not fail a link */
static void
mt7996_sta_scs_sync(struct mt7996_dev *dev, struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_scs_stream *stream;

	list_for_each_entry(stream, &msta->scs_list, list)
		mt7996_sta_scs_set(dev, sta, stream);
}

static void
mt7996_scs_stream_free(struct mt7996_dev *dev,
		       struct mt7996_scs_stream *stream)
{
	dev->scs_id_mask &= ~BIT_ULL(stream->fw_id);
	kfree(stream);
}

void mt7996_sta_scs_free(struct mt7996_dev *dev, struct mt7996_sta *msta)
{
	struct mt7996_scs_stream *stream, *tmp;

	list_for_each_entry_safe(stream, tmp, &msta->scs_list, list) {
		list_del(&stream->list);
		mt7996_scs_stream_free(dev, stream);
	}
}

static int
mt7996_mac_sta_link_connect(struct mt7996_dev *dev,
			    struct ieee80211_bss_conf *link_conf,
			    struct ieee80211_link_sta *link_sta,
			    struct mt7996_vif_link *link,
			    struct mt7996_sta_link *msta_link)
{
	int err;

	err = mt7996_mcu_add_sta(dev, link_conf, link_sta, link, msta_link,
				 CONN_STATE_CONNECT, true);
	if (err != -EREMOTEIO)
		return err;

	err = mt7996_mcu_sta_rec_check(dev, link, msta_link);
	if (!err) {
		msta_link->sta_rec_active = true;
		dev_warn(dev->mt76.dev,
			 "wcid %d: STA_REC refused at connect, in use\n",
			 msta_link->wcid.idx);
		return -EREMOTEIO;
	}

	if (err != -ENOENT) {
		msta_link->sta_rec_active = true;
		dev_warn(dev->mt76.dev,
			 "wcid %d: STA_REC refused at connect, check failed: %d\n",
			 msta_link->wcid.idx, err);
		spin_lock_bh(&dev->mt76.lock);
		mt7996_mac_full_reset_queue(dev);
		spin_unlock_bh(&dev->mt76.lock);
	} else if (link_sta->sta->mlo) {
		dev_warn(dev->mt76.dev,
			 "wcid %d: STA_REC refused at connect, not in use\n",
			 msta_link->wcid.idx);
	}

	if (link_sta->sta->mlo)
		msta_link->sta_rec_reserved = true;

	return -EREMOTEIO;
}

static int
mt7996_mac_sta_rec_finish(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta,
			  struct mt7996_sta_link *msta_link,
			  struct mt7996_vif_link *mld_link)
{
	unsigned int link_id = msta_link->wcid.link_id;
	struct ieee80211_bss_conf *link_conf;
	struct ieee80211_link_sta *link_sta;
	struct mt7996_vif_link *link;
	int err;

	link = mt7996_vif_link(dev, vif, link_id);
	if (!link)
		return -ENOLINK;

	if (sta->mlo) {
		struct mt7996_vif_link *off_link = link;

		err = mt7996_mcu_sta_rec_check(dev, link, msta_link);
		if (err)
			return err == -ENOENT ? 0 : err;

		if (sta->valid_links && !msta_link->wcid.link_valid)
			off_link = mld_link;
		if (!off_link)
			return -ENOLINK;

		err = mt7996_mcu_teardown_mld_sta(dev, off_link, msta_link);
		if (err)
			return err;

		err = mt7996_mcu_sta_rec_check(dev, link, msta_link);
		if (err)
			return err == -ENOENT ? 0 : err;
	}

	link_conf = link_conf_dereference_protected(vif, link_id);
	link_sta = link_sta_dereference_protected(sta, link_id);
	if (!link_conf || !link_sta)
		return -ENOLINK;

	return mt7996_mcu_add_sta(dev, link_conf, link_sta, link, msta_link,
				  CONN_STATE_DISCONNECT, false);
}

static void
mt7996_mac_sta_rec_teardown(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_sta_link *msta_link, *rec_link = NULL;
	struct mt7996_vif_link *link, *rec_vif_link = NULL;
	unsigned long active = 0;
	unsigned int link_id;
	int err = 0;
	bool sent;

	for (link_id = 0; link_id < ARRAY_SIZE(msta->link); link_id++) {
		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (!msta_link || !msta_link->sta_rec_active)
			continue;

		active |= BIT(link_id);
		if (sta->valid_links && !msta_link->wcid.link_valid)
			continue;

		link = mt7996_vif_link(dev, vif, link_id);
		if (!link)
			continue;

		rec_link = msta_link;
		rec_vif_link = link;
	}

	if (!active)
		return;

	/* the disconnect and the MLD_OFF keep the BF state of the firmware,
	 * and a release after them can hit the profile of the next owner
	 */
	for_each_set_bit(link_id, &active, IEEE80211_MLD_MAX_NUM_LINKS) {
		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		link = mt7996_vif_link(dev, vif, link_id) ?: rec_vif_link;
		if (link)
			mt7996_mcu_sta_bf_release(dev, link, msta_link);
	}

	if (rec_link && sta->mlo)
		err = mt7996_mcu_teardown_mld_sta(dev, rec_vif_link, rec_link);
	sent = mt7996_mcu_cmd_answered(err);

	for_each_set_bit(link_id, &active, IEEE80211_MLD_MAX_NUM_LINKS) {
		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (sent)
			err = mt7996_mac_sta_rec_finish(dev, vif, sta, msta_link,
							rec_vif_link);
		if (err) {
			dev_warn(dev->mt76.dev,
				 "wcid %d: STA_REC teardown not sent: %d\n",
				 msta_link->wcid.idx, err);
			continue;
		}

		msta_link->sta_rec_active = false;
	}
}

static int
mt7996_mac_sta_links_event(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			   struct ieee80211_sta *sta, unsigned long links,
			   enum mt76_sta_event ev)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	unsigned long iter_links = links;
	unsigned int link_id;
	int err;

	for_each_set_bit(link_id, &iter_links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_bss_conf *link_conf;
		struct ieee80211_link_sta *link_sta;
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;
		int i;

		link_conf = link_conf_dereference_protected(vif, link_id);
		link_sta = link_sta_dereference_protected(sta, link_id);
		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		link = mt7996_vif_link(dev, vif, link_id);

		switch (ev) {
		case MT76_STA_EVENT_ASSOC:
			msta_link->wcid.sta = 1;
			msta_link->wcid.sta_disabled = 0;

			err = mt7996_mac_sta_link_connect(dev, link_conf,
							  link_sta, link,
							  msta_link);
			if (err)
				return err;

			msta_link->sta_rec_active = true;
			msta_link->connected = true;
			err = mt7996_mcu_add_rate_ctrl(dev, msta_link->sta, vif,
						       link_id, 0);
			if (err)
				return err;

			msta_link->wcid.tx_info |= MT_WCID_TX_INFO_SET;
			break;
		case MT76_STA_EVENT_AUTHORIZE:
			err = mt7996_mcu_add_sta(dev, link_conf, link_sta,
						 link, msta_link,
						 CONN_STATE_PORT_SECURE, false);
			if (err)
				return err;
			break;
		case MT76_STA_EVENT_DISASSOC:
			for (i = 0; i < ARRAY_SIZE(msta_link->twt.flow); i++)
				mt7996_mac_twt_teardown_flow(dev, link,
							     msta_link, i);

			if (links == BIT(link_id)) /* last link */
				mt7996_mac_sta_rec_teardown(dev, vif, sta);
			msta_link->wcid.tx_info &= ~MT_WCID_TX_INFO_SET;
			msta_link->wcid.sta_disabled = 1;
			msta_link->wcid.sta = 0;
			links = links & ~BIT(link_id);
			break;
		}
	}

	return 0;
}

static void
mt7996_mac_sta_link_ps_leave(struct mt7996_dev *dev,
			     struct mt7996_vif_link *link,
			     struct mt7996_sta_link *msta_link)
{
	/* HW cannot derive the BSSID from 4-address non-AMSDU frames,
	 * so PS exit is missed on links other than the setup link.
	 * Let the firmware wake those links instead.
	 */
	if (!is_mt7996(&dev->mt76) ||
	    !test_bit(MT_WCID_FLAG_4ADDR, &msta_link->wcid.flags) ||
	    msta_link->wcid.link_id == msta_link->sta->deflink_id)
		return;

	mt7996_mcu_ps_leave(dev, link, msta_link);
}

static void
mt7996_mac_sta_links_ps_leave(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta, unsigned long links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	unsigned int link_id;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		link = mt7996_vif_link(dev, vif, link_id);
		mt7996_mac_sta_link_ps_leave(dev, link, msta_link);
	}
}

static void
mt7996_mac_sta_clear_connected(struct mt7996_dev *dev, struct mt7996_sta *msta)
{
	unsigned int link_id;

	for (link_id = 0; link_id < ARRAY_SIZE(msta->link); link_id++) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (msta_link)
			msta_link->connected = false;
	}
}

static int
mt7996_mac_sta_peer_mld(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	unsigned long links = mt7996_mac_sta_links(dev, vif, sta);
	unsigned int link_id;
	int err;

	if (!(links & BIT(msta->deflink_id)))
		return 0;

	err = mt7996_mcu_set_peer_mld(dev, vif, sta);
	if (!mt7996_mcu_cmd_answered(err))
		return err;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		msta_link->sta_rec_active = true;
	}

	return err;
}

static int
mt7996_mac_sta_event(struct mt7996_dev *dev, struct ieee80211_vif *vif,
		     struct ieee80211_sta *sta, enum mt76_sta_event ev)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	int err;

	mutex_lock(&dev->mt76.mutex);

	if (ev == MT76_STA_EVENT_ASSOC && sta->mlo) {
		err = mt7996_mac_sta_peer_mld(dev, vif, sta);
		if (err)
			goto out;
	}

	err = mt7996_mac_sta_links_event(dev, vif, sta,
					 mt7996_mac_sta_links(dev, vif, sta),
					 ev);
	if (err)
		goto out;

	switch (ev) {
	case MT76_STA_EVENT_ASSOC:
		msta->conn_state = CONN_STATE_CONNECT;
		/* a hardware restart replays the association with no
		 * sta_set_4addr, and the first STA_REC_RA after the last
		 * CONNECT put the links other than the setup link into power
		 * save again
		 */
		mt7996_mac_sta_links_ps_leave(dev, vif, sta,
					      mt7996_mac_sta_links(dev, vif, sta));
		/* PEER_MLD_INFO cleared the mapping, and the firmware of a
		 * hardware restart lost it
		 */
		if (sta->mlo && mt7996_sta_ttlm_active(msta))
			mt7996_mcu_peer_mld_ttlm_req(dev, vif, sta,
						     &msta->neg_ttlm);
		break;
	case MT76_STA_EVENT_AUTHORIZE:
		msta->conn_state = CONN_STATE_PORT_SECURE;
		mt7996_sta_scs_sync(dev, sta);
		break;
	case MT76_STA_EVENT_DISASSOC:
		msta->conn_state = CONN_STATE_DISCONNECT;
		msta->peer_mld_links = 0;
		WRITE_ONCE(msta->neg_ttlm.valid, false);
		mt7996_mac_sta_clear_connected(dev, msta);
		break;
	}

out:
	mutex_unlock(&dev->mt76.mutex);

	return err;
}

static void
mt7996_mac_sta_links_set_keys(struct mt7996_dev *dev,
			      struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta, unsigned long links)
{
	unsigned int link_id;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_key_iter_data it = {
			.cmd = SET_KEY,
			.link_id = link_id,
			.link = mt7996_vif_link(dev, vif, link_id),
			.sta = sta,
		};

		if (!it.link)
			continue;

		ieee80211_iter_keys(mt76_hw(dev), vif, mt7996_key_iter, &it);
	}
}

static bool
mt7996_rx_reorder_host(struct mt7996_dev *dev)
{
	return !mt7996_has_hwrro(dev) &&
	       !mtk_wed_device_active(&dev->mt76.mmio.wed) &&
	       !mt76_npu_device_active(&dev->mt76);
}

static u16
mt7996_mac_sta_ba_rx_ssn(struct mt7996_dev *dev, struct mt7996_sta *msta,
			 unsigned int tid)
{
	struct mt76_rx_tid *tid_rx;
	u16 ssn;

	tid_rx = mt76_dereference(msta->deflink.wcid.aggr[tid], &dev->mt76);
	if (!tid_rx)
		return msta->ba_rx[tid].ssn;

	spin_lock_bh(&tid_rx->lock);
	ssn = tid_rx->head;
	spin_unlock_bh(&tid_rx->lock);

	return ssn;
}

static int
mt7996_mac_sta_links_ba_add(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta, unsigned long links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	u16 rx_restart = 0;
	unsigned int tid;
	int err;

	if (!links)
		return 0;

	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		struct ieee80211_ampdu_params params = {
			.sta = sta,
			.tid = tid,
		};

		if (msta->ba_tx_mask & BIT(tid)) {
			params.ssn = msta->ba_tx[tid].ssn;
			params.buf_size = msta->ba_tx[tid].buf_size;
			params.amsdu = msta->ba_tx[tid].amsdu;
			err = mt7996_mcu_add_tx_ba(dev, &params, vif, links,
						   true);
			if (err)
				return err;
		}

		if (!(msta->ba_rx_mask & BIT(tid)))
			continue;

		/* without host reordering, the reorder head stays at the
		 * session start, so have the originator set up a new session
		 */
		if (!mt7996_rx_reorder_host(dev)) {
			rx_restart |= BIT(tid);
			continue;
		}

		params.ssn = mt7996_mac_sta_ba_rx_ssn(dev, msta, tid);
		params.buf_size = msta->ba_rx[tid].buf_size;
		params.amsdu = msta->ba_rx[tid].amsdu;
		err = mt7996_mcu_add_rx_ba(dev, &params, vif, links, true);
		if (err)
			return err;
	}

	if (rx_restart)
		ieee80211_stop_rx_ba_session(vif, rx_restart, sta->addr);

	return 0;
}

static int
mt7996_mac_sta_link_resume(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			   struct mt7996_vif_link *link,
			   struct mt7996_sta_link *msta_link)
{
	int err;

	err = mt7996_mcu_wtbl_update_hdr_trans(dev, vif, link, msta_link);
	if (err)
		return err;

	mt7996_mcu_sta_init_vow(dev, &link->mt76, &msta_link->wcid,
				mt7996_sta_airtime_weight(msta_link->sta));

	return 0;
}

static int
mt7996_mac_sta_links_sync(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta, unsigned long links,
			  unsigned long add)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	unsigned long new_links = 0, resumed = 0, joined, updated;
	unsigned int link_id;
	int err;

	if (msta->conn_state == CONN_STATE_DISCONNECT) {
		msta->seclink_id = mt7996_sta_seclink_get(dev, msta);
		return 0;
	}

	links &= mt7996_mac_sta_links(dev, vif, sta);
	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (!msta_link->connected)
			new_links |= BIT(link_id);
		else if (!(msta_link->wcid.tx_info & MT_WCID_TX_INFO_SET))
			resumed |= BIT(link_id);
	}

	err = mt7996_mac_sta_links_event(dev, vif, sta, new_links,
					 MT76_STA_EVENT_ASSOC);
	if (err)
		return err;

	for_each_set_bit(link_id, &resumed, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		link = mt7996_vif_link(dev, vif, link_id);

		if (msta->conn_state != CONN_STATE_PORT_SECURE) {
			err = mt7996_mac_sta_link_resume(dev, vif, link,
							 msta_link);
			if (err)
				return err;
		}

		err = mt7996_mcu_add_rate_ctrl(dev, msta, vif, link_id, 0);
		if (err)
			return err;

		msta_link->wcid.tx_info |= MT_WCID_TX_INFO_SET;
	}

	mt7996_mac_sta_links_set_keys(dev, vif, sta, links & add);

	updated = new_links;
	if (msta->conn_state == CONN_STATE_PORT_SECURE) {
		updated |= resumed;
		err = mt7996_mac_sta_links_event(dev, vif, sta, updated,
						 MT76_STA_EVENT_AUTHORIZE);
		if (err)
			return err;
	}

	joined = new_links | resumed;
	mt7996_mac_sta_links_ps_leave(dev, vif, sta, joined);

	/* a link list without a removed link stalls the remaining links */
	updated = sta->mlo && joined ? links & ~updated : 0;
	for_each_set_bit(link_id, &updated, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		link = mt7996_vif_link(dev, vif, link_id);
		err = mt7996_mcu_update_mld_sta(dev, vif, sta, link, msta_link);
		if (err)
			return err;
	}

	if (joined)
		msta->seclink_id = mt7996_sta_seclink_get(dev, msta);

	return mt7996_mac_sta_links_ba_add(dev, vif, sta, new_links | resumed);
}

static void
mt7996_mac_sta_links_reset(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			   struct ieee80211_sta *sta, unsigned long links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	unsigned int link_id;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;
		int i;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (!msta_link)
			continue;

		link = mt7996_vif_link(dev, vif, link_id);
		if (link) {
			for (i = 0; i < ARRAY_SIZE(msta_link->twt.flow); i++)
				mt7996_mac_twt_teardown_flow(dev, link,
							     msta_link, i);
		}

		msta_link->wcid.tx_info &= ~MT_WCID_TX_INFO_SET;
		/* the firmware entry of a pair member keeps its key */
		if (!mt7996_sta_pair_link(msta, link_id))
			msta_link->wcid.hw_key_idx = -1;
	}
}

static void
mt7996_mac_sta_links_bss_add(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			     struct ieee80211_sta *sta, unsigned long links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	unsigned int link_id;

	if (vif->type != NL80211_IFTYPE_STATION ||
	    msta->conn_state == CONN_STATE_DISCONNECT)
		return;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_bss_conf *link_conf;
		struct mt7996_vif_link *link;
		struct mt7996_phy *phy;

		link_conf = link_conf_dereference_protected(vif, link_id);
		if (!link_conf || !link_conf->bssid ||
		    is_zero_ether_addr(link_conf->bssid))
			continue;

		link = mt7996_vif_link(dev, vif, link_id);
		if (!link)
			continue;

		phy = mt7996_vif_link_phy(link);
		if (phy)
			mt7996_vif_link_bss_add(phy, vif, link_conf, link, true);
	}
}

/* mac80211 took the last reported counters of a link that left valid_links */
static void
mt7996_mac_sta_links_stats_reset(struct mt7996_dev *dev,
				 struct ieee80211_sta *sta, unsigned long links)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	unsigned int link_id;

	links &= ~sta->valid_links;
	if (links & BIT(msta->deflink_id)) {
		msta->tx_failed_base = msta->tx_failed_last;
		msta->tx_retries_base = msta->tx_retries_last;
	}

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (msta_link)
			msta_link->tx_bytes_base = msta_link->tx_bytes_last;
	}
}

static int
mt7996_mac_sta_change_links(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta, u16 old_links,
			    u16 new_links)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	unsigned long add = new_links & ~old_links;
	unsigned long rem = old_links & ~new_links;
	int ret;

	mutex_lock(&dev->mt76.mutex);

	mt7996_mac_sta_links_stats_reset(dev, sta, rem);
	mt7996_mac_sta_links_reset(dev, vif, sta, rem);
	mt7996_mac_sta_remove_links(dev, vif, sta, rem, false);
	mt7996_mac_sta_links_bss_add(dev, vif, sta, add);
	ret = mt7996_mac_sta_add_links(dev, vif, sta, add);
	if (ret)
		goto out;

	ret = mt7996_mac_sta_links_sync(dev, vif, sta, new_links, add);
	if (ret) {
		mt7996_mac_sta_links_reset(dev, vif, sta, add);
		mt7996_mac_sta_remove_links(dev, vif, sta, add, false);
		mt7996_mac_sta_links_sync(dev, vif, sta, new_links & ~add, 0);
	} else if (msta->peer_mld_links && (mvif->quiet_links & add)) {
		mt7996_mcu_peer_mld_ttlm_req(dev, vif, sta, &msta->neg_ttlm);
	}

out:
	mt7996_sta_scs_sync(dev, sta);
	mt7996_sta_epcs_sync(dev, (struct mt7996_sta *)sta->drv_priv);
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static void
mt7996_mac_sta_remove(struct mt7996_dev *dev, struct ieee80211_vif *vif,
		      struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_sta_link *msta_link = &msta->deflink;
	int i;

	mutex_lock(&dev->mt76.mutex);

	/* the firmware can still hold an agreement whose delete failed, so
	 * its table entry stays counted
	 */
	for (i = 0; i < ARRAY_SIZE(msta_link->twt.flow); i++) {
		if (msta_link->twt.flowid_mask & BIT(i))
			list_del_init(&msta_link->twt.flow[i].list);
	}
	WRITE_ONCE(msta_link->twt.flowid_mask, 0);

	mt7996_mac_sta_rec_teardown(dev, vif, sta);
	for (i = 0; i < ARRAY_SIZE(msta->link); i++)
		mt7996_mac_sta_remove_link(dev, sta, i, true);
	mt7996_sta_scs_free(dev, msta);
	mutex_unlock(&dev->mt76.mutex);
}

static void
mt7996_set_active_links(struct ieee80211_vif *vif)
{
	u16 active_links;

	if (vif->type != NL80211_IFTYPE_STATION)
		return;

	if (!ieee80211_vif_is_mld(vif))
		return;

	active_links = mt76_select_links(vif, MT7996_MAX_RADIOS);
	if (hweight16(active_links) < 2)
		return;

	ieee80211_set_active_links_async(vif, active_links);
}

static void
mt7996_sta_pre_rcu_remove(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	unsigned int link_id;

	mutex_lock(&dev->mt76.mutex);
	spin_lock_bh(&dev->mt76.status_lock);

	for (link_id = 0; link_id < ARRAY_SIZE(msta->link); link_id++) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (msta_link)
			rcu_assign_pointer(dev->mt76.wcid[msta_link->wcid.idx],
					   NULL);
	}

	spin_unlock_bh(&dev->mt76.status_lock);
	mutex_unlock(&dev->mt76.mutex);
}

static int
mt7996_sta_state(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		 struct ieee80211_sta *sta, enum ieee80211_sta_state old_state,
		 enum ieee80211_sta_state new_state)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	enum mt76_sta_event ev;

	if (old_state == IEEE80211_STA_NOTEXIST &&
	    new_state == IEEE80211_STA_NONE)
		return mt7996_mac_sta_add(dev, vif, sta);

	if (old_state == IEEE80211_STA_NONE &&
	    new_state == IEEE80211_STA_NOTEXIST)
		mt7996_mac_sta_remove(dev, vif, sta);

	if (old_state == IEEE80211_STA_AUTHORIZED &&
	    new_state == IEEE80211_STA_ASSOC) {
		struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;

		mutex_lock(&dev->mt76.mutex);
		msta->conn_state = CONN_STATE_CONNECT;
		mt7996_sta_scs_sync(dev, sta);
		mutex_unlock(&dev->mt76.mutex);

		return 0;
	}

	if (old_state == IEEE80211_STA_AUTH &&
	    new_state == IEEE80211_STA_ASSOC) {
		struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;

		clear_bit(MT7996_STA_FLAG_DISCONNECT_QUEUED, &msta->flags);
		mt7996_set_active_links(vif);
		ev = MT76_STA_EVENT_ASSOC;
	} else if (old_state == IEEE80211_STA_ASSOC &&
		   new_state == IEEE80211_STA_AUTHORIZED) {
		ev = MT76_STA_EVENT_AUTHORIZE;
	} else if (old_state == IEEE80211_STA_ASSOC &&
		   new_state == IEEE80211_STA_AUTH) {
		ev = MT76_STA_EVENT_DISASSOC;
	} else {
		return 0;
	}

	return mt7996_mac_sta_event(dev, vif, sta, ev);
}

static void mt7996_tx(struct ieee80211_hw *hw,
		      struct ieee80211_tx_control *control,
		      struct sk_buff *skb)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct ieee80211_sta *sta = control->sta;
	struct mt7996_sta *msta = sta ? (void *)sta->drv_priv : NULL;
	struct mt76_phy *mphy = hw->priv;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_vif *vif = info->control.vif;
	struct mt7996_vif *mvif = vif ? (void *)vif->drv_priv : NULL;
	struct mt76_wcid *wcid = &dev->mt76.global_wcid;
	u8 deflink_id = IEEE80211_LINK_UNSPECIFIED;
	u8 link_id = u32_get_bits(info->control.flags,
				  IEEE80211_TX_CTRL_MLO_LINK);

	rcu_read_lock();

	if (msta)
		deflink_id = msta->deflink_id;
	else if (mvif)
		deflink_id = mvif->mt76.deflink_id;

	/* the primary link is unset until the first link has been added */
	if (deflink_id >= IEEE80211_MLD_MAX_NUM_LINKS)
		deflink_id = 0;

	/* Use primary link_id if the value from mac80211 is set to
	 * IEEE80211_LINK_UNSPECIFIED.
	 */
	if (link_id == IEEE80211_LINK_UNSPECIFIED) {
		link_id = deflink_id;
		if (msta)
			link_id = mt7996_sta_tx_enabled_link_get(msta, link_id,
								 skb_get_queue_mapping(skb));
		if (link_id == IEEE80211_LINK_UNSPECIFIED) {
			ieee80211_free_txskb(hw, skb);
			goto unlock;
		}
	}

	if (mvif) {
		struct mt76_vif_link *mlink, *roc_link;
		struct mt76_phy *roc_phy;

		mlink = rcu_dereference(mvif->mt76.link[link_id]);
		if (mlink && mlink->wcid)
			wcid = mlink->wcid;

		roc_phy = READ_ONCE(mvif->mt76.roc_phy);
		if (roc_phy && (info->flags & IEEE80211_TX_CTL_TX_OFFCHAN)) {
			mphy = roc_phy;
			roc_link = rcu_dereference(roc_phy->roc_link);
			if (roc_link && roc_link->mvif == &mvif->mt76)
				wcid = roc_link->wcid;
		} else if (mlink) {
			mphy = mt76_vif_link_phy(mlink);
		}
	}

	/* the radar TX stop of the firmware does not hold the ALTX queue */
	if (!mphy ||
	    READ_ONCE(((struct mt7996_phy *)mphy->priv)->rdd_tx_paused)) {
		ieee80211_free_txskb(hw, skb);
		goto unlock;
	}

	if (msta) {
		struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link(msta, link_id);
		if (msta_link)
			wcid = &msta_link->wcid;

		if (!(info->flags & IEEE80211_TX_CTL_HW_80211_ENCAP) &&
		    (ieee80211_is_disassoc(hdr->frame_control) ||
		     ieee80211_is_deauth(hdr->frame_control)))
			set_bit(MT7996_STA_FLAG_DISCONNECT_QUEUED,
				&msta->flags);
	}
	/* the wcid names the link of the frame to mt7996_tx_prepare_skb(),
	 * which moves the TXD to the PEER_MLD pair; a pair link can be one
	 * that mac80211 removed
	 */
	mt76_tx(mphy, control->sta, wcid, skb);
unlock:
	rcu_read_unlock();
}

static int mt7996_set_rts_threshold(struct ieee80211_hw *hw, int radio_idx,
				    u32 val)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	int i, ret = 0;

	mutex_lock(&dev->mt76.mutex);

	for (i = 0; i < hw->wiphy->n_radio; i++) {
		struct mt7996_phy *phy = dev->radio_phy[i];

		if (radio_idx >= 0 && i != radio_idx)
			continue;

		ret = mt7996_mcu_set_rts_thresh(phy, val);
		if (ret)
			break;
	}

	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static void
mt7996_sta_ba_update(u16 *mask, struct mt7996_sta_ba *ba,
		     struct ieee80211_ampdu_params *params, bool enable)
{
	if (!enable) {
		*mask &= ~BIT(params->tid);
		return;
	}

	*mask |= BIT(params->tid);
	ba[params->tid].ssn = params->ssn;
	ba[params->tid].buf_size = params->buf_size;
	ba[params->tid].amsdu = params->amsdu;
}

static int
mt7996_ampdu_action(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		    struct ieee80211_ampdu_params *params)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct ieee80211_sta *sta = params->sta;
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct ieee80211_txq *txq = sta->txq[params->tid];
	u16 tid = params->tid;
	u16 ssn = params->ssn;
	struct mt76_txq *mtxq;
	unsigned long links;
	int ret = 0;

	if (!txq)
		return -EINVAL;

	mtxq = (struct mt76_txq *)txq->drv_priv;

	mutex_lock(&dev->mt76.mutex);

	links = mt7996_mac_sta_links(dev, vif, sta);

	switch (params->action) {
	case IEEE80211_AMPDU_RX_START:
		/* Since packets belonging to the same TID can be split over
		 * multiple links, store the AMPDU state for reordering in the
		 * primary link
		 */
		mt76_rx_aggr_start(&dev->mt76, &msta->deflink.wcid, tid,
				   ssn, params->buf_size);
		ret = mt7996_mcu_add_rx_ba(dev, params, vif, links, true);
		mt7996_sta_ba_update(&msta->ba_rx_mask, msta->ba_rx, params,
				     !ret);
		break;
	case IEEE80211_AMPDU_RX_STOP:
		mt76_rx_aggr_stop(&dev->mt76, &msta->deflink.wcid, tid);
		mt7996_sta_ba_update(&msta->ba_rx_mask, msta->ba_rx, params,
				     false);
		ret = mt7996_mcu_add_rx_ba(dev, params, vif, links, false);
		break;
	case IEEE80211_AMPDU_TX_OPERATIONAL:
		mtxq->aggr = true;
		mtxq->send_bar = false;
		ret = mt7996_mcu_add_tx_ba(dev, params, vif, links, true);
		mt7996_sta_ba_update(&msta->ba_tx_mask, msta->ba_tx, params,
				     !ret);
		break;
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		mtxq->aggr = false;
		clear_bit(tid, &msta->deflink.wcid.ampdu_state);
		mt7996_sta_ba_update(&msta->ba_tx_mask, msta->ba_tx, params,
				     false);
		ret = mt7996_mcu_add_tx_ba(dev, params, vif, links, false);
		break;
	case IEEE80211_AMPDU_TX_START:
		set_bit(tid, &msta->deflink.wcid.ampdu_state);
		ret = IEEE80211_AMPDU_TX_START_IMMEDIATE;
		break;
	case IEEE80211_AMPDU_TX_STOP_CONT:
		mtxq->aggr = false;
		clear_bit(tid, &msta->deflink.wcid.ampdu_state);
		mt7996_sta_ba_update(&msta->ba_tx_mask, msta->ba_tx, params,
				     false);
		ret = mt7996_mcu_add_tx_ba(dev, params, vif, links, false);
		ieee80211_stop_tx_ba_cb_irqsafe(vif, sta->addr, tid);
		break;
	}

	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static int
mt7996_get_stats(struct ieee80211_hw *hw,
		 struct ieee80211_low_level_stats *stats)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	int i;

	mutex_lock(&dev->mt76.mutex);

	memset(stats, 0, sizeof(*stats));
	for (i = 0; i < hw->wiphy->n_radio; i++) {
		struct mt7996_phy *phy = dev->radio_phy[i];
		struct mt76_mib_stats *mib = &phy->mib;

		stats->dot11RTSSuccessCount += mib->rts_cnt;
		stats->dot11RTSFailureCount += mib->rts_retries_cnt;
		stats->dot11FCSErrorCount += mib->fcs_err_cnt;
		stats->dot11ACKFailureCount += mib->ack_fail_cnt;
	}

	mutex_unlock(&dev->mt76.mutex);

	return 0;
}

static u64 mt7996_tsf_latch(struct mt7996_dev *dev, u8 band, u16 n)
{
	union {
		u64 t64;
		u32 t32[2];
	} tsf;

	mt76_rmw(dev, MT_LPON_TCR(band, n), MT_LPON_TCR_SW_MODE,
		 MT_LPON_TCR_SW_READ);
	tsf.t32[0] = mt76_rr(dev, MT_LPON_UTTR0(band));
	tsf.t32[1] = mt76_rr(dev, MT_LPON_UTTR1(band));

	return tsf.t64;
}

u64 __mt7996_get_tsf(struct ieee80211_hw *hw, struct mt7996_vif_link *link)
{
	struct mt7996_phy *phy = mt7996_vif_link_phy(link);
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	u64 first = 0, tsf = 0;
	u8 band;
	u16 n;
	int i;

	if (!phy)
		return 0;

	lockdep_assert_held(&dev->mt76.mutex);

	n = link->mt76.omac_idx > HW_BSSID_MAX ? HW_BSSID_0
					       : link->mt76.omac_idx;
	band = phy->mt76->band_idx;

	for (i = 0; i < MT7996_TSF_READ_TRIES; i++) {
		first = mt7996_tsf_latch(dev, band, n);
		tsf = mt7996_tsf_latch(dev, band, n);
		if (tsf - first <= MT7996_TSF_READ_SPAN_US)
			return tsf;
	}

	dev_warn_once(dev->mt76.dev,
		      "TSF reads of band %u do not agree: %llu, %llu\n",
		      band, first, tsf);

	return tsf;
}

static u64
mt7996_get_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	u64 ret;

	mutex_lock(&dev->mt76.mutex);
	ret = __mt7996_get_tsf(hw, &mvif->deflink);
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static u64
mt7996_get_link_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		    unsigned int link_id)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_vif_link *link;
	u64 ret = 0;

	mutex_lock(&dev->mt76.mutex);
	link = mt7996_vif_link(dev, vif, link_id);
	if (link)
		ret = __mt7996_get_tsf(hw, link);
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static void
mt7996_tsf_load(struct mt7996_dev *dev, u8 band, u16 n, u64 val, u32 mode)
{
	union {
		u64 t64;
		u32 t32[2];
	} tsf = { .t64 = val, };

	mt76_wr(dev, MT_LPON_UTTR0(band), tsf.t32[0]);
	mt76_wr(dev, MT_LPON_UTTR1(band), tsf.t32[1]);
	mt76_rmw(dev, MT_LPON_TCR(band, n), MT_LPON_TCR_SW_MODE, mode);
	mt76_clear(dev, MT_LPON_TCR(band, n), MT_LPON_TCR_SW_MODE);
}

static void
mt7996_set_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
	       u64 timestamp)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_vif_link *link;
	struct mt7996_phy *phy;
	u16 n;
	int i;

	mutex_lock(&dev->mt76.mutex);

	link = mt7996_vif_link(dev, vif, mvif->mt76.deflink_id);
	if (!link)
		goto unlock;

	n = link->mt76.omac_idx > HW_BSSID_MAX ? HW_BSSID_0
					       : link->mt76.omac_idx;
	phy = mt7996_vif_link_phy(link);
	if (!phy)
		goto unlock;

	for (i = 0; i < MT7996_TSF_WRITE_TRIES; i++) {
		mt7996_tsf_load(dev, phy->mt76->band_idx, n, timestamp,
				MT_LPON_TCR_SW_WRITE);
		if (__mt7996_get_tsf(hw, link) - timestamp <=
		    MT7996_TSF_READ_SPAN_US)
			break;
	}

unlock:
	mutex_unlock(&dev->mt76.mutex);
}

static void
mt7996_offset_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		  s64 timestamp)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_vif_link *link;
	struct mt7996_phy *phy;
	u16 n;

	mutex_lock(&dev->mt76.mutex);

	link = mt7996_vif_link(dev, vif, mvif->mt76.deflink_id);
	if (!link)
		goto unlock;

	phy = mt7996_vif_link_phy(link);
	if (!phy)
		goto unlock;

	n = link->mt76.omac_idx > HW_BSSID_MAX ? HW_BSSID_0
					       : link->mt76.omac_idx;
	mt7996_tsf_load(dev, phy->mt76->band_idx, n, timestamp,
			MT_LPON_TCR_SW_ADJUST);

unlock:
	mutex_unlock(&dev->mt76.mutex);
}

static void
mt7996_set_coverage_class(struct ieee80211_hw *hw, int radio_idx,
			  s16 coverage_class)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_phy *phy;

	mutex_lock(&dev->mt76.mutex);
	mt7996_for_each_phy(dev, phy) {
		phy->coverage_class = max_t(s16, coverage_class, 0);
		mt7996_mac_set_coverage_class(phy);
	}
	mutex_unlock(&dev->mt76.mutex);
}

static int
mt7996_set_antenna(struct ieee80211_hw *hw, int radio_idx,
		   u32 tx_ant, u32 rx_ant)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	int i;

	if (tx_ant != rx_ant)
		return -EINVAL;

	for (i = 0; i < hw->wiphy->n_radio; i++) {
		struct mt7996_phy *phy = dev->radio_phy[i];

		if (!(tx_ant & phy->orig_chainmask))
			return -EINVAL;
	}

	mutex_lock(&dev->mt76.mutex);

	for (i = 0; i < hw->wiphy->n_radio; i++) {
		struct mt7996_phy *phy = dev->radio_phy[i];
		u8 band_idx = phy->mt76->band_idx;
		u8 shift = dev->chainshift[band_idx];

		phy->mt76->chainmask = tx_ant & phy->orig_chainmask;
		phy->mt76->antenna_mask = (phy->mt76->chainmask >> shift) &
					  phy->orig_antenna_mask;

		mt76_set_stream_caps(phy->mt76, true);
		mt7996_set_stream_vht_txbf_caps(phy);
		mt7996_set_stream_he_eht_caps(phy);
		mt7996_mcu_set_txpower_sku(phy);
	}

	mutex_unlock(&dev->mt76.mutex);

	return 0;
}

static bool mt7996_wcid_txrate_get(struct mt76_wcid *wcid,
				   struct rate_info *txrate)
{
	struct rate_info rate = wcid->rate;

	if (!rate.legacy && !rate.flags)
		return false;

	*txrate = rate;

	return true;
}

static void mt7996_sta_statistics(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_sta *sta,
				  struct station_info *sinfo)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_sta_link *msta_link;
	u32 tx_packets = 0, rx_packets = 0;
	u64 tx_bytes = 0, rx_bytes = 0;
	unsigned int link_id;

	rcu_read_lock();

	msta_link = mt7996_sta_link(msta, msta->deflink_id);
	if (!msta_link)
		goto out;

	if (mt7996_wcid_txrate_get(&msta_link->wcid, &sinfo->txrate))
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BITRATE);

	/* a TX free names the wcid of the TXD, one of the PEER_MLD pair */
	for (link_id = 0; link_id < ARRAY_SIZE(msta->link); link_id++) {
		struct mt7996_sta_link *iter = mt7996_sta_link(msta, link_id);

		if (!iter)
			continue;

		tx_bytes += iter->wcid.stats.tx_bytes;
		rx_bytes += iter->wcid.stats.rx_bytes;
		tx_packets += iter->wcid.stats.tx_packets;
		rx_packets += iter->wcid.stats.rx_packets;
	}

	sinfo->tx_failed = atomic_read(&msta->tx_failed);
	sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_FAILED);

	sinfo->tx_retries = atomic_read(&msta->tx_retries);
	sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_RETRIES);

	sinfo->ack_signal = (s8)msta_link->ack_signal;
	sinfo->filled |= BIT_ULL(NL80211_STA_INFO_ACK_SIGNAL);

	sinfo->avg_ack_signal =
		-(s8)ewma_avg_signal_read(&msta_link->avg_ack_signal);
	sinfo->filled |= BIT_ULL(NL80211_STA_INFO_ACK_SIGNAL_AVG);

	if (mtk_wed_device_active(&dev->mt76.mmio.wed)) {
		sinfo->tx_bytes = tx_bytes;
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BYTES64);

		sinfo->rx_bytes = rx_bytes;
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_RX_BYTES64);

		sinfo->tx_packets = tx_packets;
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_PACKETS);

		sinfo->rx_packets = rx_packets;
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_RX_PACKETS);
	}

out:
	rcu_read_unlock();
}

static void mt7996_link_sta_statistics(struct ieee80211_hw *hw,
				       struct ieee80211_vif *vif,
				       struct ieee80211_link_sta *link_sta,
				       struct link_station_info *link_sinfo)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)link_sta->sta->drv_priv;
	struct mt7996_sta_link *msta_link;

	rcu_read_lock();

	msta_link = mt7996_sta_link(msta, link_sta->link_id);
	if (!msta_link)
		goto out;

	if (mt7996_wcid_txrate_get(&msta_link->wcid, &link_sinfo->txrate))
		link_sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BITRATE);

	msta_link->tx_bytes_last = READ_ONCE(msta_link->wcid.stats.tx_bytes);
	link_sinfo->tx_bytes = msta_link->tx_bytes_last -
			       msta_link->tx_bytes_base;
	link_sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_BYTES64);

	if (link_sta->link_id == msta->deflink_id) {
		msta->tx_failed_last = atomic_read(&msta->tx_failed);
		msta->tx_retries_last = atomic_read(&msta->tx_retries);
		link_sinfo->tx_failed = msta->tx_failed_last -
					msta->tx_failed_base;
		link_sinfo->tx_retries = msta->tx_retries_last -
					 msta->tx_retries_base;
	}
	link_sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_FAILED) |
			      BIT_ULL(NL80211_STA_INFO_TX_RETRIES);

	link_sinfo->tx_duration = msta_link->airtime_tx;
	link_sinfo->rx_duration = msta_link->airtime_rx;
	link_sinfo->filled |= BIT_ULL(NL80211_STA_INFO_TX_DURATION) |
			      BIT_ULL(NL80211_STA_INFO_RX_DURATION);

out:
	rcu_read_unlock();
}

static void mt7996_link_rate_ctrl_update(struct mt7996_dev *dev,
					 struct mt7996_sta_link *msta_link,
					 u32 changed)
{
	struct mt7996_sta *msta = msta_link->sta;
	u8 link_id = msta_link->wcid.link_id;

	spin_lock_bh(&dev->mt76.sta_poll_lock);

	msta_link->changed |= changed;
	if (list_empty(&msta_link->rc_list) &&
	    rcu_access_pointer(msta->link[link_id]) == msta_link)
		list_add_tail(&msta_link->rc_list, &dev->sta_rc_list);

	spin_unlock_bh(&dev->mt76.sta_poll_lock);
}

static void mt7996_link_sta_rc_update(struct ieee80211_hw *hw,
				      struct ieee80211_vif *vif,
				      struct ieee80211_link_sta *link_sta,
				      u32 changed)
{
	struct ieee80211_sta *sta = link_sta->sta;
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_sta_link *msta_link;

	rcu_read_lock();

	msta_link = mt7996_sta_link(msta, link_sta->link_id);
	if (msta_link) {
		mt7996_link_rate_ctrl_update(dev, msta_link, changed);
		ieee80211_queue_work(hw, &dev->rc_work);
	}

	rcu_read_unlock();
}

struct mt7996_rate_ctrl_iter_data {
	struct mt7996_dev *dev;
	struct mt7996_vif *mvif;
};

static void mt7996_sta_rate_ctrl_update(void *data, struct ieee80211_sta *sta)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_rate_ctrl_iter_data *it = data;
	unsigned int link_id;

	if (msta->vif != it->mvif)
		return;

	for (link_id = 0; link_id < ARRAY_SIZE(msta->link); link_id++) {
		struct mt7996_sta_link *msta_link;

		msta_link = mt7996_sta_link(msta, link_id);
		if (msta_link)
			mt7996_link_rate_ctrl_update(it->dev, msta_link,
						     IEEE80211_RC_SUPP_RATES_CHANGED);
	}
}

static bool
mt7996_bitrate_mask_band_valid(struct ieee80211_supported_band *sband,
			       struct ieee80211_vif *vif,
			       const struct cfg80211_bitrate_mask *mask)
{
	u8 gi = mask->control[sband->band].he_gi;
	u8 ltf = mask->control[sband->band].he_ltf;
	int i, nrates = 0;

	if (ieee80211_get_he_iftype_cap_vif(sband, vif) &&
	    !mt76_connac_gi_ltf_fill(&gi, &ltf, false, NULL))
		return false;

	if (!ieee80211_get_eht_iftype_cap_vif(sband, vif))
		return true;

	gi = mask->control[sband->band].eht_gi;
	ltf = mask->control[sband->band].eht_ltf;
	if (gi == GENMASK(7, 0) && ltf == GENMASK(7, 0))
		return true;

	if (!mt76_connac_gi_ltf_fill(&gi, &ltf, true, NULL))
		return false;

	/* only the single rate command carries the EHT GI and LTF */
	for (i = 0; i < ARRAY_SIZE(mask->control[sband->band].eht_mcs); i++)
		nrates += hweight16(mask->control[sband->band].eht_mcs[i]);

	return nrates == 1;
}

static int
mt7996_set_bitrate_mask(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			const struct cfg80211_bitrate_mask *mask)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_rate_ctrl_iter_data it = {
		.dev = dev,
		.mvif = mvif,
	};
	unsigned int link_id;
	int band;

	for (band = 0; band < NUM_NL80211_BANDS; band++) {
		struct ieee80211_supported_band *sband = hw->wiphy->bands[band];

		if (sband && !mt7996_bitrate_mask_band_valid(sband, vif, mask))
			return -EINVAL;
	}

	mutex_lock(&dev->mt76.mutex);

	/* link 0 is deflink, whose mask the links added later take */
	for (link_id = 0; link_id < IEEE80211_MLD_MAX_NUM_LINKS; link_id++) {
		struct mt7996_vif_link *link;

		link = mt7996_vif_link(dev, vif, link_id);
		if (link)
			link->bitrate_mask = *mask;
	}

	mutex_unlock(&dev->mt76.mutex);

	/* if multiple rates across different preambles are given we can
	 * reconfigure this info with all peers using sta_rec command with
	 * the below exception cases.
	 * - single rate : if a rate is passed along with different preambles,
	 * we select the highest one as fixed rate. i.e VHT MCS for VHT peers.
	 * - multiple rates: if it's not in range format i.e 0-{7,8,9} for VHT
	 * then multiple MCS setting (MCS 4,5,6) is not supported.
	 */
	ieee80211_iterate_stations_atomic(hw, mt7996_sta_rate_ctrl_update, &it);
	ieee80211_queue_work(hw, &dev->rc_work);

	return 0;
}

static void mt7996_sta_set_airtime_weight(struct ieee80211_hw *hw,
					  struct ieee80211_vif *vif,
					  struct ieee80211_sta *sta, u16 weight)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct ieee80211_link_sta *link_sta;
	unsigned int link_id;

	mutex_lock(&dev->mt76.mutex);

	msta->airtime_weight = weight;
	for_each_sta_active_link(vif, sta, link_sta, link_id) {
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;

		link = mt7996_vif_link(dev, vif, link_id);
		if (!link)
			continue;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (!msta_link || !msta_link->connected)
			continue;

		mt7996_mcu_set_vow_drr_ctrl(dev, link->mt76.band_idx,
					    &msta_link->wcid, &link->mt76,
					    VOW_DRR_CTRL_STA_ALL, weight);
	}

	mutex_unlock(&dev->mt76.mutex);
}

static void mt7996_sta_set_4addr(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 struct ieee80211_sta *sta,
				 bool enabled)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct ieee80211_link_sta *link_sta;
	unsigned int link_id;

	mutex_lock(&dev->mt76.mutex);

	assign_bit(MT_WCID_FLAG_4ADDR, &msta->wcid_flags, enabled);
	for_each_sta_active_link(vif, sta, link_sta, link_id) {
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;

		link = mt7996_vif_link(dev, vif, link_id);
		if (!link)
			continue;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (!msta_link)
			continue;

		mt7996_sta_link_hdr_trans_set(msta, msta_link);
		if (!msta_link->connected)
			continue;

		mt7996_mcu_wtbl_update_hdr_trans(dev, vif, link, msta_link);
		mt7996_mac_sta_link_ps_leave(dev, link, msta_link);
	}

	mutex_unlock(&dev->mt76.mutex);
}

static u16 mt7996_sta_scs_update(struct mt7996_dev *dev,
				 struct ieee80211_sta *sta,
				 const struct cfg80211_scs_desc *desc)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_scs_stream *old, *new;
	int ret;

	old = mt7996_sta_scs_find(msta, desc->id);
	if (desc->req_type == NL80211_SCS_REQ_REMOVE || !desc->qos_char) {
		if (old) {
			mt7996_sta_scs_unset(dev, msta, old);
			list_del(&old->list);
			mt7996_scs_stream_free(dev, old);
		}

		return WLAN_STATUS_SUCCESS;
	}

	/* The firmware only supports uplink streams */
	if (ieee80211_qos_char_direction(desc->qos_char) !=
	    IEEE80211_QOS_CHAR_DIR_UPLINK ||
	    desc->qos_char_len > MT7996_SCS_QOS_CHAR_LEN)
		return WLAN_STATUS_REQUEST_DECLINED;

	/* The firmware maps only the eight user priority TIDs to an AC, and
	 * keeps an unlinked record for a service interval that is shorter
	 * than 1 ms or whose maximum is below its minimum.
	 */
	if (mt7996_qos_char_tid(desc->qos_char) >= IEEE80211_FIRST_TSPEC_TSID ||
	    le32_to_cpu(desc->qos_char->min_service_interval) < USEC_PER_MSEC ||
	    le32_to_cpu(desc->qos_char->max_service_interval) <
	    le32_to_cpu(desc->qos_char->min_service_interval))
		return WLAN_STATUS_REQUEST_DECLINED;

	/* the firmware keys a stream entry by the wcid, the TID and the
	 * direction, and a stream can move to any link of the station
	 */
	if (mt7996_sta_scs_tid_busy(msta, desc->id,
				    mt7996_qos_char_tid(desc->qos_char)))
		return WLAN_STATUS_REQUEST_DECLINED;

	if (!old && !~dev->scs_id_mask)
		return WLAN_STATUS_INSUFFICIENT_TCLAS_PROCESSING_RESOURCES;

	new = kzalloc_obj(*new);
	if (!new)
		return WLAN_STATUS_REQUEST_DECLINED;

	if (old) {
		new->fw_id = old->fw_id;
	} else {
		new->fw_id = __ffs64(~dev->scs_id_mask);
		dev->scs_id_mask |= BIT_ULL(new->fw_id);
	}

	new->id = desc->id;
	new->link_id = IEEE80211_LINK_UNSPECIFIED;
	new->len = desc->qos_char_len;
	memcpy(new->qos_char, desc->qos_char, desc->qos_char_len);

	/* the add of a new TID finds no firmware entry of the old one */
	if (old)
		mt7996_sta_scs_unset(dev, msta, old);

	ret = mt7996_sta_scs_set(dev, sta, new);
	if (ret) {
		mt7996_sta_scs_unset(dev, msta, new);
		if (old)
			mt7996_sta_scs_set(dev, sta, old);

		if (old)
			kfree(new);
		else
			mt7996_scs_stream_free(dev, new);

		if (ret == -ENOSPC)
			return WLAN_STATUS_INSUFFICIENT_TCLAS_PROCESSING_RESOURCES;

		return WLAN_STATUS_REQUEST_DECLINED;
	}

	if (old) {
		list_replace(&old->list, &new->list);
		kfree(old);
	} else {
		list_add_tail(&new->list, &msta->scs_list);
	}

	return WLAN_STATUS_SUCCESS;
}

static int mt7996_sta_set_scs(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta,
			      struct cfg80211_scs_desc * const *desc,
			      u16 *status, u8 n_desc)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	u8 i;

	mutex_lock(&dev->mt76.mutex);

	for (i = 0; i < n_desc; i++)
		status[i] = mt7996_sta_scs_update(dev, sta, desc[i]);

	mutex_unlock(&dev->mt76.mutex);

	return 0;
}

static void mt7996_sta_set_decap_offload(struct ieee80211_hw *hw,
					 struct ieee80211_vif *vif,
					 struct ieee80211_sta *sta,
					 bool enabled)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct ieee80211_link_sta *link_sta;
	unsigned int link_id;

	mutex_lock(&dev->mt76.mutex);

	assign_bit(MT_WCID_FLAG_HDR_TRANS, &msta->wcid_flags, enabled);
	for_each_sta_active_link(vif, sta, link_sta, link_id) {
		struct mt7996_sta_link *msta_link;
		struct mt7996_vif_link *link;

		link = mt7996_vif_link(dev, vif, link_id);
		if (!link)
			continue;

		msta_link = mt7996_sta_link_protected(dev, msta, link_id);
		if (!msta_link)
			continue;

		mt7996_sta_link_hdr_trans_set(msta, msta_link);
		if (!msta_link->connected)
			continue;

		mt7996_mcu_wtbl_update_hdr_trans(dev, vif, link, msta_link);
	}

	mutex_unlock(&dev->mt76.mutex);
}

static const char mt7996_gstrings_stats[][ETH_GSTRING_LEN] = {
	"tx_ampdu_cnt",
	"tx_stop_q_empty_cnt",
	"tx_mpdu_attempts",
	"tx_mpdu_success",
	"tx_rwp_fail_cnt",
	"tx_rwp_need_cnt",
	"tx_pkt_ebf_cnt",
	"tx_pkt_ibf_cnt",
	"tx_ampdu_len:0-1",
	"tx_ampdu_len:2-10",
	"tx_ampdu_len:11-19",
	"tx_ampdu_len:20-28",
	"tx_ampdu_len:29-37",
	"tx_ampdu_len:38-46",
	"tx_ampdu_len:47-55",
	"tx_ampdu_len:56-79",
	"tx_ampdu_len:80-103",
	"tx_ampdu_len:104-127",
	"tx_ampdu_len:128-151",
	"tx_ampdu_len:152-175",
	"tx_ampdu_len:176-199",
	"tx_ampdu_len:200-223",
	"tx_ampdu_len:224-247",
	"ba_miss_count",
	"tx_beamformer_ppdu_iBF",
	"tx_beamformer_ppdu_eBF",
	"tx_beamformer_rx_feedback_all",
	"tx_beamformer_rx_feedback_he",
	"tx_beamformer_rx_feedback_vht",
	"tx_beamformer_rx_feedback_ht",
	"tx_beamformer_rx_feedback_bw", /* zero based idx: 20, 40, 80, 160 */
	"tx_beamformer_rx_feedback_nc",
	"tx_beamformer_rx_feedback_nr",
	"tx_beamformee_ok_feedback_pkts",
	"tx_beamformee_feedback_trig",
	"tx_mu_beamforming",
	"tx_mu_mpdu",
	"tx_mu_successful_mpdu",
	"tx_su_successful_mpdu",
	"tx_msdu_pack_1",
	"tx_msdu_pack_2",
	"tx_msdu_pack_3",
	"tx_msdu_pack_4",
	"tx_msdu_pack_5",
	"tx_msdu_pack_6",
	"tx_msdu_pack_7",
	"tx_msdu_pack_8",

	/* rx counters */
	"rx_fifo_full_cnt",
	"rx_mpdu_cnt",
	"channel_idle_cnt",
	"rx_vector_mismatch_cnt",
	"rx_delimiter_fail_cnt",
	"rx_len_mismatch_cnt",
	"rx_ampdu_cnt",
	"rx_ampdu_bytes_cnt",
	"rx_ampdu_valid_subframe_cnt",
	"rx_ampdu_valid_subframe_b_cnt",
	"rx_pfdrop_cnt",
	"rx_vec_queue_overflow_drop_cnt",
	"rx_ba_cnt",

	/* per vif counters */
	"v_tx_mode_cck",
	"v_tx_mode_ofdm",
	"v_tx_mode_ht",
	"v_tx_mode_ht_gf",
	"v_tx_mode_vht",
	"v_tx_mode_he_su",
	"v_tx_mode_he_ext_su",
	"v_tx_mode_he_tb",
	"v_tx_mode_he_mu",
	"v_tx_mode_eht_su",
	"v_tx_mode_eht_trig",
	"v_tx_mode_eht_mu",
	"v_tx_bw_20",
	"v_tx_bw_40",
	"v_tx_bw_80",
	"v_tx_bw_160",
	"v_tx_bw_320",
	"v_tx_mcs_0",
	"v_tx_mcs_1",
	"v_tx_mcs_2",
	"v_tx_mcs_3",
	"v_tx_mcs_4",
	"v_tx_mcs_5",
	"v_tx_mcs_6",
	"v_tx_mcs_7",
	"v_tx_mcs_8",
	"v_tx_mcs_9",
	"v_tx_mcs_10",
	"v_tx_mcs_11",
	"v_tx_mcs_12",
	"v_tx_mcs_13",
	"v_tx_nss_1",
	"v_tx_nss_2",
	"v_tx_nss_3",
	"v_tx_nss_4",
};

#define MT7996_SSTATS_LEN ARRAY_SIZE(mt7996_gstrings_stats)

/* Ethtool related API */
static
void mt7996_get_et_strings(struct ieee80211_hw *hw,
			   struct ieee80211_vif *vif,
			   u32 sset, u8 *data)
{
	if (sset == ETH_SS_STATS)
		memcpy(data, mt7996_gstrings_stats,
		       sizeof(mt7996_gstrings_stats));
}

static
int mt7996_get_et_sset_count(struct ieee80211_hw *hw,
			     struct ieee80211_vif *vif, int sset)
{
	if (sset == ETH_SS_STATS)
		return MT7996_SSTATS_LEN;

	return 0;
}

static void mt7996_ethtool_worker(void *wi_data, struct ieee80211_sta *sta)
{
	struct mt76_ethtool_worker_info *wi = wi_data;
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_sta_link *msta_link;
	unsigned int link_id;

	if (msta->vif->deflink.mt76.idx != wi->idx)
		return;

	for (link_id = 0; link_id < ARRAY_SIZE(msta->link); link_id++) {
		msta_link = mt7996_sta_link(msta, link_id);
		if (msta_link)
			mt76_ethtool_worker(wi, &msta_link->wcid.stats, true);
	}
}

static
void mt7996_get_et_stats(struct ieee80211_hw *hw,
			 struct ieee80211_vif *vif,
			 struct ethtool_stats *stats, u64 *data)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt7996_phy *phy = mt7996_vif_link_phy(&mvif->deflink);
	struct mt76_mib_stats *mib = &phy->mib;
	struct mt76_ethtool_worker_info wi = {
		.data = data,
		.idx = mvif->deflink.mt76.idx,
	};
	/* See mt7996_ampdu_stat_read_phy, etc */
	int i, ei = 0;

	if (!phy)
		return;

	mutex_lock(&dev->mt76.mutex);

	mt7996_mac_update_stats(phy);
	mt7996_mac_update_ple_stats(dev);

	data[ei++] = mib->tx_ampdu_cnt;
	data[ei++] = mib->tx_stop_q_empty_cnt;
	data[ei++] = mib->tx_mpdu_attempts_cnt;
	data[ei++] = mib->tx_mpdu_success_cnt;
	data[ei++] = mib->tx_rwp_fail_cnt;
	data[ei++] = mib->tx_rwp_need_cnt;
	data[ei++] = mib->tx_bf_ebf_ppdu_cnt;
	data[ei++] = mib->tx_bf_ibf_ppdu_cnt;

	/* Tx ampdu stat */
	for (i = 0; i < 15 /*ARRAY_SIZE(bound)*/; i++)
		data[ei++] = phy->mt76->aggr_stats[i];
	data[ei++] = phy->mib.ba_miss_cnt;

	/* Tx Beamformer monitor */
	data[ei++] = mib->tx_bf_ibf_ppdu_cnt;
	data[ei++] = mib->tx_bf_ebf_ppdu_cnt;

	/* Tx Beamformer Rx feedback monitor */
	data[ei++] = mib->tx_bf_rx_fb_all_cnt;
	data[ei++] = mib->tx_bf_rx_fb_he_cnt;
	data[ei++] = mib->tx_bf_rx_fb_vht_cnt;
	data[ei++] = mib->tx_bf_rx_fb_ht_cnt;

	data[ei++] = mib->tx_bf_rx_fb_bw;
	data[ei++] = mib->tx_bf_rx_fb_nc_cnt;
	data[ei++] = mib->tx_bf_rx_fb_nr_cnt;

	/* Tx Beamformee Rx NDPA & Tx feedback report */
	data[ei++] = mib->tx_bf_fb_cpl_cnt;
	data[ei++] = mib->tx_bf_fb_trig_cnt;

	/* Tx SU & MU counters */
	data[ei++] = mib->tx_mu_bf_cnt;
	data[ei++] = mib->tx_mu_mpdu_cnt;
	data[ei++] = mib->tx_mu_acked_mpdu_cnt;
	data[ei++] = mib->tx_su_acked_mpdu_cnt;

	/* Tx amsdu info (pack-count histogram) */
	for (i = 0; i < ARRAY_SIZE(dev->tx_amsdu); i++)
		data[ei++] = dev->tx_amsdu[i];

	/* rx counters */
	data[ei++] = mib->rx_fifo_full_cnt;
	data[ei++] = mib->rx_mpdu_cnt;
	data[ei++] = mib->channel_idle_cnt;
	data[ei++] = mib->rx_vector_mismatch_cnt;
	data[ei++] = mib->rx_delimiter_fail_cnt;
	data[ei++] = mib->rx_len_mismatch_cnt;
	data[ei++] = mib->rx_ampdu_cnt;
	data[ei++] = mib->rx_ampdu_bytes_cnt;
	data[ei++] = mib->rx_ampdu_valid_subframe_cnt;
	data[ei++] = mib->rx_ampdu_valid_subframe_bytes_cnt;
	data[ei++] = mib->rx_pfdrop_cnt;
	data[ei++] = mib->rx_vec_queue_overflow_drop_cnt;
	data[ei++] = mib->rx_ba_cnt;

	/* Add values for all stations owned by this vif */
	wi.initial_stat_idx = ei;
	ieee80211_iterate_stations_atomic(hw, mt7996_ethtool_worker, &wi);

	mutex_unlock(&dev->mt76.mutex);

	if (wi.sta_count == 0)
		return;

	ei += wi.worker_stat_count;
	if (ei != MT7996_SSTATS_LEN)
		dev_err(dev->mt76.dev, "ei: %d  MT7996_SSTATS_LEN: %d",
			ei, (int)MT7996_SSTATS_LEN);
}

static void
mt7996_twt_teardown_request(struct ieee80211_hw *hw,
			    struct ieee80211_sta *sta,
			    u8 flow)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_sta_link *msta_link = &msta->deflink;
	u8 mask = mt76_connac_twt_teardown_mask(flow);
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_vif_link *link;
	struct ieee80211_vif *vif;
	int i;

	vif = container_of((void *)msta->vif, struct ieee80211_vif, drv_priv);
	mutex_lock(&dev->mt76.mutex);
	link = mt7996_vif_link(dev, vif, msta_link->wcid.link_id);
	if (!link || !mt7996_vif_link_phy(link))
		goto out;

	for (i = 0; i < ARRAY_SIZE(msta_link->twt.flow); i++) {
		if (mask & BIT(i))
			mt7996_mac_twt_teardown_flow(dev, link, msta_link, i);
	}
out:
	mutex_unlock(&dev->mt76.mutex);
}

static int
mt7996_set_radar_background(struct ieee80211_hw *hw,
			    struct cfg80211_chan_def *chandef)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_phy *phy;
	int ret = -EINVAL;
	bool running;

	if (chandef)
		phy = mt7996_band_phy(dev, chandef->chan->band);
	else
		phy = dev->rdd2_phy;
	if (!phy)
	    return -EINVAL;

	mutex_lock(&dev->mt76.mutex);

	if (dev->mt76.region == NL80211_DFS_UNSET)
		goto out;

	if (dev->rdd2_phy && dev->rdd2_phy != phy) {
		/* rdd2 is already locked */
		ret = -EBUSY;
		goto out;
	}

	/* rdd2 already configured on a radar channel */
	running = dev->rdd2_phy &&
		  cfg80211_chandef_valid(&dev->rdd2_chandef) &&
		  !!(dev->rdd2_chandef.chan->flags & IEEE80211_CHAN_RADAR);

	if (!chandef || running ||
	    !(chandef->chan->flags & IEEE80211_CHAN_RADAR)) {
		ret = mt7996_mcu_rdd_background_enable(phy, NULL);
		if (ret)
			goto out;

		if (!running)
			goto update_phy;
	}

	ret = mt7996_mcu_rdd_background_enable(phy, chandef);
	if (ret)
		goto out;

update_phy:
	dev->rdd2_phy = chandef ? phy : NULL;
	if (chandef)
		dev->rdd2_chandef = *chandef;
	WRITE_ONCE(dev->rdd2_radar_required,
		   chandef && cfg80211_chandef_dfs_required(hw->wiphy, chandef,
							    NL80211_IFTYPE_AP) > 0);
out:
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static struct mtk_wed_device *
mt7996_sta_wed(struct mt7996_dev *dev, struct mt7996_sta_link *msta_link)
{
	if (dev->hif2 &&
	    ((is_mt7996(&dev->mt76) && msta_link->wcid.phy_idx == MT_BAND2) ||
	     (is_mt7992(&dev->mt76) && msta_link->wcid.phy_idx == MT_BAND1)))
		return &dev->mt76.mmio.wed_hif2;

	return &dev->mt76.mmio.wed;
}

struct mt7996_flow_wcid {
	struct mtk_wed_device *wed;
	u16 idx;
};

/*
 * The forward path fills the entries with the index of the default link at
 * that time, so look at every link of the station.
 */
static int
mt7996_sta_flow_wcids(struct mt7996_dev *dev, struct ieee80211_sta *sta,
		      struct mt7996_flow_wcid *wcid)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	int i, n = 0;

	rcu_read_lock();
	for (i = 0; i < ARRAY_SIZE(msta->link); i++) {
		struct mt7996_sta_link *msta_link;
		struct mtk_wed_device *wed;

		msta_link = mt7996_sta_link(msta, i);
		if (!msta_link)
			continue;

		wed = mt7996_sta_wed(dev, msta_link);
		if (!mtk_wed_device_active(wed))
			continue;

		wcid[n].wed = wed;
		wcid[n].idx = msta_link->wcid.idx;
		n++;
	}
	rcu_read_unlock();

	return n;
}

/*
 * The key describes the frames to the station, so an entry that carries the
 * frames of the station is compared in the mirrored direction. A routed entry
 * of that direction holds the MAC addresses of the next hop and reports none,
 * so the comparison skips the fields that the entry does not carry.
 */
static bool
mt7996_flow_match(const struct cfg80211_flow_info *info, bool rx,
		  const void *arg)
{
	const struct ieee80211_flow_match *m = arg;
	struct cfg80211_flow_info ref = {
		.key = *m->key,
		.present = m->fields,
	};
	enum cfg80211_flow_dir dir = CFG80211_FLOW_AS_IS;
	struct cfg80211_flow_key key, want;
	u32 fields = m->fields;

	if (rx) {
		dir = CFG80211_FLOW_MIRRORED;
		fields &= info->present;
	}

	if (!cfg80211_flow_key_build(info, fields, dir, &key))
		return false;

	cfg80211_flow_key_build(&ref, fields, CFG80211_FLOW_AS_IS, &want);

	return !memcmp(&key, &want, sizeof(key));
}

static void
mt7996_flow_offload_flush(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta,
			  const struct ieee80211_flow_match *match)
{
	bool (*fn)(const struct cfg80211_flow_info *info, bool rx,
		   const void *arg) = match ? mt7996_flow_match : NULL;
	struct mt7996_flow_wcid wcid[IEEE80211_MLD_MAX_NUM_LINKS];
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mtk_wed_device *rx_wed = &dev->mt76.mmio.wed;
	int i, n;

	n = mt7996_sta_flow_wcids(dev, sta, wcid);
	for (i = 0; i < n; i++) {
		mtk_wed_device_flow_flush(wcid[i].wed, wcid[i].idx, fn, match);

		/* uplink entries belong to the RX WED */
		if (wcid[i].wed != rx_wed && mtk_wed_device_active(rx_wed))
			mtk_wed_device_flow_flush(rx_wed, wcid[i].idx, fn,
						  match);
	}
}

static void
mt7996_flow_stats_merge(struct mtk_wed_device *wed, u16 idx,
			const struct ieee80211_flow_match *match,
			struct ieee80211_flow_stats *stats, int *ret)
{
	unsigned long lastused;

	if (mtk_wed_device_flow_stats(wed, idx, mt7996_flow_match, match,
				      &lastused))
		return;

	if (*ret || time_after(lastused, stats->lastused))
		stats->lastused = lastused;

	*ret = 0;
}

static int
mt7996_flow_offload_stats(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta,
			  const struct ieee80211_flow_match *match,
			  struct ieee80211_flow_stats *stats)
{
	struct mt7996_flow_wcid wcid[IEEE80211_MLD_MAX_NUM_LINKS];
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mtk_wed_device *rx_wed = &dev->mt76.mmio.wed;
	int i, n, ret = -ENOENT;

	n = mt7996_sta_flow_wcids(dev, sta, wcid);
	for (i = 0; i < n; i++) {
		mt7996_flow_stats_merge(wcid[i].wed, wcid[i].idx, match, stats,
					&ret);

		/* uplink entries belong to the RX WED */
		if (wcid[i].wed != rx_wed && mtk_wed_device_active(rx_wed))
			mt7996_flow_stats_merge(rx_wed, wcid[i].idx, match,
						stats, &ret);
	}

	return ret;
}

static int
mt7996_net_fill_forward_path(struct ieee80211_hw *hw,
			     struct ieee80211_vif *vif,
			     struct ieee80211_sta *sta,
			     struct net_device_path_ctx *ctx,
			     struct net_device_path *path)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_sta_link *msta_link;
	struct mt7996_vif_link *link;
	struct mtk_wed_device *wed;

	link = mt7996_vif_link(dev, vif, msta->deflink_id);
	if (!link)
		return -EIO;

	msta_link = mt7996_sta_link(msta, msta->deflink_id);
	if (!msta_link)
		return -EIO;

	if (!msta_link->wcid.sta ||
	    msta_link->wcid.idx >= mt7996_wtbl_sta_limit(dev))
		return -EIO;

	wed = mt7996_sta_wed(dev, msta_link);

	if (!mtk_wed_device_active(wed) &&
	    !mt76_npu_device_active(&dev->mt76))
		return -ENODEV;

	path->type = DEV_PATH_MTK_WDMA;
	path->dev = ctx->dev;
#ifdef CONFIG_NET_MEDIATEK_SOC_WED
	if (mtk_wed_device_active(wed))
		path->mtk_wdma.wdma_idx = wed->wdma_idx;
	else
#endif
	if (is_mt7996(&dev->mt76) && mt76_npu_device_active(&dev->mt76) &&
	    msta_link->wcid.phy_idx == MT_BAND2)
		path->mtk_wdma.wdma_idx = 1;
	else
		path->mtk_wdma.wdma_idx = link->mt76.band_idx;
	path->mtk_wdma.bss = link->mt76.idx;
	path->mtk_wdma.queue = 0;
	/* as mt7996_tx_prepare_skb() does for the frames of the host */
	path->mtk_wdma.wcid = mt7996_get_tx_wcid(&msta_link->wcid)->idx;

	if (ieee80211_hw_check(hw, SUPPORTS_AMSDU_IN_AMPDU) &&
	    mtk_wed_is_amsdu_supported(wed))
		path->mtk_wdma.amsdu = msta_link->wcid.amsdu;
	else
		path->mtk_wdma.amsdu = 0;
	ctx->dev = NULL;

	return 0;
}

#if defined(CONFIG_NET_MEDIATEK_SOC_WED) || defined(CONFIG_MT7996_NPU)
static int
mt7996_net_setup_tc(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		    struct net_device *netdev, enum tc_setup_type type,
		    void *type_data)
{
#ifdef CONFIG_NET_MEDIATEK_SOC_WED
	struct mt7996_dev *dev = mt7996_hw_dev(hw);

	if (mtk_wed_device_active(&dev->mt76.mmio.wed))
		return mt76_wed_net_setup_tc(hw, vif, netdev, type,
					     type_data);
#endif
	return mt76_npu_net_setup_tc(hw, vif, netdev, type, type_data);
}
#endif

static void
mt7996_vif_link_roc_abort(struct mt7996_dev *dev, struct ieee80211_vif *vif)
{
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	struct mt76_phy *phy = READ_ONCE(mvif->mt76.roc_phy);
	struct mt76_vif_link *mlink;
	bool abort;

	if (!phy)
		return;

	mutex_lock(&dev->mt76.mutex);
	mlink = mt76_dereference(phy->roc_link, &dev->mt76);
	abort = phy->roc_vif == vif && mlink && !mlink->offchannel;
	mutex_unlock(&dev->mt76.mutex);

	if (abort)
		mt76_abort_roc(phy);
}

static bool
mt7996_can_start_ap_removal(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    u16 links)
{
	unsigned long removed = links;
	unsigned int link_id;

	for_each_set_bit(link_id, &removed, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_bss_conf *link_conf;

		link_conf = link_conf_dereference_protected(vif, link_id);
		if (!link_conf)
			continue;

		/* a nontransmitted BSS has no template of its own, and its
		 * removal is inside the Multiple BSSID element
		 */
		if (link_conf->nontransmitted ||
		    !mt7996_mcu_mld_reconf_countable(link_conf))
			return false;
	}

	return true;
}

static int
mt7996_change_vif_links(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			u16 old_links, u16 new_links,
			struct ieee80211_bss_conf *old[IEEE80211_MLD_MAX_NUM_LINKS])
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_vif *mvif = (struct mt7996_vif *)vif->drv_priv;
	bool sta_links_destroy;
	int ret = 0;

	sta_links_destroy = !vif->valid_links &&
			    vif->type == NL80211_IFTYPE_STATION;
	/* a ROC can hold a station link that is destroyed below */
	if (sta_links_destroy)
		mt7996_vif_link_roc_abort(dev, vif);

	mutex_lock(&dev->mt76.mutex);

	mt7996_mcu_beacon_reconf_gone(dev, vif, old_links & ~new_links);

	if (!old_links) {
		int idx;

		idx = get_own_mld_idx(dev->mld_idx_mask, true);
		if (idx < 0) {
			ret = -ENOSPC;
			goto out;
		}
		mvif->mld_group_idx = idx;
		dev->mld_idx_mask |= BIT_ULL(mvif->mld_group_idx);

		idx = get_free_idx(dev->mld_remap_idx_mask, 0, 15) - 1;
		if (idx < 0) {
			dev->mld_idx_mask &= ~BIT_ULL(mvif->mld_group_idx);
			ret = -ENOSPC;
			goto out;
		}
		mvif->mld_remap_idx = idx;
		dev->mld_remap_idx_mask |= BIT_ULL(mvif->mld_remap_idx);
	}

	if (new_links)
		goto out;

	/* the firmware supports no MLD link removal for a station link, so
	 * remove its BSS before the group and remap index can be reused
	 */
	if (sta_links_destroy)
		mt7996_vif_links_destroy(dev, vif, mvif->mt76.valid_links,
					 old);

	dev->mld_idx_mask &= ~BIT_ULL(mvif->mld_group_idx);
	dev->mld_remap_idx_mask &= ~BIT_ULL(mvif->mld_remap_idx);

out:
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static void
mt7996_reconfig_complete(struct ieee80211_hw *hw,
			 enum ieee80211_reconfig_type reconfig_type)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_phy *phy;

	ieee80211_wake_queues(hw);
	mt7996_for_each_phy(dev, phy)
		ieee80211_queue_delayed_work(hw, &phy->mt76->mac_work,
					     MT7996_WATCHDOG_TIME);

	if (reconfig_type == IEEE80211_RECONFIG_TYPE_RESTART)
		queue_work(system_highpri_wq, &dev->reconf_work);
}

static int
mt7996_set_eml_op_mode(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		       struct ieee80211_sta *sta,
		       struct ieee80211_eml_params *eml_params)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	int ret;

	mutex_lock(&dev->mt76.mutex);
	ret = mt7996_mcu_set_emlsr_mode(dev, vif, sta, eml_params);
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static int
mt7996_adv_ttlm_request(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			struct cfg80211_adv_ttlm_params *params)
{
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	int ret;

	mutex_lock(&dev->mt76.mutex);
	ret = mt7996_mcu_mld_adv_ttlm(dev, vif, params);
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static void
mt7996_adv_ttlm_cancel(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		       u64 cookie)
{
	mt7996_mcu_mld_adv_ttlm_cancel(mt7996_hw_dev(hw), vif, cookie);
}

/* A per-TID pause has no pause reason, so the next pause or resume of the
 * station replaces it. Support value 1 holds for both directions.
 */
static bool
mt7996_ttlm_map_uniform(const u16 *map, u16 valid_links)
{
	u16 links = map[0] & valid_links;
	int tid;

	for (tid = 1; tid < IEEE80211_TTLM_NUM_TIDS; tid++)
		if ((map[tid] & valid_links) != links)
			return false;

	return true;
}

static bool
mt7996_sta_ttlm_links_uniform(struct ieee80211_sta *sta,
			      const struct ieee80211_neg_ttlm *ttlm)
{
	return mt7996_ttlm_map_uniform(ttlm->downlink, sta->valid_links) &&
	       mt7996_ttlm_map_uniform(ttlm->uplink, sta->valid_links);
}

static int
mt7996_set_sta_ttlm(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		    struct ieee80211_sta *sta,
		    const struct ieee80211_neg_ttlm *ttlm)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	int ret, tid;

	if (!mt7996_sta_ttlm_links_uniform(sta, ttlm))
		return -EOPNOTSUPP;

	mutex_lock(&dev->mt76.mutex);
	ret = mt7996_mcu_peer_mld_ttlm_req(dev, vif, sta, ttlm);
	if (ret)
		goto out;

	for (tid = 0; tid < IEEE80211_TTLM_NUM_TIDS; tid++) {
		WRITE_ONCE(msta->neg_ttlm.downlink[tid], ttlm->downlink[tid]);
		WRITE_ONCE(msta->neg_ttlm.uplink[tid], ttlm->uplink[tid]);
	}
	WRITE_ONCE(msta->neg_ttlm.valid, ttlm->valid);
	mt7996_sta_scs_sync(dev, sta);

out:
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static int
mt7996_sta_set_epcs(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		    struct ieee80211_link_sta *link_sta,
		    const struct ieee80211_sta_epcs *epcs)
{
	struct mt7996_sta *msta = (struct mt7996_sta *)link_sta->sta->drv_priv;
	struct mt7996_dev *dev = mt7996_hw_dev(hw);
	struct mt7996_sta_link *msta_link;
	int ret = -ENOLINK;

	mutex_lock(&dev->mt76.mutex);

	msta_link = mt7996_sta_link_protected(dev, msta, link_sta->link_id);
	if (!msta_link)
		goto out;

	if (epcs)
		ret = mt7996_sta_epcs_enable(dev, vif, msta_link,
					     link_sta->link_id, epcs);
	else
		ret = mt7996_sta_epcs_disable(dev, msta, msta_link);

out:
	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

const struct ieee80211_ops mt7996_ops = {
	.add_chanctx = mt76_add_chanctx,
	.remove_chanctx = mt76_remove_chanctx,
	.change_chanctx = mt7996_change_chanctx,
	.assign_vif_chanctx = mt76_assign_vif_chanctx,
	.unassign_vif_chanctx = mt76_unassign_vif_chanctx,
	.switch_vif_chanctx = mt76_switch_vif_chanctx,
	.tx = mt7996_tx,
	.start = mt7996_start,
	.stop = mt7996_stop,
	.add_interface = mt7996_add_interface,
	.remove_interface = mt7996_remove_interface,
	.config = mt7996_config,
	.conf_tx = mt7996_conf_tx,
	.configure_filter = mt7996_configure_filter,
	.vif_cfg_changed = mt7996_vif_cfg_changed,
	.link_info_changed = mt7996_link_info_changed,
	.sta_state = mt7996_sta_state,
	.sta_pre_rcu_remove = mt7996_sta_pre_rcu_remove,
	.link_sta_rc_update = mt7996_link_sta_rc_update,
	.set_key = mt7996_set_key,
	.ampdu_action = mt7996_ampdu_action,
	.set_rts_threshold = mt7996_set_rts_threshold,
	.wake_tx_queue = mt76_wake_tx_queue,
	.hw_scan = mt76_hw_scan,
	.cancel_hw_scan = mt76_cancel_hw_scan,
	.remain_on_channel = mt76_remain_on_channel,
	.cancel_remain_on_channel = mt76_cancel_remain_on_channel,
	.release_buffered_frames = mt76_release_buffered_frames,
	.get_txpower = mt7996_get_txpower,
	.pre_channel_switch = mt7996_pre_channel_switch,
	.post_channel_switch = mt7996_post_channel_switch,
	.abort_channel_switch = mt7996_abort_channel_switch,
	.channel_switch_rx_beacon = mt7996_channel_switch_rx_beacon,
	.get_stats = mt7996_get_stats,
	.get_et_sset_count = mt7996_get_et_sset_count,
	.get_et_stats = mt7996_get_et_stats,
	.get_et_strings = mt7996_get_et_strings,
	.get_tsf = mt7996_get_tsf,
	.get_link_tsf = mt7996_get_link_tsf,
	.set_tsf = mt7996_set_tsf,
	.offset_tsf = mt7996_offset_tsf,
	.get_survey = mt76_get_survey,
	.get_antenna = mt76_get_antenna,
	.set_antenna = mt7996_set_antenna,
	.set_bitrate_mask = mt7996_set_bitrate_mask,
	.set_coverage_class = mt7996_set_coverage_class,
	.sta_statistics = mt7996_sta_statistics,
	.link_sta_statistics = mt7996_link_sta_statistics,
	.sta_set_4addr = mt7996_sta_set_4addr,
	.sta_set_scs = mt7996_sta_set_scs,
	.sta_set_decap_offload = mt7996_sta_set_decap_offload,
	.sta_set_airtime_weight = mt7996_sta_set_airtime_weight,
	.add_twt_setup = mt7996_mac_add_twt_setup,
	.twt_teardown_request = mt7996_twt_teardown_request,
	.add_btwt = mt7996_mac_add_btwt,
	.del_btwt = mt7996_mac_del_btwt,
	.btwt_sta_add = mt7996_mac_btwt_sta_add,
	.btwt_sta_remove = mt7996_mac_btwt_sta_remove,
#ifdef CONFIG_MAC80211_DEBUGFS
	.sta_add_debugfs = mt7996_sta_add_debugfs,
	.link_sta_add_debugfs = mt7996_link_sta_add_debugfs,
#endif
	.set_radar_background = mt7996_set_radar_background,
	.net_fill_forward_path = mt7996_net_fill_forward_path,
	.flow_offload_flush = mt7996_flow_offload_flush,
	.flow_offload_stats = mt7996_flow_offload_stats,
#if defined(CONFIG_NET_MEDIATEK_SOC_WED) || defined(CONFIG_MT7996_NPU)
	.net_setup_tc = mt7996_net_setup_tc,
#endif
	.can_start_ap_removal = mt7996_can_start_ap_removal,
	.change_vif_links = mt7996_change_vif_links,
	.change_sta_links = mt7996_mac_sta_change_links,
	.reconfig_complete = mt7996_reconfig_complete,
	.set_eml_op_mode = mt7996_set_eml_op_mode,
	.adv_ttlm_request = mt7996_adv_ttlm_request,
	.adv_ttlm_cancel = mt7996_adv_ttlm_cancel,
	.set_sta_ttlm = mt7996_set_sta_ttlm,
	.can_neg_ttlm = mt76_can_neg_ttlm,
	.sta_set_epcs = mt7996_sta_set_epcs,
};

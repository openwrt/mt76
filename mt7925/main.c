// SPDX-License-Identifier: BSD-3-Clause-Clear
/* Copyright (C) 2023 MediaTek Inc. */

#include <linux/etherdevice.h>
#include <linux/platform_device.h>
#include <linux/pci.h>
#include <linux/module.h>
#include <linux/ctype.h>
#include <net/ipv6.h>
#include "mt7925.h"
#include "p2p.h"
#include "regd.h"
#include "mcu.h"
#include "mac.h"
#include "nan.h"

static void
mt7925_init_he_caps(struct mt792x_phy *phy, enum nl80211_band band,
		    struct ieee80211_sband_iftype_data *data,
		    enum nl80211_iftype iftype)
{
	struct ieee80211_sta_he_cap *he_cap = &data->he_cap;
	struct ieee80211_he_cap_elem *he_cap_elem = &he_cap->he_cap_elem;
	struct ieee80211_he_mcs_nss_supp *he_mcs = &he_cap->he_mcs_nss_supp;
	int i, nss = hweight8(phy->mt76->antenna_mask);
	u16 mcs_map = 0;

	for (i = 0; i < 8; i++) {
		if (i < nss)
			mcs_map |= (IEEE80211_HE_MCS_SUPPORT_0_11 << (i * 2));
		else
			mcs_map |= (IEEE80211_HE_MCS_NOT_SUPPORTED << (i * 2));
	}

	he_cap->has_he = true;

	he_cap_elem->mac_cap_info[0] = IEEE80211_HE_MAC_CAP0_HTC_HE;
	he_cap_elem->mac_cap_info[3] = IEEE80211_HE_MAC_CAP3_OMI_CONTROL |
				       IEEE80211_HE_MAC_CAP3_MAX_AMPDU_LEN_EXP_EXT_3;
	he_cap_elem->mac_cap_info[4] = IEEE80211_HE_MAC_CAP4_AMSDU_IN_AMPDU;

	if (band == NL80211_BAND_2GHZ)
		he_cap_elem->phy_cap_info[0] =
			IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_IN_2G;
	else
		he_cap_elem->phy_cap_info[0] =
			IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_40MHZ_80MHZ_IN_5G |
			IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_160MHZ_IN_5G;

	he_cap_elem->phy_cap_info[1] =
		IEEE80211_HE_PHY_CAP1_LDPC_CODING_IN_PAYLOAD;
	he_cap_elem->phy_cap_info[2] =
		IEEE80211_HE_PHY_CAP2_NDP_4x_LTF_AND_3_2US |
		IEEE80211_HE_PHY_CAP2_STBC_TX_UNDER_80MHZ |
		IEEE80211_HE_PHY_CAP2_STBC_RX_UNDER_80MHZ |
		IEEE80211_HE_PHY_CAP2_UL_MU_FULL_MU_MIMO |
		IEEE80211_HE_PHY_CAP2_UL_MU_PARTIAL_MU_MIMO;

	switch (iftype) {
	case NL80211_IFTYPE_AP:
		he_cap_elem->mac_cap_info[2] |=
			IEEE80211_HE_MAC_CAP2_BSR;
		he_cap_elem->mac_cap_info[4] |=
			IEEE80211_HE_MAC_CAP4_BQR;
		he_cap_elem->mac_cap_info[5] |=
			IEEE80211_HE_MAC_CAP5_OM_CTRL_UL_MU_DATA_DIS_RX;
		he_cap_elem->phy_cap_info[3] |=
			IEEE80211_HE_PHY_CAP3_DCM_MAX_CONST_TX_QPSK |
			IEEE80211_HE_PHY_CAP3_DCM_MAX_CONST_RX_QPSK;
		he_cap_elem->phy_cap_info[6] |=
			IEEE80211_HE_PHY_CAP6_PARTIAL_BW_EXT_RANGE |
			IEEE80211_HE_PHY_CAP6_PPE_THRESHOLD_PRESENT;
		he_cap_elem->phy_cap_info[9] |=
			IEEE80211_HE_PHY_CAP9_TX_1024_QAM_LESS_THAN_242_TONE_RU |
			IEEE80211_HE_PHY_CAP9_RX_1024_QAM_LESS_THAN_242_TONE_RU;
		break;
	case NL80211_IFTYPE_STATION:
		he_cap_elem->mac_cap_info[1] |=
			IEEE80211_HE_MAC_CAP1_TF_MAC_PAD_DUR_16US;

		if (band == NL80211_BAND_2GHZ)
			he_cap_elem->phy_cap_info[0] |=
				IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_2G;
		else
			he_cap_elem->phy_cap_info[0] |=
				IEEE80211_HE_PHY_CAP0_CHANNEL_WIDTH_SET_RU_MAPPING_IN_5G;

		he_cap_elem->phy_cap_info[1] |=
			IEEE80211_HE_PHY_CAP1_DEVICE_CLASS_A |
			IEEE80211_HE_PHY_CAP1_HE_LTF_AND_GI_FOR_HE_PPDUS_0_8US;
		he_cap_elem->phy_cap_info[3] |=
			IEEE80211_HE_PHY_CAP3_DCM_MAX_CONST_TX_QPSK |
			IEEE80211_HE_PHY_CAP3_DCM_MAX_CONST_RX_QPSK;
		he_cap_elem->phy_cap_info[4] |=
			IEEE80211_HE_PHY_CAP4_SU_BEAMFORMEE |
			IEEE80211_HE_PHY_CAP4_BEAMFORMEE_MAX_STS_UNDER_80MHZ_4 |
			IEEE80211_HE_PHY_CAP4_BEAMFORMEE_MAX_STS_ABOVE_80MHZ_4;
		he_cap_elem->phy_cap_info[5] |=
			IEEE80211_HE_PHY_CAP5_NG16_SU_FEEDBACK |
			IEEE80211_HE_PHY_CAP5_NG16_MU_FEEDBACK;
		he_cap_elem->phy_cap_info[6] |=
			IEEE80211_HE_PHY_CAP6_CODEBOOK_SIZE_42_SU |
			IEEE80211_HE_PHY_CAP6_CODEBOOK_SIZE_75_MU |
			IEEE80211_HE_PHY_CAP6_TRIG_CQI_FB |
			IEEE80211_HE_PHY_CAP6_PARTIAL_BW_EXT_RANGE |
			IEEE80211_HE_PHY_CAP6_PPE_THRESHOLD_PRESENT;
		he_cap_elem->phy_cap_info[7] |=
			IEEE80211_HE_PHY_CAP7_POWER_BOOST_FACTOR_SUPP |
			IEEE80211_HE_PHY_CAP7_HE_SU_MU_PPDU_4XLTF_AND_08_US_GI;
		he_cap_elem->phy_cap_info[8] |=
			IEEE80211_HE_PHY_CAP8_20MHZ_IN_40MHZ_HE_PPDU_IN_2G |
			IEEE80211_HE_PHY_CAP8_20MHZ_IN_160MHZ_HE_PPDU |
			IEEE80211_HE_PHY_CAP8_80MHZ_IN_160MHZ_HE_PPDU |
			IEEE80211_HE_PHY_CAP8_DCM_MAX_RU_484;
		he_cap_elem->phy_cap_info[9] |=
			IEEE80211_HE_PHY_CAP9_LONGER_THAN_16_SIGB_OFDM_SYM |
			IEEE80211_HE_PHY_CAP9_NON_TRIGGERED_CQI_FEEDBACK |
			IEEE80211_HE_PHY_CAP9_TX_1024_QAM_LESS_THAN_242_TONE_RU |
			IEEE80211_HE_PHY_CAP9_RX_1024_QAM_LESS_THAN_242_TONE_RU |
			IEEE80211_HE_PHY_CAP9_RX_FULL_BW_SU_USING_MU_WITH_COMP_SIGB |
			IEEE80211_HE_PHY_CAP9_RX_FULL_BW_SU_USING_MU_WITH_NON_COMP_SIGB;
		break;
	default:
		break;
	}

	he_mcs->rx_mcs_80 = cpu_to_le16(mcs_map);
	he_mcs->tx_mcs_80 = cpu_to_le16(mcs_map);
	he_mcs->rx_mcs_160 = cpu_to_le16(mcs_map);
	he_mcs->tx_mcs_160 = cpu_to_le16(mcs_map);

	memset(he_cap->ppe_thres, 0, sizeof(he_cap->ppe_thres));

	if (he_cap_elem->phy_cap_info[6] &
	    IEEE80211_HE_PHY_CAP6_PPE_THRESHOLD_PRESENT) {
		mt76_connac_gen_ppe_thresh(he_cap->ppe_thres, nss, band);
	} else {
		he_cap_elem->phy_cap_info[9] |=
			u8_encode_bits(IEEE80211_HE_PHY_CAP9_NOMINAL_PKT_PADDING_16US,
				       IEEE80211_HE_PHY_CAP9_NOMINAL_PKT_PADDING_MASK);
	}

	if (band == NL80211_BAND_6GHZ) {
		struct ieee80211_supported_band *sband =
			&phy->mt76->sband_5g.sband;
		struct ieee80211_sta_ht_cap *ht_cap = &sband->ht_cap;

		u16 cap = IEEE80211_HE_6GHZ_CAP_TX_ANTPAT_CONS |
			  IEEE80211_HE_6GHZ_CAP_RX_ANTPAT_CONS;

		cap |= u16_encode_bits(ht_cap->ampdu_density,
				       IEEE80211_HE_6GHZ_CAP_MIN_MPDU_START) |
		       u16_encode_bits(IEEE80211_VHT_MAX_AMPDU_1024K,
				       IEEE80211_HE_6GHZ_CAP_MAX_AMPDU_LEN_EXP) |
		       u16_encode_bits(IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_11454,
				       IEEE80211_HE_6GHZ_CAP_MAX_MPDU_LEN);

		data->he_6ghz_capa.capa = cpu_to_le16(cap);
	}
}

static void
mt7925_init_eht_caps(struct mt792x_phy *phy, enum nl80211_band band,
		     struct ieee80211_sband_iftype_data *data)
{
	struct ieee80211_sta_eht_cap *eht_cap = &data->eht_cap;
	struct ieee80211_eht_cap_elem_fixed *eht_cap_elem = &eht_cap->eht_cap_elem;
	struct ieee80211_eht_mcs_nss_supp *eht_nss = &eht_cap->eht_mcs_nss_supp;
	enum nl80211_chan_width width = phy->mt76->chandef.width;
	int nss = hweight8(phy->mt76->antenna_mask);
	int sts = hweight16(phy->mt76->chainmask);
	u8 val;

	if (!phy->dev->has_eht)
		return;

	eht_cap->has_eht = true;

	eht_cap_elem->mac_cap_info[0] =
		IEEE80211_EHT_MAC_CAP0_EPCS_PRIO_ACCESS |
		IEEE80211_EHT_MAC_CAP0_OM_CONTROL;

	eht_cap_elem->phy_cap_info[0] =
		IEEE80211_EHT_PHY_CAP0_NDP_4_EHT_LFT_32_GI |
		IEEE80211_EHT_PHY_CAP0_SU_BEAMFORMER |
		IEEE80211_EHT_PHY_CAP0_SU_BEAMFORMEE;

	if (band == NL80211_BAND_6GHZ && is_320mhz_supported(&phy->dev->mt76))
		eht_cap_elem->phy_cap_info[0] |=
			IEEE80211_EHT_PHY_CAP0_320MHZ_IN_6GHZ;

	val = (sts > 3) ? sts - 1 : 3;

	eht_cap_elem->phy_cap_info[0] |=
		u8_encode_bits(u8_get_bits(val, BIT(0)),
			       IEEE80211_EHT_PHY_CAP0_BEAMFORMEE_SS_80MHZ_MASK);

	eht_cap_elem->phy_cap_info[1] =
		u8_encode_bits(u8_get_bits(val, GENMASK(2, 1)),
			       IEEE80211_EHT_PHY_CAP1_BEAMFORMEE_SS_80MHZ_MASK) |
		u8_encode_bits(val,
			       IEEE80211_EHT_PHY_CAP1_BEAMFORMEE_SS_160MHZ_MASK);

	if (band == NL80211_BAND_6GHZ && is_320mhz_supported(&phy->dev->mt76))
		eht_cap_elem->phy_cap_info[1] |=
			u8_encode_bits(val,
				       IEEE80211_EHT_PHY_CAP1_BEAMFORMEE_SS_320MHZ_MASK);

	eht_cap_elem->phy_cap_info[2] =
		u8_encode_bits(sts - 1, IEEE80211_EHT_PHY_CAP2_SOUNDING_DIM_80MHZ_MASK) |
		u8_encode_bits(sts - 1, IEEE80211_EHT_PHY_CAP2_SOUNDING_DIM_160MHZ_MASK);

	if (band == NL80211_BAND_6GHZ && is_320mhz_supported(&phy->dev->mt76))
		eht_cap_elem->phy_cap_info[2] |=
			u8_encode_bits(sts - 1,
				       IEEE80211_EHT_PHY_CAP2_SOUNDING_DIM_320MHZ_MASK);

	eht_cap_elem->phy_cap_info[3] =
		IEEE80211_EHT_PHY_CAP3_NG_16_SU_FEEDBACK |
		IEEE80211_EHT_PHY_CAP3_NG_16_MU_FEEDBACK |
		IEEE80211_EHT_PHY_CAP3_CODEBOOK_4_2_SU_FDBK |
		IEEE80211_EHT_PHY_CAP3_CODEBOOK_7_5_MU_FDBK |
		IEEE80211_EHT_PHY_CAP3_TRIG_SU_BF_FDBK |
		IEEE80211_EHT_PHY_CAP3_TRIG_MU_BF_PART_BW_FDBK |
		IEEE80211_EHT_PHY_CAP3_TRIG_CQI_FDBK;

	eht_cap_elem->phy_cap_info[4] =
		u8_encode_bits(min_t(int, sts - 1, 2),
			       IEEE80211_EHT_PHY_CAP4_MAX_NC_MASK);

	eht_cap_elem->phy_cap_info[5] =
		IEEE80211_EHT_PHY_CAP5_NON_TRIG_CQI_FEEDBACK |
		u8_encode_bits(IEEE80211_EHT_PHY_CAP5_COMMON_NOMINAL_PKT_PAD_16US,
			       IEEE80211_EHT_PHY_CAP5_COMMON_NOMINAL_PKT_PAD_MASK) |
		u8_encode_bits(u8_get_bits(0x11, GENMASK(1, 0)),
			       IEEE80211_EHT_PHY_CAP5_MAX_NUM_SUPP_EHT_LTF_MASK);

	val = width == NL80211_CHAN_WIDTH_320 ? 0xf :
	      width == NL80211_CHAN_WIDTH_160 ? 0x7 :
	      width == NL80211_CHAN_WIDTH_80 ? 0x3 : 0x1;
	eht_cap_elem->phy_cap_info[6] =
		u8_encode_bits(u8_get_bits(0x11, GENMASK(4, 2)),
			       IEEE80211_EHT_PHY_CAP6_MAX_NUM_SUPP_EHT_LTF_MASK) |
		u8_encode_bits(val, IEEE80211_EHT_PHY_CAP6_MCS15_SUPP_MASK);

	eht_cap_elem->phy_cap_info[7] =
		IEEE80211_EHT_PHY_CAP7_NON_OFDMA_UL_MU_MIMO_80MHZ |
		IEEE80211_EHT_PHY_CAP7_NON_OFDMA_UL_MU_MIMO_160MHZ |
		IEEE80211_EHT_PHY_CAP7_MU_BEAMFORMER_80MHZ |
		IEEE80211_EHT_PHY_CAP7_MU_BEAMFORMER_160MHZ;

	val = u8_encode_bits(nss, IEEE80211_EHT_MCS_NSS_RX) |
	      u8_encode_bits(nss, IEEE80211_EHT_MCS_NSS_TX);

	eht_nss->bw._80.rx_tx_mcs9_max_nss = val;
	eht_nss->bw._80.rx_tx_mcs11_max_nss = val;
	eht_nss->bw._80.rx_tx_mcs13_max_nss = val;
	eht_nss->bw._160.rx_tx_mcs9_max_nss = val;
	eht_nss->bw._160.rx_tx_mcs11_max_nss = val;
	eht_nss->bw._160.rx_tx_mcs13_max_nss = val;
	if (band == NL80211_BAND_6GHZ && is_320mhz_supported(&phy->dev->mt76)) {
		eht_nss->bw._320.rx_tx_mcs9_max_nss = val;
		eht_nss->bw._320.rx_tx_mcs11_max_nss = val;
		eht_nss->bw._320.rx_tx_mcs13_max_nss = val;
	}
}

int mt7925_init_mlo_caps(struct mt792x_phy *phy)
{
	struct wiphy *wiphy = phy->mt76->hw->wiphy;
	static const u8 ext_capa_sta[] = {
		[0] = WLAN_EXT_CAPA1_EXT_CHANNEL_SWITCHING,
		[2] = WLAN_EXT_CAPA3_MULTI_BSSID_SUPPORT,
		[7] = WLAN_EXT_CAPA8_OPMODE_NOTIF,
	};
	static struct wiphy_iftype_ext_capab ext_capab[] = {
		{
			.iftype = NL80211_IFTYPE_STATION,
			.extended_capabilities = ext_capa_sta,
			.extended_capabilities_mask = ext_capa_sta,
			.extended_capabilities_len = sizeof(ext_capa_sta),
		},
	};

	if (!(phy->chip_cap & BIT_ULL(MT792x_CHIP_CAP_MLO_EN)))
		return 0;

	ext_capab[0].eml_capabilities = phy->eml_cap;
	ext_capab[0].mld_capa_and_ops =
		u16_encode_bits(0, IEEE80211_MLD_CAP_OP_MAX_SIMUL_LINKS) |
		u16_encode_bits(IEEE80211_MLD_CAP_OP_TID_TO_LINK_MAP_NEG_SUPP_SAME,
				IEEE80211_MLD_CAP_OP_TID_TO_LINK_MAP_NEG_SUPP);

	wiphy->flags |= WIPHY_FLAG_SUPPORTS_MLO;
	wiphy->iftype_ext_capab = ext_capab;
	wiphy->num_iftype_ext_capab = ARRAY_SIZE(ext_capab);

	return 0;
}

static void
__mt7925_set_stream_he_eht_caps(struct mt792x_phy *phy,
				struct ieee80211_supported_band *sband,
				enum nl80211_band band)
{
	struct ieee80211_sband_iftype_data *data = phy->iftype[band];
	int i, n = 0;

	for (i = 0; i < NUM_NL80211_IFTYPES; i++) {
		switch (i) {
		case NL80211_IFTYPE_STATION:
		case NL80211_IFTYPE_AP:
			break;
		default:
			continue;
		}

		data[n].types_mask = BIT(i);
		mt7925_init_he_caps(phy, band, &data[n], i);
		mt7925_init_eht_caps(phy, band, &data[n]);

		n++;
	}

	_ieee80211_set_sband_iftype_data(sband, data, n);
}

void mt7925_set_stream_he_eht_caps(struct mt792x_phy *phy)
{
	if (phy->mt76->cap.has_2ghz)
		__mt7925_set_stream_he_eht_caps(phy, &phy->mt76->sband_2g.sband,
						NL80211_BAND_2GHZ);

	if (phy->mt76->cap.has_5ghz)
		__mt7925_set_stream_he_eht_caps(phy, &phy->mt76->sband_5g.sband,
						NL80211_BAND_5GHZ);

	if (phy->mt76->cap.has_6ghz)
		__mt7925_set_stream_he_eht_caps(phy, &phy->mt76->sband_6g.sband,
						NL80211_BAND_6GHZ);
}

int __mt7925_start(struct mt792x_phy *phy)
{
	struct mt76_phy *mphy = phy->mt76;
	int err;

	err = mt7925_mcu_set_channel_domain(mphy);
	if (err)
		return err;

	err = mt7925_mcu_set_rts_thresh(phy, 0x92b);
	if (err)
		return err;

	mt792x_mac_reset_counters(phy);
	set_bit(MT76_STATE_RUNNING, &mphy->state);

	ieee80211_queue_delayed_work(mphy->hw, &mphy->mac_work,
				     MT792x_WATCHDOG_TIME);

	if (phy->chip_cap & BIT_ULL(MT792x_CHIP_CAP_WF_RF_PIN_CTRL_EVT_EN))
		wiphy_rfkill_start_polling(mphy->hw->wiphy);

	return 0;
}
EXPORT_SYMBOL_GPL(__mt7925_start);

static int mt7925_start(struct ieee80211_hw *hw)
{
	struct mt792x_phy *phy = mt792x_hw_phy(hw);
	int err;

	mt792x_mutex_acquire(phy->dev);
	INIT_LIST_HEAD(&phy->dev->monitor_list);
	phy->dev->monitor_vifs = 0;
	err = __mt7925_start(phy);
	mt792x_mutex_release(phy->dev);

	return err;
}

static void mt7925_mac_link_bss_unwind(struct mt792x_dev *dev,
				       struct mt792x_bss_conf *mconf,
				       struct mt792x_link_sta *mlink)
{
	rcu_assign_pointer(dev->mt76.wcid[mlink->wcid.idx], NULL);
	mt76_wcid_cleanup(&dev->mt76, &mlink->wcid);
	dev->mt76.vif_mask &= ~BIT_ULL(mconf->mt76.idx);
	mconf->vif->phy->omac_mask &= ~BIT_ULL(mconf->mt76.omac_idx);
	mt7925_p2p_bmc_remove(dev, mconf);
}

static int mt7925_mac_link_bss_add(struct mt792x_dev *dev,
				   struct ieee80211_bss_conf *link_conf,
				   struct mt792x_link_sta *mlink,
				   bool share_omac, u8 link_idx)
{
	struct mt792x_bss_conf *mconf = mt792x_link_conf_to_mconf(link_conf);
	struct ieee80211_vif *vif = link_conf->vif;
	struct mt792x_vif *mvif = mconf->vif;
	struct mt76_txq *mtxq;
	int idx, ret = 0;

	if (vif->type == NL80211_IFTYPE_P2P_DEVICE) {
		mconf->mt76.idx = MT792x_MAX_INTERFACES;
	} else {
		mconf->mt76.idx = __ffs64(~dev->mt76.vif_mask);

		if (mconf->mt76.idx >= MT792x_MAX_INTERFACES) {
			ret = -ENOSPC;
			goto out;
		}
	}

	/* Links share the primary OMAC except in 3-link hybrid mode. */
	if (share_omac)
		mconf->mt76.omac_idx = mvif->bss_conf.mt76.idx;
	else
		mconf->mt76.omac_idx = mconf->mt76.idx;
	/* The hybrid-MLO TX OM remap index is derived per BSS_INFO from the
	 * current valid_links in mt7925_mcu_bss_mld_tlv(), not here: the deflink
	 * is added before the MLD exists.
	 */
	WRITE_ONCE(mconf->om_remap_idx, MT792x_OM_REMAP_IDX_NONE);
	mconf->mt76.band_idx = MT792x_BAND_AUTO;

	mconf->absent = false;

	if (is_mt7927(&dev->mt76)) {
		struct ieee80211_channel *chan;

		if (link_conf->chanreq.oper.chan)
			chan = link_conf->chanreq.oper.chan;
		else
			chan = mvif->phy->mt76->chandef.chan;

		mconf->mt76.band_idx = mt7927_band_idx(chan->band);
	}

	mconf->mt76.wmm_idx = ieee80211_vif_is_mld(vif) ?
			      0 : mconf->mt76.idx % MT76_CONNAC_MAX_WMM_SETS;
	/* Per-MLD 0-based link index for the firmware, independent of the
	 * device-wide BSS index (mt76.idx).
	 */
	mconf->mt76.link_idx = ieee80211_vif_is_mld(vif) ? link_idx : 0;

	if (mvif->phy->mt76->chandef.chan &&
	    mvif->phy->mt76->chandef.chan->band != NL80211_BAND_2GHZ)
		mconf->mt76.basic_rates_idx = MT792x_BASIC_RATES_TBL + 4;
	else
		mconf->mt76.basic_rates_idx = MT792x_BASIC_RATES_TBL;

	if (vif->p2p || vif->type == NL80211_IFTYPE_P2P_DEVICE) {
		ret = mt7925_p2p_bmc_add(dev, mconf);
		if (ret)
			goto out;
	}

	dev->mt76.vif_mask |= BIT_ULL(mconf->mt76.idx);
	mvif->phy->omac_mask |= BIT_ULL(mconf->mt76.omac_idx);

	idx = MT792x_WTBL_RESERVED - mconf->mt76.idx;

	mlink->wcid.idx = idx;
	mlink->wcid.tx_info |= MT_WCID_TX_INFO_SET;
	mt76_wcid_init(&mlink->wcid, 0);
	mt76_wcid_rx_group_pn_set(&mlink->wcid, vif, &mconf->mt76.rx_group_pn);

	mt7925_mac_wtbl_update(dev, idx,
			       MT_WTBL_UPDATE_ADM_COUNT_CLEAR);

	ewma_rssi_init(&mconf->rssi);

	rcu_assign_pointer(dev->mt76.wcid[idx], &mlink->wcid);

	ret = mt792x_mcu_set_dev_active(dev, link_conf, mconf,
					&mlink->wcid, true);
	if (ret) {
		if (mconf != &mvif->bss_conf)
			mt7925_mac_link_bss_unwind(dev, mconf, mlink);
		goto out;
	}

	if (mlink != &mvif->sta.deflink)
		goto out;

	if (vif->txq) {
		mtxq = (struct mt76_txq *)vif->txq->drv_priv;
		mtxq->wcid = idx;
	}

	/* A NAN vif has no vif->txq; its SDFs are queued on vif->txq_mgmt,
	 * whose wcid was never set and defaults to 0 (WTBL 0 has no unicast
	 * rate), so unicast follow-ups go unacknowledged. Point txq_mgmt at
	 * the same interface WTBL as the beacon path so SDFs continue to use
	 * txq_mgmt but with a properly initialised wcid.
	 */
	if (vif->txq_mgmt) {
		mtxq = (struct mt76_txq *)vif->txq_mgmt->drv_priv;
		mtxq->wcid = idx;
	}

out:
	return ret;
}

static void
mt7925_vif_set_beacon_filter(struct mt792x_dev *dev, struct ieee80211_vif *vif,
			     bool enable)
{
	struct ieee80211_hw *hw = mt76_hw(dev);

	if (mt7925_mcu_set_beacon_filter(dev, vif, enable) < 0)
		return;

	if (enable) {
		vif->driver_flags |= IEEE80211_VIF_BEACON_FILTER;
		ieee80211_hw_set(hw, CONNECTION_MONITOR);
	} else {
		vif->driver_flags &= ~IEEE80211_VIF_BEACON_FILTER;
		__clear_bit(IEEE80211_HW_CONNECTION_MONITOR, hw->flags);
	}
}

static void
mt7925_sniffer_interface_iter(void *priv, u8 *mac, struct ieee80211_vif *vif)
{
	struct mt792x_dev *dev = priv;
	struct mt76_connac_pm *pm = &dev->pm;
	bool monitor = mt792x_monitor_active(dev);

	mt7925_mcu_set_sniffer(dev, vif, monitor);
	pm->enable = pm->enable_user && !monitor;
	pm->ds_enable = pm->ds_enable_user && !monitor;

	mt7925_mcu_set_deep_sleep(dev, pm->ds_enable);

	if (monitor) {
		mt7925_mcu_set_beacon_filter(dev, vif, false);
		return;
	}

	if (vif->cfg.assoc &&
	    (pm->enable || (vif->driver_flags & IEEE80211_VIF_BEACON_FILTER)))
		mt7925_vif_set_beacon_filter(dev, vif, true);
}

static void mt7925_monitor_hdr_trans_update(struct mt792x_dev *dev)
{
	mt76_rmw_field(dev, MT_MDP_DCR0, MT_MDP_DCR0_RX_HDR_TRANS_EN,
		       !mt792x_monitor_active(dev));
}

static int
mt7925_add_interface(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_phy *phy = mt792x_hw_phy(hw);
	int ret = 0;

	mt792x_mutex_acquire(dev);

	mvif->phy = phy;
	mvif->bss_conf.vif = mvif;
	mvif->sta.vif = mvif;
	mvif->deflink_id = IEEE80211_LINK_UNSPECIFIED;
	mvif->mlo_pm_state = MT792x_MLO_LINK_DISASSOC;
	mvif->fw_active_links = U16_MAX;
	mvif->fw_unusable_links = 0;
	/* drv_priv is kept over a hardware restart */
	mvif->valid_links = 0;

	ret = mt7925_mac_link_bss_add(dev, &vif->bss_conf, &mvif->sta.deflink,
				      true, 0);
	if (ret < 0) {
		struct mt76_wcid *wcid = &mvif->sta.deflink.wcid;

		/* mac80211 calls no remove_interface after a failed add */
		if (rcu_access_pointer(dev->mt76.wcid[wcid->idx]) == wcid)
			mt7925_mac_link_bss_unwind(dev, &mvif->bss_conf,
						   &mvif->sta.deflink);
		goto out;
	}

	if (vif->type == NL80211_IFTYPE_MONITOR) {
		dev->monitor_vifs++;
		mvif->sniffer_band = 0xff;
		list_add_tail(&mvif->monitor_list, &dev->monitor_list);
		mt7925_sniffer_interface_iter(dev, NULL, vif);
		mt7925_mcu_config_sniffer(mvif, NULL);
		ieee80211_iterate_active_interfaces_mtx(hw,
							IEEE80211_IFACE_ITER_NORMAL,
							mt7925_sniffer_interface_iter, dev);
		mt7925_monitor_hdr_trans_update(dev);
	}

	vif->driver_flags |= IEEE80211_VIF_BEACON_FILTER;
	if (phy->chip_cap & BIT_ULL(MT792x_CHIP_CAP_RSSI_NOTIFY_EVT_EN))
		vif->driver_flags |= IEEE80211_VIF_SUPPORTS_CQM_RSSI;

	INIT_WORK(&mvif->csa_work, mt7925_csa_work);
	timer_setup(&mvif->csa_timer, mt792x_csa_timer, 0);

	if (vif->type == NL80211_IFTYPE_NAN)
		dev->nan_vif = vif;

out:
	mt792x_mutex_release(dev);

	return ret;
}

void mt7925_monitor_rearm(struct mt792x_dev *dev)
{
	struct mt792x_vif *mvif;

	lockdep_assert_held(&dev->mt76.mutex);

	list_for_each_entry(mvif, &dev->monitor_list, monitor_list) {
		struct ieee80211_vif *vif;

		vif = container_of((void *)mvif, struct ieee80211_vif, drv_priv);
		mt7925_mcu_set_sniffer(dev, vif, true);
		mt7925_mcu_config_sniffer(mvif, mvif->bss_conf.mt76.ctx);
	}

	if (!list_empty(&dev->monitor_list))
		mt7925_monitor_hdr_trans_update(dev);
}

static void mt7927_monitor_band_stop(struct mt792x_dev *dev, u8 band_idx)
{
	struct mt792x_vif *mvif;

	list_for_each_entry(mvif, &dev->monitor_list, monitor_list)
		if (mvif->sniffer_band == band_idx)
			return;

	mt7925_mcu_set_band_sniffer(dev, band_idx, false);
}

void mt7927_monitor_band_set(struct mt792x_dev *dev, struct mt792x_vif *mvif,
			     u8 band_idx)
{
	u8 old_band = mvif->sniffer_band;

	lockdep_assert_held(&dev->mt76.mutex);

	mvif->sniffer_band = band_idx;
	if (old_band != band_idx && old_band != 0xff)
		mt7927_monitor_band_stop(dev, old_band);
}

static void
mt7925_remove_interface(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_bss_conf *mconf;

	mt792x_mutex_acquire(dev);

	if (dev->nan_vif == vif)
		dev->nan_vif = NULL;

	/* A suspend without WoWLAN removes the interface without stop_nan */
	if (vif->type == NL80211_IFTYPE_NAN)
		mt7925_nan_dw_wcid_release(dev, vif);

	mconf = mt792x_link_conf_to_mconf(&vif->bss_conf);
	mt792x_mac_link_bss_remove(dev, mconf, &mvif->sta.deflink);
	mt7925_p2p_bmc_remove(dev, mconf);

	if (vif->type != NL80211_IFTYPE_MONITOR) {
		mt7925_monitor_rearm(dev);
	} else {
		list_del(&mvif->monitor_list);
		if (is_mt7927(&dev->mt76))
			mt7927_monitor_band_set(dev, mvif, 0xff);
		if (!--dev->monitor_vifs) {
			mt7925_sniffer_interface_iter(dev, NULL, vif);
			ieee80211_iterate_active_interfaces_mtx(hw,
								IEEE80211_IFACE_ITER_NORMAL,
								mt7925_sniffer_interface_iter,
								dev);
			mt7925_monitor_hdr_trans_update(dev);
		}
	}

	mt792x_mutex_release(dev);
}

static void mt7925_roc_iter(void *priv, u8 *mac,
			    struct ieee80211_vif *vif)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	u64 *bss_mask = priv;

	*bss_mask |= BIT_ULL(mvif->bss_conf.mt76.idx);
}

static void mt7925_roc_abort_all(struct mt792x_phy *phy, u8 token, u8 bss_idx)
{
	u64 bss_mask = BIT_ULL(bss_idx);

	ieee80211_iterate_active_interfaces_atomic(phy->mt76->hw,
						   IEEE80211_IFACE_ITER_RESUME_ALL,
						   mt7925_roc_iter, &bss_mask);

	while (bss_mask) {
		bss_idx = __ffs64(bss_mask);
		bss_mask &= ~BIT_ULL(bss_idx);
		mt7925_mcu_abort_roc(phy, bss_idx, token);
	}
}

static bool mt7925_roc_clear(struct mt792x_phy *phy, bool *report)
{
	bool active;

	spin_lock_bh(&phy->roc_lock);
	active = test_and_clear_bit(MT76_STATE_ROC, &phy->mt76->state);
	if (report)
		*report = phy->roc_expiry_token == phy->roc_token_id;
	phy->roc_expiry_token = -1;
	spin_unlock_bh(&phy->roc_lock);

	return active;
}

static bool mt7925_roc_granted(struct mt792x_phy *phy)
{
	bool granted;

	spin_lock_bh(&phy->roc_lock);
	granted = phy->roc_grant;
	spin_unlock_bh(&phy->roc_lock);

	return granted;
}

static bool mt7925_roc_stop(struct mt792x_phy *phy, bool *report)
{
	if (!mt7925_roc_clear(phy, report))
		return false;

	timer_delete_sync(&phy->roc_timer);

	cancel_work(&phy->roc_work);

	return true;
}

void mt7925_roc_abort_sync(struct mt792x_dev *dev)
{
	struct mt792x_phy *phy = &dev->phy;
	bool report;

	if (!mt7925_roc_stop(phy, &report))
		return;

	mt7925_roc_abort_all(phy, phy->roc_token_id, phy->roc_bss_idx);

	if (report)
		ieee80211_remain_on_channel_expired(phy->mt76->hw);
}
EXPORT_SYMBOL_GPL(mt7925_roc_abort_sync);

static int mt7925_abort_roc(struct mt792x_phy *phy,
			    struct mt792x_bss_conf *mconf, bool cancel)
{
	bool report = false;
	int err = 0;

	mt792x_mutex_acquire(phy->dev);
	if (phy->roc_token_id == mconf->vif->roc_token &&
	    phy->roc_bss_idx == mconf->mt76.idx &&
	    mt7925_roc_stop(phy, cancel ? NULL : &report))
		err = mt7925_mcu_abort_roc(phy, mconf->mt76.idx,
					   phy->roc_token_id);
	mt792x_mutex_release(phy->dev);

	if (report)
		ieee80211_remain_on_channel_expired(phy->mt76->hw);

	return err;
}

/* Callers hold the mutex that mt7925_roc_work() takes, so no cancel_work_sync() */
static void mt7925_roc_stale_reclaim(struct mt792x_phy *phy)
{
	bool expired, notify = false;
	u8 token, bss_idx;

	spin_lock_bh(&phy->roc_lock);
	token = phy->roc_token_id;
	bss_idx = phy->roc_bss_idx;
	expired = test_bit(MT76_STATE_ROC, &phy->mt76->state) &&
		  !timer_pending(&phy->roc_timer);
	if (expired) {
		clear_bit(MT76_STATE_ROC, &phy->mt76->state);
		notify = phy->roc_expiry_token == token;
		phy->roc_expiry_token = -1;
	}
	spin_unlock_bh(&phy->roc_lock);

	if (!expired)
		return;

	timer_delete_sync(&phy->roc_timer);
	cancel_work(&phy->roc_work);

	mt7925_roc_abort_all(phy, token, bss_idx);

	if (notify)
		ieee80211_remain_on_channel_expired(phy->mt76->hw);
}

void mt7925_roc_work(struct work_struct *work)
{
	struct mt792x_phy *phy;
	bool abort = false;
	u8 bss_idx = 0;
	int token;

	phy = (struct mt792x_phy *)container_of(work, struct mt792x_phy,
						roc_work);

	spin_lock_bh(&phy->roc_lock);
	token = phy->roc_expiry_token;
	if (token == phy->roc_token_id &&
	    test_bit(MT76_STATE_ROC, &phy->mt76->state) &&
	    !timer_pending(&phy->roc_timer))
		phy->roc_expiry_token = -1;
	else
		token = -1;
	spin_unlock_bh(&phy->roc_lock);

	/* Before the abort round trip, so that no mgmt_tx joins the dead ROC */
	if (token >= 0)
		ieee80211_remain_on_channel_expired(phy->mt76->hw);

	mt792x_mutex_acquire(phy->dev);
	spin_lock_bh(&phy->roc_lock);
	if (token == phy->roc_token_id &&
	    test_and_clear_bit(MT76_STATE_ROC, &phy->mt76->state)) {
		bss_idx = phy->roc_bss_idx;
		abort = true;
	}
	spin_unlock_bh(&phy->roc_lock);

	if (abort)
		mt7925_roc_abort_all(phy, token, bss_idx);
	else
		mt7925_roc_stale_reclaim(phy);
	mt792x_mutex_release(phy->dev);
}

static int mt7925_set_roc(struct mt792x_phy *phy,
			  struct mt792x_bss_conf *mconf,
			  struct ieee80211_channel *chan,
			  int duration,
			  enum mt7925_roc_req type)
{
	int err;
	u8 token;

	mt7925_roc_stale_reclaim(phy);

	spin_lock_bh(&phy->roc_lock);
	if (test_and_set_bit(MT76_STATE_ROC, &phy->mt76->state)) {
		spin_unlock_bh(&phy->roc_lock);
		return -EBUSY;
	}

	token = ++phy->roc_token_id;
	mconf->vif->roc_token = token;
	phy->roc_bss_idx = mconf->mt76.idx;

	/* plain ROC, see mt7925_set_mlo_roc() */
	phy->roc_is_mlo = false;
	phy->roc_grant = false;
	phy->roc_expiry_token = -1;
	phy->roc_notify = type == MT7925_ROC_REQ_ROC;
	spin_unlock_bh(&phy->roc_lock);

	err = mt7925_mcu_set_roc(phy, mconf, chan, duration, type, token);
	if (err < 0) {
		mt7925_roc_clear(phy, NULL);
		goto out;
	}

	if (!wait_event_timeout(phy->roc_wait,
				mt7925_roc_granted(phy), 4 * HZ)) {
		mt7925_roc_clear(phy, NULL);
		timer_delete_sync(&phy->roc_timer);
		mt7925_mcu_abort_roc(phy, mconf->mt76.idx, phy->roc_token_id);
		err = -ETIMEDOUT;
	}

out:
	return err;
}

static int mt7925_set_mlo_roc(struct mt792x_phy *phy,
			      struct mt792x_bss_conf *mconf,
			      u16 sel_links)
{
	int err;
	u8 token;

	mt7925_roc_abort_sync(phy->dev);

	spin_lock_bh(&phy->roc_lock);
	set_bit(MT76_STATE_ROC, &phy->mt76->state);

	token = ++phy->roc_token_id;
	mconf->vif->roc_token = token;
	phy->roc_bss_idx = mconf->mt76.idx;
	phy->roc_is_mlo = true;
	phy->roc_grant = false;
	phy->roc_expiry_token = -1;
	phy->roc_notify = false;
	spin_unlock_bh(&phy->roc_lock);

	err = mt7925_mcu_set_mlo_roc(phy, mconf, sel_links, 5, token);
	if (err < 0) {
		mt7925_roc_clear(phy, NULL);
		goto out;
	}

	if (!wait_event_timeout(phy->roc_wait,
				mt7925_roc_granted(phy), 4 * HZ)) {
		mt7925_roc_clear(phy, NULL);
		timer_delete_sync(&phy->roc_timer);
		mt7925_mcu_abort_roc(phy, mconf->mt76.idx, phy->roc_token_id);
		err = -ETIMEDOUT;
	}

out:
	return err;
}

static int mt7925_remain_on_channel(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif,
				    struct ieee80211_channel *chan,
				    int duration,
				    enum ieee80211_roc_type type)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_phy *phy = mt792x_hw_phy(hw);
	int err;

	mt792x_mutex_acquire(phy->dev);
	mt792x_mcu_set_dev_active(phy->dev, &vif->bss_conf, &mvif->bss_conf,
				  &mvif->sta.deflink.wcid, true);
	err = mt7925_set_roc(phy, &mvif->bss_conf,
			     chan, duration, MT7925_ROC_REQ_ROC);
	mt792x_mutex_release(phy->dev);

	return err;
}

static int mt7925_cancel_remain_on_channel(struct ieee80211_hw *hw,
					   struct ieee80211_vif *vif)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_phy *phy = mt792x_hw_phy(hw);

	return mt7925_abort_roc(phy, &mvif->bss_conf, true);
}

static int mt7925_set_link_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			       struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			       struct ieee80211_key_conf *key, int link_id,
			       struct mt792x_link_sta *mlink)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_sta *msta = sta ? (struct mt792x_sta *)sta->drv_priv :
				  &mvif->sta;
	struct ieee80211_bss_conf *link_conf;
	int idx = key->keyidx, err = 0;
	struct mt792x_bss_conf *mconf;
	struct mt76_wcid *wcid;
	u8 *wcid_keyidx;

	link_conf = mt792x_vif_to_bss_conf(vif, link_id);
	mconf = mt792x_vif_to_link(mvif, link_id);
	wcid = &mlink->wcid;
	wcid_keyidx = &wcid->hw_key_idx;

	/* fall back to sw encryption for unsupported ciphers */
	switch (key->cipher) {
	case WLAN_CIPHER_SUITE_AES_CMAC:
		key->flags |= IEEE80211_KEY_FLAG_GENERATE_MMIE;
		wcid_keyidx = &wcid->hw_key_idx2;
		break;
	case WLAN_CIPHER_SUITE_WEP40:
	case WLAN_CIPHER_SUITE_WEP104:
		if (!mvif->wep_sta)
			return -EOPNOTSUPP;
		break;
	case WLAN_CIPHER_SUITE_TKIP:
	case WLAN_CIPHER_SUITE_CCMP:
	case WLAN_CIPHER_SUITE_CCMP_256:
	case WLAN_CIPHER_SUITE_GCMP:
	case WLAN_CIPHER_SUITE_GCMP_256:
	case WLAN_CIPHER_SUITE_SMS4:
		break;
	default:
		return -EOPNOTSUPP;
	}

	if (cmd == SET_KEY && !mconf->mt76.cipher) {
		struct mt792x_phy *phy = mt792x_hw_phy(hw);

		mconf->mt76.cipher = mt7925_mcu_get_cipher(key->cipher);
		/* only refresh the SEC (cipher) tag, not the whole BSS_INFO */
		mt7925_mcu_add_bss_sec(phy, link_conf);
	}

	if (cmd == SET_KEY)
		*wcid_keyidx = idx;
	else if (idx == *wcid_keyidx)
		*wcid_keyidx = -1;
	else
		goto out;

	if (!sta)
		mt76_wcid_key_setup(&dev->mt76, wcid,
				    cmd == SET_KEY ? key : NULL);
	else if (cmd == SET_KEY)
		mt76_wcid_key_link_setup(wcid, key);

	err = mt7925_mcu_add_key(&dev->mt76, vif, &mlink->bip,
				 key, MCU_UNI_CMD(STA_REC_UPDATE),
				 &mlink->wcid, cmd, msta);

	/* The BMC index can go to a station later, so always remove the key */
	if (!sta && mconf->bmc_valid && (!err || cmd == DISABLE_KEY)) {
		int bmc_err;

		bmc_err = mt7925_mcu_add_key(&dev->mt76, vif, &mconf->bmc.bip,
					     key, MCU_UNI_CMD(STA_REC_UPDATE),
					     &mconf->bmc.wcid, cmd, msta);
		if (bmc_err && cmd == SET_KEY) {
			mt7925_mcu_add_key(&dev->mt76, vif, &mlink->bip, key,
					   MCU_UNI_CMD(STA_REC_UPDATE),
					   &mlink->wcid, DISABLE_KEY, msta);
			*wcid_keyidx = -1;
			mt76_wcid_key_setup(&dev->mt76, wcid, NULL);
		}

		err = err ?: bmc_err;
	}

	if (err)
		goto out;

	if (key->cipher == WLAN_CIPHER_SUITE_WEP104 ||
	    key->cipher == WLAN_CIPHER_SUITE_WEP40)
		err = mt7925_mcu_add_key(&dev->mt76, vif, &mvif->wep_sta->deflink.bip,
					 key, MCU_WMWA_UNI_CMD(STA_REC_UPDATE),
					 &mvif->wep_sta->deflink.wcid, cmd, msta);
out:
	return err;
}

static int mt7925_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			  struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			  struct ieee80211_key_conf *key)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_sta *msta = sta ? (struct mt792x_sta *)sta->drv_priv :
				  &mvif->sta;
	struct mt792x_link_sta *mlink;
	int err = 0;

	/* Route NAN/NAN_DATA keys.
	 *
	 * mt7925_nan_set_key() owns every key that needs a dedicated WTBL and
	 * returns -EOPNOTSUPP to signal "not mine, use the normal HW path".
	 * Three cases legitimately reach the normal path:
	 *
	 *   NAN     + pairwise  (NM-TK):     set_link_key via NMI peer WTBL
	 *   NAN_DATA + pairwise (ND-TK):     set_link_key via NDI peer WTBL
	 *   NAN     + group     (TX IGTK/BIGTK): set_link_key via NAN iface WTBL
	 *
	 * NAN_DATA TX GTK is the one group key on NAN_DATA that nan_set_key
	 * also declines (-EOPNOTSUPP) because NDC ID is unavailable at set_key
	 * time.  It must NOT reach set_link_key: that function would succeed
	 * and silently install the key on the interface WTBL, causing mac80211
	 * to mark it as HW-offloaded and skip SW crypto.  Return -EOPNOTSUPP
	 * so mac80211 uses SW encryption until TX GTK support is complete.
	 */
	if (vif->type == NL80211_IFTYPE_NAN || vif->type == NL80211_IFTYPE_NAN_DATA) {
		err = mt7925_nan_set_key(hw, cmd, vif, sta, key);
		if (err != -EOPNOTSUPP)
			return err;
		/* Block NAN_DATA group keys from reaching set_link_key. */
		if (vif->type == NL80211_IFTYPE_NAN_DATA &&
		    !(key->flags & IEEE80211_KEY_FLAG_PAIRWISE))
			return -EOPNOTSUPP;
	}

	/* wcid->hw_key_idx2 and the firmware command have room for one BIP
	 * key, which is the IGTK.
	 */
	if (key->keyidx > 5 && vif->type != NL80211_IFTYPE_NAN)
		return -EOPNOTSUPP;

	/* The hardware does not support per-STA RX GTK, fallback
	 * to software mode for these.
	 */
	if ((vif->type == NL80211_IFTYPE_ADHOC ||
	     vif->type == NL80211_IFTYPE_MESH_POINT) &&
	    (key->cipher == WLAN_CIPHER_SUITE_TKIP ||
	     key->cipher == WLAN_CIPHER_SUITE_CCMP) &&
	    !(key->flags & IEEE80211_KEY_FLAG_PAIRWISE))
		return -EOPNOTSUPP;

	mt792x_mutex_acquire(dev);

	/* the links of a station share one RX PN state, seeded before the
	 * key reaches any of them
	 */
	if (sta && cmd == SET_KEY)
		mt76_wcid_key_setup(&dev->mt76, &msta->deflink.wcid, key);

	if (ieee80211_vif_is_mld(vif)) {
		unsigned int link_id;
		unsigned long add;

		add = key->link_id != -1 ? BIT(key->link_id) : msta->valid_links;

		for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS) {
			mlink = mt792x_sta_to_link(msta, link_id);
			err = mt7925_set_link_key(hw, cmd, vif, sta, key, link_id,
						  mlink);
			if (err < 0)
				break;
		}
	} else {
		mlink = mt792x_sta_to_link(msta, vif->bss_conf.link_id);
		err = mt7925_set_link_key(hw, cmd, vif, sta, key,
					  vif->bss_conf.link_id, mlink);
	}

	mt792x_mutex_release(dev);

	return err;
}

static void
mt7925_pm_interface_iter(void *priv, u8 *mac, struct ieee80211_vif *vif)
{
	struct mt792x_dev *dev = priv;
	bool pm_enable;

	mt792x_mutex_acquire(dev);

	pm_enable = dev->pm.enable_user && !mt792x_monitor_active(dev);
	mt7925_vif_set_beacon_filter(dev, vif, pm_enable);

	mt792x_mutex_release(dev);
}

void mt7925_set_runtime_pm(struct mt792x_dev *dev)
{
	struct ieee80211_hw *hw = mt76_hw(dev);
	struct mt76_connac_pm *pm = &dev->pm;
	bool monitor;

	mutex_lock(&dev->mt76.mutex);
	monitor = mt792x_monitor_active(dev);
	pm->enable = pm->enable_user && !monitor;
	mutex_unlock(&dev->mt76.mutex);

	ieee80211_iterate_active_interfaces(hw,
					    IEEE80211_IFACE_ITER_RESUME_ALL,
					    mt7925_pm_interface_iter, dev);

	mt792x_mutex_acquire(dev);
	monitor = mt792x_monitor_active(dev);
	pm->ds_enable = pm->ds_enable_user && !monitor;
	mt7925_mcu_set_deep_sleep(dev, pm->ds_enable);
	mt792x_mutex_release(dev);
}

static int mt7925_config(struct ieee80211_hw *hw, int radio_idx, u32 changed)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	int ret = 0;

	mt792x_mutex_acquire(dev);

	if (changed & IEEE80211_CONF_CHANGE_POWER)
		ret = mt7925_set_tx_sar_pwr(hw, NULL);

	mt792x_mutex_release(dev);

	return ret;
}

static void mt7925_configure_filter(struct ieee80211_hw *hw,
				    unsigned int changed_flags,
				    unsigned int *total_flags,
				    u64 multicast)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_phy *phy = mt792x_hw_phy(hw);
	u32 flags = MT7925_FILTER_ENABLE;

#define MT7925_FILTER(_fif, _type) do {			\
		if (*total_flags & (_fif))		\
			flags |= MT7925_FILTER_##_type;	\
	} while (0)

	MT7925_FILTER(FIF_FCSFAIL, FCSFAIL);
	MT7925_FILTER(FIF_CONTROL, CONTROL);
	MT7925_FILTER(FIF_OTHER_BSS, OTHER_BSS);

	phy->rxfilter = flags;

	mt792x_mutex_acquire(dev);
	mt7925_mcu_set_rxfilter(dev, flags, 0, 0);
	mt792x_mutex_release(dev);

	*total_flags &= (FIF_OTHER_BSS | FIF_FCSFAIL | FIF_CONTROL);
}

static u8
mt7925_get_rates_table(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		       bool beacon, bool mcast)
{
	struct mt76_vif_link *mvif = (struct mt76_vif_link *)vif->drv_priv;
	struct mt76_phy *mphy = hw->priv;
	u16 rate;
	u8 i, idx, ht;

	rate = mt76_connac2_mac_tx_rate_val(mphy, &vif->bss_conf, beacon, mcast);
	ht = FIELD_GET(MT_TX_RATE_MODE, rate) > MT_PHY_TYPE_OFDM;

	if (beacon && ht) {
		struct mt792x_dev *dev = mt792x_hw_dev(hw);

		/* must odd index */
		idx = MT7925_BEACON_RATES_TBL + 2 * (mvif->idx % 20);
		mt7925_mac_set_fixed_rate_table(dev, idx, rate);
		return idx;
	}

	idx = FIELD_GET(MT_TX_RATE_IDX, rate);
	for (i = 0; i < ARRAY_SIZE(mt76_rates); i++)
		if ((mt76_rates[i].hw_value & GENMASK(7, 0)) == idx)
			return MT792x_BASIC_RATES_TBL + i;

	return mvif->basic_rates_idx;
}

static void mt7925_nan_sta_wcids_init(struct mt792x_sta *msta);

static bool
mt7925_sta_link_idx_kept(struct mt792x_sta *msta, struct mt792x_link_sta *mlink)
{
	return mlink == &msta->deflink && msta->deflink_idx_kept;
}

/* Undo the host-side publish of a link wcid. */
static void mt7925_mac_link_sta_free_wcid(struct mt76_dev *mdev,
					  struct mt792x_sta *msta,
					  struct mt792x_link_sta *mlink)
{
	struct mt76_wcid *wcid = &mlink->wcid;

	rcu_assign_pointer(mdev->wcid[wcid->idx], NULL);
	mt76_wcid_cleanup(mdev, wcid);
	if (!mt7925_sta_link_idx_kept(msta, mlink))
		mt76_wcid_mask_clear(mdev->wcid_mask, wcid->idx);
}

/* Allocate and publish the wcid only; no MCU command is sent.
 * Nothing is published when it fails.
 */
static int mt7925_mac_link_sta_alloc(struct mt76_dev *mdev,
				     struct ieee80211_vif *vif,
				     struct ieee80211_link_sta *link_sta,
				     struct mt792x_link_sta *mlink)
{
	struct mt792x_sta *msta = (struct mt792x_sta *)link_sta->sta->drv_priv;
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt76_wcid *wcid = &mlink->wcid;
	int idx;

	if (WARN_ON_ONCE(!mlink))
		return -EINVAL;

	if (mt7925_sta_link_idx_kept(msta, mlink))
		idx = mlink->wcid.idx;
	else
		idx = mt76_wcid_alloc(dev->mt76.wcid_mask, MT792x_WTBL_STA - 1);
	if (idx < 0)
		return -ENOSPC;

	mt76_wcid_init(&mlink->wcid, 0);
	mlink->wcid.sta = 1;
	mlink->wcid.idx = idx;
	mlink->wcid.tx_info |= MT_WCID_TX_INFO_SET;
	mlink->last_txs = jiffies;
	mlink->wcid.link_id = link_sta->link_id;
	mlink->wcid.link_valid = !!link_sta->sta->valid_links;
	mlink->sta = msta;

	if (link_sta->sta->tdls)
		set_bit(MT_WCID_FLAG_TDLS_PEER, &mlink->wcid.flags);

	/* links added later inherit the sta decap offload setting */
	if (msta->decap_offload)
		set_bit(MT_WCID_FLAG_HDR_TRANS, &mlink->wcid.flags);

	ewma_signal_init(&wcid->rssi);
	rcu_assign_pointer(dev->mt76.wcid[wcid->idx], wcid);
	ewma_avg_signal_init(&mlink->avg_ack_signal);
	memset(mlink->airtime_ac, 0,
	       sizeof(msta->deflink.airtime_ac));

	return 0;
}

/* Program BSS_INFO and the STATE_NONE STA_REC of one link. The wcid must
 * already be allocated and published by mt7925_mac_link_sta_alloc().
 * On failure the caller unwinds the published state.
 */
static int mt7925_mac_link_sta_add(struct mt76_dev *mdev,
				   struct ieee80211_vif *vif,
				   struct ieee80211_link_sta *link_sta,
				   struct mt792x_link_sta *mlink)
{
	struct mt792x_sta *msta = (struct mt792x_sta *)link_sta->sta->drv_priv;
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct ieee80211_bss_conf *link_conf;
	u8 link_id = link_sta->link_id;
	struct mt792x_bss_conf *mconf;
	bool pm_woken = false;
	int ret;

	mconf = mt792x_vif_to_link(mvif, link_id);

	ret = mt76_connac_pm_wake(&dev->mphy, &dev->pm);
	if (ret)
		return ret;
	pm_woken = true;

	mt7925_mac_wtbl_update(dev, mlink->wcid.idx,
			       MT_WTBL_UPDATE_ADM_COUNT_CLEAR);

	link_conf = mt792x_vif_to_bss_conf(vif, link_id);

	/* NAN_DATA (NDI) peers skip association - fill link_sta caps
	 * from sband and push BSS_INFO with correct phymode + RLM.
	 */
	if (vif->type == NL80211_IFTYPE_NAN_DATA) {
		struct ieee80211_chanctx_conf *nan_ctx;

		nan_ctx = mt7925_nan_seed_link_sta(dev, link_sta);
		mconf->mt76.ctx = nan_ctx;

		ret = mt7925_mcu_add_bss_info(&dev->phy, nan_ctx,
					      link_conf, link_sta, true);
		if (ret)
			goto out_pm;
	}

	/* should update bss info before STA add */
	if (vif->type == NL80211_IFTYPE_STATION && !link_sta->sta->tdls) {
		struct mt792x_link_sta *mlink_bc;

		mlink_bc = mt792x_sta_to_link(&mvif->sta, mconf->link_id);
		ret = mt7925_mcu_add_bss_info_sta(&dev->phy, mconf->mt76.ctx,
						  link_conf, link_sta,
						  mconf->mt76.bmc_wcid ?: mlink_bc->wcid.idx,
						  mlink->wcid.idx,
						  false);
		if (ret)
			goto out_pm;
	}

	/* Raise this link's STA_REC to STATE_NONE, after its BSS_INFO. */
	ret = mt7925_mcu_sta_update(dev, link_sta, vif, mlink, true,
				    MT76_STA_INFO_STATE_NONE);
	if (ret)
		goto out_pm;

	if (vif->type == NL80211_IFTYPE_NAN || vif->type == NL80211_IFTYPE_NAN_DATA)
		mt7925_nan_sta_wcids_init(msta);

	mt76_connac_power_save_sched(&dev->mphy, &dev->pm);

	return 0;

out_pm:
	if (pm_woken)
		mt76_connac_power_save_sched(&dev->mphy, &dev->pm);
	return ret;
}

/*
 * Host-only unwind for sta_add_links() failures.
 *
 * If add_links fail due to MCU/firmware timeouts; calling the full remove
 * path would send more firmware commands and may hang again. So only rollback
 * host-published state here (msta->link/valid_links, dev->mt76.wcid[idx]) and
 * free mlink objects (RCU-safe). Firmware state is left for reset/recovery.
 */
static void
mt7925_mac_sta_unwind_links_host(struct mt792x_dev *dev,
				 struct ieee80211_sta *sta,
				 unsigned long links)
{
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	unsigned int link_id;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt792x_link_sta *mlink;

		mlink = rcu_replace_pointer(msta->link[link_id], NULL,
					    lockdep_is_held(&dev->mt76.mutex));
		if (!mlink)
			continue;

		msta->valid_links &= ~BIT(link_id);
		if (msta->deflink_id == link_id)
			msta->deflink_id = IEEE80211_LINK_UNSPECIFIED;

		mt7925_mac_link_sta_free_wcid(&dev->mt76, msta, mlink);

		if (mlink != &msta->deflink)
			kfree_rcu(mlink, rcu_head);
	}
}

static int
mt7925_mac_sta_add_links(struct mt792x_dev *dev, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta, unsigned long new_links)
{
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	unsigned long added_links = 0;
	bool upgraded = false;
	unsigned int link_id;
	int err = 0;

	/* Publish every link before sending any STA_REC, so the MLD setup TLV
	 * describes the whole MLD.
	 */
	for_each_set_bit(link_id, &new_links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_link_sta *link_sta;
		struct mt792x_link_sta *mlink;
		bool is_deflink = false;
		bool upgrade = false;

		if (msta->deflink_id == IEEE80211_LINK_UNSPECIFIED) {
			mlink = &msta->deflink;
			is_deflink = true;
		} else if (link_id == msta->deflink_id &&
			   rcu_access_pointer(msta->link[link_id]) ==
			   &msta->deflink) {
			/* Single link to MLD upgrade: re-add the primary with
			 * a new wcid so it binds to the granted band. This runs
			 * from the AUTHORIZE transition before mac80211 sets
			 * WLAN_STA_AUTHORIZED. Unpublish the link and wait for
			 * the TX path before its wcid is set up again.
			 */
			link_sta = mt792x_sta_to_link_sta(vif, sta, link_id);
			if (mt7925_mcu_sta_update(dev, link_sta, vif,
						  &msta->deflink, false,
						  MT76_STA_INFO_STATE_NONE))
				dev_dbg(dev->mt76.dev,
					"failed to tear down the old STA_REC\n");
			rcu_assign_pointer(msta->link[link_id], NULL);
			synchronize_rcu();
			mt76_connac_free_pending_tx_skbs(&dev->pm,
							 &msta->deflink.wcid);
			mt7925_mac_link_sta_free_wcid(&dev->mt76, msta,
						      &msta->deflink);
			mlink = &msta->deflink;
			is_deflink = true;
			upgrade = true;
		} else {
			mlink = kzalloc(sizeof(*mlink), GFP_KERNEL);
			if (!mlink) {
				err = -ENOMEM;
				break;
			}
		}

		mlink->sta = msta;
		mlink->wcid.def_wcid = &msta->deflink.wcid;

		link_sta = mt792x_sta_to_link_sta(vif, sta, link_id);
		err = mt7925_mac_link_sta_alloc(&dev->mt76, vif, link_sta,
						mlink);
		if (err) {
			if (!is_deflink) {
				kfree(mlink);
			} else if (upgrade) {
				/* the upgrade path above already freed the
				 * deflink wcid; drop the link, and hold its old
				 * index again for __mt76_sta_remove()
				 */
				msta->valid_links &= ~BIT(link_id);
				msta->deflink_id = IEEE80211_LINK_UNSPECIFIED;
				mt76_wcid_mask_set(dev->mt76.wcid_mask,
						   msta->deflink.wcid.idx);
				msta->deflink_idx_kept = true;
			}
			break;
		}

		/* The station stays after the upgrade, so __mt76_sta_remove()
		 * frees the new deflink index.
		 */
		if (upgrade) {
			msta->deflink_idx_kept = true;
			upgraded = true;
		}

		rcu_assign_pointer(msta->link[link_id], mlink);
		msta->valid_links |= BIT(link_id);
		if (is_deflink) {
			msta->deflink_id = link_id;
			mt76_sta_txq_wcid_set(sta, mlink->wcid.idx);
		}

		added_links |= BIT(link_id);
	}

	/* Configure the primary link first, it anchors the MLD. */
	if (!err && msta->deflink_id != IEEE80211_LINK_UNSPECIFIED &&
	    (added_links & BIT(msta->deflink_id))) {
		struct mt792x_link_sta *mlink =
			mt792x_sta_to_link(msta, msta->deflink_id);
		struct ieee80211_link_sta *link_sta =
			mt792x_sta_to_link_sta(vif, sta, msta->deflink_id);

		err = mt7925_mac_link_sta_add(&dev->mt76, vif, link_sta, mlink);
	}
	for_each_set_bit(link_id, &added_links,
			 IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_link_sta *link_sta;
		struct mt792x_link_sta *mlink;

		if (err)
			break;
		if (link_id == msta->deflink_id)
			continue;

		mlink = mt792x_sta_to_link(msta, link_id);
		link_sta = mt792x_sta_to_link_sta(vif, sta, link_id);
		err = mt7925_mac_link_sta_add(&dev->mt76, vif, link_sta,
					      mlink);
	}

	/* an upgraded primary stays for the regular station removal */
	if (err && upgraded)
		added_links &= ~BIT(msta->deflink_id);
	if (err && added_links)
		mt7925_mac_sta_unwind_links_host(dev, sta, added_links);

	return err;
}

int mt7925_mac_sta_add(struct mt76_dev *mdev, struct ieee80211_vif *vif,
		       struct ieee80211_sta *sta)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	int err;

	msta->vif = mvif;

	if (vif->type == NL80211_IFTYPE_STATION)
		mvif->wep_sta = msta;

	msta->deflink_idx_kept = false;

	if (ieee80211_vif_is_mld(vif)) {
		msta->deflink_id = IEEE80211_LINK_UNSPECIFIED;

		err = mt7925_mac_sta_add_links(dev, vif, sta, sta->valid_links);
	} else {
		err = mt7925_mac_link_sta_alloc(mdev, vif, &sta->deflink,
						&msta->deflink);
		if (!err) {
			err = mt7925_mac_link_sta_add(mdev, vif, &sta->deflink,
						      &msta->deflink);
			if (err)
				mt7925_mac_link_sta_free_wcid(mdev, msta,
							      &msta->deflink);
		}
	}

	return err;
}
EXPORT_SYMBOL_GPL(mt7925_mac_sta_add);

struct mt7925_set_links_key_iter {
	struct ieee80211_sta *sta;
	unsigned long links;
	int err;
};

/* Install the existing keys on the given links. */
static void
mt7925_set_links_key_iter(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_sta *sta,
			  struct ieee80211_key_conf *key, void *data)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_sta *msta = sta ? (struct mt792x_sta *)sta->drv_priv :
				 &mvif->sta;
	struct mt7925_set_links_key_iter *it = data;
	unsigned long links = key->link_id != -1 ? BIT(key->link_id) : it->links;
	unsigned int link_id;

	if (it->err)
		return;

	/* only the keys of the AP and the group keys */
	if (sta && sta != it->sta)
		return;

	/* one BIP slot, which is the IGTK, see mt7925_set_key() */
	if (key->keyidx > 5 && vif->type != NL80211_IFTYPE_NAN)
		return;

	links &= it->links;

	for_each_set_bit(link_id, &links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt792x_link_sta *mlink = mt792x_sta_to_link(msta, link_id);

		if (!mlink)
			continue;

		it->err = mt7925_set_link_key(hw, SET_KEY, vif, sta, key,
					      link_id, mlink);
		if (it->err)
			return;
	}
}

static void mt7925_mac_link_sta_assoc(struct mt76_dev *mdev,
				      struct ieee80211_vif *vif,
				      struct ieee80211_link_sta *link_sta)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct ieee80211_bss_conf *link_conf;
	struct mt792x_link_sta *mlink;
	struct mt792x_sta *msta;

	mt792x_mutex_acquire(dev);

	msta = (struct mt792x_sta *)link_sta->sta->drv_priv;
	mlink = mt792x_sta_to_link(msta, link_sta->link_id);

	if (ieee80211_vif_is_mld(vif)) {
		link_conf = mt792x_vif_to_bss_conf(vif, msta->deflink_id);
	} else {
		link_conf = mt792x_vif_to_bss_conf(vif, vif->bss_conf.link_id);
	}

	if (vif->type == NL80211_IFTYPE_STATION && !link_sta->sta->tdls) {
		struct mt792x_bss_conf *mconf;

		mconf = mt792x_link_conf_to_mconf(link_conf);
		mt7925_mcu_add_bss_info(&dev->phy, mconf->mt76.ctx,
					link_conf, link_sta, true);
	}

	ewma_avg_signal_init(&mlink->avg_ack_signal);

	if (mt7925_mac_wtbl_update(dev, mlink->wcid.idx,
				   MT_WTBL_UPDATE_ADM_COUNT_CLEAR))
		memset(mlink->airtime_ac, 0, sizeof(mlink->airtime_ac));

	mt7925_mcu_sta_update(dev, link_sta, vif, mlink, true,
			      MT76_STA_INFO_STATE_ASSOC);

	mt792x_mutex_release(dev);
}

/* Re-send each link's BSS_INFO after its STATE_NONE STA_REC, then raise
 * every link to STATE_ASSOC, primary first.
 */
static int mt7925_mac_multi_links_sta_assoc(struct mt76_dev *mdev,
					    struct ieee80211_vif *vif,
					    struct ieee80211_sta *sta,
					    unsigned long new_links)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	unsigned int link_id;
	int err;

	if (vif->type != NL80211_IFTYPE_STATION)
		return 0;

	if (msta->deflink_id != IEEE80211_LINK_UNSPECIFIED &&
	    (new_links & BIT(msta->deflink_id))) {
		struct ieee80211_bss_conf *link_conf =
			mt792x_vif_to_bss_conf(vif, msta->deflink_id);
		struct ieee80211_link_sta *link_sta =
			mt792x_sta_to_link_sta(vif, sta, msta->deflink_id);

		if (link_conf && link_sta) {
			struct mt792x_bss_conf *mconf =
				mt792x_link_conf_to_mconf(link_conf);

			err = mt7925_mcu_add_bss_info(&dev->phy,
						      mconf->mt76.ctx,
						      link_conf, link_sta,
						      true);
			if (err)
				return err;
		}
	}

	for_each_set_bit(link_id, &new_links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_bss_conf *link_conf;
		struct ieee80211_link_sta *link_sta;
		struct mt792x_bss_conf *mconf;

		if (link_id == msta->deflink_id)
			continue;

		link_conf = mt792x_vif_to_bss_conf(vif, link_id);
		link_sta = mt792x_sta_to_link_sta(vif, sta, link_id);
		if (!link_conf || !link_sta)
			continue;
		mconf = mt792x_link_conf_to_mconf(link_conf);

		err = mt7925_mcu_add_bss_info(&dev->phy, mconf->mt76.ctx,
					      link_conf, link_sta, true);
		if (err)
			return err;
	}

	if (msta->deflink_id != IEEE80211_LINK_UNSPECIFIED &&
	    (new_links & BIT(msta->deflink_id))) {
		struct mt792x_link_sta *mlink =
			mt792x_sta_to_link(msta, msta->deflink_id);
		struct ieee80211_link_sta *link_sta =
			mt792x_sta_to_link_sta(vif, sta, msta->deflink_id);

		if (mlink && link_sta) {
			err = mt7925_mcu_sta_update(dev, link_sta, vif,
						    mlink, true,
						    MT76_STA_INFO_STATE_ASSOC);
			if (err)
				return err;
		}
	}

	for_each_set_bit(link_id, &new_links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_link_sta *link_sta;
		struct mt792x_link_sta *mlink;

		if (link_id == msta->deflink_id)
			continue;

		mlink = mt792x_sta_to_link(msta, link_id);
		link_sta = mt792x_sta_to_link_sta(vif, sta, link_id);
		if (!mlink || !link_sta)
			continue;

		err = mt7925_mcu_sta_update(dev, link_sta, vif, mlink, true,
					    MT76_STA_INFO_STATE_ASSOC);
		if (err)
			return err;
	}

	return 0;
}

/* Mark per-peer NAN group key WTBLs as unallocated at station add time.
 * Pairs with mt7925_nan_peer_wcids_free() at station remove time.
 */
static void mt7925_nan_sta_wcids_init(struct mt792x_sta *msta)
{
	msta->nan_rx_gtk_wcid.idx = MT792x_WCID_IDX_UNSET;
	msta->nan_rx_igtk_wcid.idx = MT792x_WCID_IDX_UNSET;
}

/* Free a lazily-allocated per-peer NAN group key WTBL and reset its sentinel. */
static void mt7925_nan_wcid_free(struct mt76_dev *mdev, struct mt76_wcid *wcid)
{
	u16 idx = wcid->idx;

	rcu_assign_pointer(mdev->wcid[idx], NULL);
	mt76_wcid_cleanup(mdev, wcid);
	mt76_wcid_mask_clear(mdev->wcid_mask, idx);
	wcid->idx = MT792x_WCID_IDX_UNSET;
}

/* Release any lazily-allocated per-peer NAN group key WTBLs for a departing
 * station.  Called from mt7925_mac_link_sta_remove() after the primary WTBL
 * is already freed, so the NAN-specific cleanup is clearly separated from the
 * generic STA teardown path.
 */
static void mt7925_nan_peer_wcids_free(struct mt76_dev *mdev,
				       struct ieee80211_vif *vif,
				       struct ieee80211_sta *sta)
{
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;

	if (vif->type == NL80211_IFTYPE_NAN_DATA &&
	    msta->nan_rx_gtk_wcid.idx != MT792x_WCID_IDX_UNSET)
		mt7925_nan_wcid_free(mdev, &msta->nan_rx_gtk_wcid);

	if (msta->nan_rx_igtk_wcid.idx != MT792x_WCID_IDX_UNSET)
		mt7925_nan_wcid_free(mdev, &msta->nan_rx_igtk_wcid);
}

static void mt7925_mac_link_sta_remove(struct mt76_dev *mdev,
				       struct ieee80211_vif *vif,
				       struct ieee80211_link_sta *link_sta,
				       struct mt792x_link_sta *mlink)
{
	struct mt792x_sta *msta = (struct mt792x_sta *)link_sta->sta->drv_priv;
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt76_wcid *wcid = &mlink->wcid;
	struct ieee80211_bss_conf *link_conf;
	u8 link_id = link_sta->link_id;

	mt7925_roc_abort_sync(dev);

	mt76_connac_free_pending_tx_skbs(&dev->pm, wcid);
	mt76_connac_pm_wake(&dev->mphy, &dev->pm);

	mt7925_mcu_sta_update(dev, link_sta, vif, mlink, false,
			      MT76_STA_INFO_STATE_NONE);
	mt7925_mac_wtbl_update(dev, mlink->wcid.idx,
			       MT_WTBL_UPDATE_ADM_COUNT_CLEAR);

	link_conf = mt792x_vif_to_bss_conf(vif, link_id);

	if (vif->type == NL80211_IFTYPE_STATION && !link_sta->sta->tdls) {
		struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
		struct mt792x_bss_conf *mconf;

		mconf = mt792x_link_conf_to_mconf(link_conf);

		/* reset to auto band so the deactivate drops the band binding;
		 * mt7927 keeps a fixed band
		 */
		if (!is_mt7927(&dev->mt76))
			mconf->mt76.band_idx = MT792x_BAND_AUTO;
		/* back to the legacy WMM index, MLO uses 0 */
		mconf->mt76.wmm_idx = mconf->mt76.idx %
				      MT76_CONNAC_MAX_WMM_SETS;

		if (ieee80211_vif_is_mld(vif)) {
			/* Sub-links are removed. The primary link is kept for
			 * reconnect but deactivated in firmware.
			 */
			if (mconf != &mvif->bss_conf) {
				mt792x_mac_link_bss_remove(dev, mconf, mlink);
			} else {
				mt792x_mcu_set_dev_active(dev, link_conf, mconf,
							  &mlink->wcid, false);
			}
		} else {
			/* deactivate DEV and BSS, re-activated on the next connect */
			mt7925_mcu_add_bss_info(&dev->phy, mconf->mt76.ctx, link_conf,
						link_sta, false);
			mt792x_mcu_set_dev_active(dev, link_conf, mconf,
						  &mlink->wcid, false);
		}
	}

	spin_lock_bh(&mdev->sta_poll_lock);
	if (!list_empty(&mlink->wcid.poll_list))
		list_del_init(&mlink->wcid.poll_list);
	spin_unlock_bh(&mdev->sta_poll_lock);

	/* __mt76_sta_remove() frees the index of the embedded wcid */
	if (mlink == &msta->deflink)
		msta->deflink_idx_kept = true;
	mt7925_mac_link_sta_free_wcid(mdev, msta, mlink);

	if (vif->type == NL80211_IFTYPE_NAN || vif->type == NL80211_IFTYPE_NAN_DATA)
		mt7925_nan_peer_wcids_free(mdev, vif, link_sta->sta);

	mt76_connac_power_save_sched(&dev->mphy, &dev->pm);
}

static int
mt7925_mac_sta_remove_links(struct mt792x_dev *dev, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta, unsigned long old_links)
{
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt76_dev *mdev = &dev->mt76;
	unsigned int link_id;

	/* clean up bss before starec */
	for_each_set_bit(link_id, &old_links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_link_sta *link_sta;
		struct ieee80211_bss_conf *link_conf;
		struct mt792x_bss_conf *mconf;
		struct mt792x_link_sta *mlink;

		/* AP, NAN, and NAN_DATA BSSes host multiple peer STAs; removing
		 * one peer must not deactivate the shared BSS. For NAN, doing
		 * so would kill the sync BSS and the firmware would drop all
		 * subsequent host-originated NAN management frames. For
		 * NAN_DATA, it would tear down all other NDPs sharing the same
		 * NDI.
		 */
		if (vif->type == NL80211_IFTYPE_AP ||
		    vif->type == NL80211_IFTYPE_NAN ||
		    vif->type == NL80211_IFTYPE_NAN_DATA)
			break;

		if (vif->type == NL80211_IFTYPE_STATION && sta->tdls)
			continue;

		link_sta = mt792x_sta_to_link_sta(vif, sta, link_id);
		if (!link_sta)
			continue;

		mlink = mt792x_sta_to_link(msta, link_id);
		if (!mlink)
			continue;

		link_conf = mt792x_vif_to_bss_conf(vif, link_id);
		if (!link_conf)
			continue;

		mconf = mt792x_link_conf_to_mconf(link_conf);

		/* reset to auto band before the disconnect command; mt7927
		 * keeps a fixed band
		 */
		if (!is_mt7927(&dev->mt76))
			mconf->mt76.band_idx = MT792x_BAND_AUTO;

		mt7925_mcu_add_bss_info(&dev->phy, mconf->mt76.ctx, link_conf,
					link_sta, false);
	}

	for_each_set_bit(link_id, &old_links, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct ieee80211_link_sta *link_sta;
		struct mt792x_link_sta *mlink;

		link_sta = mt792x_sta_to_link_sta(vif, sta, link_id);

		mlink = rcu_replace_pointer(msta->link[link_id], NULL,
					    lockdep_is_held(&mdev->mutex));
		if (!mlink)
			continue;

		msta->valid_links &= ~BIT(link_id);

		if (link_sta) {
			mt7925_mac_link_sta_remove(&dev->mt76, vif, link_sta,
						   mlink);
		} else {
			struct mt792x_bss_conf *mconf;

			/* The AP removed the link while mac80211 had it
			 * inactive, so it has no link_sta anymore. Reset the
			 * band like mt7925_mac_link_sta_remove(), so that the
			 * DEV deactivation in mt7925_change_vif_links() finds
			 * the entry of the activation, and send the STA_REC
			 * removal. __mt76_sta_remove() frees the index of the
			 * embedded wcid.
			 */
			mconf = mt76_dereference(mvif->link_conf[link_id],
						 mdev);
			if (mconf) {
				if (!is_mt7927(mdev))
					mconf->mt76.band_idx = MT792x_BAND_AUTO;
				mconf->mt76.wmm_idx = mconf->mt76.idx %
						      MT76_CONNAC_MAX_WMM_SETS;
			}
			mt7925_mcu_sta_update(dev, NULL, vif, mlink, false,
					      MT76_STA_INFO_STATE_NONE);
			if (mlink == &msta->deflink)
				msta->deflink_idx_kept = true;
			mt7925_mac_link_sta_free_wcid(mdev, msta, mlink);
		}
		mlink->sta = NULL;

		if (mlink != &msta->deflink)
			kfree_rcu(mlink, rcu_head);

		if (msta->deflink_id == link_id)
			msta->deflink_id = IEEE80211_LINK_UNSPECIFIED;
	}

	return 0;
}

/* Bring up all selected links at once: one MLO ROC for the whole set,
 * then add every link on its granted band. Keys were installed when only
 * the primary link existed, so re-install them on all links afterwards.
 */
static void
mt7925_mac_set_links(struct mt76_dev *mdev, struct ieee80211_vif *vif,
		     struct ieee80211_sta *sta)
{
	struct mt792x_bss_conf *mconfs[IEEE80211_MLD_MAX_NUM_LINKS] = {}, *mconf;
	struct mt792x_link_sta *mlinks[IEEE80211_MLD_MAX_NUM_LINKS] = {}, *mlink;
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_bss_conf *pri_mconf = &mvif->bss_conf;
	struct mt7925_set_links_key_iter key_it = { };
	unsigned long sel_links, add, bss_done = 0;
	u8 order[IEEE80211_MLD_MAX_NUM_LINKS];
	struct ieee80211_bss_conf *link_conf;
	unsigned long valid, used_idx = 0;
	unsigned int link_id, i;
	int nadd = 0, err;
	u8 max_links;
	u8 link_idx;
	bool hybrid;

	max_links = MT7925_MLO_MAX_LINKS;
	if (dev->phy.chip_cap & BIT_ULL(MT792x_CHIP_CAP_MLO_HYBRID_EN))
		max_links = MT7925_MLO_MAX_HYBRID_LINKS;
	sel_links = mt76_select_links(vif, max_links);
	hybrid = mt7925_mlo_is_3_links_hybrid(&dev->phy, sel_links);

	if (!ieee80211_vif_is_mld(vif) || hweight16(sel_links) < 2)
		return;

	/* the links are set up once, on the first authorization */
	if (mvif->valid_links != BIT(mvif->deflink_id))
		return;

	add = sel_links & ~mvif->valid_links;

	mt792x_mutex_acquire(dev);

	/* allocate and publish the added sub-links' bss_conf / link_sta */
	for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS) {
		mconf = kzalloc_obj(*mconf);
		mlink = kzalloc_obj(*mlink);
		if (!mconf || !mlink) {
			kfree(mconf);
			kfree(mlink);
			err = -ENOMEM;
			goto free;
		}

		mconfs[link_id] = mconf;
		mlinks[link_id] = mlink;
		mconf->link_id = link_id;
		mconf->vif = mvif;
		mlink->wcid.link_id = link_id;
		mlink->wcid.link_valid = !!vif->valid_links;
		mlink->wcid.def_wcid = &mvif->sta.deflink.wcid;
	}

	/* Keep bands the firmware does not allow as the third link off the
	 * last slot, which the firmware uses for a virtual link.
	 */
	for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS)
		order[nadd++] = link_id;

	if (hybrid && nadd >= 2) {
		link_conf = mt792x_vif_to_bss_conf(vif, order[nadd - 1]);
		if (link_conf && link_conf->chanreq.oper.chan) {
			enum nl80211_band b = link_conf->chanreq.oper.chan->band;
			u8 lim = dev->phy.mlo_third_link_band_limit;
			bool limited;

			limited = (b == NL80211_BAND_5GHZ &&
				   (lim & MT792x_THIRD_LINK_LIMIT_5G)) ||
				  (b == NL80211_BAND_2GHZ &&
				   (lim & MT792x_THIRD_LINK_LIMIT_2G));
			if (limited)
				swap(order[nadd - 1], order[nadd - 2]);
		}
	}

	/* firmware link indexes taken by the links set up earlier */
	valid = mvif->valid_links;
	for_each_set_bit(link_id, &valid, IEEE80211_MLD_MAX_NUM_LINKS) {
		mconf = mt76_dereference(mvif->link_conf[link_id], &dev->mt76);
		if (mconf)
			used_idx |= BIT(mconf->mt76.link_idx);
	}

	for (i = 0; i < nadd; i++) {
		link_id = order[i];
		mconf = mconfs[link_id];
		mlink = mlinks[link_id];
		link_conf = mt792x_vif_to_bss_conf(vif, link_id);

		rcu_assign_pointer(mvif->link_conf[link_id], mconf);
		rcu_assign_pointer(mvif->sta.link[link_id], mlink);

		link_idx = ffz(used_idx);
		used_idx |= BIT(link_idx);

		err = mt7925_mac_link_bss_add(dev, link_conf, mlink, !hybrid,
					      link_idx);
		if (err < 0)
			goto free_bss;

		bss_done |= BIT(link_id);
	}

	/* roc_iter looks up links via valid_links, publish before the ROC */
	mvif->valid_links |= add;

	/* one channel request covering all links */
	err = mt7925_set_mlo_roc(&dev->phy, pri_mconf, sel_links);
	if (err < 0)
		goto free_bss;

	err = mt7925_mac_sta_add_links(dev, vif, sta, sel_links);
	if (err < 0)
		goto free_roc;

	/* Re-send BSS_INFO after the STA_REC so firmware binds own_mld_id on
	 * every link, then raise every link to STATE_ASSOC.
	 */
	err = mt7925_mac_multi_links_sta_assoc(mdev, vif, sta, sel_links);
	if (err < 0)
		goto free_roc;

	/* Keys were installed when only the primary link existed; install
	 * them on all links.
	 */
	key_it.sta = sta;
	key_it.links = sel_links;
	ieee80211_iter_keys(mdev->hw, vif, mt7925_set_links_key_iter, &key_it);
	if (key_it.err)
		dev_err(dev->mt76.dev, "failed to set the MLO link keys: %d\n",
			key_it.err);

	if (vif->driver_flags & IEEE80211_VIF_BEACON_FILTER) {
		for_each_set_bit(link_id, &sel_links, IEEE80211_MLD_MAX_NUM_LINKS) {
			link_conf = mt792x_vif_to_bss_conf(vif, link_id);
			mt7925_mcu_uni_bss_bcnft(dev, link_conf, true);
		}
	}

	mt792x_mutex_release(dev);

	return;

free_roc:
	mt7925_roc_abort_sync(dev);
	/* roll back the added sta links that mt7925_mac_sta_add_links()
	 * published. The primary link's STA_REC was reset to STATE_NONE during
	 * the upgrade and cannot be restored here, so drop the connection
	 * instead of leaving it half torn down.
	 */
	mt7925_mac_sta_remove_links(dev, vif, sta, add);
	ieee80211_connection_loss(vif);
free_bss:
	for_each_set_bit(link_id, &bss_done, IEEE80211_MLD_MAX_NUM_LINKS)
		mt792x_mac_link_bss_remove(dev, mconfs[link_id],
					   mlinks[link_id]);
free:
	for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS) {
		rcu_assign_pointer(mvif->link_conf[link_id], NULL);
		rcu_assign_pointer(mvif->sta.link[link_id], NULL);
	}

	/* wait for the readers before freeing the links */
	synchronize_rcu();

	for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS) {
		kfree(mconfs[link_id]);
		kfree(mlinks[link_id]);
	}

	mvif->valid_links &= ~add;

	mt792x_mutex_release(dev);

	dev_err(dev->mt76.dev, "failed to set up the MLO links: %d\n", err);
}

int mt7925_mac_sta_event(struct mt76_dev *mdev, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta, enum mt76_sta_event ev)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct ieee80211_link_sta *link_sta = &sta->deflink;

	if (mvif->roc_join_held && !sta->tdls &&
	    (ev == MT76_STA_EVENT_AUTHORIZE || ev == MT76_STA_EVENT_DISASSOC)) {
		mvif->roc_join_held = false;
		mt7925_abort_roc(mvif->phy, &mvif->bss_conf, false);
	}

	switch (ev) {
	case MT76_STA_EVENT_ASSOC:
		if (ieee80211_vif_is_mld(vif)) {
			struct mt792x_sta *msta =
				(struct mt792x_sta *)sta->drv_priv;

			link_sta = mt792x_sta_to_link_sta(vif, sta,
							  msta->deflink_id);
		}
		mt7925_mac_link_sta_assoc(mdev, vif, link_sta);
		break;
	case MT76_STA_EVENT_AUTHORIZE:
		if (vif->type == NL80211_IFTYPE_NAN_DATA) {
			int ret;

			mt792x_mutex_acquire(dev);
			ret = mt792x_nan_map_sta_rec(mdev, vif, sta);
			mt792x_mutex_release(dev);

			return ret;
		}

		if (ieee80211_vif_is_mld(vif) &&
		    vif->type == NL80211_IFTYPE_STATION && !sta->tdls)
			mt7925_mac_set_links(mdev, vif, sta);
		break;
	default:
		break;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mt7925_mac_sta_event);

void mt7925_mac_sta_remove(struct mt76_dev *mdev, struct ieee80211_vif *vif,
			   struct ieee80211_sta *sta)
{
	struct mt792x_dev *dev = container_of(mdev, struct mt792x_dev, mt76);
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;

	/* Release NAN peer record before tearing down the STA. */
	if (vif->type == NL80211_IFTYPE_NAN ||
	    vif->type == NL80211_IFTYPE_NAN_DATA) {
		int ret = mt792x_nan_set_peer_rec(mdev, sta);

		if (ret)
			dev_err(mdev->dev,
				"NAN: failed to deactivate peer record: %d\n",
				ret);
	}

	/* Release NDP context ID for NAN_DATA sta. */
	if (vif->type == NL80211_IFTYPE_NAN_DATA) {
		struct ieee80211_sta *nmi_sta;

		rcu_read_lock();
		nmi_sta = rcu_dereference(sta->nmi);
		if (nmi_sta) {
			struct mt792x_sta *nmi_msta =
				(struct mt792x_sta *)nmi_sta->drv_priv;

			if (msta->nan_sched.ndp_ctx_assigned) {
				clear_bit(msta->nan_sched.ndp_ctx_id,
					  &nmi_msta->nan_sched.ndp_ctx_bitmap);
				msta->nan_sched.ndp_ctx_assigned = false;
			}
		}
		rcu_read_unlock();
	}

	if (ieee80211_vif_is_mld(vif))
		mt7925_mac_sta_remove_links(dev, vif, sta, msta->valid_links);
	else
		mt7925_mac_link_sta_remove(mdev, vif, &sta->deflink,
					   &msta->deflink);

	if (vif->type == NL80211_IFTYPE_STATION) {
		mvif->wep_sta = NULL;
		mvif->roc_join_held = false;
		ewma_rssi_init(&mvif->bss_conf.rssi);
	}

	mvif->mlo_pm_state = MT792x_MLO_LINK_DISASSOC;
	mvif->fw_active_links = U16_MAX;
	mvif->fw_unusable_links = 0;
}
EXPORT_SYMBOL_GPL(mt7925_mac_sta_remove);

static int mt7925_set_rts_threshold(struct ieee80211_hw *hw, int radio_idx,
				    u32 val)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);

	mt792x_mutex_acquire(dev);
	mt7925_mcu_set_rts_thresh(&dev->phy, val);
	mt792x_mutex_release(dev);

	return 0;
}

static int
mt7925_ampdu_action(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		    struct ieee80211_ampdu_params *params)
{
	enum ieee80211_ampdu_mlme_action action = params->action;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct ieee80211_sta *sta = params->sta;
	struct ieee80211_txq *txq = sta->txq[params->tid];
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	u16 tid = params->tid;
	u16 ssn = params->ssn;
	struct mt76_txq *mtxq;
	int ret = 0;

	if (!txq)
		return -EINVAL;

	mtxq = (struct mt76_txq *)txq->drv_priv;

	mt792x_mutex_acquire(dev);
	switch (action) {
	case IEEE80211_AMPDU_RX_START:
		mt76_rx_aggr_start(&dev->mt76, &msta->deflink.wcid, tid, ssn,
				   params->buf_size);
		mt7925_mcu_uni_rx_ba(dev, params, vif, true);
		break;
	case IEEE80211_AMPDU_RX_STOP:
		mt76_rx_aggr_stop(&dev->mt76, &msta->deflink.wcid, tid);
		mt7925_mcu_uni_rx_ba(dev, params, vif, false);
		break;
	case IEEE80211_AMPDU_TX_OPERATIONAL:
		mtxq->aggr = true;
		mtxq->send_bar = false;
		mt7925_mcu_uni_tx_ba(dev, params, vif, true);
		break;
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		mtxq->aggr = false;
		clear_bit(tid, &msta->deflink.wcid.ampdu_state);
		mt7925_mcu_uni_tx_ba(dev, params, vif, false);
		break;
	case IEEE80211_AMPDU_TX_START:
		set_bit(tid, &msta->deflink.wcid.ampdu_state);
		ret = IEEE80211_AMPDU_TX_START_IMMEDIATE;
		break;
	case IEEE80211_AMPDU_TX_STOP_CONT:
		mtxq->aggr = false;
		clear_bit(tid, &msta->deflink.wcid.ampdu_state);
		mt7925_mcu_uni_tx_ba(dev, params, vif, false);
		ieee80211_stop_tx_ba_cb_irqsafe(vif, sta->addr, tid);
		break;
	}
	mt792x_mutex_release(dev);

	return ret;
}

static void
mt7925_mlo_pm_iter(void *priv, u8 *mac, struct ieee80211_vif *vif)
{
	struct mt792x_dev *dev = priv;
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct ieee80211_bss_conf *bss_conf;
	unsigned long valid;
	int i;

	mt792x_mutex_acquire(dev);

	if (mvif->mlo_pm_state != MT792x_MLO_CHANGED_PS)
		goto out;

	valid = ieee80211_vif_is_mld(vif) ? mvif->valid_links : BIT(0);
	for_each_set_bit(i, &valid, IEEE80211_MLD_MAX_NUM_LINKS) {
		bss_conf = mt792x_vif_to_bss_conf(vif, i);
		if (!bss_conf)
			continue;

		mt7925_mcu_uni_bss_ps(dev, bss_conf);
	}
out:
	mt792x_mutex_release(dev);
}

void mt7925_mlo_pm_work(struct work_struct *work)
{
	struct mt792x_dev *dev = container_of(work, struct mt792x_dev,
					      mlo_pm_work.work);
	struct ieee80211_hw *hw = mt76_hw(dev);

	ieee80211_iterate_active_interfaces(hw,
					    IEEE80211_IFACE_ITER_RESUME_ALL,
					    mt7925_mlo_pm_iter, dev);
}

void mt7925_scan_work(struct work_struct *work)
{
	struct mt792x_phy *phy;
	struct mt792x_dev *dev;
	struct mt76_connac_pm *pm;

	phy = (struct mt792x_phy *)container_of(work, struct mt792x_phy,
						scan_work.work);

	dev = phy->dev;
	pm = &dev->pm;

	if (pm->suspended)
		return;

	while (true) {
		struct sk_buff *skb;
		struct tlv *tlv;
		u32 tlv_len;

		spin_lock_bh(&phy->dev->mt76.lock);
		skb = __skb_dequeue(&phy->scan_event_list);
		spin_unlock_bh(&phy->dev->mt76.lock);

		if (!skb)
			break;

		skb_pull(skb, sizeof(struct mt7925_mcu_rxd) + 4);
		tlv = (struct tlv *)skb->data;
		tlv_len = skb->len;

		mt7925_for_each_tlv(tlv, tlv_len) {
			struct mt7925_mcu_scan_chinfo_event *evt;

			switch (le16_to_cpu(tlv->tag)) {
			case UNI_EVENT_SCAN_DONE_BASIC:
				if (test_and_clear_bit(MT76_HW_SCANNING, &phy->mt76->state)) {
					struct cfg80211_scan_info info = {
						.aborted = false,
					};
					ieee80211_scan_completed(phy->mt76->hw, &info);
					mt792x_mutex_acquire(dev);
					mt7925_monitor_rearm(dev);
					mt792x_mutex_release(dev);
				}
				break;
			case UNI_EVENT_SCAN_DONE_CHNLINFO:
				if (le16_to_cpu(tlv->len) < sizeof(*tlv) + sizeof(*evt))
					break;

				evt = (struct mt7925_mcu_scan_chinfo_event *)tlv->data;

				mt7925_regd_change(phy, evt->alpha2);

				break;
			case UNI_EVENT_SCAN_DONE_NLO:
				ieee80211_sched_scan_results(phy->mt76->hw);
				break;
			default:
				break;
			}
		}

		dev_kfree_skb(skb);
	}
}

/* A sched scan runs on the DEV, which a disconnected station keeps
 * deactivated. Drop the DEV again once the scan stops, unless the vif
 * still uses it.
 */
void mt7925_sched_scan_dev_release(struct mt792x_dev *dev,
				   struct ieee80211_vif *vif)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;

	if (vif->type != NL80211_IFTYPE_STATION || vif->cfg.assoc ||
	    mvif->bss_conf.mt76.ctx ||
	    test_bit(MT76_HW_SCANNING, &dev->mphy.state) ||
	    test_bit(MT76_STATE_ROC, &dev->mphy.state))
		return;

	mt792x_mcu_set_dev_active(dev, &vif->bss_conf, &mvif->bss_conf,
				  &mvif->sta.deflink.wcid, false);
}

static int
mt7925_hw_scan(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
	       struct ieee80211_scan_request *req)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt76_phy *mphy = hw->priv;
	int err;

	mt792x_mutex_acquire(dev);
	mt792x_mcu_set_dev_active(dev, &vif->bss_conf, &mvif->bss_conf,
				  &mvif->sta.deflink.wcid, true);
	err = mt7925_mcu_hw_scan(mphy, vif, req);
	mt792x_mutex_release(dev);

	return err;
}

static void
mt7925_cancel_hw_scan(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt76_phy *mphy = hw->priv;

	mt792x_mutex_acquire(dev);
	mt7925_mcu_cancel_hw_scan(mphy, vif);
	mt7925_monitor_rearm(dev);
	mt792x_mutex_release(dev);
}

static int
mt7925_start_sched_scan(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			struct cfg80211_sched_scan_request *req,
			struct ieee80211_scan_ies *ies)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt76_phy *mphy = hw->priv;
	int err;

	mt792x_mutex_acquire(dev);

	mt792x_mcu_set_dev_active(dev, &vif->bss_conf, &mvif->bss_conf,
				  &mvif->sta.deflink.wcid, true);

	err = mt7925_mcu_sched_scan_req(mphy, vif, req, ies);
	if (err < 0)
		goto out;

	err = mt7925_mcu_sched_scan_enable(mphy, vif, true);
out:
	if (err < 0)
		mt7925_sched_scan_dev_release(dev, vif);
	mt792x_mutex_release(dev);

	return err;
}

static int
mt7925_stop_sched_scan(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt76_phy *mphy = hw->priv;
	int err;

	mt792x_mutex_acquire(dev);
	err = mt7925_mcu_sched_scan_enable(mphy, vif, false);
	mt7925_sched_scan_dev_release(dev, vif);
	mt792x_mutex_release(dev);

	return err;
}

static int
mt7925_set_antenna(struct ieee80211_hw *hw, int radio_idx,
		   u32 tx_ant, u32 rx_ant)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_phy *phy = mt792x_hw_phy(hw);
	int max_nss = hweight8(hw->wiphy->available_antennas_tx);

	if (!tx_ant || tx_ant != rx_ant || ffs(tx_ant) > max_nss)
		return -EINVAL;

	if ((BIT(hweight8(tx_ant)) - 1) != tx_ant)
		tx_ant = BIT(ffs(tx_ant) - 1) - 1;

	mt792x_mutex_acquire(dev);

	phy->mt76->antenna_mask = tx_ant;
	phy->mt76->chainmask = tx_ant;

	mt76_set_stream_caps(phy->mt76, true);
	mt7925_set_stream_he_eht_caps(phy);

	/* TODO: update bmc_wtbl spe_idx when antenna changes */
	mt792x_mutex_release(dev);

	return 0;
}

#ifdef CONFIG_PM
static int mt7925_suspend(struct ieee80211_hw *hw,
			  struct cfg80211_wowlan *wowlan)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_phy *phy = mt792x_hw_phy(hw);

	cancel_delayed_work_sync(&phy->scan_work);
	cancel_delayed_work_sync(&phy->mt76->mac_work);

	cancel_delayed_work_sync(&dev->pm.ps_work);
	cancel_delayed_work_sync(&dev->mlo_pm_work);
	mt76_connac_free_pending_tx_skbs(&dev->pm, NULL);

	mt792x_mutex_acquire(dev);

	clear_bit(MT76_STATE_RUNNING, &phy->mt76->state);
	ieee80211_iterate_active_interfaces_mtx(hw,
						IEEE80211_IFACE_ITER_RESUME_ALL,
						mt7925_mcu_set_suspend_iter,
						&dev->mphy);

	mt792x_mutex_release(dev);

	return 0;
}

static int mt7925_resume(struct ieee80211_hw *hw)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_phy *phy = mt792x_hw_phy(hw);

	mt792x_mutex_acquire(dev);

	set_bit(MT76_STATE_RUNNING, &phy->mt76->state);
	ieee80211_iterate_active_interfaces_mtx(hw,
						IEEE80211_IFACE_ITER_RESUME_ALL,
						mt792x_rx_group_pn_reset_iter,
						NULL);
	ieee80211_iterate_active_interfaces_mtx(hw,
						IEEE80211_IFACE_ITER_RESUME_ALL,
						mt7925_mcu_set_suspend_iter,
						&dev->mphy);

	ieee80211_queue_delayed_work(hw, &phy->mt76->mac_work,
				     MT792x_WATCHDOG_TIME);

	mt792x_mutex_release(dev);

	return 0;
}

static void mt7925_set_rekey_data(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct cfg80211_gtk_rekey_data *data)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);

	mt792x_mutex_acquire(dev);
	mt76_connac_mcu_update_gtk_rekey(hw, vif, data);
	mvif->gtk_rekey_offload = true;
	mt792x_mutex_release(dev);
}
#endif /* CONFIG_PM */

static void mt7925_sta_set_decap_offload(struct ieee80211_hw *hw,
					 struct ieee80211_vif *vif,
					 struct ieee80211_sta *sta,
					 bool enabled)
{
	struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	unsigned long valid;
	u8 i;

	if (!msta->vif)
		return;

	mt792x_mutex_acquire(dev);

	/* remember the setting, links added later inherit it */
	msta->decap_offload = enabled;

	/* only the links of the sta carry the flag */
	valid = ieee80211_vif_is_mld(vif) ? msta->valid_links : BIT(0);

	for_each_set_bit(i, &valid, IEEE80211_MLD_MAX_NUM_LINKS) {
		struct mt792x_bss_conf *mconf;
		struct mt792x_link_sta *mlink;

		mconf = mt792x_vif_to_link(mvif, i);
		mlink = mt792x_sta_to_link(msta, i);

		if (!mlink)
			continue;

		if (enabled)
			set_bit(MT_WCID_FLAG_HDR_TRANS, &mlink->wcid.flags);
		else
			clear_bit(MT_WCID_FLAG_HDR_TRANS, &mlink->wcid.flags);

		if (!mlink->wcid.sta)
			continue;

		mt7925_mcu_wtbl_update_hdr_trans(dev, vif, mconf, mlink);
	}

	mt792x_mutex_release(dev);
}

#if IS_ENABLED(CONFIG_IPV6)
static void __mt7925_ipv6_addr_change(struct ieee80211_hw *hw,
				      struct ieee80211_bss_conf *link_conf,
				      struct inet6_dev *idev)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)link_conf->vif->drv_priv;
	struct mt792x_bss_conf *mconf =
		mt792x_vif_to_link_rcu(mvif, link_conf->link_id);
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct inet6_ifaddr *ifa;
	struct sk_buff *skb;
	u8 idx = 0;

	struct {
		struct {
			u8 bss_idx;
			u8 pad[3];
		} __packed hdr;
		struct mt7925_arpns_tlv arpns;
		struct in6_addr ns_addrs[IEEE80211_BSS_ARP_ADDR_LIST_LEN];
	} req_hdr = {
		.hdr = {
			.bss_idx = mconf->mt76.idx,
		},
		.arpns = {
			.tag = cpu_to_le16(UNI_OFFLOAD_OFFLOAD_ND),
			.len = cpu_to_le16(sizeof(req_hdr) - 4),
			.enable = true,
		},
	};

	read_lock_bh(&idev->lock);
	list_for_each_entry(ifa, &idev->addr_list, if_list) {
		if (ifa->flags & IFA_F_TENTATIVE)
			continue;
		req_hdr.ns_addrs[idx] = ifa->addr;
		if (++idx >= IEEE80211_BSS_ARP_ADDR_LIST_LEN)
			break;
	}
	read_unlock_bh(&idev->lock);

	if (!idx)
		return;

	req_hdr.arpns.ips_num = idx;

	skb = __mt76_mcu_msg_alloc(&dev->mt76, NULL, sizeof(req_hdr),
				   0, GFP_ATOMIC);
	if (!skb)
		return;

	skb_put_data(skb, &req_hdr, sizeof(req_hdr));

	skb_queue_tail(&dev->ipv6_ns_list, skb);

	ieee80211_queue_work(dev->mt76.hw, &dev->ipv6_ns_work);
}

static void mt7925_ipv6_addr_change(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif,
				    struct inet6_dev *idev)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	unsigned long valid = ieee80211_vif_is_mld(vif) ?
			      mvif->valid_links : BIT(0);
	struct ieee80211_bss_conf *bss_conf;
	int i;

	if (!mvif->phy)
		return;

	for_each_set_bit(i, &valid, IEEE80211_MLD_MAX_NUM_LINKS) {
		bss_conf = rcu_dereference(vif->link_conf[i]);
		if (!bss_conf)
			continue;

		__mt7925_ipv6_addr_change(hw, bss_conf, idev);
	}
}

#endif

int mt7925_set_tx_sar_pwr(struct ieee80211_hw *hw,
			  const struct cfg80211_sar_specs *sar)
{
	struct mt76_phy *mphy = hw->priv;

	if (sar) {
		int err = mt76_init_sar_power(hw, sar);

		if (err)
			return err;
	}
	mt792x_init_acpi_sar_power(mt792x_hw_phy(hw), !sar);

	return mt7925_mcu_set_rate_txpower(mphy);
}

static int mt7925_set_sar_specs(struct ieee80211_hw *hw,
				const struct cfg80211_sar_specs *sar)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	int err;

	mt792x_mutex_acquire(dev);
	err = mt7925_mcu_set_clc(dev, dev->mt76.alpha2,
			 dev->country_ie_env);
	if (err < 0)
		goto out;

	err = mt7925_set_tx_sar_pwr(hw, sar);

out:
	mt792x_mutex_release(dev);
	return err;
}

static void
mt7925_channel_switch_beacon(struct ieee80211_hw *hw,
			     struct ieee80211_vif *vif,
			     struct cfg80211_chan_def *chandef)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);

	mt792x_mutex_acquire(dev);
	mt7925_mcu_uni_add_beacon_offload(dev, hw, vif, true);
	mt792x_mutex_release(dev);
}

static int
mt7925_conf_tx(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
	       unsigned int link_id, u16 queue,
	       const struct ieee80211_tx_queue_params *params)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	static const u8 mq_to_aci[] = {
		    [IEEE80211_AC_VO] = 3,
		    [IEEE80211_AC_VI] = 2,
		    [IEEE80211_AC_BE] = 0,
		    [IEEE80211_AC_BK] = 1,
	};
	struct mt792x_bss_conf *mconf;

	mutex_lock(&dev->mt76.mutex);
	mconf = mt792x_vif_to_link(mvif, link_id);
	/* firmware uses access class index */
	mconf->queue_params[mq_to_aci[queue]] = *params;
	mutex_unlock(&dev->mt76.mutex);

	return 0;
}

static int
mt7925_start_ap(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
		struct ieee80211_bss_conf *link_conf)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_bss_conf *mconf;
	bool roc_taken = false;
	u32 hold_time;
	int err;

	mt792x_mutex_acquire(dev);

	mconf = mt792x_link_conf_to_mconf(link_conf);

	/* Unlike JOIN, GO_START_BSS allows CNM to create a new channel context */
	if (mconf->mt76.ctx) {
		hold_time = vif->p2p ? MT7925_P2P_CHNL_HOLD_TIME_MS :
				       MT7925_SAP_CHNL_HOLD_TIME_MS;

		err = mt7925_set_roc(mvif->phy, mconf, mconf->mt76.ctx->def.chan,
				     hold_time, MT7925_ROC_REQ_GO_START_BSS);

		if (err < 0 && err != -EBUSY && err != -ETIMEDOUT)
			err = mt7925_set_roc(mvif->phy, mconf,
					     mconf->mt76.ctx->def.chan,
					     hold_time, MT7925_ROC_REQ_JOIN);

		if (!err)
			roc_taken = true;
		else if (!is_mt7927(&dev->mt76))
			mconf->mt76.band_idx = MT792x_BAND_AUTO;
	}

	err = mt7925_mcu_add_bss_info(&dev->phy, mconf->mt76.ctx,
				      link_conf, NULL, true);
	if (err)
		goto out;

	err = mt7925_mcu_set_bss_pm(dev, link_conf, true);
	if (err)
		goto out;

	err = mt7925_mcu_sta_update(dev, NULL, vif,
				    &mvif->sta.deflink, true,
				    MT76_STA_INFO_STATE_NONE);
out:
	mt792x_mutex_release(dev);

	/* The FW asserts if the host never aborts a granted request */
	if (roc_taken)
		mt7925_abort_roc(mvif->phy, mconf, false);

	return err;
}

static void
mt7925_stop_ap(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
	       struct ieee80211_bss_conf *link_conf)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	int err;

	mt792x_mutex_acquire(dev);

	mt792x_link_conf_to_mconf(link_conf)->absent = false;

	err = mt7925_mcu_set_bss_pm(dev, link_conf, false);
	if (err)
		goto out;

	mt7925_mcu_add_bss_info(&dev->phy, mvif->bss_conf.mt76.ctx, link_conf,
				NULL, false);

out:
	mt792x_mutex_release(dev);
}

static int
mt7925_add_chanctx(struct ieee80211_hw *hw,
		   struct ieee80211_chanctx_conf *ctx)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);

	mutex_lock(&dev->mt76.mutex);
	dev->new_ctx = ctx;
	mutex_unlock(&dev->mt76.mutex);

	return 0;
}

static void
mt7925_remove_chanctx(struct ieee80211_hw *hw,
		      struct ieee80211_chanctx_conf *ctx)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);

	mutex_lock(&dev->mt76.mutex);
	if (dev->new_ctx == ctx)
		dev->new_ctx = NULL;
	mutex_unlock(&dev->mt76.mutex);
}

static void
mt7925_link_change_chanctx(struct ieee80211_vif *vif,
			   struct mt792x_bss_conf *mconf,
			   struct ieee80211_chanctx_conf *ctx, u32 changed)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct ieee80211_bss_conf *link_conf;

	if (!mconf || mconf->mt76.ctx != ctx)
		return;

	if (vif->type == NL80211_IFTYPE_MONITOR) {
		mt7925_mcu_set_sniffer(mvif->phy->dev, vif, true);
		mt7925_mcu_config_sniffer(mvif, ctx);
		mt7925_monitor_hdr_trans_update(mvif->phy->dev);
	} else {
		link_conf = mt792x_vif_to_bss_conf(vif, mconf->link_id);
		if (mt7925_p2p_chanctx_bss_programmed(vif, link_conf))
			mt7925_mcu_set_chctx(mvif->phy->mt76, &mconf->mt76,
					     link_conf, ctx);

		if (changed & IEEE80211_CHANCTX_CHANGE_PUNCTURING)
			mt7925_mcu_set_eht_pp(mvif->phy->mt76, &mconf->mt76,
					      link_conf, ctx);
	}
	mt76_phy_chandef_set(mvif->phy->mt76, &ctx->def);
}

static void
mt7925_change_chanctx(struct ieee80211_hw *hw,
		      struct ieee80211_chanctx_conf *ctx,
		      u32 changed)
{
	struct mt792x_phy *phy = mt792x_hw_phy(hw);
	struct ieee80211_vif *vif;

	mt792x_mutex_acquire(phy->dev);
	for_each_active_interface(vif, hw) {
		struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
		unsigned long valid = mvif->valid_links;
		u8 i;

		if (!ieee80211_vif_is_mld(vif)) {
			mt7925_link_change_chanctx(vif, &mvif->bss_conf, ctx,
						   changed);
			continue;
		}

		for_each_set_bit(i, &valid, IEEE80211_MLD_MAX_NUM_LINKS)
			mt7925_link_change_chanctx(vif,
						   mt792x_vif_to_link(mvif, i),
						   ctx, changed);
	}
	mt792x_mutex_release(phy->dev);
}

static void mt7925_mgd_prepare_tx(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_prep_tx_info *info)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_bss_conf *mconf;
	u16 duration = info->duration ? info->duration :
		       jiffies_to_msecs(HZ);

	if (info->was_assoc)
		return;

	if (!info->duration && vif->p2p)
		duration = MT7925_P2P_GC_JOIN_CH_REQ_INTERVAL_MS;

	mt792x_mutex_acquire(dev);

	mconf = mt792x_vif_to_link(mvif, info->link_id);

	/* an inactive MLO link may have no chanctx */
	if (mconf->mt76.ctx)
		mt7925_set_roc(mvif->phy, mconf, mconf->mt76.ctx->def.chan,
			       duration, MT7925_ROC_REQ_JOIN);

	mt792x_mutex_release(dev);
}

static void mt7925_mgd_complete_tx(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif,
				   struct ieee80211_prep_tx_info *info)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_bss_conf *mconf;

	if (info->was_assoc)
		return;

	/* Keep the join ROC until the station is authorized, so that it
	 * covers the 4-way handshake. mt7925_mac_sta_event() releases it.
	 * On MLD it is released here, mt7925_mac_set_links() requests the
	 * MLO ROC at authorization.
	 */
	if (vif->type == NL80211_IFTYPE_STATION && !ieee80211_vif_is_mld(vif) &&
	    info->success &&
	    (info->subtype == IEEE80211_STYPE_ASSOC_REQ ||
	     info->subtype == IEEE80211_STYPE_REASSOC_REQ)) {
		mvif->roc_join_held = true;
		return;
	}

	/* abort on the link the ROC was started on; mt792x_vif_to_link needs
	 * the mt76 mutex, drop it before mt7925_abort_roc re-takes it
	 */
	mt792x_mutex_acquire(dev);
	mconf = mt792x_vif_to_link(mvif, info->link_id);
	mt792x_mutex_release(dev);

	mt7925_abort_roc(mvif->phy, mconf, false);
}

static void mt7925_vif_cfg_changed(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif,
				   u64 changed)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	unsigned long valid = ieee80211_vif_is_mld(vif) ?
				      mvif->valid_links : BIT(0);
	struct ieee80211_bss_conf *bss_conf;
	int i;

	mt792x_mutex_acquire(dev);

	if (changed & BSS_CHANGED_ASSOC) {
		mt7925_mcu_sta_update(dev, NULL, vif,
				      &mvif->sta.deflink, true,
				      MT76_STA_INFO_STATE_ASSOC);
		mt7925_mcu_set_beacon_filter(dev, vif, vif->cfg.assoc);
		if (!vif->cfg.assoc)
			mt792x_rx_group_pn_forget(vif);

		if (ieee80211_vif_is_mld(vif))
			mvif->mlo_pm_state = MT792x_MLO_LINK_ASSOC;

		/* PERF_IND is supported on MT7928 only within this family */
		if (is_mt7928(&dev->mt76))
			mt792x_perf_ind_update(dev, vif, MT792x_PERF_IND_TIME);
	}

	if (changed & BSS_CHANGED_ARP_FILTER) {
		for_each_set_bit(i, &valid, IEEE80211_MLD_MAX_NUM_LINKS) {
			bss_conf = mt792x_vif_to_bss_conf(vif, i);
			if (!bss_conf)
				continue;
			mt7925_mcu_update_arp_filter(&dev->mt76, bss_conf);
		}
	}

	if (changed & BSS_CHANGED_PS) {
		if (hweight16(mvif->valid_links) < 2) {
			/* legacy */
			bss_conf = &vif->bss_conf;
			mt7925_mcu_uni_bss_ps(dev, bss_conf);
		} else {
			if (mvif->mlo_pm_state == MT792x_MLO_LINK_ASSOC) {
				mvif->mlo_pm_state = MT792x_MLO_CHANGED_PS_PENDING;
			} else if (mvif->mlo_pm_state == MT792x_MLO_CHANGED_PS) {
				for_each_set_bit(i, &valid, IEEE80211_MLD_MAX_NUM_LINKS) {
					bss_conf = mt792x_vif_to_bss_conf(vif, i);
					if (!bss_conf)
						continue;
					mt7925_mcu_uni_bss_ps(dev, bss_conf);
				}
			}
		}
	}

	mt792x_mutex_release(dev);

	if (vif->type == NL80211_IFTYPE_NAN &&
	    changed & BSS_CHANGED_NAN_LOCAL_SCHED) {
		mt7925_nan_local_sched_changed(dev, vif);
	}
}

static void mt7925_link_info_changed(struct ieee80211_hw *hw,
				     struct ieee80211_vif *vif,
				     struct ieee80211_bss_conf *info,
				     u64 changed)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_phy *phy = mt792x_hw_phy(hw);
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_bss_conf *mconf;

	mt792x_mutex_acquire(dev);

	mconf = mt792x_vif_to_link(mvif, info->link_id);

	if (changed & BSS_CHANGED_ERP_SLOT) {
		int slottime = info->use_short_slot ? 9 : 20;

		if (slottime != phy->slottime) {
			phy->slottime = slottime;
			mt7925_mcu_set_timing(phy, info);
		}
	}

	if (changed & BSS_CHANGED_MCAST_RATE)
		mconf->mt76.mcast_rates_idx =
				mt7925_get_rates_table(hw, vif, false, true);

	if (changed & BSS_CHANGED_BASIC_RATES)
		mconf->mt76.basic_rates_idx =
				mt7925_get_rates_table(hw, vif, false, false);

	if (changed & (BSS_CHANGED_BEACON |
		       BSS_CHANGED_BEACON_ENABLED)) {
		mconf->mt76.beacon_rates_idx =
				mt7925_get_rates_table(hw, vif, true, false);

		mt7925_mcu_uni_add_beacon_offload(dev, hw, vif,
						  info->enable_beacon);
	}

	/* ensure that enable txcmd_mode after bss_info */
	if (changed & (BSS_CHANGED_QOS | BSS_CHANGED_BEACON_ENABLED))
		mt7925_mcu_set_tx(dev, info);

	if (mvif->mlo_pm_state == MT792x_MLO_CHANGED_PS_PENDING) {
		/* Indicate the secondary setup done */
		mt7925_mcu_uni_bss_bcnft(dev, info, true);

		ieee80211_queue_delayed_work(hw, &dev->mlo_pm_work, 5 * HZ);
		mvif->mlo_pm_state = MT792x_MLO_CHANGED_PS;
	}

	if (changed & BSS_CHANGED_CQM)
		mt7925_mcu_set_rssimonitor(dev, vif);

	mt792x_mutex_release(dev);
}

static void
mt7925_vif_link_remove(struct mt792x_dev *dev, struct mt792x_vif *mvif,
		       unsigned int link_id, struct ieee80211_bss_conf *link_conf,
		       struct mt792x_bss_conf *mconf,
		       struct mt792x_link_sta *mlink, bool bss_remove)
{
	rcu_assign_pointer(mvif->link_conf[link_id], NULL);
	rcu_assign_pointer(mvif->sta.link[link_id], NULL);

	if (bss_remove)
		__mt792x_mac_link_bss_remove(dev, link_conf, mconf, mlink);

	if (mconf != &mvif->bss_conf) {
		mt7925_p2p_bmc_remove(dev, mconf);
		kfree_rcu(mconf, mt76.rcu_head);
	}
	if (mlink != &mvif->sta.deflink)
		kfree_rcu(mlink, rcu_head);
}

static int
mt7925_change_vif_links(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			u16 old_links, u16 new_links,
			struct ieee80211_bss_conf *old[IEEE80211_MLD_MAX_NUM_LINKS])
{
	struct mt792x_bss_conf *mconfs[IEEE80211_MLD_MAX_NUM_LINKS] = {}, *mconf;
	struct mt792x_link_sta *mlinks[IEEE80211_MLD_MAX_NUM_LINKS] = {}, *mlink;
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	unsigned long rem = new_links ? 0 : mvif->valid_links;
	unsigned long add = new_links & ~mvif->valid_links;
	unsigned long keep = mvif->valid_links & ~rem;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	unsigned long added = 0, used_idx = 0;
	struct ieee80211_bss_conf *link_conf;
	unsigned int link_id;
	bool share_omac;
	u8 link_idx;
	int err;

	if (old_links == new_links)
		return 0;

	/* Only links that are not set up yet are added. The links stay,
	 * active or not, until the teardown, which removes all of them as
	 * mac80211 only passes the active ones.
	 *
	 * TODO: ML reconfiguration
	 */
	if (!add && new_links)
		return 0;

	mt792x_mutex_acquire(dev);

	for_each_set_bit(link_id, &rem, IEEE80211_MLD_MAX_NUM_LINKS) {
		mconf = mt76_dereference(mvif->link_conf[link_id], &dev->mt76);
		mlink = mt76_dereference(mvif->sta.link[link_id], &dev->mt76);

		if (!mconf || !mlink)
			continue;

		/* A link removed earlier by ML reconfiguration was kept set
		 * up and has no conf in old[] anymore; use the vif conf.
		 */
		mt7925_vif_link_remove(dev, mvif, link_id,
				       old[link_id] ?: &vif->bss_conf, mconf,
				       mlink, mconf != &mvif->bss_conf);
	}

	for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS) {
		if (!old_links) {
			mvif->deflink_id = link_id;
			mconf = &mvif->bss_conf;
			mlink = &mvif->sta.deflink;
		} else {
			mconf = kzalloc_obj(*mconf);
			mlink = kzalloc_obj(*mlink);
			if (!mconf || !mlink) {
				kfree(mconf);
				kfree(mlink);
				err = -ENOMEM;
				goto free_unpublished;
			}
		}

		mconfs[link_id] = mconf;
		mlinks[link_id] = mlink;
		mconf->link_id = link_id;
		mconf->vif = mvif;
		mlink->wcid.link_id = link_id;
		mlink->wcid.link_valid = !!vif->valid_links;
		mlink->wcid.def_wcid = &mvif->sta.deflink.wcid;
	}

	if (hweight16(mvif->valid_links) == 0)
		mt792x_mac_link_bss_remove(dev, &mvif->bss_conf,
					   &mvif->sta.deflink);

	/* firmware link indexes still taken by the links that stay */
	for_each_set_bit(link_id, &keep, IEEE80211_MLD_MAX_NUM_LINKS) {
		mconf = mt76_dereference(mvif->link_conf[link_id], &dev->mt76);
		if (mconf)
			used_idx |= BIT(mconf->mt76.link_idx);
	}

	share_omac = !mt7925_mlo_is_3_links_hybrid(&dev->phy, keep | add);
	for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS) {
		mconf = mconfs[link_id];
		mlink = mlinks[link_id];
		link_conf = mt792x_vif_to_bss_conf(vif, link_id);

		rcu_assign_pointer(mvif->link_conf[link_id], mconf);
		rcu_assign_pointer(mvif->sta.link[link_id], mlink);

		link_idx = ffz(used_idx);
		used_idx |= BIT(link_idx);

		err = mt7925_mac_link_bss_add(dev, link_conf, mlink,
					      share_omac, link_idx);
		if (err < 0)
			goto free;

		added |= BIT(link_id);
	}

	mvif->valid_links = keep | add;

	/* The normal MLO to legacy switch is handled on the sta_remove path,
	 * which deactivates the DEV and restores the legacy WMM index; the
	 * next connect, scan or off-channel reactivates the DEV with the
	 * legacy address. This only covers a failed connection setup in
	 * ieee80211_prep_connection(), where the links are torn down without
	 * a station removal.
	 */
	if (!new_links) {
		mvif->bss_conf.mt76.omac_idx = mvif->bss_conf.mt76.idx;
		mvif->bss_conf.mt76.wmm_idx = mvif->bss_conf.mt76.idx %
					      MT76_CONNAC_MAX_WMM_SETS;
		mt792x_mcu_set_dev_active(dev, &vif->bss_conf, &mvif->bss_conf,
					  &mvif->sta.deflink.wcid, false);
	}

	mt792x_mutex_release(dev);

	return 0;

free:
	for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS)
		mt7925_vif_link_remove(dev, mvif, link_id,
				       mt792x_vif_to_bss_conf(vif, link_id),
				       mconfs[link_id], mlinks[link_id],
				       added & BIT(link_id));
	goto out;

free_unpublished:
	for_each_set_bit(link_id, &add, IEEE80211_MLD_MAX_NUM_LINKS) {
		kfree(mconfs[link_id]);
		kfree(mlinks[link_id]);
	}
out:
	mt792x_mutex_release(dev);

	return err;
}

static int
mt7925_change_sta_links(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			struct ieee80211_sta *sta, u16 old_links, u16 new_links)
{
	/* No-op: links are set up in one shot by mt7925_mac_set_links() at
	 * AUTHORIZE and torn down by mt7925_mac_sta_remove() on the sta_state
	 * path. Links are not added or removed dynamically here. mac80211
	 * requires the hook to be present.
	 *
	 * TODO: ML reconfiguration
	 */
	return 0;
}

static bool
mt7925_can_activate_links(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  u16 active_links)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;

	if (!ieee80211_vif_is_mld(vif) || !vif->cfg.assoc)
		return true;

	return !(active_links & ~mvif->valid_links);
}

static int mt7925_assign_vif_chanctx(struct ieee80211_hw *hw,
				     struct ieee80211_vif *vif,
				     struct ieee80211_bss_conf *link_conf,
				     struct ieee80211_chanctx_conf *ctx)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_bss_conf *mconf;
	u8 band_idx;

	mt792x_mutex_acquire(dev);

	if (ieee80211_vif_is_mld(vif)) {
		mconf = mt792x_vif_to_link(mvif, link_conf->link_id);
	} else {
		mconf = &mvif->bss_conf;

		/* mt7927 has a fixed band, which the DEV takes on activation */
		if (is_mt7927(&dev->mt76)) {
			band_idx = mt7927_band_idx(ctx->def.chan->band);

			if (vif->type == NL80211_IFTYPE_MONITOR)
				mt7927_monitor_band_set(dev, mvif, band_idx);
			mt792x_mcu_set_dev_active(dev, link_conf, mconf,
						  &mvif->sta.deflink.wcid, false);
			mconf->mt76.band_idx = band_idx;
		}

		mt792x_mcu_set_dev_active(dev, link_conf, mconf,
					  &mvif->sta.deflink.wcid, true);
	}

	mconf->mt76.ctx = ctx;
	mt76_phy_chandef_set(mvif->phy->mt76, &ctx->def);
	if (vif->type == NL80211_IFTYPE_MONITOR) {
		mt7925_mcu_set_sniffer(dev, vif, true);
		mt7925_mcu_config_sniffer(mvif, ctx);
		mt7925_monitor_hdr_trans_update(dev);
	}
	mt792x_mutex_release(dev);

	return 0;
}

static void mt7925_unassign_vif_chanctx(struct ieee80211_hw *hw,
					struct ieee80211_vif *vif,
					struct ieee80211_bss_conf *link_conf,
					struct ieee80211_chanctx_conf *ctx)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_bss_conf *mconf;

	mt792x_mutex_acquire(dev);

	if (ieee80211_vif_is_mld(vif))
		mconf = mt792x_vif_to_link(mvif, link_conf->link_id);
	else
		mconf = &mvif->bss_conf;

	mconf->mt76.ctx = NULL;
	mt792x_mutex_release(dev);

	if (link_conf->csa_active) {
		timer_delete_sync(&mvif->csa_timer);
		cancel_work_sync(&mvif->csa_work);
	}
}

static void mt7925_rfkill_poll(struct ieee80211_hw *hw)
{
	struct mt792x_phy *phy = mt792x_hw_phy(hw);
	int ret;

	mt792x_mutex_acquire(phy->dev);
	ret = mt7925_mcu_wf_rf_pin_ctrl(phy);
	mt792x_mutex_release(phy->dev);

	wiphy_rfkill_set_hw_state(hw->wiphy, ret == 0);
}

static int mt7925_switch_vif_chanctx(struct ieee80211_hw *hw,
				     struct ieee80211_vif_chanctx_switch *vifs,
				     int n_vifs,
				     enum ieee80211_chanctx_switch_mode mode)
{
	return mt7925_assign_vif_chanctx(hw, vifs->vif, vifs->link_conf,
					 vifs->new_ctx);
}

void mt7925_csa_work(struct work_struct *work)
{
	struct ieee80211_chanctx_conf *ctx;
	struct mt792x_vif *mvif;
	struct mt792x_dev *dev;
	struct ieee80211_vif *vif;
	struct ieee80211_bss_conf *link_conf;
	struct mt792x_bss_conf *mconf;
	bool roc_started;
	u8 link_id, roc_rtype;
	int ret = 0;

	mvif = (struct mt792x_vif *)container_of(work, struct mt792x_vif,
						csa_work);
	dev = mvif->phy->dev;
	vif = container_of((void *)mvif, struct ieee80211_vif, drv_priv);

	if (ieee80211_vif_is_mld(vif))
		return;

	link_id = 0;
	mconf = &mvif->bss_conf;
	link_conf = &vif->bss_conf;
	roc_rtype = MT7925_ROC_REQ_JOIN;

	mt792x_mutex_acquire(dev);
	ctx = dev->new_ctx;
	if (!ctx) {
		mt792x_mutex_release(dev);
		return;
	}

	ret = mt7925_set_roc(mvif->phy, mconf, ctx->def.chan, 4000, roc_rtype);
	roc_started = !ret;
	if (!ret)
		ret = mt7925_mcu_set_chctx(mvif->phy->mt76, &mconf->mt76, link_conf,
					   ctx);
	mt792x_mutex_release(dev);

	if (roc_started)
		mt7925_abort_roc(mvif->phy, mconf, false);

	ieee80211_chswitch_done(vif, !ret, link_id);
}

static int mt7925_pre_channel_switch(struct ieee80211_hw *hw,
				     struct ieee80211_vif *vif,
				     struct ieee80211_channel_switch *chsw)
{
	if (ieee80211_vif_is_mld(vif))
		return -EOPNOTSUPP;

	if (vif->type != NL80211_IFTYPE_STATION || !vif->cfg.assoc)
		return -EOPNOTSUPP;

	if (!cfg80211_chandef_usable(hw->wiphy, &chsw->chandef,
				     IEEE80211_CHAN_DISABLED))
		return -EOPNOTSUPP;

	return 0;
}

static void mt7925_channel_switch(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_channel_switch *chsw)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	u16 beacon_interval;

	if (ieee80211_vif_is_mld(vif))
		return;

	beacon_interval = vif->bss_conf.beacon_int;

	mvif->csa_timer.expires = TU_TO_EXP_TIME(beacon_interval * chsw->count);
	add_timer(&mvif->csa_timer);
}

static void mt7925_abort_channel_switch(struct ieee80211_hw *hw,
					struct ieee80211_vif *vif,
					struct ieee80211_bss_conf *link_conf)
{
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;

	timer_delete_sync(&mvif->csa_timer);
	cancel_work_sync(&mvif->csa_work);
}

static void mt7925_channel_switch_rx_beacon(struct ieee80211_hw *hw,
					    struct ieee80211_vif *vif,
					    struct ieee80211_channel_switch *chsw)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
	u16 beacon_interval;

	if (ieee80211_vif_is_mld(vif))
		return;

	if (!dev->new_ctx)
		return;

	beacon_interval = vif->bss_conf.beacon_int;

	if (cfg80211_chandef_identical(&chsw->chandef,
				       &dev->new_ctx->def) &&
				       chsw->count) {
		mod_timer(&mvif->csa_timer,
			  TU_TO_EXP_TIME(beacon_interval * chsw->count));
	}
}

static int mt7925_start_nan(struct ieee80211_hw *hw,
			    struct ieee80211_vif *vif,
			    struct cfg80211_nan_conf *conf)
{
	struct ieee80211_bss_conf *link_conf = &vif->bss_conf;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	struct ieee80211_channel *chan;
	int err = 0;

	mt792x_mutex_acquire(dev);

	chan = conf->band_cfgs[NL80211_BAND_2GHZ].chan;
	if (!chan) {
		err = -EINVAL;
		goto out;
	}

	cfg80211_chandef_create(&link_conf->chanreq.oper, chan,
				NL80211_CHAN_NO_HT);

	err = mt7925_mcu_add_bss_info(&dev->phy, NULL,
				      link_conf, NULL, true);
	if (err < 0)
		goto out;

	err = mt7925_nan_enable(vif, dev, conf);
	if (err) {
		mt7925_mcu_add_bss_info(&dev->phy, NULL, link_conf, NULL, false);
		goto out;
	}

	err = mt7925_nan_update_phy_setting(dev);
	if (err) {
		mt7925_nan_disable(vif, dev);
		mt7925_mcu_add_bss_info(&dev->phy, NULL, link_conf, NULL, false);
	}

out:
	mt792x_mutex_release(dev);

	return err;
}

static int mt7925_stop_nan(struct ieee80211_hw *hw,
			   struct ieee80211_vif *vif)
{
	struct ieee80211_bss_conf *link_conf = &vif->bss_conf;
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	int err, ret;

	/* Drop a deferred event queued just before stop so a stale cluster_id
	 * cannot leak into a restart; the work re-checks liveness anyway.
	 */
	spin_lock_bh(&dev->nan_deferred_lock);
	dev->nan_deferred_pending = 0;
	spin_unlock_bh(&dev->nan_deferred_lock);

	mt792x_mutex_acquire(dev);

	err = mt7925_nan_disable(vif, dev);

	ret = mt7925_mcu_add_bss_info(&dev->phy, NULL, link_conf,
				      NULL, false);
	if (!err)
		err = ret;

	mt792x_mutex_release(dev);

	return err;
}

static int mt7925_nan_change_conf(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct cfg80211_nan_conf *conf,
				  u32 changes)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	int err = 0;

	mt792x_mutex_acquire(dev);

	err = mt7925_nan_change_configure(vif, dev, conf);

	mt792x_mutex_release(dev);

	return err;
}

static int mt7925_nan_peer_sched_changed(struct ieee80211_hw *hw,
					 struct ieee80211_sta *sta)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);
	int err = 0;

	mt792x_mutex_acquire(dev);

	err = mt792x_nan_set_peer_schedule(dev, sta);

	mt792x_mutex_release(dev);

	return err;
}

static void mt7925_sta_pre_rcu_remove(struct ieee80211_hw *hw,
				      struct ieee80211_vif *vif,
				      struct ieee80211_sta *sta)
{
	struct mt76_phy *phy = hw->priv;
	struct mt76_dev *dev = phy->dev;
	struct mt76_wcid *wcid = (struct mt76_wcid *)sta->drv_priv;

	mutex_lock(&dev->mutex);
	spin_lock_bh(&dev->status_lock);

	if (ieee80211_vif_is_mld(vif)) {
		struct mt792x_sta *msta = (struct mt792x_sta *)sta->drv_priv;
		struct mt792x_vif *mvif = (struct mt792x_vif *)vif->drv_priv;
		unsigned long valid = mvif->valid_links;
		struct mt792x_link_sta *mlink;
		unsigned int link_id;

		for_each_set_bit(link_id, &valid, IEEE80211_MLD_MAX_NUM_LINKS) {
			mlink = mt792x_sta_to_link(msta, link_id);
			if (!mlink || !mlink->wcid.sta)
				continue;
			if (mlink->wcid.idx < ARRAY_SIZE(dev->wcid))
				rcu_assign_pointer(dev->wcid[mlink->wcid.idx],
						   NULL);
		}
	} else {
		rcu_assign_pointer(dev->wcid[wcid->idx], NULL);
	}

	spin_unlock_bh(&dev->status_lock);
	mutex_unlock(&dev->mutex);
}

static void mt7925_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct mt792x_dev *dev = mt792x_hw_dev(hw);

	cancel_delayed_work_sync(&dev->mlo_pm_work);

	mt792x_stop(hw, suspend);
	wiphy_work_cancel(hw->wiphy, &dev->reset_vif_work);
}

const struct ieee80211_ops mt7925_ops = {
	.tx = mt792x_tx,
	.start = mt7925_start,
	.stop = mt7925_stop,
	.add_interface = mt7925_add_interface,
	.remove_interface = mt7925_remove_interface,
	.config = mt7925_config,
	.conf_tx = mt7925_conf_tx,
	.configure_filter = mt7925_configure_filter,
	.start_ap = mt7925_start_ap,
	.stop_ap = mt7925_stop_ap,
	.sta_state = mt76_sta_state,
	.sta_pre_rcu_remove = mt7925_sta_pre_rcu_remove,
	.set_key = mt7925_set_key,
	.sta_set_decap_offload = mt7925_sta_set_decap_offload,
#if IS_ENABLED(CONFIG_IPV6)
	.ipv6_addr_change = mt7925_ipv6_addr_change,
#endif /* CONFIG_IPV6 */
	.ampdu_action = mt7925_ampdu_action,
	.set_rts_threshold = mt7925_set_rts_threshold,
	.wake_tx_queue = mt76_wake_tx_queue,
	.release_buffered_frames = mt76_release_buffered_frames,
	.channel_switch_beacon = mt7925_channel_switch_beacon,
	.get_txpower = mt792x_get_txpower,
	.get_stats = mt792x_get_stats,
	.get_et_sset_count = mt792x_get_et_sset_count,
	.get_et_strings = mt792x_get_et_strings,
	.get_et_stats = mt792x_get_et_stats,
	.get_tsf = mt792x_get_tsf,
	.set_tsf = mt792x_set_tsf,
	.get_survey = mt76_get_survey,
	.get_antenna = mt76_get_antenna,
	.set_antenna = mt7925_set_antenna,
	.set_coverage_class = mt792x_set_coverage_class,
	.hw_scan = mt7925_hw_scan,
	.cancel_hw_scan = mt7925_cancel_hw_scan,
	.sta_statistics = mt792x_sta_statistics,
	.sched_scan_start = mt7925_start_sched_scan,
	.sched_scan_stop = mt7925_stop_sched_scan,
	CFG80211_TESTMODE_CMD(mt7925_testmode_cmd)
	CFG80211_TESTMODE_DUMP(mt7925_testmode_dump)
#ifdef CONFIG_PM
	.suspend = mt7925_suspend,
	.resume = mt7925_resume,
	.set_wakeup = mt792x_set_wakeup,
	.set_rekey_data = mt7925_set_rekey_data,
#endif /* CONFIG_PM */
	.flush = mt792x_flush,
	.set_sar_specs = mt7925_set_sar_specs,
	.remain_on_channel = mt7925_remain_on_channel,
	.cancel_remain_on_channel = mt7925_cancel_remain_on_channel,
	.add_chanctx = mt7925_add_chanctx,
	.remove_chanctx = mt7925_remove_chanctx,
	.change_chanctx = mt7925_change_chanctx,
	.assign_vif_chanctx = mt7925_assign_vif_chanctx,
	.unassign_vif_chanctx = mt7925_unassign_vif_chanctx,
	.mgd_prepare_tx = mt7925_mgd_prepare_tx,
	.mgd_complete_tx = mt7925_mgd_complete_tx,
	.vif_cfg_changed = mt7925_vif_cfg_changed,
	.link_info_changed = mt7925_link_info_changed,
	.can_activate_links = mt7925_can_activate_links,
	.can_neg_ttlm = mt76_can_neg_ttlm,
	.change_vif_links = mt7925_change_vif_links,
	.change_sta_links = mt7925_change_sta_links,
	.rfkill_poll = mt7925_rfkill_poll,

	.switch_vif_chanctx = mt7925_switch_vif_chanctx,
	.pre_channel_switch = mt7925_pre_channel_switch,
	.channel_switch = mt7925_channel_switch,
	.abort_channel_switch = mt7925_abort_channel_switch,
	.channel_switch_rx_beacon = mt7925_channel_switch_rx_beacon,
	.start_nan = mt7925_start_nan,
	.stop_nan = mt7925_stop_nan,
	.nan_change_conf = mt7925_nan_change_conf,
	.nan_peer_sched_changed = mt7925_nan_peer_sched_changed,
};
EXPORT_SYMBOL_GPL(mt7925_ops);

MODULE_AUTHOR("Deren Wu <deren.wu@mediatek.com>");
MODULE_DESCRIPTION("MediaTek MT7925 core driver");
MODULE_LICENSE("Dual BSD/GPL");

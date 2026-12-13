/* SPDX-License-Identifier: BSD-3-Clause-Clear */
/*
 * Copyright (C) 2022 MediaTek Inc.
 */

#ifndef __MT7996_H
#define __MT7996_H

#include <linux/interrupt.h>
#include <linux/ktime.h>
#include "../mt76_connac.h"
#include "regs.h"

#define MT7996_MAX_RADIOS		3
#define MT7996_MAX_INTERFACES		19	/* per-band */
#define MT7996_MAX_WMM_SETS		4
#define MT7996_WTBL_BMC_SIZE		(is_mt7996(&dev->mt76) ? 64 : 32)
#define MT7996_WTBL_RESERVED		(mt7996_wtbl_size(dev) - 1)
#define MT7996_WTBL_STA			(MT7996_WTBL_RESERVED - \
					 mt7996_max_interface_num(dev))
#define MT7996_DUP_WTBL_NUM		80

#define MT7996_WATCHDOG_TIME		(HZ / 10)
#define MT7996_AIRTIME_MISSED_MAX	4
#define MT7996_RESET_TIMEOUT		(30 * HZ)
#define MT7996_TSF_READ_TRIES		3
#define MT7996_TSF_READ_SPAN_US		1000
#define MT7996_TSF_WRITE_TRIES		2

/* the firmware starts the count of a template at its pre-TBTT pass, this
 * long before a TBTT of the link
 */
#define MT7996_PRE_TBTT_US		8192

#define to_rssi(field, rcpi)		((FIELD_GET(field, rcpi) - 220) / 2)

#define MT7996_TX_RING_SIZE		2048
#define MT7996_TX_MCU_RING_SIZE		256
#define MT7996_TX_FWDL_RING_SIZE	128

#define MT7996_RX_RING_SIZE		1536
#define MT7996_RX_MCU_RING_SIZE		512
#define MT7996_RX_MCU_RING_SIZE_WA	1024
#define MT7996_NPU_TX_RING_SIZE		1024
#define MT7996_NPU_RX_RING_SIZE		1024
#define MT7996_NPU_TXD_SIZE		3

/* scatter-gather of mcu event is not supported in connac3 */
#define MT7996_RX_MCU_BUF_SIZE		(2048 + \
					 SKB_DATA_ALIGN(sizeof(struct skb_shared_info)))

#define MT7996_DEVICE_ID		0x7990
#define MT7996_DEVICE_ID_2		0x7991
#define MT7992_DEVICE_ID		0x7992
#define MT7992_DEVICE_ID_2		0x799a
#define MT7990_DEVICE_ID		0x7993
#define MT7990_DEVICE_ID_2		0x799b

#define MT7996_FIRMWARE_WA		"mediatek/mt7996/mt7996_wa.bin"
#define MT7996_FIRMWARE_WM		"mediatek/mt7996/mt7996_wm.bin"
#define MT7996_FIRMWARE_DSP		"mediatek/mt7996/mt7996_dsp.bin"
#define MT7996_ROM_PATCH		"mediatek/mt7996/mt7996_rom_patch.bin"

#define MT7996_FIRMWARE_WA_233		"mediatek/mt7996/mt7996_wa_233.bin"
#define MT7996_FIRMWARE_WM_233		"mediatek/mt7996/mt7996_wm_233.bin"
#define MT7996_FIRMWARE_DSP_233		MT7996_FIRMWARE_DSP
#define MT7996_ROM_PATCH_233		"mediatek/mt7996/mt7996_rom_patch_233.bin"

#define MT7992_FIRMWARE_WA		"mediatek/mt7996/mt7992_wa.bin"
#define MT7992_FIRMWARE_WM		"mediatek/mt7996/mt7992_wm.bin"
#define MT7992_FIRMWARE_DSP		"mediatek/mt7996/mt7992_dsp.bin"
#define MT7992_ROM_PATCH		"mediatek/mt7996/mt7992_rom_patch.bin"

#define MT7992_FIRMWARE_WA_23		"mediatek/mt7996/mt7992_wa_23.bin"
#define MT7992_FIRMWARE_WM_23		"mediatek/mt7996/mt7992_wm_23.bin"
#define MT7992_FIRMWARE_DSP_23		"mediatek/mt7996/mt7992_dsp_23.bin"
#define MT7992_ROM_PATCH_23		"mediatek/mt7996/mt7992_rom_patch_23.bin"

#define MT7992_FIRMWARE_WA_24		"mediatek/mt7996/mt7992_wa_24.bin"
#define MT7992_FIRMWARE_WM_24		"mediatek/mt7996/mt7992_wm_24.bin"
#define MT7992_FIRMWARE_DSP_24		"mediatek/mt7996/mt7992_dsp_24.bin"
#define MT7992_ROM_PATCH_24		"mediatek/mt7996/mt7992_rom_patch_24.bin"

#define MT7990_FIRMWARE_WA		""
#define MT7990_FIRMWARE_WM		"mediatek/mt7996/mt7990_wm.bin"
#define MT7990_FIRMWARE_DSP		""
#define MT7990_ROM_PATCH		"mediatek/mt7996/mt7990_rom_patch.bin"

#define MT7996_EEPROM_DEFAULT		"mediatek/mt7996/mt7996_eeprom.bin"
#define MT7996_EEPROM_DEFAULT_INT	"mediatek/mt7996/mt7996_eeprom_2i5i6i.bin"
#define MT7996_EEPROM_DEFAULT_233	"mediatek/mt7996/mt7996_eeprom_233.bin"
#define MT7996_EEPROM_DEFAULT_233_INT	"mediatek/mt7996/mt7996_eeprom_233_2i5i6i.bin"

#define MT7992_EEPROM_DEFAULT		"mediatek/mt7996/mt7992_eeprom.bin"
#define MT7992_EEPROM_DEFAULT_INT	"mediatek/mt7996/mt7992_eeprom_2i5i.bin"
#define MT7992_EEPROM_DEFAULT_MIX	"mediatek/mt7996/mt7992_eeprom_2i5e.bin"
#define MT7992_EEPROM_DEFAULT_23	"mediatek/mt7996/mt7992_eeprom_23.bin"
#define MT7992_EEPROM_DEFAULT_23_INT	"mediatek/mt7996/mt7992_eeprom_23_2i5i.bin"
#define MT7992_EEPROM_DEFAULT_24	"mediatek/mt7996/mt7992_eeprom_24_2i5i.bin"

#define MT7990_EEPROM_DEFAULT		"mediatek/mt7996/mt7990_eeprom.bin"
#define MT7990_EEPROM_DEFAULT_INT	"mediatek/mt7996/mt7990_eeprom_2i5i.bin"

#define MT7996_EEPROM_SIZE		7680
#define MT7996_EEPROM_BLOCK_SIZE	16
#define MT7996_EXT_EEPROM_BLOCK_SIZE	1024
#define MT7996_TOKEN_SIZE		16384
#define MT7996_HW_TOKEN_SIZE		8192

#define MT7996_CFEND_RATE_DEFAULT	0x49	/* OFDM 24M */
#define MT7996_CFEND_RATE_11B		0x03	/* 11B LP, 11M */
#define MT7996_IBF_MAX_NC		2
#define MT7996_IBF_TIMEOUT		0x18
#define MT7996_IBF_TIMEOUT_LEGACY	0x48
#define MT7996_RTS_LEN_THRES		0x92b
#define MT7996_RTS_LEN_THRES_MAX	GENMASK(22, 0)

#define MT7992_CFEND_RATE_DEFAULT	0x4b	/* OFDM 6M */
#define MT7992_IBF_TIMEOUT		0xff

#define MT7996_SKU_RATE_NUM		417
#define MT7996_SKU_PATH_NUM		494

#define MT7996_MAX_TWT_AGRT		16
#define MT7996_MAX_STA_TWT_AGRT		8
#define MT7996_MAX_BTWT_AGRT		4
#define MT7996_MAX_BTWT_MEMBER		8
#define MT7996_MIN_TWT_DUR		64
#define MT7996_MAX_QUEUE		(__MT_RXQ_MAX +	__MT_MCUQ_MAX + 3)
#define MT7996_TX_AGG_CNT_NUM		16

/* NOTE: used to map mt76_rates. idx may change if firmware expands table */
#define MT7996_BASIC_RATES_TBL		31
#define MT7996_BASIC_RATES_TBL_OFDM	(MT7996_BASIC_RATES_TBL + 4 * 2)
#define MT7996_BEACON_RATES_TBL		25

#define MT7996_THERMAL_THROTTLE_MAX	100
#define MT7996_CDEV_THROTTLE_MAX	99
#define MT7996_CRIT_TEMP_IDX		0
#define MT7996_MAX_TEMP_IDX		1
#define MT7996_CRIT_TEMP		110
#define MT7996_MAX_TEMP			120

#define MT7996_MAX_HIF_RXD_IN_PG	5
#define MT7996_RRO_MSDU_PG_HASH_SIZE	127
#define MT7996_RRO_MAX_SESSION		1024
#define MT7996_RRO_WINDOW_MAX_LEN	1024
#define MT7996_RRO_ADDR_ELEM_LEN	128
#define MT7996_RRO_BA_BITMAP_LEN	2
#define MT7996_RRO_BA_BITMAP_CR_SIZE	((MT7996_RRO_MAX_SESSION * 128) /	\
					 MT7996_RRO_BA_BITMAP_LEN)
#define MT7996_RRO_BA_BITMAP_SESSION_SIZE	(MT7996_RRO_MAX_SESSION /	\
						 MT7996_RRO_ADDR_ELEM_LEN)
#define MT7996_RRO_WINDOW_MAX_SIZE	(MT7996_RRO_WINDOW_MAX_LEN *		\
					 MT7996_RRO_BA_BITMAP_SESSION_SIZE)

#define MT7996_RX_BUF_SIZE		(1800 + \
					 SKB_DATA_ALIGN(sizeof(struct skb_shared_info)))
#define MT7996_RX_MSDU_PAGE_SIZE	(128 + \
					 SKB_DATA_ALIGN(sizeof(struct skb_shared_info)))

/* RRO 3.1 */
#define MT7996_RRO_MSDU_PG_CR_CNT	8
#define MT7996_RRO_MSDU_PG_SIZE_PER_CR	0x10000

struct mt7996_vif;
struct mt7996_sta;
struct mt7996_dfs_pulse;
struct mt7996_dfs_pattern;
struct mt7996_mcu_epcs_sta;

enum mt7996_ram_type {
	MT7996_RAM_TYPE_WM,
	MT7996_RAM_TYPE_WA,
	MT7996_RAM_TYPE_DSP,
};

enum mt7996_var_type {
	MT7996_VAR_TYPE_444,
	MT7996_VAR_TYPE_233,
};

enum mt7992_var_type {
	MT7992_VAR_TYPE_44,
	MT7992_VAR_TYPE_23,
	MT7992_VAR_TYPE_24,
};

enum mt7990_var_type {
	MT7990_VAR_TYPE_23,
};

enum mt7996_fem_type {
	MT7996_FEM_EXT,
	MT7996_FEM_INT,
	MT7996_FEM_MIX,
};

enum mt7996_eeprom_mode {
	EEPROM_MODE_DEFAULT_BIN,
	EEPROM_MODE_EFUSE,
	EEPROM_MODE_FLASH,
	EEPROM_MODE_EXT,
};

#define MT7996_EFUSE_BASE_OFFS_ADIE0	0x400
#define MT7996_EFUSE_BASE_OFFS_ADIE1	0x1e00
#define MT7996_EFUSE_BASE_OFFS_ADIE2	0x1200
#define MT7992_EFUSE_BASE_OFFS_ADIE1	0x1200

enum mt7996_txq_id {
	MT7996_TXQ_FWDL = 16,
	MT7996_TXQ_MCU_WM,
	MT7996_TXQ_BAND0,
	MT7996_TXQ_BAND1,
	MT7996_TXQ_MCU_WA,
	MT7996_TXQ_BAND2,
};

enum mt7996_rxq_id {
	MT7996_RXQ_MCU_WM = 0,
	MT7996_RXQ_MCU_WA,
	MT7996_RXQ_MCU_WA_MAIN = 2,
	MT7996_RXQ_MCU_WA_EXT = 3, /* for mt7992 */
	MT7996_RXQ_MCU_WA_TRI = 3,
	MT7996_RXQ_BAND0 = 4,
	MT7996_RXQ_BAND1 = 5, /* for mt7992 */
	MT7996_RXQ_BAND2 = 5,
	MT7996_RXQ_RRO_BAND0 = 8,
	MT7996_RXQ_RRO_BAND1 = 9,
	MT7996_RXQ_RRO_BAND2 = 6,
	MT7996_RXQ_MSDU_PG_BAND0 = 10,
	MT7996_RXQ_MSDU_PG_BAND1 = 11,
	MT7996_RXQ_MSDU_PG_BAND2 = 12,
	MT7996_RXQ_TXFREE0 = 9,
	MT7996_RXQ_TXFREE1 = 9,
	MT7996_RXQ_TXFREE2 = 7,
	MT7996_RXQ_RRO_IND = 0,
	MT7996_RXQ_RRO_RXDMAD_C = 0,
	MT7990_RXQ_TXFREE0 = 6,
	MT7990_RXQ_TXFREE1 = 7,
};

struct mt7996_twt_flow {
	struct list_head list;
	u64 start_tsf;
	u64 tsf;
	u32 duration;
	u16 wcid;
	__le16 mantissa;
	u8 exp;
	u8 table_id;
	u8 id;
	u8 protection:1;
	u8 flowtype:1;
	u8 trigger:1;
	u8 sched:1;
};

struct mt7996_btwt_member {
	u16 wcid;
	u8 table_id;
	u8 dl_tids;
	u8 ul_tids;
};

struct mt7996_btwt {
	struct mt7996_vif_link *link;
	u64 start_tsf;
	u16 mantissa;
	u8 exp;
	u8 duration;
	u8 id;
	bool trigger;
	bool announce;
	bool restricted;
	u8 dl_tids;
	u8 ul_tids;
	u8 n_member;
	struct mt7996_btwt_member member[MT7996_MAX_BTWT_MEMBER];
};

DECLARE_EWMA(avg_signal, 10, 8)

struct mt7996_sta_link {
	struct mt76_wcid wcid; /* must be first */

	struct mt7996_sta *sta;
	bool connected;
	bool sta_rec_active;
	bool sta_rec_reserved;
	bool bf_active;

	struct list_head rc_list;

	int ack_signal;
	struct ewma_avg_signal avg_ack_signal;

	u64 airtime_tx;
	u64 airtime_rx;

	u64 tx_bytes_last;
	u64 tx_bytes_base;

	unsigned long changed;

	struct mt76_connac_sta_key_conf bip;

	struct {
		u8 flowid_mask;
		u8 btwt_mask;
		struct mt7996_twt_flow flow[MT7996_MAX_STA_TWT_AGRT];
	} twt;

	bool epcs;
	u8 epcs_slot;

	struct rcu_head rcu_head;
};

#define MT7996_EPCS_SLOTS	16

struct mt7996_epcs_ac {
	__le16 txop;
	u8 ecw_min;
	u8 ecw_max;
	u8 aifsn;
	u8 __rsv[3];
	u8 mu_ecw_min;
	u8 mu_ecw_max;
	u8 mu_aifsn;
	u8 mu_timer;
} __packed;

/* firmware layout of an EPCS slot, indexed by LMAC AC */
struct mt7996_epcs_set {
	struct mt7996_epcs_ac ac[IEEE80211_NUM_ACS];
	__le16 flags;
	u8 __rsv[2];
} __packed;

struct mt7996_sta_ba {
	u16 ssn;
	u16 buf_size;
	bool amsdu;
};

#define MT7996_SCS_QOS_CHAR_LEN	44
#define MT7996_SCS_CTRL_TID	GENMASK(5, 2)
#define MT7996_SCS_START_LEN	4
#define MT7996_SCS_LINK_ID	GENMASK(3, 0)
/* the firmware gives an SCS record only to a wcid with a large MU record */
#define MT7996_SCS_WCID_MAX	277

struct mt7996_scs_stream {
	struct list_head list;
	u8 id;
	u8 fw_id;
	u8 link_id;
	u8 len;
	u8 qos_char[MT7996_SCS_QOS_CHAR_LEN];
};

static inline u8
mt7996_qos_char_tid(const struct ieee80211_qos_char_elem *qc)
{
	return u32_get_bits(le32_to_cpu(qc->control), MT7996_SCS_CTRL_TID);
}

static inline int
mt7996_scs_stream_link_offset(const struct mt7996_scs_stream *stream)
{
	const struct ieee80211_qos_char_elem *qc = (void *)stream->qos_char;
	int offset = sizeof(*qc) + MT7996_SCS_START_LEN;
	u16 present = ieee80211_qos_char_presence(qc);

	/* cfg80211 checked the element with ieee80211_qos_char_size_ok() */
	if (!(present & IEEE80211_QOS_CHAR_PRES_SERVICE_START_LINK_ID))
		return 0;

	if (present & IEEE80211_QOS_CHAR_PRES_MAX_MSDU_SIZE)
		offset += 2;

	return offset;
}

enum mt7996_sta_flags {
	MT7996_STA_FLAG_DISCONNECT_QUEUED,
};

struct mt7996_sta {
	struct mt7996_sta_link deflink; /* must be first */
	struct mt7996_sta_link __rcu *link[IEEE80211_MLD_MAX_NUM_LINKS];
	u8 deflink_id;
	u8 seclink_id;
	u8 fw_mld_link_id;
	u8 fw_sec_link_id;
	u8 conn_state;
	u16 peer_mld_links;
	u16 fw_mld_idx;
	u16 tx_released_links;
	u8 eml_bands;

	unsigned long flags;
	unsigned long wcid_flags;
	u16 airtime_weight;

	u32 airtime_seq;
	u64 airtime_tx[IEEE80211_NUM_ACS];
	u64 airtime_rx[IEEE80211_NUM_ACS];

	/* TX free names the wcid of the TXD, not the link of the frame */
	atomic_t tx_failed;
	atomic_t tx_retries;
	u32 tx_failed_last;
	u32 tx_retries_last;
	u32 tx_failed_base;
	u32 tx_retries_base;

	u16 ba_tx_mask;
	u16 ba_rx_mask;
	struct mt7996_sta_ba ba_tx[IEEE80211_NUM_TIDS];
	struct mt7996_sta_ba ba_rx[IEEE80211_NUM_TIDS];

	struct list_head scs_list;

	struct ieee80211_neg_ttlm neg_ttlm;

	/* the firmware clears the EPCS priority of the whole MLD at a link
	 * disable, so a remaining link enables it again after the link change
	 */
	bool epcs_resync;

	struct mt7996_vif *vif;
};

struct mt7996_vif_link {
	struct mt76_vif_link mt76; /* must be first */

	struct mt7996_sta_link msta_link;
	struct cfg80211_bitrate_mask bitrate_mask;

	u8 mld_idx;
	u8 bmc_bssid[ETH_ALEN];
	bool bmc_sta_added;
	bool csa_bcn_uploaded;
	bool bcn_cntdwn;
	bool bcn_enabled;

	/* BSS of each partner CSA entry that the last command named; the
	 * firmware keeps a count and a Max Channel Switch Time per entry
	 */
	u8 partner_csa_bss[__MT_MAX_BAND];
	u8 partner_csa_named;

	/* critical update of the last template that the firmware accepted,
	 * under mt76_dev.lock
	 */
	u32 crit_update_id;
	unsigned long crit_update_time;
	bool crit_update_active;
	bool crit_update_pending;
	bool crit_update_ambiguous;
};

struct mt7996_vif_link_info {
	struct ieee80211_tx_queue_params queue_params[IEEE80211_NUM_ACS];
	/* kept across a full reset, which frees the links of an MLD */
	struct mt76_cntdwn cntdwn;
};

struct mt7996_vif {
	struct mt7996_vif_link deflink; /* must be first */
	struct mt76_vif_data mt76;

	struct mt7996_vif_link_info link_info[IEEE80211_MLD_MAX_NUM_LINKS];

	u8 mld_group_idx;
	u8 mld_remap_idx;

	/* links whose MLD peers are paused, under mt76_dev.mutex; the TX path
	 * reads quiet_links without it
	 */
	u16 csa_quiet_links;
	u16 tx_blocked_links;
	u16 quiet_links;

	/* advertised TID-to-link mapping, under mt76_dev.lock; the TX path
	 * reads attlm_stop_links without it
	 */
	u64 attlm_cookie;
	u64 attlm_tbtt_boottime;
	u64 attlm_end_boottime;
	u64 attlm_end_bound;
	/* the firmware ends a mapping by the TSF of the BSS of its request */
	u64 attlm_end_tsf;
	u8 attlm_ref_link;
	u8 attlm_ref_band;
	u8 attlm_ref_omac;
	bool attlm_end_check;
	bool attlm_ttlm_resend;
	bool attlm_eht_pause;
	bool attlm_cancelled;
	/* the firmware copies the index of the newest request into each
	 * event, and the events of a request come before its response is read
	 */
	u8 attlm_idx;
	bool attlm_requesting;
	bool attlm_early_switch;
	bool attlm_early_end;
	u16 attlm_links;
	u16 attlm_stop_links;
	u16 attlm_bcn_links;
	u16 attlm_disc_links;
	u16 attlm_disc_off;
	u16 attlm_disc_sync;
	/* disabled links whose Beacon frames carry the profiles of a multiple
	 * BSSID set
	 */
	u16 attlm_mbss_links;
	u16 attlm_mbss_restart;
	struct hrtimer attlm_end_timer;
	/* the firmware drops the CSA or colour change countdown of a BSS
	 * whose Beacon is off, so the driver finishes it on a stopped link
	 */
	u16 attlm_cntdwn_links;
	u16 attlm_hold_links;
	u64 attlm_cntdwn_end[IEEE80211_MLD_MAX_NUM_LINKS];
	struct hrtimer attlm_cntdwn_timer;

	/* AP Removal Timer that the firmware counts, under mt76_dev.lock:
	 * the removed links and the time of their timer, and the links whose
	 * template with the Reconfiguration element the firmware holds, and
	 * the expired links whose TX mt7996_mcu_mld_reconf_work() stops, and
	 * the links whose TX it stopped, until they go, and the removed links
	 * without a channel whose end the driver reported, until they go;
	 * the removal TBTT of the removed links, with the links
	 * whose TX stop is still due, also in the TSF of the link that it was
	 * taken from; the links that the last timer command named with a BSS;
	 * the links whose template that starts a removal waits for the next
	 * TBTT of the removed link, with the removed links of that start, the
	 * link whose template goes up first, and the failed uploads of that
	 * start
	 */
	u16 reconf_links;
	u16 reconf_to_sec;
	u16 reconf_cmd_links;
	u16 reconf_bcn_links;
	u16 reconf_stop_links;
	u16 reconf_done_links;
	u16 reconf_off_air_links;
	u16 reconf_tbtt_links;
	u16 reconf_timer_links;
	u16 reconf_wait_links;
	u16 reconf_wait_removed;
	u8 reconf_wait_link;
	u8 reconf_start_tries;
	u64 reconf_tbtt_boottime;
	u64 reconf_tbtt_tsf;
	u8 reconf_tbtt_link;
	struct hrtimer reconf_timer;
	struct hrtimer reconf_start_timer;
	struct mt7996_dev *reconf_dev;
};

/* crash-dump */
struct mt7996_crash_data {
	guid_t guid;
	struct timespec64 timestamp;

	u8 *memdump_buf;
	size_t memdump_buf_len;
};

struct mt7996_hif {
	struct list_head list;

	struct device *dev;
	void __iomem *regs;
	int irq;

	enum pci_bus_speed speed;
	enum pcie_link_width width;
};

#define WED_RRO_ADDR_SIGNATURE_MASK	GENMASK(31, 24)
#define WED_RRO_ADDR_COUNT_MASK		GENMASK(14, 4)
#define WED_RRO_ADDR_HEAD_HIGH_MASK	GENMASK(3, 0)
struct mt7996_wed_rro_addr {
	__le32 head_low;
	__le32 data;
};

struct mt7996_wed_rro_session_id {
	struct list_head list;
	u16 id;
};

struct mt7996_msdu_page {
	struct list_head list;

	struct mt76_queue *q;
	dma_addr_t dma_addr;
	void *buf;
};

/* data1 */
#define RRO_HIF_DATA1_LS_MASK		BIT(30)
#define RRO_HIF_DATA1_SDL_MASK		GENMASK(29, 16)
/* data4 */
#define RRO_HIF_DATA4_RX_TOKEN_ID_MASK	GENMASK(15, 0)
struct mt7996_rro_hif {
	__le32 data0;
	__le32 data1;
	__le32 data2;
	__le32 data3;
	__le32 data4;
	__le32 data5;
};

#define MSDU_PAGE_INFO_OWNER_MASK	BIT(31)
#define MSDU_PAGE_INFO_PG_HIGH_MASK	GENMASK(3, 0)
struct mt7996_msdu_page_info {
	struct mt7996_rro_hif rxd[MT7996_MAX_HIF_RXD_IN_PG];
	__le32 pg_low;
	__le32 data;
};

#define MT7996_MAX_RRO_RRS_RING 4
struct mt7996_rro_queue_regs_emi {
	struct {
		__le16 idx;
		__le16 rsv;
	} ring[MT7996_MAX_RRO_RRS_RING];
};

struct mt7996_phy {
	struct mt76_phy *mt76;
	struct mt7996_dev *dev;

	struct ieee80211_sband_iftype_data iftype[NUM_NL80211_BANDS][NUM_NL80211_IFTYPES];

	struct thermal_zone_device *tzone;
	struct thermal_cooling_device *cdev;
	u8 cdev_state;
	u8 throttle_state;
	u32 throttle_temp[2]; /* 0: critical high, 1: maximum */

	u32 rxfilter;
	u64 omac_mask;

	u16 noise;

	s16 coverage_class;
	u8 slottime;

	u16 beacon_rate;
	/* the firmware holds one in-band discovery frame per band, under
	 * mt76_dev.mutex
	 */
	struct mt7996_vif_link *inband_discov_link;

	u32 rx_ampdu_ts;
	u32 ampdu_ref;
	int txpower;

	struct mt76_mib_stats mib;
	struct mt76_channel_state state_ts;

	u16 orig_chainmask;
	u16 orig_antenna_mask;

	bool has_aux_rx;
	bool counter_reset;
	bool rdd_tx_paused;
	bool rdd_stopped;
	bool radar_required;
	bool offchan_bcn_stopped;
	bool fw_offchannel;
};

struct mt7996_dev {
	union { /* must be first */
		struct mt76_dev mt76;
		struct mt76_phy mphy;
	};

	struct mt7996_phy *radio_phy[MT7996_MAX_RADIOS];
	struct wiphy_radio radios[MT7996_MAX_RADIOS];
	struct wiphy_radio_freq_range radio_freqs[MT7996_MAX_RADIOS];
	struct mac_address radio_addrs[MT7996_MAX_RADIOS];

	struct mt7996_hif *hif2;
	struct device *hif2_dev;
	struct mt7996_reg_desc reg;
	u8 q_id[MT7996_MAX_QUEUE];
	u32 q_int_mask[MT7996_MAX_QUEUE];
	u32 q_wfdma_mask;

	u64 mld_idx_mask;
	u64 mld_remap_idx_mask;

	const struct mt76_bus_ops *bus_ops;
	struct mt7996_phy phy;

	/* monitor rx chain configured channel */
	struct cfg80211_chan_def rdd2_chandef;
	struct mt7996_phy *rdd2_phy;
	bool rdd2_radar_required;

	u16 chainmask;
	u8 chainshift[__MT_MAX_BAND];
	u32 hif_idx;

	struct work_struct init_work;
	struct work_struct rc_work;
	struct work_struct dump_work;
	struct work_struct reset_work;
	struct work_struct reconf_work;
	struct work_struct attlm_work;
	struct work_struct cntdwn_work;
	struct work_struct rdd_resume_work;
	struct hrtimer cntdwn_timer;
	wait_queue_head_t reset_wait;
	struct {
		u32 state;
		u32 wa_reset_count;
		u32 wm_reset_count;
		bool hw_full_reset;
		bool hw_init_done;
		bool restart;
	} recovery;

	struct {
		atomic_t missed;
		u32 seq;
	} airtime;

	atomic_t tx_nokey_drops;

	/* protects coredump data */
	struct mutex dump_mutex;
#ifdef CONFIG_DEV_COREDUMP
	struct {
		struct mt7996_crash_data *crash_data;
	} coredump;
#endif

	struct list_head sta_rc_list;
	struct list_head twt_list;

	u32 hw_pattern;

	u8 eeprom_mode;
	bool has_eht:1;

	struct {
		struct {
			void *ptr;
			dma_addr_t phy_addr;
		} ba_bitmap[MT7996_RRO_BA_BITMAP_LEN];
		struct {
			void *ptr;
			dma_addr_t phy_addr;
		} addr_elem[MT7996_RRO_ADDR_ELEM_LEN];
		struct {
			void *ptr;
			dma_addr_t phy_addr;
		} session;
		struct {
			void *ptr;
			dma_addr_t phy_addr;
		} msdu_pg[MT7996_RRO_MSDU_PG_CR_CNT];
		struct {
			struct mt7996_rro_queue_regs_emi *ptr;
			dma_addr_t phy_addr;
		} emi_rings_cpu;
		struct {
			struct mt7996_rro_queue_regs_emi *ptr;
			dma_addr_t phy_addr;
		} emi_rings_dma;

		struct work_struct work;
		struct list_head poll_list;
		spinlock_t lock;

		struct list_head page_cache;
		struct list_head page_map[MT7996_RRO_MSDU_PG_HASH_SIZE];
	} wed_rro;

	dma_addr_t npu_txd_addr[2 * MT7996_NPU_TXD_SIZE];

	bool ibf;
	u8 fw_debug_wm;
	u8 fw_debug_wa;
	u8 fw_debug_bin;
	u8 fw_debug_level;
	u16 fw_debug_seq;
	u32 fw_debug_module;

	struct dentry *debugfs_dir;
	struct rchan *relay_fwlog;

	struct {
		u16 table_mask;
		u8 n_agrt;
		u8 btwt_mask;
		struct mt7996_btwt btwt[MT7996_MAX_BTWT_AGRT];
	} twt;

	/* the firmware keys an SCS record by its SCSID alone */
	u64 scs_id_mask;

	/* the firmware holds one EPCS slot table for all bands */
	struct {
		struct mt7996_epcs_set set;
		u16 refs;
	} epcs_slot[MT7996_EPCS_SLOTS];

	spinlock_t reg_lock;

	/* protected by dev->mt76.mutex */
	u64 tx_amsdu[8];

	u8 wtbl_size_group;
	struct {
		u8 type:4;
		u8 fem:4;
	} var;

	bool vow_atf_en;
};

enum {
	WFDMA0 = 0x0,
	WFDMA1,
	WFDMA_EXT,
	__MT_WFDMA_MAX,
};

enum rdd_idx {
	MT_RDD_IDX_BAND2,	/* RDD idx for band idx 2 */
	MT_RDD_IDX_BAND1,	/* RDD idx for band idx 1 */
	MT_RDD_IDX_BACKGROUND,	/* RDD idx for background chain */
};

enum mt7996_rdd_cmd {
	RDD_STOP,
	RDD_START,
	RDD_DET_MODE,
	RDD_RADAR_EMULATE,
	RDD_START_TXQ = 20,
	RDD_CAC_START = 50,
	RDD_CAC_END,
	RDD_NORMAL_START,
	RDD_DISABLE_DFS_CAL,
	RDD_PULSE_DBG,
	RDD_READ_PULSE,
	RDD_RESUME_BF,
	RDD_IRQ_OFF,
};

static inline int
mt7996_get_rdd_idx(struct mt7996_phy *phy, bool is_background)
{
	if (!phy->mt76->cap.has_5ghz)
		return -1;

	if (is_background)
		return MT_RDD_IDX_BACKGROUND;

	if (phy->mt76->band_idx == MT_BAND2)
		return MT_RDD_IDX_BAND2;

	return MT_RDD_IDX_BAND1;
}

static inline void
mt7996_wm_excp_log_set(struct mt7996_dev *dev, bool enable)
{
	if (enable) {
		mt76_set(dev, MT_MCU_WM_EXCP_PC_CTRL, MT_MCU_WM_EXCP_CTRL_EN);
		mt76_set(dev, MT_MCU_WM_EXCP_LR_CTRL, MT_MCU_WM_EXCP_CTRL_EN);
	} else {
		mt76_clear(dev, MT_MCU_WM_EXCP_PC_CTRL, MT_MCU_WM_EXCP_CTRL_EN);
		mt76_clear(dev, MT_MCU_WM_EXCP_LR_CTRL, MT_MCU_WM_EXCP_CTRL_EN);
	}
}

static inline struct mt7996_dev *
mt7996_hw_dev(struct ieee80211_hw *hw)
{
	struct mt76_phy *phy = hw->priv;

	return container_of(phy->dev, struct mt7996_dev, mt76);
}

static inline struct mt7996_phy *
__mt7996_phy(struct mt7996_dev *dev, enum mt76_band_id band)
{
	struct mt76_phy *phy = dev->mt76.phys[band];

	if (!phy)
		return NULL;

	return phy->priv;
}

static inline struct mt7996_phy *
mt7996_phy2(struct mt7996_dev *dev)
{
	return __mt7996_phy(dev, MT_BAND1);
}

static inline struct mt7996_phy *
mt7996_phy3(struct mt7996_dev *dev)
{
	return __mt7996_phy(dev, MT_BAND2);
}

static inline bool
mt7996_band_valid(struct mt7996_dev *dev, u8 band)
{
	if (!is_mt7996(&dev->mt76))
		return band <= MT_BAND1;

	return band <= MT_BAND2;
}

static inline struct mt7996_phy *
mt7996_band_phy(struct mt7996_dev *dev, enum nl80211_band band)
{
	struct mt76_phy *mphy;

	mphy = dev->mt76.band_phys[band];
	if (!mphy)
		return NULL;

	return mphy->priv;
}

static inline struct mt7996_vif_link *
mt7996_vif_link(struct mt7996_dev *dev, struct ieee80211_vif *vif, int link_id)
{
	return (struct mt7996_vif_link *)mt76_vif_link(&dev->mt76, vif, link_id);
}

static inline struct mt7996_phy *
mt7996_vif_link_phy(struct mt7996_vif_link *link)
{
	struct mt76_phy *mphy = mt76_vif_link_phy(&link->mt76);

	if (!mphy)
		return NULL;

	return mphy->priv;
}

static inline struct mt7996_vif_link *
mt7996_vif_conf_link(struct mt7996_dev *dev, struct ieee80211_vif *vif,
		     struct ieee80211_bss_conf *link_conf)
{
	return (struct mt7996_vif_link *)mt76_vif_conf_link(&dev->mt76, vif,
							    link_conf);
}

static inline u16
mt7996_sta_airtime_weight(struct mt7996_sta *msta)
{
	/* mac80211 never passes 0, and drv_priv is zeroed only when
	 * the station is allocated, so a weight survives a restart
	 */
	return msta->airtime_weight ?: IEEE80211_DEFAULT_AIRTIME_WEIGHT;
}

static inline u8 mt7996_ac_to_tid(u8 ac)
{
	static const u8 ac_to_tid[] = {
		[IEEE80211_AC_BE] = 0,
		[IEEE80211_AC_BK] = 1,
		[IEEE80211_AC_VI] = 4,
		[IEEE80211_AC_VO] = 6
	};

	return ac_to_tid[ac];
}

static inline struct mt76_vif_link *
mt7996_offchannel_link(struct mt76_wcid *wcid)
{
	struct mt7996_sta_link *msta_link;
	struct mt7996_vif_link *link;

	msta_link = container_of(wcid, struct mt7996_sta_link, wcid);
	link = container_of(msta_link, struct mt7996_vif_link, msta_link);

	return &link->mt76;
}

static inline struct mt7996_sta_link *
mt7996_sta_link(struct mt7996_sta *msta, u8 link_id)
{
	if (link_id >= IEEE80211_MLD_MAX_NUM_LINKS)
		return NULL;

	return rcu_dereference(msta->link[link_id]);
}

static inline struct mt7996_sta_link *
mt7996_sta_link_protected(struct mt7996_dev *dev, struct mt7996_sta *msta,
			  u8 link_id)
{
	if (link_id >= IEEE80211_MLD_MAX_NUM_LINKS)
		return NULL;

	return mt76_dereference(msta->link[link_id], &dev->mt76);
}

/* a clear of pause reason 9 in the firmware loses this state */
static inline bool mt7996_sta_ttlm_active(struct mt7996_sta *msta)
{
	return msta->neg_ttlm.valid || msta->vif->quiet_links;
}

#define mt7996_for_each_phy(dev, phy)					\
	for (int __i = 0; __i < ARRAY_SIZE((dev)->radio_phy); __i++)	\
		if (((phy) = (dev)->radio_phy[__i]) != NULL)

extern const struct ieee80211_ops mt7996_ops;
extern struct pci_driver mt7996_pci_driver;
extern struct pci_driver mt7996_hif_driver;

struct mt7996_dev *mt7996_mmio_probe(struct device *pdev,
				     void __iomem *mem_base, u32 device_id);
void mt7996_rro_hw_init(struct mt7996_dev *dev);
void mt7996_wfsys_reset(struct mt7996_dev *dev);
irqreturn_t mt7996_irq_handler(int irq, void *dev_instance);
u64 __mt7996_get_tsf(struct ieee80211_hw *hw, struct mt7996_vif_link *link);
int mt7996_register_device(struct mt7996_dev *dev);
void mt7996_unregister_device(struct mt7996_dev *dev);
int mt7996_global_wcid_init(struct mt7996_dev *dev);
int mt7996_vif_link_add(struct mt76_phy *mphy, struct ieee80211_vif *vif,
			struct ieee80211_bss_conf *link_conf,
			struct mt76_vif_link *mlink);
void mt7996_vif_link_remove(struct mt76_phy *mphy, struct ieee80211_vif *vif,
			    struct ieee80211_bss_conf *link_conf,
			    struct mt76_vif_link *mlink);
int mt7996_eeprom_init(struct mt7996_dev *dev);
int mt7996_eeprom_parse_hw_cap(struct mt7996_dev *dev, struct mt7996_phy *phy);
int mt7996_eeprom_get_target_power(struct mt7996_dev *dev,
				   struct ieee80211_channel *chan);
s8 mt7996_eeprom_get_power_delta(struct mt7996_dev *dev, int band);
bool mt7996_eeprom_has_background_radar(struct mt7996_dev *dev);
int mt7996_dma_init(struct mt7996_dev *dev);
void mt7996_dma_reset(struct mt7996_dev *dev, bool force);
void mt7996_dma_prefetch(struct mt7996_dev *dev);
void mt7996_dma_rx_napi_disable(struct mt7996_dev *dev);
void mt7996_dma_cleanup(struct mt7996_dev *dev);
void mt7996_dma_start(struct mt7996_dev *dev, bool reset, bool wed_reset);
int mt7996_init_tx_queues(struct mt7996_phy *phy, int idx,
			  int n_desc, int ring_base, struct mtk_wed_device *wed);
void mt7996_init_txpower(struct mt7996_phy *phy);
int mt7996_txbf_init(struct mt7996_dev *dev);
void mt7996_reset(struct mt7996_dev *dev);
void mt7996_mac_full_reset_queue(struct mt7996_dev *dev);
int mt7996_run(struct mt7996_phy *phy);
int mt7996_mcu_init(struct mt7996_dev *dev);
int mt7996_mcu_init_firmware(struct mt7996_dev *dev);
int mt7996_mcu_twt_agrt_update(struct mt7996_dev *dev,
			       struct mt7996_vif_link *link,
			       struct mt7996_twt_flow *flow,
			       int cmd);
int mt7996_mcu_btwt_update(struct mt7996_dev *dev, struct mt7996_btwt *btwt,
			   int cmd, u8 dl_tids, u8 ul_tids);
int mt7996_mcu_add_dev_info(struct mt7996_phy *phy, struct ieee80211_vif *vif,
			    struct ieee80211_bss_conf *link_conf,
			    struct mt76_vif_link *mlink, bool enable);
int mt7996_mcu_add_bss_info(struct mt7996_phy *phy, struct ieee80211_vif *vif,
			    struct ieee80211_bss_conf *link_conf,
			    struct mt76_vif_link *mlink,
			    struct mt7996_sta_link *msta_link, int enable);
int mt7996_mcu_update_bss_rfch(struct mt7996_phy *phy,
			       struct mt7996_vif_link *link);
int mt7996_mcu_add_sta(struct mt7996_dev *dev,
		       struct ieee80211_bss_conf *link_conf,
		       struct ieee80211_link_sta *link_sta,
		       struct mt7996_vif_link *link,
		       struct mt7996_sta_link *msta_link,
		       int conn_state, bool newly);
void mt7996_mcu_sta_eht_update(struct mt7996_dev *dev,
			       struct ieee80211_vif *vif,
			       struct ieee80211_sta *sta, unsigned long links);
int mt7996_mcu_peer_mld_ttlm_req(struct mt7996_dev *dev,
				 struct ieee80211_vif *vif,
				 struct ieee80211_sta *sta,
				 const struct ieee80211_neg_ttlm *ttlm);
int mt7996_mcu_set_peer_mld(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta);
int mt7996_mcu_teardown_mld_sta(struct mt7996_dev *dev,
				struct mt7996_vif_link *link,
				struct mt7996_sta_link *msta_link);
int mt7996_mcu_sta_rec_check(struct mt7996_dev *dev,
			     struct mt7996_vif_link *link,
			     struct mt7996_sta_link *msta_link);
int mt7996_mcu_sta_bf_release(struct mt7996_dev *dev,
			      struct mt7996_vif_link *link,
			      struct mt7996_sta_link *msta_link);
int mt7996_mcu_update_mld_sta(struct mt7996_dev *dev,
			      struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta,
			      struct mt7996_vif_link *link,
			      struct mt7996_sta_link *msta_link);
void mt7996_mcu_update_sta_rec_bw(void *data, struct ieee80211_sta *sta);
int mt7996_mcu_add_tx_ba(struct mt7996_dev *dev,
			 struct ieee80211_ampdu_params *params,
			 struct ieee80211_vif *vif, unsigned long links,
			 bool enable);
int mt7996_mcu_add_rx_ba(struct mt7996_dev *dev,
			 struct ieee80211_ampdu_params *params,
			 struct ieee80211_vif *vif, unsigned long links,
			 bool enable);
int mt7996_mcu_update_bss_color(struct mt7996_dev *dev,
				struct mt76_vif_link *mlink,
				struct cfg80211_he_bss_color *he_bss_color);
int mt7996_mcu_add_beacon(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_bss_conf *link_conf, bool enabled);
void mt7996_mcu_crit_update_clear(struct mt7996_dev *dev,
				  struct mt7996_vif_link *link);
void mt7996_mcu_beacon_reconf_stop(struct mt7996_dev *dev,
				   struct ieee80211_vif *vif,
				   unsigned int link_id, bool removed);
void mt7996_mcu_beacon_reconf_reset(struct mt7996_dev *dev,
				    struct ieee80211_vif *vif);
void mt7996_mcu_beacon_reconf_gone(struct mt7996_dev *dev,
				   struct ieee80211_vif *vif, u16 links);
bool mt7996_mcu_mld_reconf_countable(const struct ieee80211_bss_conf *link_conf);
int mt7996_mcu_beacon_inband_discov(struct mt7996_dev *dev,
				    struct ieee80211_bss_conf *link_conf,
				    struct mt7996_vif_link *link);
int mt7996_mcu_add_obss_spr(struct mt7996_phy *phy,
			    struct mt7996_vif_link *link,
			    struct ieee80211_he_obss_pd *he_obss_pd);
int mt7996_mcu_add_rate_ctrl(struct mt7996_dev *dev, struct mt7996_sta *msta,
			     struct ieee80211_vif *vif, u8 link_id,
			     u32 changed);
bool mt7996_mcu_gi_ltf_fill(u8 *gi, u8 *ltf, bool eht);
int mt7996_set_channel(struct mt76_phy *mphy);
int mt7996_mcu_set_chan_info(struct mt7996_phy *phy, u16 tag);
int mt7996_mcu_set_punct(struct mt7996_phy *phy);
int mt7996_mcu_set_tx(struct mt7996_dev *dev, struct ieee80211_vif *vif,
		      struct ieee80211_bss_conf *link_conf);
int mt7996_mcu_set_fixed_rate_ctrl(struct mt7996_dev *dev,
				   void *data, u16 version);
int mt7996_mcu_set_fixed_field(struct mt7996_dev *dev, struct mt7996_sta *msta,
			       void *data, u8 link_id, u32 field);
int mt7996_mcu_set_scs(struct mt7996_dev *dev,
		       struct mt7996_sta_link *msta_link,
		       const struct mt7996_scs_stream *stream, bool del);
int mt7996_mcu_set_epcs(struct mt7996_dev *dev, u16 wcid, u8 slot,
			bool enable, const struct mt7996_epcs_set *set);
int mt7996_mcu_get_epcs(struct mt7996_dev *dev, u16 wcid,
			struct mt7996_mcu_epcs_sta *sta);
int mt7996_mcu_set_eeprom(struct mt7996_dev *dev);
int mt7996_mcu_get_eeprom(struct mt7996_dev *dev, u32 offset, u8 *buf, u32 buf_len,
			  enum mt7996_eeprom_mode mode);
int mt7996_mcu_get_efuse_free_block(struct mt7996_dev *dev, u8 *block_num);
int mt7996_mcu_get_chip_config(struct mt7996_dev *dev, u32 *cap);
int mt7996_mcu_set_ser(struct mt7996_dev *dev, u8 action, u8 set, u8 band);
int mt7996_mcu_set_txbf(struct mt7996_dev *dev, u8 action);
int mt7996_mcu_set_vow_drr_ctrl(struct mt7996_dev *dev, u8 band_idx,
				struct mt76_wcid *wcid, struct mt76_vif_link *mvif,
				enum vow_drr_ctrl_id id, u16 weight);
int mt7996_mcu_sta_init_vow(struct mt7996_dev *dev, struct mt76_vif_link *mvif,
			    struct mt76_wcid *wcid, u16 weight);
int mt7996_mcu_set_vow_feature_ctrl(struct mt7996_phy *phy);
void mt7996_vow_init(struct mt7996_phy *phy);
int mt7996_mcu_set_fcc5_lpn(struct mt7996_dev *dev, int val);
int mt7996_mcu_set_pulse_th(struct mt7996_dev *dev,
			    const struct mt7996_dfs_pulse *pulse);
int mt7996_mcu_set_radar_th(struct mt7996_dev *dev, int index,
			    const struct mt7996_dfs_pattern *pattern);
int mt7996_mcu_set_radio_en(struct mt7996_phy *phy, bool enable);
int mt7996_mcu_set_rts_thresh(struct mt7996_phy *phy, u32 val);
int mt7996_mcu_set_protection(struct mt7996_phy *phy, struct mt7996_vif_link *link,
			      u8 ht_mode, bool use_cts_prot);
int mt7996_mcu_set_timing(struct mt7996_phy *phy, struct ieee80211_vif *vif,
			  struct ieee80211_bss_conf *link_conf);
int mt7996_mcu_set_bssid_mapping_addr(struct mt76_dev *dev, u8 band_idx);
int mt7996_mcu_get_chan_mib_info(struct mt7996_phy *phy, bool chan_switch);
int mt7996_mcu_get_temperature(struct mt7996_phy *phy, int *temp);
int mt7996_mcu_set_thermal_throttling(struct mt7996_phy *phy, u8 state);
int mt7996_mcu_set_thermal_protect(struct mt7996_phy *phy, bool enable);
int mt7996_mcu_set_txpower_sku(struct mt7996_phy *phy);
int mt7996_mcu_set_tx_power_ctrl(struct mt7996_phy *phy, u8 power_ctrl_id, u8 data);
int mt7996_mcu_rdd_resume_tx(struct mt7996_phy *phy);
void mt7996_mcu_rdd_resume_work(struct work_struct *work);
int mt7996_mcu_rdd_cmd(struct mt7996_dev *dev, int cmd, u8 rdd_idx, u8 val);
int mt7996_mcu_rdd_background_enable(struct mt7996_phy *phy,
				     struct cfg80211_chan_def *chandef);
int mt7996_mcu_set_fixed_rate_table(struct mt7996_phy *phy, u8 table_idx,
				    u16 rate_idx, bool beacon);
int mt7996_mcu_rf_regval(struct mt7996_dev *dev, u32 regidx, u32 *val, bool set);
int mt7996_mcu_set_hdr_trans(struct mt7996_dev *dev, bool hdr_trans);
int mt7996_mcu_set_rro(struct mt7996_dev *dev, u16 tag, u16 val);
int mt7996_mcu_wa_cmd(struct mt7996_dev *dev, int cmd, u32 a1, u32 a2, u32 a3);
int mt7996_mcu_set_qos_map(struct mt7996_dev *dev,
			   struct mt76_vif_link *mlink);
int mt7996_mcu_fw_log_2_host(struct mt7996_dev *dev, u8 type, u8 ctrl);
int mt7996_mcu_fw_dbg_ctrl(struct mt7996_dev *dev, u32 module, u8 level);
int mt7996_mcu_fw_debug_set(struct mt7996_dev *dev, u8 type, bool load);
int mt7996_mcu_trigger_assert(struct mt7996_dev *dev);
void mt7996_mcu_rx_event(struct mt7996_dev *dev, struct sk_buff *skb);
void mt7996_mcu_exit(struct mt7996_dev *dev);
int mt7996_mcu_get_all_sta_info(struct mt7996_phy *phy, u16 tag);
int mt7996_mcu_get_per_sta_rssi(struct mt7996_dev *dev, u16 *sta_list,
				u16 sta_num);
int mt7996_mcu_wed_rro_reset_sessions(struct mt7996_dev *dev, u16 id);
int mt7996_mcu_set_sniffer_mode(struct mt7996_phy *phy, bool enabled);
int mt7996_mcu_set_dup_wtbl(struct mt7996_dev *dev);
int mt7996_mcu_mld_reconf_stop_link(struct mt7996_dev *dev,
				    struct ieee80211_vif *vif,
				    u16 removed_links);
void mt7996_mcu_mld_reconf_work(struct work_struct *work);
void mt7996_mcu_mld_attlm_work(struct work_struct *work);
void mt7996_mcu_beacon_cntdwn_work(struct work_struct *work);
enum hrtimer_restart mt7996_mcu_beacon_cntdwn_timer(struct hrtimer *timer);
enum hrtimer_restart mt7996_mcu_mld_attlm_end(struct hrtimer *timer);
enum hrtimer_restart mt7996_mcu_mld_attlm_cntdwn_end(struct hrtimer *timer);
void mt7996_mcu_mld_attlm_cntdwn_reset(struct mt7996_dev *dev,
				       struct mt7996_vif *mvif, u16 links);
enum hrtimer_restart mt7996_mcu_mld_reconf_tbtt(struct hrtimer *timer);
enum hrtimer_restart mt7996_mcu_mld_reconf_window(struct hrtimer *timer);
int mt7996_mcu_mld_link_oper(struct mt7996_dev *dev,
			     struct ieee80211_bss_conf *link_conf,
			     struct mt7996_vif_link *link, bool add);
int mt7996_mcu_mld_adv_ttlm(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			    struct cfg80211_adv_ttlm_params *params);
void mt7996_mcu_mld_adv_ttlm_cancel(struct mt7996_dev *dev,
				    struct ieee80211_vif *vif, u64 cookie);
void mt7996_mcu_mld_adv_ttlm_reset(struct mt7996_dev *dev,
				   struct ieee80211_vif *vif);
void mt7996_mcu_mld_adv_ttlm_end(struct mt7996_dev *dev,
				 struct ieee80211_vif *vif, gfp_t gfp);

static inline bool mt7996_has_hwrro(struct mt7996_dev *dev)
{
	return dev->mt76.hwrro_mode != MT76_HWRRO_OFF;
}

static inline u8 mt7996_max_interface_num(struct mt7996_dev *dev)
{
	return min(MT7996_MAX_INTERFACES * (1 + mt7996_band_valid(dev, MT_BAND1) +
					    mt7996_band_valid(dev, MT_BAND2)),
		   MT7996_WTBL_BMC_SIZE);
}

static inline u16 mt7996_wtbl_size(struct mt7996_dev *dev)
{
	return (dev->wtbl_size_group << 8) + MT7996_WTBL_BMC_SIZE;
}

static inline u16 mt7996_dup_wtbl_base(struct mt7996_dev *dev)
{
	return min_t(u16, MT7996_WTBL_STA + 1, 0x400) - MT7996_DUP_WTBL_NUM;
}

static inline u16 mt7996_wtbl_sta_limit(struct mt7996_dev *dev)
{
	if (is_mt7990(&dev->mt76))
		return MT7996_WTBL_STA;

	return mt7996_dup_wtbl_base(dev);
}

void mt7996_dual_hif_set_irq_mask(struct mt7996_dev *dev, bool write_reg,
				  u32 clear, u32 set);

static inline void mt7996_irq_enable(struct mt7996_dev *dev, u32 mask)
{
	if (dev->hif2)
		mt7996_dual_hif_set_irq_mask(dev, false, 0, mask);
	else
		mt76_set_irq_mask(&dev->mt76, 0, 0, mask);

	tasklet_schedule(&dev->mt76.irq_tasklet);
}

static inline void mt7996_irq_disable(struct mt7996_dev *dev, u32 mask)
{
	if (dev->hif2)
		mt7996_dual_hif_set_irq_mask(dev, true, mask, 0);
	else
		mt76_set_irq_mask(&dev->mt76, MT_INT_MASK_CSR, mask, 0);
}

void mt7996_memcpy_fromio(struct mt7996_dev *dev, void *buf, u32 offset,
			  size_t len);

static inline u16 mt7996_rx_chainmask(struct mt7996_phy *phy)
{
	int max_nss = hweight16(phy->orig_antenna_mask);
	int cur_nss = hweight8(phy->mt76->antenna_mask);
	u16 tx_chainmask = phy->mt76->chainmask;

	if (cur_nss != max_nss)
		return tx_chainmask;

	return tx_chainmask | (BIT(fls(tx_chainmask)) * phy->has_aux_rx);
}

static inline bool mt7996_has_wa(struct mt7996_dev *dev)
{
	return !is_mt7990(&dev->mt76);
}

static inline bool mt7996_has_ext_eeprom(struct mt7996_dev *dev)
{
	return !is_mt7996(&dev->mt76);
}

static inline bool mt7996_has_sta_prof_cntdwn(struct mt7996_dev *dev)
{
	return is_mt7996(&dev->mt76) || is_mt7992(&dev->mt76);
}

void mt7996_mac_init(struct mt7996_dev *dev);
void mt7996_mac_reset_counters(struct mt7996_phy *phy);
void mt7996_mac_cca_stats_reset(struct mt7996_phy *phy);
void mt7996_mac_enable_nf(struct mt7996_dev *dev, u8 band);
struct mt76_wcid *mt7996_get_tx_wcid(struct mt76_wcid *wcid);
u8 mt7996_sta_tx_enabled_link_get(struct mt7996_sta *msta, u8 link_id, u8 ac);
void mt7996_mac_write_txwi(struct mt7996_dev *dev, __le32 *txwi,
			   struct sk_buff *skb, struct mt76_wcid *wcid,
			   struct ieee80211_key_conf *key, int pid,
			   enum mt76_txq_id qid, u32 changed,
			   unsigned int link_id, bool fixed_link);
void mt7996_mac_update_beacons(struct mt7996_phy *phy);
void mt7996_mac_set_coverage_class(struct mt7996_phy *phy);
void mt7996_mac_work(struct work_struct *work);
void mt7996_mac_reset_work(struct work_struct *work);
void mt7996_mac_dump_work(struct work_struct *work);
void mt7996_mac_sta_rc_work(struct work_struct *work);
void mt7996_mac_sta_ps_update(struct mt7996_dev *dev, struct mt7996_sta *msta);
void mt7996_mac_sta_ps_set(struct mt7996_dev *dev, struct mt76_wcid *wcid,
			   bool ps);
void mt7996_mac_update_stats(struct mt7996_phy *phy);
void mt7996_mac_update_ple_stats(struct mt7996_dev *dev);
void mt7996_mac_twt_teardown_flow(struct mt7996_dev *dev,
				  struct mt7996_vif_link *link,
				  struct mt7996_sta_link *msta_link,
				  u8 flowid);
void mt7996_mac_sta_remove_link(struct mt7996_dev *dev,
				struct ieee80211_sta *sta,
				unsigned int link_id, bool flush);
void mt7996_sta_scs_free(struct mt7996_dev *dev, struct mt7996_sta *msta);
u16 mt7996_mac_sta_links(struct mt7996_dev *dev, struct ieee80211_vif *vif,
			 struct ieee80211_sta *sta);
void mt7996_sta_tx_links_release(struct mt7996_dev *dev,
				 struct ieee80211_sta *sta, u16 links);
u8 mt7996_sta_seclink_get(struct mt7996_dev *dev, struct mt7996_sta *msta);
void mt7996_mac_add_twt_setup(struct ieee80211_hw *hw,
			      struct ieee80211_sta *sta,
			      struct ieee80211_twt_setup *twt);
int mt7996_mac_add_btwt(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			struct ieee80211_bss_conf *link_conf,
			struct ieee80211_btwt_sched *sched);
void mt7996_mac_del_btwt(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			 struct ieee80211_bss_conf *link_conf, u8 id);
int mt7996_mac_btwt_sta_add(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct ieee80211_link_sta *link_sta, u8 id,
			    u8 dl_tids, u8 ul_tids);
void mt7996_mac_btwt_sta_remove(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif,
				struct ieee80211_link_sta *link_sta, u8 id);
int mt7996_tx_prepare_skb(struct mt76_dev *mdev, void *txwi_ptr,
			  enum mt76_txq_id qid, struct mt76_wcid *wcid,
			  struct ieee80211_sta *sta,
			  struct mt76_tx_info *tx_info);
void mt7996_tx_token_put(struct mt7996_dev *dev);
void mt7996_queue_rx_skb(struct mt76_dev *mdev, enum mt76_rxq_id q,
			 struct sk_buff *skb, u32 *info);
void mt7996_rro_msdu_page_map_free(struct mt7996_dev *dev);
int mt7996_rro_msdu_page_add(struct mt76_dev *mdev, struct mt76_queue *q,
			     dma_addr_t dma_addr, void *data);
void mt7996_rro_rx_process(struct mt76_dev *mdev, void *data);
bool mt7996_rx_check(struct mt76_dev *mdev, void *data, int len);
void mt7996_stats_work(struct work_struct *work);
int mt76_dfs_start_rdd(struct mt7996_dev *dev, bool force);
void mt7996_dfs_set_radar_required(struct mt7996_phy *phy);
int mt7996_dfs_init_radar_detector(struct mt7996_phy *phy);
void mt7996_set_stream_he_eht_caps(struct mt7996_phy *phy);
void mt7996_set_stream_vht_txbf_caps(struct mt7996_phy *phy);
void mt7996_update_channel(struct mt76_phy *mphy);
int mt7996_init_debugfs(struct mt7996_dev *dev);
void mt7996_debugfs_rx_fw_monitor(struct mt7996_dev *dev, const void *data, int len);
bool mt7996_debugfs_rx_log(struct mt7996_dev *dev, const void *data, int len);
int mt7996_mcu_add_key(struct mt76_dev *dev, struct mt7996_vif_link *link,
		       struct ieee80211_key_conf *key, int mcu_cmd,
		       struct mt76_wcid *wcid, enum set_key_cmd cmd);
int mt7996_mcu_bcn_prot_enable(struct mt7996_dev *dev,
			       struct mt7996_vif_link *link,
			       struct mt7996_sta_link *msta_link,
			       struct ieee80211_key_conf *key);
int mt7996_mcu_wtbl_update_hdr_trans(struct mt7996_dev *dev,
				     struct ieee80211_vif *vif,
				     struct mt7996_vif_link *link,
				     struct mt7996_sta_link *msta_link);
int mt7996_mcu_ps_leave(struct mt7996_dev *dev, struct mt7996_vif_link *link,
			struct mt7996_sta_link *msta_link);
int mt7996_mcu_cp_support(struct mt7996_dev *dev, u8 mode);
int mt7996_mcu_set_emlsr_mode(struct mt7996_dev *dev,
			      struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta,
			      struct ieee80211_eml_params *eml_params);
#ifdef CONFIG_MAC80211_DEBUGFS
void mt7996_sta_add_debugfs(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta, struct dentry *dir);
void mt7996_link_sta_add_debugfs(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				 struct ieee80211_link_sta *link_sta,
				 struct dentry *dir);
#endif
int mt7996_mmio_wed_init(struct mt7996_dev *dev, void *pdev_ptr,
			 bool hif2, int *irq);
u32 mt7996_wed_init_buf(void *ptr, dma_addr_t phys, int token_id);

int mt7996_dma_rro_init(struct mt7996_dev *dev);
void mt7996_dma_rro_start(struct mt7996_dev *dev);

#ifdef CONFIG_MT7996_NPU
int __mt7996_npu_hw_init(struct mt7996_dev *dev);
int mt7996_npu_hw_init(struct mt7996_dev *dev);
int mt7996_npu_hw_stop(struct mt7996_dev *dev);
int mt7996_npu_rx_queues_init(struct mt7996_dev *dev);
#else
static inline int __mt7996_npu_hw_init(struct mt7996_dev *dev)
{
	return 0;
}

static inline int mt7996_npu_hw_init(struct mt7996_dev *dev)
{
	return 0;
}

static inline int mt7996_npu_hw_stop(struct mt7996_dev *dev)
{
	return 0;
}

static inline int mt7996_npu_rx_queues_init(struct mt7996_dev *dev)
{
	return 0;
}
#endif /* CONFIG_MT7996_NPU */

#endif

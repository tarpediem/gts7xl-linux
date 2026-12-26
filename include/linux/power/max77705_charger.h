/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Maxim MAX77705 definitions.
 *
 * Copyright (C) 2015 Samsung Electronics, Inc.
 * Copyright (C) 2025 Dzmitry Sankouski <dsankouski@gmail.com>
 */

#ifndef __MAX77705_CHARGER_H
#define __MAX77705_CHARGER_H __FILE__

#include <linux/regmap.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>

struct usb_role_switch;

struct iio_channel;

/* MAX77705_CHG_REG_CHG_INT */
#define MAX77705_BYP_I		(0)
#define MAX77705_INP_LIMIT_I	(1)
#define MAX77705_BATP_I		(2)
#define MAX77705_BAT_I		(3)
#define MAX77705_CHG_I		(4)
#define MAX77705_WCIN_I		(5)
#define MAX77705_CHGIN_I	(6)
#define MAX77705_AICL_I		(7)

/* MAX77705_CHG_REG_CHG_INT_OK */
#define MAX77705_BYP_OK		BIT(MAX77705_BYP_I)
#define MAX77705_DISQBAT_OK	BIT(MAX77705_INP_LIMIT_I)
#define MAX77705_BATP_OK	BIT(MAX77705_BATP_I)
#define MAX77705_BAT_OK		BIT(MAX77705_BAT_I)
#define MAX77705_CHG_OK		BIT(MAX77705_CHG_I)
#define MAX77705_WCIN_OK	BIT(MAX77705_WCIN_I)
#define MAX77705_CHGIN_OK	BIT(MAX77705_CHGIN_I)
#define MAX77705_AICL_OK	BIT(MAX77705_AICL_I)

/* MAX77705_CHG_REG_DETAILS_00 */
#define MAX77705_BATP_DTLS		BIT(0)
#define MAX77705_WCIN_DTLS		GENMASK(4, 3)
#define MAX77705_WCIN_DTLS_SHIFT	3
#define MAX77705_CHGIN_DTLS		GENMASK(6, 5)
#define MAX77705_CHGIN_DTLS_SHIFT	5

/* MAX77705_CHG_REG_DETAILS_01 */
#define MAX77705_CHG_DTLS	GENMASK(3, 0)
#define MAX77705_CHG_DTLS_SHIFT	0
#define MAX77705_BAT_DTLS	GENMASK(6, 4)
#define MAX77705_BAT_DTLS_SHIFT	4

/* MAX77705_CHG_REG_DETAILS_02 */
#define MAX77705_BYP_DTLS	GENMASK(3, 0)
#define MAX77705_BYP_DTLS_SHIFT	0

/* MAX77705_CHG_REG_CNFG_00 */
#define MAX77705_CHG_SHIFT	0
#define MAX77705_UNO_SHIFT	1
#define MAX77705_OTG_SHIFT	1
#define MAX77705_BUCK_SHIFT	2
#define MAX77705_BOOST_SHIFT	3
#define MAX77705_WDTEN_SHIFT	4
#define MAX77705_CHG_MASK	BIT(MAX77705_CHG_SHIFT)
#define MAX77705_UNO_MASK	BIT(MAX77705_UNO_SHIFT)
#define MAX77705_OTG_MASK	BIT(MAX77705_OTG_SHIFT)
#define MAX77705_BUCK_MASK	BIT(MAX77705_BUCK_SHIFT)
#define MAX77705_BOOST_MASK	BIT(MAX77705_BOOST_SHIFT)
#define MAX77705_WDTEN_MASK	BIT(MAX77705_WDTEN_SHIFT)
#define MAX77705_UNO_CTRL	(MAX77705_UNO_MASK | MAX77705_BOOST_MASK)
#define MAX77705_OTG_CTRL	(MAX77705_OTG_MASK | MAX77705_BOOST_MASK)

/* MAX77705_CHG_REG_CNFG_01 */
#define MAX77705_FCHGTIME_DISABLE	0
#define MAX77705_CHG_RSTRT_DISABLE	0x3

#define MAX77705_CHG_PQEN_DISABLE	0
#define MAX77705_CHG_PQEN_ENABLE	1

/* MAX77705_CHG_REG_CNFG_02 */
#define MAX77705_OTG_ILIM_500		0
#define MAX77705_OTG_ILIM_900		1
#define MAX77705_OTG_ILIM_1200		2
#define MAX77705_OTG_ILIM_1500		3

/* MAX77705_CHG_REG_CNFG_03 */
#define MAX77705_TO_ITH_150MA		0
#define MAX77705_TO_TIME_30M		3
#define MAX77705_SYS_TRACK_ENABLE	0
#define MAX77705_SYS_TRACK_DISABLE	1

/* MAX77705_CHG_REG_CNFG_04 */
#define MAX77705_CHG_MINVSYS_SHIFT	6
#define MAX77705_CHG_MINVSYS_MASK	GENMASK(7, 6)

/* MAX77705_CHG_REG_CNFG_05 */
#define MAX77705_B2SOVRC_DISABLE	0
#define MAX77705_B2SOVRC_4_5A		6
#define MAX77705_B2SOVRC_4_8A		8
#define MAX77705_B2SOVRC_5_0A		9

/* MAX77705_CHG_CNFG_06 */
#define MAX77705_WDTCLR_SHIFT		0
#define MAX77705_WDTCLR_MASK		GENMASK(1, 0)
#define MAX77705_WDTCLR			1
#define MAX77705_CHGPROT_UNLOCKED	3
#define MAX77705_SLOWEST_LX_SLOPE	3

/* MAX77705_CHG_REG_CNFG_07 */
#define MAX77705_CHG_FMBST		4
#define MAX77705_REG_FMBST_SHIFT	2
#define MAX77705_REG_FMBST_MASK		BIT(MAX77705_REG_FMBST_SHIFT)
#define MAX77705_REG_FGSRC_SHIFT	1
#define MAX77705_REG_FGSRC_MASK		BIT(MAX77705_REG_FGSRC_SHIFT)

/* MAX77705_CHG_REG_CNFG_08 */
#define MAX77705_CHG_FSW_3MHz		0
#define MAX77705_CHG_FSW_2MHz		1
#define MAX77705_CHG_FSW_1_5MHz		2

/* MAX77705_CHG_REG_CNFG_09 */
#define MAX77705_CHG_DISABLE			0

/* MAX77705_CHG_REG_CNFG_12 */
/* REG=4.5V, UVLO=4.7V */
#define MAX77705_VCHGIN_4_5		0
/* REG=4.5V, UVLO=4.7V */
#define MAX77705_WCIN_4_5		0
#define MAX77705_DISABLE_SKIP		1
#define MAX77705_AUTO_SKIP		0

#define AICL_WORK_DELAY_MS		100

/* uA */
#define MAX77705_CURRENT_CHGIN_STEP	25000
#define MAX77705_CURRENT_CHG_STEP	50000
#define MAX77705_CURRENT_CHGIN_MIN	100000
#define MAX77705_CURRENT_CHGIN_MAX	3200000

enum max77705_field_idx {
	MAX77705_CHGPROT,
	MAX77705_CHG_EN,
	MAX77705_CHG_CC_LIM,
	MAX77705_CHG_CHGIN_LIM,
	MAX77705_CHG_CV_PRM,
	MAX77705_CHG_PQEN,
	MAX77705_CHG_RSTRT,
	MAX77705_CHG_WCIN,
	MAX77705_FCHGTIME,
	MAX77705_LX_SLOPE,
	MAX77705_MODE,
	MAX77705_OTG_ILIM,
	MAX77705_REG_B2SOVRC,
	MAX77705_REG_DISKIP,
	MAX77705_REG_FSW,
	MAX77705_SYS_TRACK,
	MAX77705_TO,
	MAX77705_TO_TIME,
	MAX77705_VBYPSET,
	MAX77705_VCHGIN,
	MAX77705_WCIN,
	MAX77705_N_REGMAP_FIELDS,
};

static const struct reg_field max77705_reg_field[MAX77705_N_REGMAP_FIELDS] = {
	[MAX77705_MODE]			= REG_FIELD(MAX77705_CHG_REG_CNFG_00,   0, 3),
	[MAX77705_FCHGTIME]		= REG_FIELD(MAX77705_CHG_REG_CNFG_01,   0, 2),
	[MAX77705_CHG_RSTRT]		= REG_FIELD(MAX77705_CHG_REG_CNFG_01,   4, 5),
	[MAX77705_CHG_PQEN]		= REG_FIELD(MAX77705_CHG_REG_CNFG_01,   7, 7),
	[MAX77705_CHG_CC_LIM]		= REG_FIELD(MAX77705_CHG_REG_CNFG_02,   0, 5),
	[MAX77705_OTG_ILIM]		= REG_FIELD(MAX77705_CHG_REG_CNFG_02,   6, 7),
	[MAX77705_TO]			= REG_FIELD(MAX77705_CHG_REG_CNFG_03,   0, 2),
	[MAX77705_TO_TIME]		= REG_FIELD(MAX77705_CHG_REG_CNFG_03,   3, 5),
	[MAX77705_SYS_TRACK]		= REG_FIELD(MAX77705_CHG_REG_CNFG_03,   7, 7),
	[MAX77705_CHG_CV_PRM]		= REG_FIELD(MAX77705_CHG_REG_CNFG_04,   0, 5),
	[MAX77705_REG_B2SOVRC]		= REG_FIELD(MAX77705_CHG_REG_CNFG_05,   0, 3),
	[MAX77705_CHGPROT]		= REG_FIELD(MAX77705_CHG_REG_CNFG_06,   2, 3),
	[MAX77705_LX_SLOPE]		= REG_FIELD(MAX77705_CHG_REG_CNFG_06,   5, 6),
	[MAX77705_REG_FSW]		= REG_FIELD(MAX77705_CHG_REG_CNFG_08,   0, 1),
	[MAX77705_CHG_CHGIN_LIM]	= REG_FIELD(MAX77705_CHG_REG_CNFG_09,   0, 6),
	[MAX77705_CHG_EN]		= REG_FIELD(MAX77705_CHG_REG_CNFG_09,   7, 7),
	[MAX77705_CHG_WCIN]		= REG_FIELD(MAX77705_CHG_REG_CNFG_10,   0, 5),
	[MAX77705_VBYPSET]		= REG_FIELD(MAX77705_CHG_REG_CNFG_11,   0, 6),
	[MAX77705_REG_DISKIP]		= REG_FIELD(MAX77705_CHG_REG_CNFG_12,   0, 0),
	[MAX77705_WCIN]			= REG_FIELD(MAX77705_CHG_REG_CNFG_12,   1, 2),
	[MAX77705_VCHGIN]		= REG_FIELD(MAX77705_CHG_REG_CNFG_12,   3, 4),
};

/* Reasons the safety monitor keeps charging disabled (bit numbers) */
enum max77705_block {
	MAX77705_BLOCK_COLD,
	MAX77705_BLOCK_HOT,
	MAX77705_BLOCK_SENSOR,
	MAX77705_BLOCK_TIMER,
	MAX77705_BLOCK_LIMITS,
	MAX77705_BLOCK_IO,	/* a register could not be read */
	MAX77705_BLOCK_USER,	/* charge_behaviour = inhibit-charge */
	MAX77705_BLOCK_SOC,	/* capacity reached charge_control_end_threshold */
};

struct max77705_charger_data {
	struct device			*dev;
	struct regmap		*regmap;
	struct regmap_field	*rfield[MAX77705_N_REGMAP_FIELDS];
	struct power_supply_battery_info *bat_info;
	struct workqueue_struct *wqueue;
	struct work_struct	chgin_work;
	struct power_supply	*psy_chg;

	/*
	 * Optional safety monitor, active when a "battery-temp" IIO channel
	 * is given: charging is enabled only while the battery thermistor is
	 * inside the battery's alert-celsius window, the safety timer has not
	 * run out and the limits below are in the registers.
	 */
	struct iio_channel	*temp_chan;
	struct delayed_work	safety_work;
	struct mutex		lock;
	struct mutex		usbc_mbox;	/* one USB-C mailbox command at a time */
	bool			safety_ready;
	bool			user_inhibit;
	struct power_supply	*fg_psy;	/* battery, for the capacity window */
	int			soc_start;	/* resume below this capacity, % */
	int			soc_end;	/* stop at or above this capacity, % */
	int			soc;
	unsigned long		block;
	unsigned int		cc_max_ua;	/* reference charge current now (per cable) */
	unsigned int		cc_sdp_ua;	/* default: battery constant-charge-current-max */
	unsigned int		cc_dcp_ua;	/* BC1.2 DCP detected; 0 = not used */
	unsigned int		chgin_max_ua;	/* reference input limit now (per cable) */
	unsigned int		chgin_sdp_ua;	/* default: USB SDP, CDP, unknown */
	unsigned int		chgin_dcp_ua;	/* BC1.2 DCP detected; 0 = not used */
	unsigned int		chgin_typec15_ua; /* Type-C Rp 1.5 A seen; 0 = not used */
	unsigned int		chgin_typec30_ua; /* Type-C Rp 3.0 A seen; 0 = not used */
	unsigned int		typec_adv_ma;	/* last Type-C advertisement used, 0 = none */

	/*
	 * USB-C data role and VBUS output (optional, needs the safety monitor,
	 * the USB-C block and a "usb-role-switch" reference). All under lock.
	 */
	struct usb_role_switch	*role_sw;
	struct delayed_work	usbc_work;
	bool			usbc_ready;
	bool			role_auto;	/* follow the USB-C attach state */
	int			cc_stat;	/* debounced CCStat, -1 unknown */
	int			cc_stat_seen;	/* last raw CCStat */
	int			cc_stat_count;	/* consecutive equal reads */
	bool			sink_host;	/* sink, PD data role DFP: host role */
	bool			otg_vbus_auto;	/* boost allowed (sysfs, default off) */
	u8			usbc_source_mode; /* last SET_ALTERNATEMODE, 0 = none */
	u8			usbc_boot_mode;	/* from DT, sent once by the first poll */
	bool			boost_on;	/* we turned the OTG boost on */
	bool			boost_fault;	/* tripped: no boost until detach */
	unsigned int		otg_soc_min;	/* no boost below this capacity, % */
	unsigned long		boost_offs;
	struct i2c_adapter	*usbc_adap;	/* USB-C block, not claimed */
	struct max77705_dp	*dp;		/* video output, NULL without it */
	int			usb_type;
	unsigned int		cv_reg;		/* encoded target, from DT */
	unsigned long		limit_rewrites;
	unsigned int		safety_timer_s;
	u64			charge_time_s;
	u64			last_check_s;
	int			temp_mc;
	bool			temp_valid;
	bool			wdt_expired_logged;
};

/* USB-C block of the same chip: address, and the firmware's mailbox */
#define MAX77705_USBC_ADDR		0x25
#define MAX77705_USBC_SOURCE_VDM	3	/* SET_ALTERNATEMODE: source + VDM */

int max77705_usbc_xfer(struct max77705_charger_data *chg, u8 opcode, const u8 *tx,
		       unsigned int tx_len, u8 *rx, unsigned int rx_len, unsigned int wait_ms);

/* max77705_dp.c; set_attached runs under chg->lock and only takes note */
int max77705_dp_init(struct max77705_charger_data *chg);
void max77705_dp_set_attached(struct max77705_charger_data *chg, bool attached);
void max77705_dp_release(struct max77705_charger_data *chg);

#endif /* __MAX77705_CHARGER_H */

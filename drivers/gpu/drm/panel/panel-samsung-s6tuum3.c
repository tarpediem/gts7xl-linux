// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6TUUM3 DDI with Anapass TCON, AMSA24VU01 2800x1752 OLED panel
 * (Galaxy Tab S7+, gts7xl). Command mode, DSC 1.1 with two 1400x12 slices.
 *
 * Started from linux-mdss-dsi-panel-driver-generator output for the stock
 * device tree node "ss_dsi_panel_S6TUUM3_AMSA24VU01_WQXGA", completed from the
 * Samsung vendor kernel (techpack/display/msm: dsi/dsi_panel.c,
 * samsung/ss_dsi_panel_common.c, samsung/S6TUUM3_AMSA24VU01/). Every command
 * byte, wait and power step below comes from those sources; the vendor
 * driver's optional features (ESD interrupt, mDNIe, self mask, POC, HBM,
 * firmware update) are not implemented.
 *
 * Power sequence of the vendor kernel ("Anapass power sequence"):
 *   vddlcd on, 10 ms -> DSI lanes in LP-11 -> reset low 1 ms, high 1 ms ->
 *   200 ms, then wait up to 300 ms for TCON_RDY -> HS commands.
 * The vendor kernel skips the reset and TCON wait when TCON_RDY is already
 * high; here that shortcut is only taken after an enable() of our own that
 * worked, never on the panel the bootloader left running (its DSI link dies
 * when the MDSS is reset) nor after a failed enable().
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/device-id/of.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define S6TUUM3_MAX_BRIGHTNESS		255	/* normal range, no HBM */
#define S6TUUM3_DEFAULT_BRIGHTNESS	128	/* 183 cd/m2 in the vendor table */
#define S6TUUM3_FIRST_FRAME_MS		50	/* 6 frames at 120 Hz */

struct s6tuum3 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator *vddlcd;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *tcon_rdy_gpio;
	struct delayed_work display_on_work;
	struct mutex cmd_lock;	/* register offset (B0h) + write pairs */
	bool enabled;
	bool initialised;	/* last enable() completed without error */
	bool first_display_on_done;
};

static inline struct s6tuum3 *to_s6tuum3(struct drm_panel *panel)
{
	return container_of_const(panel, struct s6tuum3, panel);
}

/*
 * The vendor command lists send every register write as a DCS long write
 * (data type 0x39), even with one or two bytes of payload, and the
 * compression mode packet with a single payload byte. mipi_dsi_dcs_write()
 * would turn short writes into 0x05/0x15 packets, so build the messages here.
 */
static void s6tuum3_tx(struct mipi_dsi_multi_context *ctx, u8 type,
		       const u8 *data, size_t len)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	const struct mipi_dsi_host_ops *ops = dsi->host->ops;
	struct mipi_dsi_msg msg = {
		.channel = dsi->channel,
		.type = type,
		.tx_buf = data,
		.tx_len = len,
	};
	ssize_t ret;

	if (ctx->accum_err)
		return;

	if (dsi->mode_flags & MIPI_DSI_MODE_LPM)
		msg.flags |= MIPI_DSI_MSG_USE_LPM;

	ret = ops->transfer(dsi->host, &msg);
	if (ret < 0) {
		ctx->accum_err = ret;
		dev_err(&dsi->dev, "type %#04x cmd %#04x: write failed: %zd\n",
			type, data[0], ret);
	}
}

#define s6tuum3_long(ctx, seq...)					\
	do {								\
		static const u8 d[] = { seq };				\
		s6tuum3_tx(ctx, MIPI_DSI_DCS_LONG_WRITE, d, sizeof(d));	\
	} while (0)

/* Normal brightness levels 0-255 to the 11-bit DBV ("gm2_wrdisbv" column of
 * samsung,candela_map_table_revA in the stock device tree). */
static const u16 s6tuum3_dbv[S6TUUM3_MAX_BRIGHTNESS + 1] = {
	  10,   25,   25,   32,   32,   43,   49,   54,
	  64,   74,   80,   85,   91,   98,  106,  111,
	 120,  127,  134,  141,  148,  155,  162,  162,
	 168,  168,  175,  175,  182,  182,  189,  189,
	 196,  196,  203,  203,  210,  210,  217,  217,
	 292,  292,  299,  306,  313,  320,  327,  334,
	 341,  348,  355,  361,  368,  375,  382,  389,
	 396,  403,  410,  417,  423,  430,  437,  444,
	 451,  458,  465,  472,  479,  485,  492,  499,
	 506,  513,  520,  527,  534,  541,  547,  554,
	 561,  568,  575,  582,  589,  596,  603,  609,
	 616,  623,  630,  637,  644,  651,  658,  665,
	 671,  678,  685,  692,  699,  706,  713,  720,
	 727,  733,  740,  747,  754,  761,  768,  775,
	 782,  789,  796,  802,  809,  816,  823,  830,
	 837,  844,  851,  858,  864,  871,  878,  885,
	 892,  901,  910,  919,  928,  937,  947,  956,
	 965,  974,  983,  992, 1001, 1010, 1019, 1028,
	1038, 1047, 1056, 1065, 1074, 1083, 1092, 1101,
	1110, 1119, 1128, 1138, 1147, 1156, 1165, 1174,
	1183, 1192, 1201, 1210, 1219, 1228, 1238, 1247,
	1256, 1265, 1274, 1283, 1292, 1301, 1310, 1319,
	1329, 1338, 1347, 1356, 1365, 1374, 1383, 1392,
	1401, 1410, 1419, 1429, 1438, 1447, 1456, 1465,
	1474, 1483, 1492, 1501, 1510, 1520, 1529, 1538,
	1547, 1556, 1565, 1574, 1583, 1592, 1601, 1610,
	1620, 1629, 1638, 1647, 1656, 1665, 1674, 1683,
	1692, 1701, 1711, 1720, 1729, 1738, 1747, 1756,
	1765, 1774, 1783, 1792, 1801, 1811, 1820, 1829,
	1838, 1847, 1856, 1865, 1874, 1883, 1892, 1901,
	1911, 1920, 1929, 1938, 1947, 1956, 1965, 1974,
	1983, 1992, 2002, 2011, 2020, 2029, 2038, 2047,
};

/*
 * Brightness packet of the vendor kernel for a gamma-mode2 panel at 120 Hz in
 * the normal range: ACL on (15 %), gamma mode2 (68h, 51h DBV low byte first,
 * 53h), VRR 120 Hz. 53h is 0x20 (no dimming) for the first packet after
 * power on and 0x28 afterwards.
 */
static void s6tuum3_brightness(struct mipi_dsi_multi_context *ctx,
			       u16 level, bool smooth)
{
	u16 dbv = s6tuum3_dbv[min_t(u16, level, S6TUUM3_MAX_BRIGHTNESS)];
	u8 wrdisbv[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
			 dbv & 0xff, (dbv >> 8) & 0x07 };
	u8 ctrl[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY, smooth ? 0x28 : 0x20 };

	/* samsung,acl_on_tx_cmds_revA */
	s6tuum3_long(ctx, 0x55, 0x02);
	s6tuum3_long(ctx, 0xb0, 0x00, 0x0f);
	s6tuum3_long(ctx, 0xb8, 0x55);
	s6tuum3_long(ctx, 0xb0, 0x00, 0x11);
	s6tuum3_long(ctx, 0xb8, 0x7f);
	/* samsung,gamma_mode2_normal_tx_cmds_revA */
	s6tuum3_long(ctx, 0x68, 0x19, 0x20, 0x00, 0x14);
	s6tuum3_tx(ctx, MIPI_DSI_DCS_LONG_WRITE, wrdisbv, sizeof(wrdisbv));
	s6tuum3_tx(ctx, MIPI_DSI_DCS_LONG_WRITE, ctrl, sizeof(ctrl));
	/* samsung,vrr_tx_cmds_revA, 120 Hz */
	s6tuum3_long(ctx, 0x60, 0x20);
}

/* qcom,mdss-dsi-on-command of timing node wqxga120hs */
static void s6tuum3_on(struct mipi_dsi_multi_context *ctx)
{
	static const u8 compression_on[] = { 0x01 };

	/* GLUT setting */
	s6tuum3_long(ctx, 0xd3, 0x4d);
	s6tuum3_long(ctx, 0x98, 0x00);
	/* 120 Hz */
	s6tuum3_long(ctx, 0x60, 0x20);
	mipi_dsi_msleep(ctx, 50);
	/* TSP vsync */
	s6tuum3_long(ctx, 0xb0, 0x00, 0x08);
	s6tuum3_long(ctx, 0x78, 0x30);
	s6tuum3_long(ctx, 0xb0, 0x00, 0x39);
	s6tuum3_long(ctx, 0x78, 0x3c);
	s6tuum3_long(ctx, 0xb0, 0x00, 0x3e);
	s6tuum3_long(ctx, 0x78, 0x3c);
	/* DSC on */
	s6tuum3_tx(ctx, MIPI_DSI_COMPRESSION_MODE, compression_on,
		   sizeof(compression_on));
	/* PPS, 88 bytes, sent through register 9Eh ("samsung,no_qcom_pps") */
	s6tuum3_long(ctx, 0x9e,
		     0x11, 0x01, 0x00, 0x89, 0x30, 0x80, 0x06, 0xd8, 0x0a, 0xf0,
		     0x00, 0x0c, 0x05, 0x78, 0x05, 0x78, 0x02, 0x00, 0x03, 0xbd,
		     0x00, 0x20, 0x01, 0x9c, 0x00, 0x13, 0x00, 0x0c, 0x08, 0xbb,
		     0x03, 0x45, 0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
		     0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38, 0x46, 0x54,
		     0x62, 0x69, 0x70, 0x77, 0x79, 0x7b, 0x7d, 0x7e, 0x01, 0x02,
		     0x01, 0x00, 0x09, 0x40, 0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa,
		     0x19, 0xf8, 0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
		     0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x63, 0xf4);
	/* DECA off */
	s6tuum3_long(ctx, 0x9a, 0x00);
	/* ACL on, normal */
	s6tuum3_long(ctx, 0x55, 0x02);
	s6tuum3_long(ctx, 0xb0, 0x00, 0x0f);
	s6tuum3_long(ctx, 0xb8, 0x55);
	s6tuum3_long(ctx, 0xb0, 0x00, 0x11);
	s6tuum3_long(ctx, 0xb8, 0x7f);
	/* ELVSS on */
	s6tuum3_long(ctx, 0xb0, 0x00, 0x28);
	s6tuum3_long(ctx, 0x68, 0xe0, 0x00, 0x0c, 0xc1, 0x1a, 0x1a);
	s6tuum3_long(ctx, 0x68, 0x14);
	s6tuum3_long(ctx, 0xb0, 0x00, 0xc3);
	s6tuum3_long(ctx, 0xb3, 0x0c);
	/* IRC on, moderato */
	s6tuum3_long(ctx, 0x86, 0x0a, 0x6b);
	/* Samsung MCD IP */
	s6tuum3_long(ctx, 0xb0, 0x00, 0x19);
	s6tuum3_long(ctx, 0xc5, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01);
	/* 4Ch, 5Ch MCU access disable */
	s6tuum3_long(ctx, 0xb0, 0x00, 0x14);
	s6tuum3_long(ctx, 0xd7, 0x4c, 0x5c);
	/* ELP off */
	s6tuum3_long(ctx, 0xb0, 0x00, 0x08);
	s6tuum3_long(ctx, 0x5d, 0x00);
	/* DIA on */
	s6tuum3_long(ctx, 0x79, 0x02);
	/* POC rework */
	s6tuum3_long(ctx, 0xb0, 0x00, 0x0e);
	s6tuum3_long(ctx, 0x8d, 0x01);
	s6tuum3_long(ctx, 0xb0, 0x00, 0x62);
	s6tuum3_long(ctx, 0x8d, 0x01);
}

static int s6tuum3_prepare(struct drm_panel *panel)
{
	struct s6tuum3 *ctx = to_s6tuum3(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	/* dsi_panel_power_on(): vddlcd (post-on-sleep 10 ms), then pinctrl */
	ret = regulator_enable(ctx->vddlcd);
	if (ret) {
		dev_err(dev, "failed to enable vddlcd: %d\n", ret);
		return ret;
	}
	msleep(10);

	ret = pinctrl_pm_select_default_state(dev);
	if (ret) {
		dev_err(dev, "failed to select default pins: %d\n", ret);
		regulator_disable(ctx->vddlcd);
		return ret;
	}

	/* No reset here: the vendor kernel resets only after LP-11 */
	return 0;
}

/* tcon_prepare(): runs once the DSI host drives LP-11 */
static void s6tuum3_tcon_prepare(struct s6tuum3 *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int i;

	if (gpiod_get_value_cansleep(ctx->tcon_rdy_gpio)) {
		if (ctx->initialised) {
			dev_info(dev, "TCON ready, no reset\n");
			return;
		}
		dev_info(dev, "TCON ready but not initialised by us: reset\n");
	}

	/* qcom,mdss-dsi-reset-sequence = <0 1>, <1 1> (raw levels, ms) */
	gpiod_direction_output(ctx->reset_gpio, 1);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 1100);

	/* wait_tcon_ready(): 200 ms, then up to 300 x 1 ms */
	msleep(200);
	for (i = 0; i < 300; i++) {
		if (gpiod_get_value_cansleep(ctx->tcon_rdy_gpio))
			break;
		usleep_range(1000, 1010);
	}

	/* The vendor kernel logs and carries on if the TCON never gets ready */
	if (i == 300)
		dev_err(dev, "TCON not ready after %d ms\n", i + 200);
	else
		dev_info(dev, "TCON ready after %d ms\n", i + 200);
}

/*
 * ss_event_frame_update(): the vendor kernel sends display on after the first
 * frame has been transferred. The panel memory holds garbage after a power on,
 * and it shows on the screen if display on goes out earlier. A drm_panel has no
 * hook for the end of the first frame, so leave it some time instead.
 */
static void s6tuum3_display_on_work(struct work_struct *work)
{
	struct s6tuum3 *ctx = container_of(to_delayed_work(work),
					   struct s6tuum3, display_on_work);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->cmd_lock);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 17);
	/* UPI sync 70 us */
	s6tuum3_long(&dsi_ctx, 0xb0, 0x00, 0x78);
	s6tuum3_long(&dsi_ctx, 0xcb, 0x70, 0x33);

	/* First display on after boot: clear status bits */
	if (!ctx->first_display_on_done && !dsi_ctx.accum_err) {
		usleep_range(18000, 18100);
		s6tuum3_long(&dsi_ctx, 0xf8, 0x58, 0x00, 0xd0, 0x1d);
		s6tuum3_long(&dsi_ctx, 0xf9, 0x00, 0x00, 0x00, 0x00);
		if (!dsi_ctx.accum_err)
			ctx->first_display_on_done = true;
	}

	/* Take the reset path on the next enable() */
	if (dsi_ctx.accum_err) {
		dev_err(&ctx->dsi->dev, "display on failed: %d\n",
			dsi_ctx.accum_err);
		ctx->initialised = false;
	}
}

static int s6tuum3_enable(struct drm_panel *panel)
{
	struct s6tuum3 *ctx = to_s6tuum3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 level = S6TUUM3_DEFAULT_BRIGHTNESS;

	/* bl->props.brightness: the core still flags the backlight as blank */
	if (panel->backlight)
		level = panel->backlight->props.brightness;

	s6tuum3_tcon_prepare(ctx);

	/* dsi_panel_enable(): DSI_CMD_SET_ON */
	s6tuum3_on(&dsi_ctx);

	/* ss_panel_on_post(): brightness packet at the current level */
	s6tuum3_brightness(&dsi_ctx, level, false);

	/*
	 * Never fail: drm_panel_disable() is skipped after a failed enable(),
	 * and the panel must still get display off before its power is cut
	 * (the vendor kernel ignores TX errors and always runs the off path).
	 * Force the reset path on the next enable() instead.
	 */
	if (dsi_ctx.accum_err) {
		dev_err(&ctx->dsi->dev, "panel init failed: %d\n",
			dsi_ctx.accum_err);
		ctx->initialised = false;
	} else {
		ctx->initialised = true;
	}

	ctx->enabled = true;
	schedule_delayed_work(&ctx->display_on_work,
			      msecs_to_jiffies(S6TUUM3_FIRST_FRAME_MS));

	return 0;
}

static int s6tuum3_disable(struct drm_panel *panel)
{
	struct s6tuum3 *ctx = to_s6tuum3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->enabled = false;
	cancel_delayed_work_sync(&ctx->display_on_work);

	/* qcom,mdss-dsi-off-command: display off, wait 100 ms */
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);

	/* Failures here are ignored, as in the vendor kernel */
	if (dsi_ctx.accum_err)
		dev_warn(&ctx->dsi->dev, "display off failed: %d\n",
			 dsi_ctx.accum_err);

	return 0;
}

static int s6tuum3_unprepare(struct drm_panel *panel)
{
	struct s6tuum3 *ctx = to_s6tuum3(panel);
	struct device *dev = &ctx->dsi->dev;

	/* dsi_panel_power_off(): reset low, suspend pins, vddlcd off */
	gpiod_direction_output(ctx->reset_gpio, 1);
	pinctrl_pm_select_sleep_state(dev);
	msleep(10);	/* qcom,supply-pre-off-sleep */
	regulator_disable(ctx->vddlcd);
	ctx->initialised = false;

	return 0;
}

static const struct drm_display_mode s6tuum3_mode = {
	.clock = (2800 + 64 + 64 + 48) * (1752 + 48 + 64 + 48) * 120 / 1000,
	.hdisplay = 2800,
	.hsync_start = 2800 + 64,
	.hsync_end = 2800 + 64 + 64,
	.htotal = 2800 + 64 + 64 + 48,
	.vdisplay = 1752,
	.vsync_start = 1752 + 48,
	.vsync_end = 1752 + 48 + 64,
	.vtotal = 1752 + 48 + 64 + 48,
	.width_mm = 267,
	.height_mm = 167,
	.type = DRM_MODE_TYPE_DRIVER,
};

static int s6tuum3_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &s6tuum3_mode);
}

static const struct drm_panel_funcs s6tuum3_panel_funcs = {
	.prepare = s6tuum3_prepare,
	.enable = s6tuum3_enable,
	.disable = s6tuum3_disable,
	.unprepare = s6tuum3_unprepare,
	.get_modes = s6tuum3_get_modes,
};

static int s6tuum3_bl_update_status(struct backlight_device *bl)
{
	struct s6tuum3 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	/*
	 * enable() sends the level itself; backlight_disable() before
	 * disable() must not send anything (the vendor kernel does not).
	 */
	if (!ctx->enabled || backlight_is_blank(bl))
		return 0;

	guard(mutex)(&ctx->cmd_lock);
	s6tuum3_brightness(&dsi_ctx, backlight_get_brightness(bl), true);

	return dsi_ctx.accum_err;
}

static const struct backlight_ops s6tuum3_bl_ops = {
	.update_status = s6tuum3_bl_update_status,
};

static int s6tuum3_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = S6TUUM3_DEFAULT_BRIGHTNESS,
		.max_brightness = S6TUUM3_MAX_BRIGHTNESS,
	};
	struct s6tuum3 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct s6tuum3, panel,
				   &s6tuum3_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_mutex_init(dev, &ctx->cmd_lock);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &ctx->display_on_work,
					   s6tuum3_display_on_work);
	if (ret)
		return ret;

	ctx->vddlcd = devm_regulator_get(dev, "vddlcd");
	if (IS_ERR(ctx->vddlcd))
		return dev_err_probe(dev, PTR_ERR(ctx->vddlcd),
				     "failed to get vddlcd\n");

	/*
	 * The bootloader leaves the panel running: do not touch the reset
	 * line before the power sequence asks for it.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ctx->tcon_rdy_gpio = devm_gpiod_get(dev, "tcon-rdy", GPIOD_IN);
	if (IS_ERR(ctx->tcon_rdy_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->tcon_rdy_gpio),
				     "failed to get tcon-rdy-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* Command mode, HS commands, clock lane in HS only when sending */
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/*
	 * prepare() (vddlcd) must run before the DSI host drives LP-11, and
	 * unprepare() after it stops.
	 */
	ctx->panel.prepare_prev_first = false;

	ctx->panel.backlight = devm_backlight_device_register(dev,
					dev_name(dev), dev, ctx,
					&s6tuum3_bl_ops, &props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register backlight\n");

	/*
	 * Encoder side of the PPS sent in s6tuum3_on(). The DSI host fills in
	 * the rate control parameters (DSC 1.1 pre-SCR tables), which match
	 * the PPS above except for range 14 min_qp (13 here, 12 in the PPS),
	 * as in the vendor kernel.
	 */
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = 12;
	ctx->dsc.slice_width = 1400;
	ctx->dsc.slice_count = 2800 / ctx->dsc.slice_width;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return ret;

	return devm_mipi_dsi_attach(dev, dsi);
}

static const struct of_device_id s6tuum3_of_match[] = {
	{ .compatible = "samsung,s6tuum3-amsa24vu01" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s6tuum3_of_match);

static struct mipi_dsi_driver s6tuum3_driver = {
	.probe = s6tuum3_probe,
	.driver = {
		.name = "panel-samsung-s6tuum3",
		.of_match_table = s6tuum3_of_match,
		.suppress_bind_attrs = true,
	},
};
module_mipi_dsi_driver(s6tuum3_driver);

MODULE_AUTHOR("tarpediem <tarpediem@gmail.com>");
MODULE_DESCRIPTION("DRM driver for the Samsung S6TUUM3 AMSA24VU01 OLED panel");
MODULE_LICENSE("GPL");

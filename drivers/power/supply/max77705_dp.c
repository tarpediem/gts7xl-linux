// SPDX-License-Identifier: GPL-2.0
/*
 * USB-C video output (DisplayPort Alt Mode) through the MAX77705 USB-C
 * firmware: the firmware does PD, this asks it to enter the mode and tells the
 * combo PHY, the redriver, the AUX switch and the DisplayPort controller.
 * Modelled on drivers/soc/qcom/pmic_glink_altmode.c.
 *
 * Its own work item and lock: a mailbox command takes half a second and a hot
 * plug notification much longer, which must not delay the charger's safety
 * monitor or VBUS checks. The charger only says whether we are attached.
 * Needs a "connector" child node and the firmware's source mode with vendor
 * messages (maxim,usbc-source-mode = <3>).
 */
#include <drm/bridge/aux-bridge.h>
#include <linux/auxiliary_bus.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/mfd/max77693-common.h>
#include <linux/mfd/max77705-private.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power/max77705_charger.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/usb/typec_retimer.h>

#include "max77705_dp_sm.h"

#define MAX77705_DP_REG_PD_INT		0x04
#define MAX77705_DP_REG_VDM_INT		0x05
#define MAX77705_DP_REG_CC_STATUS0	0x0a
#define MAX77705_DP_CC_PIN		GENMASK(7, 6)	/* 1 = CC1, 2 = CC2 */

#define MAX77705_DP_OP_SET_VDM_REQ	0x48
#define MAX77705_DP_OP_GET_VDM_RESP	0x4b
#define MAX77705_DP_VDM_WAIT_MS		500	/* as checked by hand */
#define MAX77705_DP_POLL_MS		1000
/* a hot plug sent before the display driver listens is lost: let it bind first */
#define MAX77705_DP_BOOT_DELAY_MS	15000

/* bytes as the stock driver sends them (Enter Mode; Configure: pin C) */
static const u8 max77705_dp_enter_mode[] = { 0x09, 0x04, 0x81, 0x01, 0xff };
static const u8 max77705_dp_configure_c[] = {
	0x0a, 0x11, 0x81, 0x01, 0xff, 0x06, 0x04, 0x00, 0x00,
};

struct max77705_dp {
	struct max77705_charger_data *chg;
	struct max77705_dp_sm sm;
	struct device_node *node;	/* the "connector" child */
	struct auxiliary_device *bridge;
	struct typec_switch *typec_switch;
	struct typec_mux *typec_mux;
	struct typec_retimer *retimer;
	struct typec_altmode altmode;
	bool oriented;		/* typec_switch has been given an orientation */
	bool ready;		/* the three handles above are held */
	bool broken;		/* they cannot be had */

	struct delayed_work work;
	struct mutex lock;	/* everything above */
	unsigned long not_before;
	bool attached;		/* from the charger: we are the source */
	unsigned int losses;	/* from the charger: detaches seen */
	unsigned int handled;	/* the last value of losses acted on */
};

static int max77705_dp_read_reg(struct max77705_dp *dp, u8 reg)
{
	union i2c_smbus_data data;
	int ret;

	ret = i2c_smbus_xfer(dp->chg->usbc_adap, MAX77705_USBC_ADDR, 0, I2C_SMBUS_READ, reg,
			     I2C_SMBUS_BYTE_DATA, &data);
	return ret ? ret : data.byte;
}

static int max77705_dp_reply(void *ctx, u8 id, u8 *buf)
{
	struct max77705_dp *dp = ctx;

	return max77705_usbc_xfer(dp->chg, MAX77705_DP_OP_GET_VDM_RESP, &id, 1,
				  buf, MAX77705_DP_REPLY_LEN, MAX77705_DP_VDM_WAIT_MS);
}

static int max77705_dp_enter(void *ctx)
{
	struct max77705_dp *dp = ctx;
	int ret;

	ret = max77705_usbc_xfer(dp->chg, MAX77705_DP_OP_SET_VDM_REQ, max77705_dp_enter_mode,
				 sizeof(max77705_dp_enter_mode), NULL, 0,
				 MAX77705_DP_VDM_WAIT_MS);
	dev_info(dp->chg->dev, "DisplayPort offered, Enter Mode sent (%d)\n", ret);
	return ret;
}

static int max77705_dp_configure(void *ctx)
{
	struct max77705_dp *dp = ctx;

	return max77705_usbc_xfer(dp->chg, MAX77705_DP_OP_SET_VDM_REQ, max77705_dp_configure_c,
				  sizeof(max77705_dp_configure_c), NULL, 0,
				  MAX77705_DP_VDM_WAIT_MS);
}

static void max77705_dp_set_lanes(struct max77705_dp *dp, bool dp_on)
{
	struct typec_displayport_data data = {
		.status = dp->sm.status,
		.conf = DP_CONF_SET_PIN_ASSIGN(BIT(DP_PIN_ASSIGN_C)),
	};
	struct typec_mux_state mux_state = { .mode = TYPEC_STATE_SAFE };
	struct typec_retimer_state retimer_state = { .mode = TYPEC_STATE_SAFE };
	int ret;

	if (dp_on) {
		mux_state.alt = &dp->altmode;
		mux_state.data = &data;
		mux_state.mode = TYPEC_MODAL_STATE(DP_PIN_ASSIGN_C);
		retimer_state.alt = &dp->altmode;
		retimer_state.data = &data;
		retimer_state.mode = mux_state.mode;
	}

	ret = typec_mux_set(dp->typec_mux, &mux_state);
	if (ret)
		dev_err(dp->chg->dev, "Type-C mux not set: %d\n", ret);
	ret = typec_retimer_set(dp->retimer, &retimer_state);
	if (ret)
		dev_err(dp->chg->dev, "Type-C retimer not set: %d\n", ret);
}

static void max77705_dp_apply(void *ctx, bool on)
{
	struct max77705_dp *dp = ctx;
	enum typec_orientation orientation = TYPEC_ORIENTATION_NONE;
	int cc;

	if (on) {
		cc = max77705_dp_read_reg(dp, MAX77705_DP_REG_CC_STATUS0);
		orientation = cc >= 0 && FIELD_GET(MAX77705_DP_CC_PIN, cc) == 2 ?
			      TYPEC_ORIENTATION_REVERSE : TYPEC_ORIENTATION_NORMAL;
		dev_info(dp->chg->dev, "DisplayPort on, 4 lanes, %s plug (CC status 0x%02x)\n",
			 orientation == TYPEC_ORIENTATION_REVERSE ? "flipped" : "normal", cc);
		typec_switch_set(dp->typec_switch, orientation);
		dp->oriented = true;
		max77705_dp_set_lanes(dp, true);
		return;
	}

	dev_info(dp->chg->dev, "DisplayPort off\n");
	max77705_dp_set_lanes(dp, false);
	if (dp->oriented) {
		typec_switch_set(dp->typec_switch, TYPEC_ORIENTATION_NONE);
		dp->oriented = false;
	}
}

static void max77705_dp_hpd(void *ctx, bool high)
{
	struct max77705_dp *dp = ctx;

	dev_info(dp->chg->dev, "DisplayPort HPD %s\n", high ? "high" : "low");
	drm_aux_hpd_bridge_notify(&dp->bridge->dev, high ? connector_status_connected :
							     connector_status_disconnected);
}

static const struct max77705_dp_ops max77705_dp_ops = {
	.reply = max77705_dp_reply,
	.enter = max77705_dp_enter,
	.configure = max77705_dp_configure,
	.apply = max77705_dp_apply,
	.hpd = max77705_dp_hpd,
};

/* the redriver and the switches may probe after us, or never */
static bool max77705_dp_get_handles(struct max77705_dp *dp)
{
	struct device *dev = dp->chg->dev;
	struct fwnode_handle *fwnode = of_fwnode_handle(dp->node);
	int ret;

	dp->typec_mux = fwnode_typec_mux_get(fwnode);
	if (IS_ERR(dp->typec_mux)) {
		ret = PTR_ERR(dp->typec_mux);
		goto err_mux;
	}
	dp->retimer = fwnode_typec_retimer_get(fwnode);
	if (IS_ERR(dp->retimer)) {
		ret = PTR_ERR(dp->retimer);
		goto err_retimer;
	}
	dp->typec_switch = fwnode_typec_switch_get(fwnode);
	if (IS_ERR(dp->typec_switch)) {
		ret = PTR_ERR(dp->typec_switch);
		goto err_switch;
	}
	dp->ready = true;
	return true;

err_switch:
	typec_retimer_put(dp->retimer);
err_retimer:
	typec_mux_put(dp->typec_mux);
err_mux:
	if (ret != -EPROBE_DEFER) {
		dev_err(dev, "no video output, Type-C mux: %d\n", ret);
		dp->broken = true;
	}
	return false;
}

/* once a second while something that takes our power is attached */
static void max77705_dp_work(struct work_struct *work)
{
	struct max77705_dp *dp = container_of(to_delayed_work(work), struct max77705_dp, work);
	unsigned int losses;
	bool attached;
	int vdm, pd;

	mutex_lock(&dp->lock);
	attached = READ_ONCE(dp->attached);
	losses = READ_ONCE(dp->losses);

	/* a detach, however short: start over */
	if (losses != dp->handled) {
		dp->handled = losses;
		max77705_dp_sm_reset(&dp->sm, &max77705_dp_ops, dp);
	}

	if (dp->broken || READ_ONCE(dp->chg->usbc_source_mode) != MAX77705_USBC_SOURCE_VDM)
		goto out;
	if (!attached) {
		/* drop the bits of the old attach; reading clears them */
		if (dp->ready) {
			max77705_dp_read_reg(dp, MAX77705_DP_REG_VDM_INT);
			max77705_dp_read_reg(dp, MAX77705_DP_REG_PD_INT);
		}
		goto out;
	}
	/* reading clears the interrupt bits: not before we can act on them */
	if (time_before(jiffies, dp->not_before) ||
	    (!dp->ready && !max77705_dp_get_handles(dp)))
		goto again;

	vdm = max77705_dp_read_reg(dp, MAX77705_DP_REG_VDM_INT);
	pd = max77705_dp_read_reg(dp, MAX77705_DP_REG_PD_INT);
	if (vdm >= 0 && pd >= 0)
		max77705_dp_sm_poll(&dp->sm, vdm, pd, &max77705_dp_ops, dp);
again:
	if (!dp->broken)
		queue_delayed_work(system_freezable_wq, &dp->work,
				   msecs_to_jiffies(MAX77705_DP_POLL_MS));
out:
	mutex_unlock(&dp->lock);
}

/*
 * From the charger's USB-C poll, every time: are we feeding something? Only
 * takes note, so that the poll is never held up.
 */
void max77705_dp_set_attached(struct max77705_charger_data *chg, bool attached)
{
	struct max77705_dp *dp = chg->dp;

	if (!dp || attached == dp->attached)
		return;
	if (!attached)
		WRITE_ONCE(dp->losses, dp->losses + 1);
	WRITE_ONCE(dp->attached, attached);
	mod_delayed_work(system_freezable_wq, &dp->work, 0);
}

/* driver stop, with the charger's poll cancelled */
void max77705_dp_release(struct max77705_charger_data *chg)
{
	struct max77705_dp *dp = chg->dp;

	if (!dp)
		return;
	chg->dp = NULL;
	cancel_delayed_work_sync(&dp->work);
	max77705_dp_sm_reset(&dp->sm, &max77705_dp_ops, dp);
	if (dp->ready) {
		typec_switch_put(dp->typec_switch);
		typec_retimer_put(dp->retimer);
		typec_mux_put(dp->typec_mux);
		dp->ready = false;
	}
	of_node_put(dp->node);
}

/* no "connector" child: no video output on this board, and that is not an error */
int max77705_dp_init(struct max77705_charger_data *chg)
{
	struct device *dev = chg->dev;
	struct device_node *np;
	struct max77705_dp *dp;
	int ret;

	if (!chg->usbc_adap)
		return 0;
	np = of_get_child_by_name(dev->of_node, "connector");
	if (!np)
		return 0;

	dp = devm_kzalloc(dev, sizeof(*dp), GFP_KERNEL);
	if (!dp) {
		of_node_put(np);
		return -ENOMEM;
	}
	dp->chg = chg;
	dp->node = np;
	dp->altmode.svid = USB_TYPEC_DP_SID;
	dp->altmode.mode = USB_TYPEC_DP_MODE;
	dp->altmode.active = 1;
	max77705_dp_sm_init(&dp->sm);
	mutex_init(&dp->lock);
	INIT_DELAYED_WORK(&dp->work, max77705_dp_work);
	dp->not_before = jiffies + msecs_to_jiffies(MAX77705_DP_BOOT_DELAY_MS);

	/* registered now, so that the display does not wait for the rest */
	dp->bridge = devm_drm_dp_hpd_bridge_alloc(dev, np);
	if (IS_ERR(dp->bridge)) {
		of_node_put(np);
		return PTR_ERR(dp->bridge);
	}
	ret = devm_drm_dp_hpd_bridge_add(dev, dp->bridge);
	if (ret) {
		of_node_put(np);
		return ret;
	}

	chg->dp = dp;
	return 0;
}

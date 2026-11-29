// SPDX-License-Identifier: GPL-2.0+
/*
 * Parade PS5169 Type-C redriver driver
 *
 * Structure after ptn36502.c; register values from the GPL-2.0 vendor driver
 * of the Samsung Galaxy Tab S7+ (drivers/redriver/ps5169.c), including that
 * board's tuning. The chip stays in reset while nothing needs it.
 */

#include <drm/bridge/aux-bridge.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/usb/typec_retimer.h>

#define PS5169_REG_MODE			0x40
#define PS5169_MODE_OFF			0x80
#define PS5169_MODE_DP4			0xa0
#define PS5169_MODE_USB			0xc0
#define PS5169_MODE_DP2_USB		0xe0
#define PS5169_MODE_FLIPPED		0x10

#define PS5169_REG_AUX_PD		0xa0
#define PS5169_REG_HPD			0xa1

#define PS5169_REG_CHIP_ID1		0xad
#define PS5169_REG_CHIP_ID2		0xac

struct ps5169 {
	struct regmap *regmap;
	struct gpio_desc *enable;
	struct typec_switch_dev *sw;
	struct typec_retimer *retimer;

	struct typec_switch *typec_switch;
	struct typec_mux *typec_mux;

	struct mutex lock; /* protect non-concurrent retimer & switch */

	enum typec_orientation orientation;
	unsigned long mode;
	u16 svid;
	bool powered;
};

/* stock WORK_MODE, with the gts7xl values for 0x52 and 0x5e */
static const struct reg_sequence ps5169_init_seq[] = {
	{ 0x9d, 0x00, 10000 },
	{ 0x40, 0x80 },
	{ 0xa0, 0x02 },
	{ 0x8d, 0x01 },
	{ 0x90, 0x01 },
	{ 0x51, 0x40 },
	{ 0x50, 0x20 },
	{ 0x54, 0x00 },
	{ 0x5d, 0x44 },
	{ 0x55, 0x00 },
	{ 0x56, 0x00 },
	{ 0x57, 0x00 },
	{ 0x58, 0x00 },
	{ 0x59, 0x00 },
	{ 0x5a, 0x00 },
	{ 0x5b, 0x00 },
	{ 0x5f, 0x00 },
	{ 0x60, 0x00 },
	{ 0x61, 0x03 },
	{ 0x65, 0x40 },
	{ 0x66, 0x00 },
	{ 0x67, 0x03 },
	{ 0x52, 0x30 },
	{ 0x5e, 0x06 },
};

static void ps5169_power_off(struct ps5169 *ps)
{
	if (!ps->powered)
		return;
	regmap_write(ps->regmap, PS5169_REG_MODE, PS5169_MODE_OFF);
	gpiod_set_value_cansleep(ps->enable, 0);
	ps->powered = false;
}

static int ps5169_power_on(struct ps5169 *ps)
{
	int ret;

	if (ps->powered)
		return 0;
	gpiod_set_value_cansleep(ps->enable, 1);
	usleep_range(10000, 11000);
	ret = regmap_write(ps->regmap, 0x9d, 0x80);
	usleep_range(10000, 11000);
	if (!ret)
		ret = regmap_multi_reg_write(ps->regmap, ps5169_init_seq,
					     ARRAY_SIZE(ps5169_init_seq));
	if (ret) {
		gpiod_set_value_cansleep(ps->enable, 0);
		return ret;
	}
	ps->powered = true;
	return 0;
}

static int ps5169_set(struct ps5169 *ps)
{
	unsigned int mode;
	int ret;

	if (ps->orientation == TYPEC_ORIENTATION_NONE ||
	    ps->mode == TYPEC_STATE_SAFE) {
		ps5169_power_off(ps);
		return 0;
	}

	if (ps->mode == TYPEC_STATE_USB) {
		mode = PS5169_MODE_USB;
	} else {
		if (ps->svid != USB_TYPEC_DP_SID)
			return -EINVAL;
		switch (ps->mode) {
		case TYPEC_DP_STATE_C:
		case TYPEC_DP_STATE_E:
			mode = PS5169_MODE_DP4;
			break;
		case TYPEC_DP_STATE_D:
			mode = PS5169_MODE_DP2_USB;
			break;
		default:
			return -EOPNOTSUPP;
		}
	}
	if (ps->orientation == TYPEC_ORIENTATION_REVERSE)
		mode |= PS5169_MODE_FLIPPED;

	ret = ps5169_power_on(ps);
	if (ret)
		return ret;
	ret = regmap_write(ps->regmap, PS5169_REG_MODE, mode);
	if (ret)
		return ret;
	if (ps->mode == TYPEC_STATE_USB)
		return regmap_write(ps->regmap, PS5169_REG_AUX_PD, 0x02);
	ret = regmap_write(ps->regmap, PS5169_REG_AUX_PD, 0x00);
	if (ret)
		return ret;
	return regmap_write(ps->regmap, PS5169_REG_HPD, 0x04);
}

static int ps5169_sw_set(struct typec_switch_dev *sw, enum typec_orientation orientation)
{
	struct ps5169 *ps = typec_switch_get_drvdata(sw);
	int ret = 0;

	ret = typec_switch_set(ps->typec_switch, orientation);
	if (ret)
		return ret;

	mutex_lock(&ps->lock);
	if (ps->orientation != orientation) {
		ps->orientation = orientation;
		ret = ps5169_set(ps);
	}
	mutex_unlock(&ps->lock);

	return ret;
}

static int ps5169_retimer_set(struct typec_retimer *retimer, struct typec_retimer_state *state)
{
	struct ps5169 *ps = typec_retimer_get_drvdata(retimer);
	struct typec_mux_state mux_state;
	int ret = 0;

	mutex_lock(&ps->lock);
	if (ps->mode != state->mode) {
		ps->mode = state->mode;
		ps->svid = state->alt ? state->alt->svid : 0;
		ret = ps5169_set(ps);
	}
	mutex_unlock(&ps->lock);

	if (ret)
		return ret;

	mux_state.alt = state->alt;
	mux_state.data = state->data;
	mux_state.mode = state->mode;

	return typec_mux_set(ps->typec_mux, &mux_state);
}

/*
 * Only reported: the display pipeline waits for this driver's bridge, so an
 * unanswering redriver must not take the internal panel down with it.
 */
static void ps5169_detect(struct device *dev, struct ps5169 *ps)
{
	unsigned int id1, id2;
	int ret;

	gpiod_set_value_cansleep(ps->enable, 1);
	usleep_range(10000, 11000);
	ret = regmap_read(ps->regmap, PS5169_REG_CHIP_ID1, &id1);
	if (!ret)
		ret = regmap_read(ps->regmap, PS5169_REG_CHIP_ID2, &id2);
	gpiod_set_value_cansleep(ps->enable, 0);
	if (ret)
		dev_warn(dev, "Failed to read chip ID: %d\n", ret);
	else
		dev_info(dev, "chip ID %02x %02x\n", id1, id2);
}

static const struct regmap_config ps5169_regmap = {
	.max_register = 0xff,
	.reg_bits = 8,
	.val_bits = 8,
};

static void ps5169_put_switch(void *data)
{
	typec_switch_put(data);
}

static void ps5169_put_mux(void *data)
{
	typec_mux_put(data);
}

static int ps5169_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_switch_desc sw_desc = { };
	struct typec_retimer_desc retimer_desc = { };
	struct ps5169 *ps;
	int ret;

	ps = devm_kzalloc(dev, sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return -ENOMEM;
	i2c_set_clientdata(client, ps);

	ps->regmap = devm_regmap_init_i2c(client, &ps5169_regmap);
	if (IS_ERR(ps->regmap))
		return PTR_ERR(ps->regmap);

	ps->mode = TYPEC_STATE_SAFE;
	ps->orientation = TYPEC_ORIENTATION_NONE;
	mutex_init(&ps->lock);

	ps->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(ps->enable))
		return dev_err_probe(dev, PTR_ERR(ps->enable), "no enable GPIO\n");

	ps->typec_switch = fwnode_typec_switch_get(dev->fwnode);
	if (IS_ERR(ps->typec_switch))
		return dev_err_probe(dev, PTR_ERR(ps->typec_switch),
				     "Failed to acquire orientation-switch\n");
	ret = devm_add_action_or_reset(dev, ps5169_put_switch, ps->typec_switch);
	if (ret)
		return ret;

	ps->typec_mux = fwnode_typec_mux_get(dev->fwnode);
	if (IS_ERR(ps->typec_mux))
		return dev_err_probe(dev, PTR_ERR(ps->typec_mux),
				     "Failed to acquire mode-switch\n");
	ret = devm_add_action_or_reset(dev, ps5169_put_mux, ps->typec_mux);
	if (ret)
		return ret;

	ps5169_detect(dev, ps);

	ret = drm_aux_bridge_register(dev);
	if (ret)
		return ret;

	sw_desc.drvdata = ps;
	sw_desc.fwnode = dev->fwnode;
	sw_desc.set = ps5169_sw_set;
	ps->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(ps->sw))
		return dev_err_probe(dev, PTR_ERR(ps->sw), "Failed to register typec switch\n");

	retimer_desc.drvdata = ps;
	retimer_desc.fwnode = dev->fwnode;
	retimer_desc.set = ps5169_retimer_set;
	ps->retimer = typec_retimer_register(dev, &retimer_desc);
	if (IS_ERR(ps->retimer)) {
		typec_switch_unregister(ps->sw);
		return dev_err_probe(dev, PTR_ERR(ps->retimer),
				     "Failed to register typec retimer\n");
	}

	return 0;
}

static void ps5169_remove(struct i2c_client *client)
{
	struct ps5169 *ps = i2c_get_clientdata(client);

	typec_retimer_unregister(ps->retimer);
	typec_switch_unregister(ps->sw);
	ps5169_power_off(ps);
}

static const struct i2c_device_id ps5169_table[] = {
	{ .name = "ps5169" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ps5169_table);

static const struct of_device_id ps5169_of_table[] = {
	{ .compatible = "parade,ps5169" },
	{ }
};
MODULE_DEVICE_TABLE(of, ps5169_of_table);

static struct i2c_driver ps5169_driver = {
	.driver = {
		.name = "ps5169",
		.of_match_table = ps5169_of_table,
	},
	.probe		= ps5169_probe,
	.remove		= ps5169_remove,
	.id_table	= ps5169_table,
};
module_i2c_driver(ps5169_driver);

MODULE_DESCRIPTION("Parade PS5169 Type-C redriver driver");
MODULE_LICENSE("GPL");

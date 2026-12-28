// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K4HA and S5K5E9 image sensors of the Galaxy Tab S7+. Register
 * settings come from the sensor module files of the stock firmware.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define S5KTAB_REG_CHIP_ID	CCI_REG16(0x0000)
#define S5KTAB_REG_MODE		CCI_REG8(0x0100)
#define S5KTAB_REG_EXPOSURE	CCI_REG16(0x0202)
#define S5KTAB_REG_AGAIN	CCI_REG16(0x0204)
#define S5KTAB_REG_VTS		CCI_REG16(0x0340)
#define S5KTAB_MCLK		(19200 * HZ_PER_KHZ)
#define S5KTAB_VTS_MAX		0xffff
#define S5KTAB_EXPOSURE_MARGIN	8
#define S5KTAB_AGAIN_MIN	0x20
#define S5KTAB_AGAIN_MAX	0x200

static const char * const s5ktab_supply_names[] = { "vana", "vio" };

static const struct cci_reg_sequence s5k4ha_init[] = {
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x3264), 0x01 },
	{ CCI_REG8(0x3290), 0x10 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x3069), 0xc7 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x32 },
	{ CCI_REG8(0x3068), 0xf7 },
	{ CCI_REG8(0x30c6), 0x01 },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x1f },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x392f), 0x01 },
	{ CCI_REG8(0x3930), 0x00 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
};

static const struct cci_reg_sequence s5k4ha_mode[] = {
	{ CCI_REG8(0x0137), 0x34 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x74 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xa5 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xd4 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0x68 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xc7 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x97 },
	{ CCI_REG8(0x034c), 0x0c },
	{ CCI_REG8(0x034d), 0xc0 },
	{ CCI_REG8(0x034e), 0x09 },
	{ CCI_REG8(0x034f), 0x90 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0xd8 },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x18 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3929), 0x3f },
	{ CCI_REG8(0x0101), 0x03 },
	{ CCI_REG8(0x3941), 0x0b },
	{ CCI_REG8(0x3942), 0x41 },
};

static const struct cci_reg_sequence s5k5e9_init[] = {
	{ CCI_REG8(0x0a02), 0x3f },
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x3290), 0x10 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x3069), 0x87 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x2f },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x16 },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x3012), 0x4e },
	{ CCI_REG8(0x3080), 0x08 },
	{ CCI_REG8(0x3083), 0x14 },
	{ CCI_REG8(0x3200), 0x01 },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x392f), 0x01 },
	{ CCI_REG8(0x3930), 0x00 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
};

static const struct cci_reg_sequence s5k5e9_mode[] = {
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x59 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xbb },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0340), 0x07 },
	{ CCI_REG8(0x0341), 0xee },
	{ CCI_REG8(0x0342), 0x0c },
	{ CCI_REG8(0x0343), 0x28 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x10 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x0e },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x1f },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x99 },
	{ CCI_REG8(0x034c), 0x0a },
	{ CCI_REG8(0x034d), 0x10 },
	{ CCI_REG8(0x034e), 0x07 },
	{ CCI_REG8(0x034f), 0x8c },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0200), 0x0b },
	{ CCI_REG8(0x0201), 0x9c },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x81 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x3929), 0x0f },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x30b8), 0x2e },
	{ CCI_REG8(0x30ba), 0x36 },
	{ CCI_REG8(0x3941), 0x0b },
	{ CCI_REG8(0x3942), 0x41 },
	{ CCI_REG8(0x3400), 0x01 },
	{ CCI_REG8(0x3c0f), 0x01 },
};

static const struct cci_reg_sequence s5k4ha_mode_small[] = {
	{ CCI_REG8(0x0137), 0x34 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x74 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xa5 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0340), 0x02 },
	{ CCI_REG8(0x0341), 0x78 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0x68 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x28 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x20 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xa7 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x7f },
	{ CCI_REG8(0x034c), 0x03 },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x02 },
	{ CCI_REG8(0x034f), 0x58 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x07 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x44 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0xd8 },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x18 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3929), 0x3f },
	{ CCI_REG8(0x0101), 0x03 },
	{ CCI_REG8(0x3941), 0x0b },
	{ CCI_REG8(0x3942), 0x41 },
};

/* 1632x1224, 2x2 binning of the whole picture. Not a stock mode. */
static const struct cci_reg_sequence s5k4ha_mode_half[] = {
	{ CCI_REG8(0x0137), 0x34 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0305), 0x04 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x74 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xa5 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xd4 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0x68 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0c },
	{ CCI_REG8(0x0349), 0xc7 },
	{ CCI_REG8(0x034a), 0x09 },
	{ CCI_REG8(0x034b), 0x97 },
	{ CCI_REG8(0x034c), 0x06 },
	{ CCI_REG8(0x034d), 0x60 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0xc8 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x03 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0xd8 },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x18 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3929), 0x3f },
	{ CCI_REG8(0x0101), 0x03 },
	{ CCI_REG8(0x3941), 0x0b },
	{ CCI_REG8(0x3942), 0x41 },
};

static const struct cci_reg_sequence s5k5e9_mode_small[] = {
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x59 },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x030d), 0x04 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xbb },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x0340), 0x03 },
	{ CCI_REG8(0x0341), 0xf8 },
	{ CCI_REG8(0x0342), 0x0c },
	{ CCI_REG8(0x0343), 0x28 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x08 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x08 },
	{ CCI_REG8(0x0348), 0x0a },
	{ CCI_REG8(0x0349), 0x27 },
	{ CCI_REG8(0x034a), 0x07 },
	{ CCI_REG8(0x034b), 0x9f },
	{ CCI_REG8(0x034c), 0x05 },
	{ CCI_REG8(0x034d), 0x10 },
	{ CCI_REG8(0x034e), 0x03 },
	{ CCI_REG8(0x034f), 0xcc },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x03 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x20 },
	{ CCI_REG8(0x0200), 0x0b },
	{ CCI_REG8(0x0201), 0x9c },
	{ CCI_REG8(0x0202), 0x00 },
	{ CCI_REG8(0x0203), 0x02 },
	{ CCI_REG8(0x0820), 0x03 },
	{ CCI_REG8(0x0821), 0x81 },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x3929), 0x0f },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x30b8), 0x2a },
	{ CCI_REG8(0x30ba), 0x2e },
	{ CCI_REG8(0x3941), 0x0b },
	{ CCI_REG8(0x3942), 0x41 },
	{ CCI_REG8(0x3400), 0x01 },
	{ CCI_REG8(0x3c0f), 0x01 },
};

struct s5ktab_mode {
	u32 width, height, hts, vts;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

#define S5KTAB_MODE(w, h, ht, vt, r) { w, h, ht, vt, r, ARRAY_SIZE(r) }

static const struct s5ktab_mode s5k4ha_modes[] = {
	S5KTAB_MODE(3264, 2448, 3688, 2516, s5k4ha_mode),
	S5KTAB_MODE(1632, 1224, 3688, 2516, s5k4ha_mode_half),
	S5KTAB_MODE(800, 600, 3688, 2516, s5k4ha_mode_small),
};

static const struct s5ktab_mode s5k5e9_modes[] = {
	S5KTAB_MODE(2576, 1932, 3112, 2030, s5k5e9_mode),
	S5KTAB_MODE(1296, 972, 3112, 2030, s5k5e9_mode_small),
};

struct s5ktab_data {
	const char *name;
	u16 chip_id;
	u32 lanes;
	s64 link_freq;
	u32 code;
	const struct cci_reg_sequence *init;
	unsigned int num_init;
	const struct s5ktab_mode *modes;
	unsigned int num_modes;
};

static const struct s5ktab_data s5k4ha_data = {
	.name = "s5k4ha", .chip_id = 0x48ab,
	.lanes = 4, .link_freq = 792000000, .code = MEDIA_BUS_FMT_SGBRG10_1X10,
	.init = s5k4ha_init, .num_init = ARRAY_SIZE(s5k4ha_init),
	.modes = s5k4ha_modes, .num_modes = ARRAY_SIZE(s5k4ha_modes),
};

static const struct s5ktab_data s5k5e9_data = {
	.name = "s5k5e9", .chip_id = 0x559b,
	.lanes = 2, .link_freq = 897600000, .code = MEDIA_BUS_FMT_SGBRG10_1X10,
	.init = s5k5e9_init, .num_init = ARRAY_SIZE(s5k5e9_init),
	.modes = s5k5e9_modes, .num_modes = ARRAY_SIZE(s5k5e9_modes),
};

struct s5ktab {
	struct device *dev;
	const struct s5ktab_data *data;
	const struct s5ktab_mode *mode;
	struct regmap *regmap;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5ktab_supply_names)];
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure, *hblank, *vblank;
	s64 link_freq[1];
};

static inline struct s5ktab *to_s5ktab(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5ktab, sd);
}

static int s5ktab_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5ktab *s = container_of(ctrl->handler, struct s5ktab, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK)
		__v4l2_ctrl_modify_range(s->exposure, s->exposure->minimum,
					 s->mode->height + ctrl->val - S5KTAB_EXPOSURE_MARGIN,
					 1, s->exposure->default_value);

	if (!pm_runtime_get_if_in_use(s->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s->regmap, S5KTAB_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s->regmap, S5KTAB_REG_AGAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s->regmap, S5KTAB_REG_VTS, s->mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(s->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5ktab_ctrl_ops = {
	.s_ctrl = s5ktab_set_ctrl,
};

static int s5ktab_init_controls(struct s5ktab *s)
{
	const struct s5ktab_data *d = s->data;
	const struct s5ktab_mode *m = s->mode;
	struct v4l2_ctrl_handler *h = &s->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *c;
	s64 rate = div_u64(d->link_freq * 2 * d->lanes, 10);
	int ret;

	v4l2_ctrl_handler_init(h, 8);
	s->link_freq[0] = d->link_freq;
	c = v4l2_ctrl_new_int_menu(h, &s5ktab_ctrl_ops, V4L2_CID_LINK_FREQ, 0, 0, s->link_freq);
	if (c)
		c->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_new_std(h, &s5ktab_ctrl_ops, V4L2_CID_PIXEL_RATE, rate, rate, 1, rate);
	s->hblank = v4l2_ctrl_new_std(h, &s5ktab_ctrl_ops, V4L2_CID_HBLANK, m->hts - m->width,
				      m->hts - m->width, 1, m->hts - m->width);
	if (s->hblank)
		s->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->vblank = v4l2_ctrl_new_std(h, &s5ktab_ctrl_ops, V4L2_CID_VBLANK, m->vts - m->height,
				      S5KTAB_VTS_MAX - m->height, 1, m->vts - m->height);
	v4l2_ctrl_new_std(h, &s5ktab_ctrl_ops, V4L2_CID_ANALOGUE_GAIN, S5KTAB_AGAIN_MIN,
			  S5KTAB_AGAIN_MAX, 1, S5KTAB_AGAIN_MIN);
	s->exposure = v4l2_ctrl_new_std(h, &s5ktab_ctrl_ops, V4L2_CID_EXPOSURE, 2,
					m->vts - S5KTAB_EXPOSURE_MARGIN, 1, m->vts / 4);

	ret = v4l2_fwnode_device_parse(s->dev, &props);
	if (!ret)
		ret = v4l2_ctrl_new_fwnode_properties(h, &s5ktab_ctrl_ops, &props);
	if (!ret)
		ret = h->error;
	if (ret) {
		v4l2_ctrl_handler_free(h);
		return ret;
	}

	s->sd.ctrl_handler = h;
	return 0;
}

static int s5ktab_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct s5ktab *s = to_s5ktab(sd);
	int ret;

	ret = pm_runtime_resume_and_get(s->dev);
	if (ret)
		return ret;

	ret = 0;
	cci_multi_reg_write(s->regmap, s->data->init, s->data->num_init, &ret);
	cci_multi_reg_write(s->regmap, s->mode->regs, s->mode->num_regs, &ret);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	cci_write(s->regmap, S5KTAB_REG_MODE, 1, &ret);
	if (ret) {
		dev_err(s->dev, "failed to start streaming: %d\n", ret);
		pm_runtime_put(s->dev);
	}
	return ret;
}

static int s5ktab_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct s5ktab *s = to_s5ktab(sd);
	int ret = cci_write(s->regmap, S5KTAB_REG_MODE, 0, NULL);

	pm_runtime_put(s->dev);
	return ret;
}

static void s5ktab_fill_format(struct s5ktab *s, const struct s5ktab_mode *m,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s->data->code;
	fmt->width = m->width;
	fmt->height = m->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5ktab_set_fmt(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct s5ktab *s = to_s5ktab(sd);
	const struct s5ktab_mode *m;
	unsigned int i;

	m = &s->data->modes[0];
	for (i = 1; i < s->data->num_modes; i++) {
		const struct s5ktab_mode *c = &s->data->modes[i];

		if (abs((int)c->width - (int)fmt->format.width) +
		    abs((int)c->height - (int)fmt->format.height) <
		    abs((int)m->width - (int)fmt->format.width) +
		    abs((int)m->height - (int)fmt->format.height))
			m = c;
	}
	s5ktab_fill_format(s, m, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY || m == s->mode)
		return 0;

	s->mode = m;
	__v4l2_ctrl_modify_range(s->hblank, m->hts - m->width, m->hts - m->width, 1,
				 m->hts - m->width);
	__v4l2_ctrl_modify_range(s->vblank, m->vts - m->height, S5KTAB_VTS_MAX - m->height, 1,
				 m->vts - m->height);
	__v4l2_ctrl_s_ctrl(s->vblank, m->vts - m->height);
	/*
	 * Keep the exposure, clamped to the new range: the modes of each sensor
	 * share HTS, so it means the same time, and AGC need not start again.
	 */
	__v4l2_ctrl_modify_range(s->exposure, 2, m->vts - S5KTAB_EXPOSURE_MARGIN, 1, m->vts / 4);
	return 0;
}

static int s5ktab_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = to_s5ktab(sd)->data->code;
	return 0;
}

static int s5ktab_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5ktab *s = to_s5ktab(sd);

	if (fse->index >= s->data->num_modes || fse->code != s->data->code)
		return -EINVAL;
	fse->min_width = fse->max_width = s->data->modes[fse->index].width;
	fse->min_height = fse->max_height = s->data->modes[fse->index].height;
	return 0;
}

static int s5ktab_get_selection(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct s5ktab *s = to_s5ktab(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = s->data->modes[0].width;
		sel->r.height = s->data->modes[0].height;
		return 0;
	}
	return -EINVAL;
}

static int s5ktab_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct s5ktab *s = to_s5ktab(sd);

	s5ktab_fill_format(s, s->mode, v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static const struct v4l2_subdev_video_ops s5ktab_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5ktab_pad_ops = {
	.set_fmt = s5ktab_set_fmt,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_selection = s5ktab_get_selection,
	.enum_mbus_code = s5ktab_enum_mbus_code,
	.enum_frame_size = s5ktab_enum_frame_size,
	.enable_streams = s5ktab_enable_streams,
	.disable_streams = s5ktab_disable_streams,
};

static const struct v4l2_subdev_ops s5ktab_subdev_ops = {
	.video = &s5ktab_video_ops,
	.pad = &s5ktab_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5ktab_internal_ops = {
	.init_state = s5ktab_init_state,
};

static const struct media_entity_operations s5ktab_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int s5ktab_power_on(struct device *dev)
{
	struct s5ktab *s = to_s5ktab(dev_get_drvdata(dev));
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(s->supplies), s->supplies);
	if (ret)
		return ret;
	ret = clk_prepare_enable(s->mclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(s->supplies), s->supplies);
		return ret;
	}
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(s->reset, 0);
	usleep_range(20000, 25000);
	return 0;
}

static int s5ktab_power_off(struct device *dev)
{
	struct s5ktab *s = to_s5ktab(dev_get_drvdata(dev));

	gpiod_set_value_cansleep(s->reset, 1);
	clk_disable_unprepare(s->mclk);
	regulator_bulk_disable(ARRAY_SIZE(s->supplies), s->supplies);
	return 0;
}

static int s5ktab_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5ktab *s;
	unsigned int i;
	u64 id = 0;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	s->data = of_device_get_match_data(dev);
	s->mode = &s->data->modes[0];
	v4l2_i2c_subdev_init(&s->sd, client, &s5ktab_subdev_ops);

	s->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s->regmap))
		return PTR_ERR(s->regmap);
	s->mclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(s->mclk))
		return dev_err_probe(dev, PTR_ERR(s->mclk), "no clock\n");
	if (clk_get_rate(s->mclk) != S5KTAB_MCLK)
		return dev_err_probe(dev, -EINVAL, "clock must be 19.2MHz\n");
	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "no reset gpio\n");
	for (i = 0; i < ARRAY_SIZE(s->supplies); i++)
		s->supplies[i].supply = s5ktab_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(s->supplies), s->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "no supplies\n");

	ret = s5ktab_power_on(dev);
	if (ret)
		return ret;
	ret = cci_read(s->regmap, S5KTAB_REG_CHIP_ID, &id, NULL);
	dev_info(dev, "%s chip id %llx, expected %x, read %d\n", s->data->name, id,
		 s->data->chip_id, ret);
	if (ret) {
		dev_err_probe(dev, ret, "sensor does not answer\n");
		goto power_off;
	}

	ret = s5ktab_init_controls(s);
	if (ret)
		goto power_off;

	s->sd.state_lock = s->ctrls.lock;
	s->sd.internal_ops = &s5ktab_internal_ops;
	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.ops = &s5ktab_entity_ops;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto free_ctrls;
	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret)
		goto cleanup_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto cleanup_subdev;
	pm_runtime_idle(dev);
	return 0;

cleanup_subdev:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&s->sd);
cleanup_entity:
	media_entity_cleanup(&s->sd.entity);
free_ctrls:
	v4l2_ctrl_handler_free(&s->ctrls);
power_off:
	s5ktab_power_off(dev);
	return ret;
}

static void s5ktab_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5ktab *s = to_s5ktab(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	pm_runtime_disable(s->dev);
	if (!pm_runtime_status_suspended(s->dev))
		s5ktab_power_off(s->dev);
	pm_runtime_set_suspended(s->dev);
}

static const struct dev_pm_ops s5ktab_pm_ops = {
	SET_RUNTIME_PM_OPS(s5ktab_power_off, s5ktab_power_on, NULL)
};

static const struct of_device_id s5ktab_of_match[] = {
	{ .compatible = "samsung,s5k4ha", .data = &s5k4ha_data },
	{ .compatible = "samsung,s5k5e9", .data = &s5k5e9_data },
	{ }
};
MODULE_DEVICE_TABLE(of, s5ktab_of_match);

static struct i2c_driver s5ktab_driver = {
	.driver = {
		.name = "s5k-tab",
		.pm = &s5ktab_pm_ops,
		.of_match_table = s5ktab_of_match,
	},
	.probe = s5ktab_probe,
	.remove = s5ktab_remove,
};
module_i2c_driver(s5ktab_driver);

MODULE_DESCRIPTION("Samsung S5K4HA and S5K5E9 image sensor driver");
MODULE_LICENSE("GPL");

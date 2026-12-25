// SPDX-License-Identifier: GPL-2.0
/*
 * A V4L2 driver for Sony IMX563 cameras.
 * Copyright (C) 2026 Waveshare International Limited
 *
 * Based on Sony IMX477 camera driver
 * Copyright (C) 2020 Raspberry Pi (Trading) Ltd
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* Registers */
#define IMX563_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX563_CHIP_ID			0x0563

#define IMX563_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX563_MODE_STANDBY		0x00
#define IMX563_MODE_STREAMING		0x01

#define IMX563_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX563_REG_LINE_LENGTH		CCI_REG16(0x0342)
#define IMX563_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX563_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX563_REG_DIGITAL_GAIN		CCI_REG16(0x020e)

#define IMX563_XCLK_FREQ		24000000U

/* Default mode: 4032x3024 RAW10, 4 lanes */
#define IMX563_WIDTH			4032U
#define IMX563_HEIGHT			3024U

#define IMX563_FRAME_LENGTH_DEFAULT	3319U
#define IMX563_LINE_LENGTH		27456U
#define IMX563_HBLANK_REPORT		1697U
#define IMX563_PIXEL_RATE		520800000ULL

#define IMX563_VBLANK_MIN		295
#define IMX563_FRAME_LENGTH_MAX		0xffff

#define IMX563_EXPOSURE_OFFSET		96
#define IMX563_EXPOSURE_MIN		4
#define IMX563_EXPOSURE_STEP		1
#define IMX563_EXPOSURE_DEFAULT		2000

#define IMX563_ANA_GAIN_MIN		0
#define IMX563_ANA_GAIN_MAX		896
#define IMX563_ANA_GAIN_STEP		1
#define IMX563_ANA_GAIN_DEFAULT		0

#define IMX563_DGTL_GAIN_MIN		0x0100
#define IMX563_DGTL_GAIN_MAX		0xffff
#define IMX563_DGTL_GAIN_STEP		1
#define IMX563_DGTL_GAIN_DEFAULT	0x0100

#define IMX563_XCLR_MIN_DELAY_US	10000
#define IMX563_XCLR_DELAY_RANGE_US	1000

struct imx563_reg_list {
	unsigned int num_of_regs;
	const struct cci_reg_sequence *regs;
};

struct imx563_mode {
	unsigned int width;
	unsigned int height;
	struct v4l2_rect crop;
	unsigned int frm_length_default;
	unsigned int line_length;
	unsigned int hblank_report;
	unsigned int vblank_min;
	u64 pixel_rate;
	u64 link_freq;
	struct imx563_reg_list reg_list;
};

/*
 * Full resolution RAW10 mode, 4 lanes, 24 MHz INCK.
 */
static const struct cci_reg_sequence mode_4032x3024_regs[] = {
	{CCI_REG8(0x0136), 0x18},	/* EXCK_FREQ: 24 MHz */
	{CCI_REG8(0x0137), 0x00},
	{CCI_REG8(0x33f0), 0x01},
	{CCI_REG8(0x33f1), 0x0a},
	{CCI_REG8(0x0111), 0x02},
	{CCI_REG8(0x9f00), 0x01},
	{CCI_REG8(0x9f04), 0x02},
	{CCI_REG8(0x9f05), 0x3f},
	{CCI_REG8(0xbc40), 0x03},
	{CCI_REG8(0xbc41), 0x03},
	{CCI_REG8(0xbc4c), 0x03},
	{CCI_REG8(0x0112), 0x0a},
	{CCI_REG8(0x0113), 0x0a},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0222), 0x01},
	{CCI_REG8(0x0340), 0x0c},
	{CCI_REG8(0x0341), 0xf7},
	{CCI_REG8(0x0342), 0x6b},
	{CCI_REG8(0x0343), 0x40},
	{CCI_REG8(0x0900), 0x00},
	{CCI_REG8(0x0901), 0x11},
	{CCI_REG8(0x0902), 0x00},
	{CCI_REG8(0x3004), 0x03},
	{CCI_REG8(0x30a5), 0x00},
	{CCI_REG8(0x30a8), 0x06},
	{CCI_REG8(0x3200), 0x01},
	{CCI_REG8(0x4060), 0x00},
	{CCI_REG8(0x4061), 0x00},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x00},
	{CCI_REG8(0x0347), 0x00},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xbf},
	{CCI_REG8(0x034a), 0x0b},
	{CCI_REG8(0x034b), 0xcf},
	{CCI_REG8(0x034c), 0x0f},
	{CCI_REG8(0x034d), 0xc0},
	{CCI_REG8(0x034e), 0x0b},
	{CCI_REG8(0x034f), 0xd0},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x0f},
	{CCI_REG8(0x040d), 0xc0},
	{CCI_REG8(0x040e), 0x0b},
	{CCI_REG8(0x040f), 0xd0},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xd0},
	{CCI_REG8(0x030b), 0x01},
	{CCI_REG8(0x030d), 0x04},
	{CCI_REG8(0x030e), 0x00},
	{CCI_REG8(0x030f), 0xd9},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x3240), 0x00},
	{CCI_REG8(0x0860), 0x00},
	{CCI_REG8(0x0861), 0x00},
	{CCI_REG8(0x0862), 0x00},
	{CCI_REG8(0x0863), 0x00},
	{CCI_REG8(0x40b8), 0x02},
	{CCI_REG8(0x40b9), 0x26},
	{CCI_REG8(0x40bc), 0x01},
	{CCI_REG8(0x40bd), 0x90},
	{CCI_REG8(0x40be), 0x01},
	{CCI_REG8(0x40bf), 0x90},
	{CCI_REG8(0x0202), 0x0b},
	{CCI_REG8(0x0203), 0xfa},
	{CCI_REG8(0x0224), 0x01},
	{CCI_REG8(0x0225), 0xf4},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x020e), 0x01},
	{CCI_REG8(0x020f), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x0218), 0x01},
	{CCI_REG8(0x0219), 0x00},
	{CCI_REG8(0xdf03), 0x00},
};

/*
 * 2016x1512 RAW10, 4 lanes, 24 MHz INCK.
 */
static const struct cci_reg_sequence mode_2016x1512_regs[] = {
	{CCI_REG8(0x0136), 0x18},
	{CCI_REG8(0x0137), 0x00},
	{CCI_REG8(0x33f0), 0x01},
	{CCI_REG8(0x33f1), 0x0a},
	{CCI_REG8(0x0111), 0x02},
	{CCI_REG8(0x9f00), 0x01},
	{CCI_REG8(0x9f04), 0x02},
	{CCI_REG8(0x9f05), 0x3f},
	{CCI_REG8(0xbc40), 0x03},
	{CCI_REG8(0xbc41), 0x03},
	{CCI_REG8(0xbc4c), 0x03},
	{CCI_REG8(0x0112), 0x0a},
	{CCI_REG8(0x0113), 0x0a},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0222), 0x01},
	{CCI_REG8(0x0340), 0x07},
	{CCI_REG8(0x0341), 0xf6},
	{CCI_REG8(0x0342), 0x3d},
	{CCI_REG8(0x0343), 0x50},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x0902), 0x00},
	{CCI_REG8(0x3004), 0x03},
	{CCI_REG8(0x30a5), 0x00},
	{CCI_REG8(0x30a8), 0x06},
	{CCI_REG8(0x3200), 0x02},
	{CCI_REG8(0x4060), 0x00},
	{CCI_REG8(0x4061), 0x00},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x00},
	{CCI_REG8(0x0347), 0x00},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xbf},
	{CCI_REG8(0x034a), 0x0b},
	{CCI_REG8(0x034b), 0xcf},
	{CCI_REG8(0x034c), 0x07},
	{CCI_REG8(0x034d), 0xe0},
	{CCI_REG8(0x034e), 0x05},
	{CCI_REG8(0x034f), 0xe8},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x07},
	{CCI_REG8(0x040d), 0xe0},
	{CCI_REG8(0x040e), 0x05},
	{CCI_REG8(0x040f), 0xe8},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xf0},
	{CCI_REG8(0x030b), 0x01},
	{CCI_REG8(0x030d), 0x04},
	{CCI_REG8(0x030e), 0x00},
	{CCI_REG8(0x030f), 0xfa},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x3240), 0x00},
	{CCI_REG8(0x0860), 0x00},
	{CCI_REG8(0x0861), 0x00},
	{CCI_REG8(0x0862), 0x00},
	{CCI_REG8(0x0863), 0x00},
	{CCI_REG8(0x40b8), 0x02},
	{CCI_REG8(0x40b9), 0x26},
	{CCI_REG8(0x40bc), 0x01},
	{CCI_REG8(0x40bd), 0x90},
	{CCI_REG8(0x40be), 0x01},
	{CCI_REG8(0x40bf), 0x90},
	{CCI_REG8(0x0202), 0x07},
	{CCI_REG8(0x0203), 0x24},
	{CCI_REG8(0x0224), 0x01},
	{CCI_REG8(0x0225), 0xf4},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x020e), 0x01},
	{CCI_REG8(0x020f), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x0218), 0x01},
	{CCI_REG8(0x0219), 0x00},
	{CCI_REG8(0xdf03), 0x00},
};

/*
 * 1920x1440 RAW10, 4 lanes, 24 MHz INCK.
 */
static const struct cci_reg_sequence mode_1920x1440_regs[] = {
	{CCI_REG8(0x0136), 0x18},
	{CCI_REG8(0x0137), 0x00},
	{CCI_REG8(0x33f0), 0x01},
	{CCI_REG8(0x33f1), 0x0a},
	{CCI_REG8(0x0111), 0x02},
	{CCI_REG8(0x9f00), 0x01},
	{CCI_REG8(0x9f04), 0x02},
	{CCI_REG8(0x9f05), 0x3f},
	{CCI_REG8(0xbc40), 0x03},
	{CCI_REG8(0xbc41), 0x03},
	{CCI_REG8(0xbc4c), 0x03},
	{CCI_REG8(0x0112), 0x0a},
	{CCI_REG8(0x0113), 0x0a},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0222), 0x01},
	{CCI_REG8(0x0340), 0x06},
	{CCI_REG8(0x0341), 0x41},
	{CCI_REG8(0x0342), 0x3e},
	{CCI_REG8(0x0343), 0xe0},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x0902), 0x00},
	{CCI_REG8(0x3004), 0x03},
	{CCI_REG8(0x30a5), 0x00},
	{CCI_REG8(0x30a8), 0x06},
	{CCI_REG8(0x3200), 0x02},
	{CCI_REG8(0x4060), 0x00},
	{CCI_REG8(0x4061), 0x00},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x00},
	{CCI_REG8(0x0347), 0x00},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xbf},
	{CCI_REG8(0x034a), 0x0b},
	{CCI_REG8(0x034b), 0xcf},
	{CCI_REG8(0x034c), 0x07},
	{CCI_REG8(0x034d), 0x80},
	{CCI_REG8(0x034e), 0x05},
	{CCI_REG8(0x034f), 0xa0},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x07},
	{CCI_REG8(0x040d), 0x80},
	{CCI_REG8(0x040e), 0x05},
	{CCI_REG8(0x040f), 0xa0},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x01},
	{CCI_REG8(0x0307), 0x02},
	{CCI_REG8(0x030b), 0x01},
	{CCI_REG8(0x030d), 0x04},
	{CCI_REG8(0x030e), 0x00},
	{CCI_REG8(0x030f), 0xfa},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x3240), 0x00},
	{CCI_REG8(0x0860), 0x00},
	{CCI_REG8(0x0861), 0x00},
	{CCI_REG8(0x0862), 0x00},
	{CCI_REG8(0x0863), 0x00},
	{CCI_REG8(0x40b8), 0x02},
	{CCI_REG8(0x40b9), 0x26},
	{CCI_REG8(0x40bc), 0x01},
	{CCI_REG8(0x40bd), 0x90},
	{CCI_REG8(0x40be), 0x01},
	{CCI_REG8(0x40bf), 0x90},
	{CCI_REG8(0x0202), 0x05},
	{CCI_REG8(0x0203), 0x8c},
	{CCI_REG8(0x0224), 0x01},
	{CCI_REG8(0x0225), 0xf4},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x020e), 0x01},
	{CCI_REG8(0x020f), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x0218), 0x01},
	{CCI_REG8(0x0219), 0x00},
	{CCI_REG8(0xdf03), 0x00},
};



static const struct imx563_mode supported_modes[] = {
	{
		.width = IMX563_WIDTH,
		.height = IMX563_HEIGHT,
		.crop = {
			.left = 0,
			.top = 0,
			.width = IMX563_WIDTH,
			.height = IMX563_HEIGHT,
		},
		.frm_length_default = IMX563_FRAME_LENGTH_DEFAULT,
		.line_length = IMX563_LINE_LENGTH,
		.hblank_report = IMX563_HBLANK_REPORT,
		.vblank_min = IMX563_VBLANK_MIN,
		.pixel_rate = IMX563_PIXEL_RATE,
		.link_freq = 651000000ULL,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_4032x3024_regs),
			.regs = mode_4032x3024_regs,
		},
	},
	{
		/* 2016x1512 at 90 fps, 2x2 binning */
		.width = 2016,
		.height = 1512,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 2016,
			.height = 1512,
		},
		.frm_length_default = 2038,
		.line_length = 15696,
		.hblank_report = 1254,
		.vblank_min = 526,		/* 2038 - 1512 */
		.pixel_rate = 600000000ULL,
		.link_freq = 750000000ULL,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_2016x1512_regs),
			.regs = mode_2016x1512_regs,
		},
	},
	{
		/* 1920x1440 at 120 fps */
		.width = 1920,
		.height = 1440,
		.crop = {
			.left = 0,
			.top = 0,
			.width = 1920,
			.height = 1440,
		},
		.frm_length_default = 1601,
		.line_length = 16096,
		.hblank_report = 1199,
		.vblank_min = 161,		/* 1601 - 1440 */
		.pixel_rate = 600000000ULL,
		.link_freq = 750000000ULL,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_1920x1440_regs),
			.regs = mode_1920x1440_regs,
		},
	},
};

static const s64 imx563_link_freqs[] = {
	135000000, 180000000, 225000000, 270000000, 360000000, 405000000,
	450000000, 498000000, 540000000, 600000000, 651000000, 675000000,
	720000000, 750000000,
};

struct imx563 {
	struct v4l2_subdev sd;
	struct regmap *regmap;
	struct clk *xclk;
	struct regulator_bulk_data supplies[3];

	struct mutex mutex;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *ana_gain;
	struct v4l2_ctrl *dig_gain;

	const struct imx563_mode *mode;
	u32 fmt_code;
	u64 link_freq_value;
	unsigned int num_lanes;

	struct media_pad pad;
};

static inline struct imx563 *to_imx563(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx563, sd);
}

static const char * const imx563_supply_name[] = {
	"VANA",
	"VDIG",
	"VDDL",
};

#define IMX563_NUM_SUPPLIES ARRAY_SIZE(imx563_supply_name)

static int imx563_get_regulators(struct device *dev, struct imx563 *priv)
{
	unsigned int i;

	for (i = 0; i < IMX563_NUM_SUPPLIES; i++)
		priv->supplies[i].supply = imx563_supply_name[i];

	return devm_regulator_bulk_get(dev, IMX563_NUM_SUPPLIES,
				       priv->supplies);
}

static int imx563_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx563 *priv = to_imx563(sd);
	int ret;

	ret = regulator_bulk_enable(IMX563_NUM_SUPPLIES, priv->supplies);
	if (ret) {
		dev_err(dev, "failed to enable regulators\n");
		return ret;
	}

	ret = clk_prepare_enable(priv->xclk);
	if (ret) {
		dev_err(dev, "failed to enable clock\n");
		goto reg_off;
	}

	usleep_range(IMX563_XCLR_MIN_DELAY_US,
		     IMX563_XCLR_MIN_DELAY_US + IMX563_XCLR_DELAY_RANGE_US);

	return 0;

reg_off:
	regulator_bulk_disable(IMX563_NUM_SUPPLIES, priv->supplies);
	return ret;
}

static int imx563_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx563 *priv = to_imx563(sd);

	clk_disable_unprepare(priv->xclk);
	regulator_bulk_disable(IMX563_NUM_SUPPLIES, priv->supplies);

	return 0;
}

static void imx563_adjust_exposure_range(struct imx563 *priv)
{
	int exposure_max, exposure_def;

	exposure_max = priv->mode->height + priv->vblank->val -
		       IMX563_EXPOSURE_OFFSET;
	exposure_def = min(exposure_max, priv->exposure->val);
	__v4l2_ctrl_modify_range(priv->exposure, priv->exposure->minimum,
				 exposure_max, priv->exposure->step,
				 exposure_def);
}

static int imx563_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx563 *priv = container_of(ctrl->handler, struct imx563,
					   ctrl_handler);
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK)
		imx563_adjust_exposure_range(priv);

	if (pm_runtime_get_if_in_use(&client->dev) == 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_LINK_FREQ:
		priv->link_freq_value = imx563_link_freqs[ctrl->val];
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(priv->regmap, IMX563_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(priv->regmap, IMX563_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(priv->regmap, IMX563_REG_DIGITAL_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(priv->regmap, IMX563_REG_FRAME_LENGTH,
				priv->mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_HBLANK:
		ret = cci_write(priv->regmap, IMX563_REG_LINE_LENGTH,
				priv->mode->width + ctrl->val, NULL);
		break;
	default:
		break;
	}

	pm_runtime_mark_last_busy(&client->dev);
	pm_runtime_put_autosuspend(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx563_ctrl_ops = {
	.s_ctrl = imx563_set_ctrl,
};

/*
 * Update the control ranges after a mode change. Called with priv->mutex
 * held, hence the unlocked __v4l2_ctrl_* variants.
 */
static void imx563_update_controls(struct imx563 *priv)
{
	const struct imx563_mode *m = priv->mode;
	unsigned int lf_idx = 0, j;

	for (j = 0; j < ARRAY_SIZE(imx563_link_freqs); j++)
		if (imx563_link_freqs[j] == (s64)m->link_freq) {
			lf_idx = j;
			break;
		}

	priv->link_freq_value = m->link_freq;

	__v4l2_ctrl_modify_range(priv->pixel_rate, m->pixel_rate,
				 m->pixel_rate, 1, m->pixel_rate);
	__v4l2_ctrl_modify_range(priv->vblank, m->vblank_min,
				 IMX563_FRAME_LENGTH_MAX - m->height, 1,
				 m->frm_length_default - m->height);
	/*
	 * Reset vblank explicitly: __v4l2_ctrl_modify_range() keeps the current
	 * value if it still falls within the new range.
	 */
	__v4l2_ctrl_s_ctrl(priv->vblank, m->frm_length_default - m->height);
	__v4l2_ctrl_modify_range(priv->hblank, m->hblank_report,
				 m->hblank_report, 1, m->hblank_report);
	__v4l2_ctrl_modify_range(priv->exposure, IMX563_EXPOSURE_MIN,
				 m->frm_length_default - IMX563_EXPOSURE_OFFSET,
				 IMX563_EXPOSURE_STEP, IMX563_EXPOSURE_DEFAULT);
	__v4l2_ctrl_s_ctrl(priv->link_freq, lf_idx);

	dev_dbg(priv->sd.dev, "mode %ux%u pixel_rate %llu link %llu\n",
		m->width, m->height, m->pixel_rate, m->link_freq);
}

static int imx563_init_controls(struct imx563 *priv)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &priv->ctrl_handler;
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);
	struct v4l2_fwnode_device_properties props;
	unsigned int hblank;
	int ret;

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (ret)
		return ret;

	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 8);
	if (ret)
		return ret;

	mutex_init(&priv->mutex);
	ctrl_hdlr->lock = &priv->mutex;

	priv->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &imx563_ctrl_ops,
					     V4L2_CID_PIXEL_RATE,
					     priv->mode->pixel_rate,
					     priv->mode->pixel_rate, 1,
					     priv->mode->pixel_rate);
	if (priv->pixel_rate)
		priv->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	{
		unsigned int lf_idx = 0, j;

		for (j = 0; j < ARRAY_SIZE(imx563_link_freqs); j++)
			if (imx563_link_freqs[j] == (s64)priv->link_freq_value) {
				lf_idx = j;
				break;
			}
		priv->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr,
							 &imx563_ctrl_ops,
							 V4L2_CID_LINK_FREQ,
							 ARRAY_SIZE(imx563_link_freqs) - 1,
							 lf_idx,
							 imx563_link_freqs);
	}

	priv->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx563_ctrl_ops,
					 V4L2_CID_VBLANK, priv->mode->vblank_min,
					 IMX563_FRAME_LENGTH_MAX - priv->mode->height,
					 1, priv->mode->frm_length_default -
						 priv->mode->height);

	/*
	 * The line length is fixed by the register sequence; report hblank in
	 * V4L2 pixel-rate units so userspace computes the correct line time.
	 */
	hblank = priv->mode->hblank_report;
	priv->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx563_ctrl_ops,
					 V4L2_CID_HBLANK, hblank, hblank, 1,
					 hblank);

	priv->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx563_ctrl_ops,
					   V4L2_CID_EXPOSURE,
					   IMX563_EXPOSURE_MIN,
					   priv->mode->frm_length_default -
						   IMX563_EXPOSURE_OFFSET,
					   IMX563_EXPOSURE_STEP,
					   IMX563_EXPOSURE_DEFAULT);

	priv->ana_gain = v4l2_ctrl_new_std(ctrl_hdlr, &imx563_ctrl_ops,
					   V4L2_CID_ANALOGUE_GAIN,
					   IMX563_ANA_GAIN_MIN,
					   IMX563_ANA_GAIN_MAX,
					   IMX563_ANA_GAIN_STEP,
					   IMX563_ANA_GAIN_DEFAULT);

	priv->dig_gain = v4l2_ctrl_new_std(ctrl_hdlr, &imx563_ctrl_ops,
					   V4L2_CID_DIGITAL_GAIN,
					   IMX563_DGTL_GAIN_MIN,
					   IMX563_DGTL_GAIN_MAX,
					   IMX563_DGTL_GAIN_STEP,
					   IMX563_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx563_ctrl_ops, &props);

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(&client->dev, "control init failed (%d)\n", ret);
		goto error;
	}

	priv->sd.ctrl_handler = ctrl_hdlr;

	mutex_lock(&priv->mutex);
	imx563_adjust_exposure_range(priv);
	mutex_unlock(&priv->mutex);

	return 0;

error:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	mutex_destroy(&priv->mutex);
	return ret;
}

static void imx563_free_controls(struct imx563 *priv)
{
	v4l2_ctrl_handler_free(priv->sd.ctrl_handler);
	mutex_destroy(&priv->mutex);
}

static int imx563_start_streaming(struct imx563 *priv)
{
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);
	const struct imx563_reg_list *reg_list = &priv->mode->reg_list;
	int ret;

	ret = cci_write(priv->regmap, IMX563_REG_MODE_SELECT,
			IMX563_MODE_STANDBY, NULL);
	if (ret)
		return ret;

	ret = cci_multi_reg_write(priv->regmap, reg_list->regs,
				  reg_list->num_of_regs, NULL);
	if (ret) {
		dev_err(&client->dev, "failed to set mode\n");
		return ret;
	}

	/*
	 * Let the sensor derive the D-PHY timings from the requested bit rate.
	 * 0x0808 is the D-PHY control register and 0x0820 holds the total bit
	 * rate in 16.16 fixed point (651 MHz * 2 DDR * 4 lanes).
	 */
	cci_write(priv->regmap, CCI_REG8(0x0808), 0x00, &ret);
	cci_write(priv->regmap, CCI_REG32(0x0820),
		  (u32)((priv->link_freq_value / 1000000) * 2 * priv->num_lanes) << 16,
		  &ret);
	if (ret)
		return ret;

	ret = cci_write(priv->regmap, CCI_REG8(0x0114),
			priv->num_lanes == 4 ? 0x03 : 0x01, NULL);
	if (ret)
		return ret;

	ret = cci_write(priv->regmap, IMX563_REG_FRAME_LENGTH,
			priv->mode->height + priv->vblank->val, NULL);
	if (ret)
		return ret;

	ret = cci_write(priv->regmap, IMX563_REG_EXPOSURE,
			priv->exposure->val, NULL);
	if (ret)
		return ret;

	ret = cci_write(priv->regmap, IMX563_REG_ANALOG_GAIN,
			priv->ana_gain->val, NULL);
	if (ret)
		return ret;

	ret = cci_write(priv->regmap, IMX563_REG_DIGITAL_GAIN,
			priv->dig_gain->val, NULL);
	if (ret)
		return ret;

	ret = cci_write(priv->regmap, IMX563_REG_MODE_SELECT,
			IMX563_MODE_STREAMING, NULL);
	if (ret)
		return ret;

	return 0;
}

static void imx563_stop_streaming(struct imx563 *priv)
{
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);

	if (cci_write(priv->regmap, IMX563_REG_MODE_SELECT,
		      IMX563_MODE_STANDBY, NULL))
		dev_err(&client->dev, "failed to set stream mode\n");
}

static int imx563_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx563 *priv = to_imx563(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret = 0;

	mutex_lock(&priv->mutex);

	if (enable) {
		ret = pm_runtime_resume_and_get(&client->dev);
		if (ret < 0)
			goto unlock;

		ret = imx563_start_streaming(priv);
		if (ret) {
			pm_runtime_put(&client->dev);
			goto unlock;
		}
	} else {
		imx563_stop_streaming(priv);
		pm_runtime_put(&client->dev);
	}

unlock:
	mutex_unlock(&priv->mutex);
	return ret;
}

static int imx563_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;

	return 0;
}

static int imx563_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static void imx563_fill_format(struct imx563 *priv, struct v4l2_mbus_framefmt *fmt)
{
	memset(fmt, 0, sizeof(*fmt));
	fmt->width = priv->mode->width;
	fmt->height = priv->mode->height;
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static int imx563_get_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx563 *priv = to_imx563(sd);

	mutex_lock(&priv->mutex);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		fmt->format = *v4l2_subdev_state_get_format(sd_state, fmt->pad);
	else
		imx563_fill_format(priv, &fmt->format);

	mutex_unlock(&priv->mutex);
	return 0;
}

static int imx563_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx563 *priv = to_imx563(sd);
	struct v4l2_mbus_framefmt *framefmt;

	mutex_lock(&priv->mutex);

	priv->mode = v4l2_find_nearest_size(supported_modes,
					    ARRAY_SIZE(supported_modes),
					    width, height,
					    fmt->format.width,
					    fmt->format.height);
	priv->fmt_code = MEDIA_BUS_FMT_SRGGB10_1X10;
	imx563_fill_format(priv, &fmt->format);
	imx563_update_controls(priv);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		framefmt = v4l2_subdev_state_get_format(sd_state, fmt->pad);
		*framefmt = fmt->format;
	}

	mutex_unlock(&priv->mutex);
	return 0;
}

static int imx563_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	struct imx563 *priv = to_imx563(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		mutex_lock(&priv->mutex);
		sel->r = priv->mode->crop;
		mutex_unlock(&priv->mutex);
		return 0;

	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX563_WIDTH;
		sel->r.height = IMX563_HEIGHT;
		return 0;

	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX563_WIDTH;
		sel->r.height = IMX563_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static const struct v4l2_subdev_video_ops imx563_video_ops = {
	.s_stream = imx563_set_stream,
};

static const struct v4l2_subdev_pad_ops imx563_pad_ops = {
	.enum_mbus_code = imx563_enum_mbus_code,
	.enum_frame_size = imx563_enum_frame_size,
	.get_fmt = imx563_get_pad_format,
	.set_fmt = imx563_set_pad_format,
	.get_selection = imx563_get_selection,
};

static const struct v4l2_subdev_ops imx563_subdev_ops = {
	.video = &imx563_video_ops,
	.pad = &imx563_pad_ops,
};

static int imx563_check_hwcfg(struct device *dev, struct imx563 *priv)
{
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint ep_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY
	};
	int ret = -EINVAL;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint) {
		dev_err(dev, "endpoint node not found\n");
		return -EINVAL;
	}

	if (v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep_cfg)) {
		dev_err(dev, "could not parse endpoint\n");
		goto error_out;
	}

	priv->num_lanes = ep_cfg.bus.mipi_csi2.num_data_lanes;
	if (priv->num_lanes != 2 && priv->num_lanes != 4) {
		dev_err(dev, "only 2 or 4 data lanes are supported, DT has %u\n",
			priv->num_lanes);
		goto error_out;
	}

	if (!ep_cfg.nr_of_link_frequencies) {
		dev_err(dev, "link-frequency property not found in DT\n");
		goto error_out;
	}

	/*
	 * 1302 Mbps/lane (651 MHz DDR bit clock), as set by the IOP PLL
	 * configuration (24 MHz / 4 * 217).
	 */
	priv->link_freq_value = 651000000;

	ret = 0;

error_out:
	v4l2_fwnode_endpoint_free(&ep_cfg);
	fwnode_handle_put(endpoint);

	return ret;
}

static int imx563_identify(struct imx563 *priv)
{
	struct i2c_client *client = v4l2_get_subdevdata(&priv->sd);
	u64 chip_id = 0;
	int ret;

	ret = cci_read(priv->regmap, IMX563_REG_CHIP_ID, &chip_id, NULL);
	if (ret) {
		dev_err(&client->dev, "failed to read chip id (%d)\n", ret);
		return ret;
	}

	dev_info(&client->dev, "chip id 0x%04llx (expected 0x%04x)\n",
		 chip_id, IMX563_CHIP_ID);

	if (chip_id != IMX563_CHIP_ID)
		dev_warn(&client->dev, "unexpected chip id, continuing anyway\n");

	return 0;
}

static const struct of_device_id imx563_dt_ids[] = {
	{ .compatible = "sony,imx563" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx563_dt_ids);

static int imx563_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx563 *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	v4l2_i2c_subdev_init(&priv->sd, client, &imx563_subdev_ops);

	priv->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(priv->regmap)) {
		ret = PTR_ERR(priv->regmap);
		dev_err(dev, "failed to initialise CCI: %d\n", ret);
		return ret;
	}

	ret = imx563_check_hwcfg(dev, priv);
	if (ret)
		return ret;

	priv->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->xclk)) {
		dev_err(dev, "failed to get xclk\n");
		return PTR_ERR(priv->xclk);
	}

	if (clk_get_rate(priv->xclk) != IMX563_XCLK_FREQ)
		dev_warn(dev, "xclk is %lu Hz, expected %u Hz\n",
			 clk_get_rate(priv->xclk), IMX563_XCLK_FREQ);

	ret = imx563_get_regulators(dev, priv);
	if (ret) {
		dev_err(dev, "failed to get regulators\n");
		return ret;
	}

	ret = imx563_power_on(dev);
	if (ret)
		return ret;

	ret = imx563_identify(priv);
	if (ret)
		goto error_power_off;

	priv->mode = &supported_modes[0];
	priv->link_freq_value = priv->mode->link_freq;
	priv->fmt_code = MEDIA_BUS_FMT_SRGGB10_1X10;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 5000);
	pm_runtime_use_autosuspend(dev);

	ret = imx563_init_controls(priv);
	if (ret)
		goto error_power_off;

	priv->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			  V4L2_SUBDEV_FL_HAS_EVENTS;
	priv->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	priv->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&priv->sd.entity, 1, &priv->pad);
	if (ret) {
		dev_err(dev, "failed to init entity pads: %d\n", ret);
		goto error_handler_free;
	}

	ret = v4l2_async_register_subdev_sensor(&priv->sd);
	if (ret < 0) {
		dev_err(dev, "failed to register sensor sub-device: %d\n", ret);
		goto error_media_entity;
	}

	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);

	return 0;

error_media_entity:
	media_entity_cleanup(&priv->sd.entity);

error_handler_free:
	imx563_free_controls(priv);

error_power_off:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	imx563_power_off(dev);

	return ret;
}

static void imx563_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx563 *priv = to_imx563(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	imx563_free_controls(priv);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx563_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops imx563_pm_ops = {
	SET_RUNTIME_PM_OPS(imx563_power_off, imx563_power_on, NULL)
};

static struct i2c_driver imx563_i2c_driver = {
	.driver = {
		.name = "imx563",
		.of_match_table = imx563_dt_ids,
		.pm = &imx563_pm_ops,
	},
	.probe = imx563_probe,
	.remove = imx563_remove,
};

module_i2c_driver(imx563_i2c_driver);

MODULE_AUTHOR("Waveshare Team <support@waveshare.com>");
MODULE_DESCRIPTION("Sony IMX563 sensor driver");
MODULE_LICENSE("GPL");

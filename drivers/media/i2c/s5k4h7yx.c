// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the Samsung S5K4H7YX 8MP CMOS image sensor.
 *
 * The sensor exposes a 16-bit big-endian register address space over a
 * MIPI CCI (I2C-compatible) control bus and a 4-lane MIPI CSI-2 output.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define S5K4H7YX_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K4H7YX_CHIP_ID		0x487b
#define S5K4H7YX_REG_REVISION		CCI_REG8(0x0002)
#define S5K4H7YX_REG_STREAMING		CCI_REG8(0x0100)
#define S5K4H7YX_REG_FLIP		CCI_REG8(0x0101)
#define S5K4H7YX_FLIP_H_MASK		BIT(0)
#define S5K4H7YX_FLIP_V_MASK		BIT(1)
#define S5K4H7YX_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K4H7YX_REG_GAIN		CCI_REG16(0x0204)
#define S5K4H7YX_REG_VTS		CCI_REG16(0x0340)
#define S5K4H7YX_REG_HTS		CCI_REG16(0x0342)
#define S5K4H7YX_REG_TEST_PATTERN	CCI_REG16(0x0600)

#define S5K4H7YX_EXPOSURE_MIN		4
#define S5K4H7YX_EXPOSURE_MARGIN	4
#define S5K4H7YX_EXPOSURE_DEFAULT	520
#define S5K4H7YX_GAIN_MIN		32
#define S5K4H7YX_GAIN_MAX		512
#define S5K4H7YX_GAIN_DEFAULT		32
#define S5K4H7YX_VTS_MAX		0xffff
#define S5K4H7YX_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10
#define S5K4H7YX_DATA_LANES		4
#define S5K4H7YX_RGB_DEPTH		10
#define S5K4H7YX_DEFAULT_CLK_FREQ	(24 * HZ_PER_MHZ)
#define S5K4H7YX_LINK_FREQ		(350 * HZ_PER_MHZ)
#define S5K4H7YX_PIXEL_RATE		280000000
#define S5K4H7YX_NATIVE_WIDTH		3264
#define S5K4H7YX_NATIVE_HEIGHT		2448
#define S5K4H7YX_SLEEP_US		(1 * USEC_PER_MSEC)
#define S5K4H7YX_WAKE_US		(5 * USEC_PER_MSEC)

static const char *const s5k4h7yx_supply_name[] = {
	"dovdd",
	"avdd",
	"dvdd",
};

static const char *const s5k4h7yx_test_pattern_menu[] = {
	"No pattern",
	"Solid color",
	"Color bars",
	"Fade to grey",
	"PN9",
};

static const s64 s5k4h7yx_link_freq_menu[] = {
	S5K4H7YX_LINK_FREQ,
};

static const struct cci_reg_sequence s5k4h7yx_init_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0b05), 0x01 },
	{ CCI_REG8(0x3074), 0x06 },
	{ CCI_REG8(0x3075), 0x2f },
	{ CCI_REG8(0x308a), 0x20 },
	{ CCI_REG8(0x308b), 0x08 },
	{ CCI_REG8(0x308c), 0x0b },
	{ CCI_REG8(0x3081), 0x07 },
	{ CCI_REG8(0x307b), 0x85 },
	{ CCI_REG8(0x307a), 0x0a },
	{ CCI_REG8(0x3079), 0x0a },
	{ CCI_REG8(0x306e), 0x71 },
	{ CCI_REG8(0x306f), 0x28 },
	{ CCI_REG8(0x301f), 0x20 },
	{ CCI_REG8(0x306b), 0x9a },
	{ CCI_REG8(0x3091), 0x1f },
	{ CCI_REG8(0x30c4), 0x06 },
	{ CCI_REG8(0x3200), 0x09 },
	{ CCI_REG8(0x306a), 0x79 },
	{ CCI_REG8(0x30b0), 0xff },
	{ CCI_REG8(0x306d), 0x08 },
	{ CCI_REG8(0x3080), 0x00 },
	{ CCI_REG8(0x3929), 0x3f },
	{ CCI_REG8(0x3084), 0x16 },
	{ CCI_REG8(0x3070), 0x0f },
	{ CCI_REG8(0x3b45), 0x01 },
	{ CCI_REG8(0x30c2), 0x05 },
	{ CCI_REG8(0x3069), 0x87 },
	{ CCI_REG8(0x3924), 0x7f },
	{ CCI_REG8(0x3925), 0xfd },
	{ CCI_REG8(0x3c08), 0xff },
	{ CCI_REG8(0x3c09), 0xff },
	{ CCI_REG8(0x3c31), 0xff },
	{ CCI_REG8(0x3c32), 0xff },
	{ CCI_REG8(0x0a02), 0x14 },
};

static const struct cci_reg_sequence s5k4h7yx_preview_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x8c },
	{ CCI_REG8(0x030d), 0x06 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xaf },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c1c), 0x05 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0820), 0x02 },
	{ CCI_REG8(0x0821), 0xbc },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3906), 0x00 },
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
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x03 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xe2 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0x68 },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0xd8 },
	{ CCI_REG8(0x0202), 0x02 },
	{ CCI_REG8(0x0203), 0x08 },
	{ CCI_REG8(0x3400), 0x01 },
	{ CCI_REG8(0x0100), 0x01 },
};

static const struct cci_reg_sequence s5k4h7yx_capture_regs[] = {
	{ CCI_REG8(0x0100), 0x00 },
	{ CCI_REG8(0x0136), 0x18 },
	{ CCI_REG8(0x0137), 0x00 },
	{ CCI_REG8(0x0305), 0x06 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x8c },
	{ CCI_REG8(0x030d), 0x06 },
	{ CCI_REG8(0x030e), 0x00 },
	{ CCI_REG8(0x030f), 0xaf },
	{ CCI_REG8(0x3c1f), 0x00 },
	{ CCI_REG8(0x3c17), 0x00 },
	{ CCI_REG8(0x3c1c), 0x05 },
	{ CCI_REG8(0x3c1d), 0x15 },
	{ CCI_REG8(0x0301), 0x04 },
	{ CCI_REG8(0x0820), 0x02 },
	{ CCI_REG8(0x0821), 0xbc },
	{ CCI_REG8(0x0822), 0x00 },
	{ CCI_REG8(0x0823), 0x00 },
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x3906), 0x04 },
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
	{ CCI_REG8(0x0900), 0x00 },
	{ CCI_REG8(0x0901), 0x00 },
	{ CCI_REG8(0x0381), 0x01 },
	{ CCI_REG8(0x0383), 0x01 },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0101), 0x00 },
	{ CCI_REG8(0x0340), 0x09 },
	{ CCI_REG8(0x0341), 0xe2 },
	{ CCI_REG8(0x0342), 0x0e },
	{ CCI_REG8(0x0343), 0x68 },
	{ CCI_REG8(0x0200), 0x0d },
	{ CCI_REG8(0x0201), 0xd8 },
	{ CCI_REG8(0x0202), 0x02 },
	{ CCI_REG8(0x0203), 0x08 },
	{ CCI_REG8(0x3400), 0x01 },
	{ CCI_REG8(0x0100), 0x01 },
};

struct s5k4h7yx_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_def;
	u32 vts_min;
	const struct cci_reg_sequence *regs;
	u32 num_regs;
};

static const struct s5k4h7yx_mode s5k4h7yx_modes[] = {
	{
		.width = S5K4H7YX_NATIVE_WIDTH,
		.height = S5K4H7YX_NATIVE_HEIGHT,
		.hts = 3688,
		.vts_def = 2530,
		.vts_min = 2530,
		.regs = s5k4h7yx_capture_regs,
		.num_regs = ARRAY_SIZE(s5k4h7yx_capture_regs),
	}, {
		.width = 1632,
		.height = 1224,
		.hts = 3688,
		.vts_def = 2530,
		.vts_min = 2530,
		.regs = s5k4h7yx_preview_regs,
		.num_regs = ARRAY_SIZE(s5k4h7yx_preview_regs),
	},
};

struct s5k4h7yx {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;

	struct clk *xclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5k4h7yx_supply_name)];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;

	unsigned long link_freq_bitmap;
	const struct s5k4h7yx_mode *cur_mode;
};

static inline struct s5k4h7yx *to_s5k4h7yx(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k4h7yx, sd);
}

static int s5k4h7yx_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4h7yx *sensor = to_s5k4h7yx(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	if (sensor->pwdn_gpio)
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 1);

	ret = regulator_enable(sensor->supplies[0].consumer);
	if (ret)
		return ret;
	usleep_range(S5K4H7YX_SLEEP_US, S5K4H7YX_SLEEP_US + 500);

	ret = regulator_enable(sensor->supplies[1].consumer);
	if (ret)
		goto err_avdd;
	usleep_range(S5K4H7YX_SLEEP_US, S5K4H7YX_SLEEP_US + 500);

	ret = regulator_enable(sensor->supplies[2].consumer);
	if (ret)
		goto err_dvdd;
	usleep_range(S5K4H7YX_SLEEP_US, S5K4H7YX_SLEEP_US + 500);

	ret = clk_prepare_enable(sensor->xclk);
	if (ret)
		goto err_clk;

	usleep_range(S5K4H7YX_SLEEP_US, S5K4H7YX_SLEEP_US + 500);

	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	if (sensor->pwdn_gpio)
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 0);
	usleep_range(S5K4H7YX_WAKE_US, S5K4H7YX_WAKE_US + 1000);

	return 0;

err_clk:
	regulator_disable(sensor->supplies[2].consumer);
err_dvdd:
	regulator_disable(sensor->supplies[1].consumer);
err_avdd:
	regulator_disable(sensor->supplies[0].consumer);
	return ret;
}

static int s5k4h7yx_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4h7yx *sensor = to_s5k4h7yx(sd);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	if (sensor->pwdn_gpio)
		gpiod_set_value_cansleep(sensor->pwdn_gpio, 1);
	usleep_range(S5K4H7YX_SLEEP_US, S5K4H7YX_SLEEP_US + 500);

	clk_disable_unprepare(sensor->xclk);
	regulator_disable(sensor->supplies[2].consumer);
	regulator_disable(sensor->supplies[1].consumer);
	regulator_disable(sensor->supplies[0].consumer);

	return 0;
}

static int s5k4h7yx_identify(struct s5k4h7yx *sensor)
{
	u64 chip_id, rev;
	int ret;

	ret = cci_read(sensor->regmap, S5K4H7YX_REG_CHIP_ID, &chip_id, NULL);
	if (ret)
		return ret;

	if (chip_id != S5K4H7YX_CHIP_ID) {
		dev_err(sensor->dev, "chip id mismatch: 0x%04x != 0x%04llx\n",
			S5K4H7YX_CHIP_ID, chip_id);
		return -ENXIO;
	}

	ret = cci_read(sensor->regmap, S5K4H7YX_REG_REVISION, &rev, NULL);
	if (ret)
		return ret;

	dev_info(sensor->dev, "chip id 0x%04llx, rev 0x%02llx\n", chip_id, rev);

	return 0;
}

static int s5k4h7yx_start_streaming(struct s5k4h7yx *sensor)
{
	int ret;

	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0)
		return ret;

	ret = cci_multi_reg_write(sensor->regmap, s5k4h7yx_init_regs,
				  ARRAY_SIZE(s5k4h7yx_init_regs), NULL);
	if (ret)
		goto err_rpm_put;

	ret = cci_multi_reg_write(sensor->regmap, sensor->cur_mode->regs,
				  sensor->cur_mode->num_regs, NULL);
	if (ret)
		goto err_rpm_put;

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrls);
	if (ret)
		goto err_rpm_put;

	ret = cci_write(sensor->regmap, S5K4H7YX_REG_STREAMING, 1, NULL);
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put(sensor->dev);
	return ret;
}

static int s5k4h7yx_stop_streaming(struct s5k4h7yx *sensor)
{
	int ret;

	ret = cci_write(sensor->regmap, S5K4H7YX_REG_STREAMING, 0, NULL);
	if (ret)
		dev_err(sensor->dev, "failed to stop streaming: %d\n", ret);

	pm_runtime_put(sensor->dev);
	return ret;
}

static int s5k4h7yx_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5k4h7yx *sensor = to_s5k4h7yx(sd);
	struct v4l2_subdev_state *state;
	int ret;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (enable)
		ret = s5k4h7yx_start_streaming(sensor);
	else
		ret = s5k4h7yx_stop_streaming(sensor);

	v4l2_subdev_unlock_state(state);

	return ret;
}

static int s5k4h7yx_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = S5K4H7YX_MBUS_CODE;

	return 0;
}

static int s5k4h7yx_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->code != S5K4H7YX_MBUS_CODE)
		return -EINVAL;

	if (fse->index >= ARRAY_SIZE(s5k4h7yx_modes))
		return -EINVAL;

	fse->min_width = s5k4h7yx_modes[fse->index].width;
	fse->max_width = s5k4h7yx_modes[fse->index].width;
	fse->min_height = s5k4h7yx_modes[fse->index].height;
	fse->max_height = s5k4h7yx_modes[fse->index].height;

	return 0;
}

static void s5k4h7yx_update_pad_format(const struct s5k4h7yx_mode *mode,
				       struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = S5K4H7YX_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(fmt->colorspace);
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k4h7yx_update_cur_mode_controls(struct s5k4h7yx *sensor,
					     const struct s5k4h7yx_mode *mode)
{
	s64 exposure_max, h_blank;
	int ret;

	ret = __v4l2_ctrl_modify_range(sensor->vblank,
				       mode->vts_min - mode->height,
				       S5K4H7YX_VTS_MAX - mode->height, 1,
				       mode->vts_def - mode->height);
	if (ret)
		return ret;

	h_blank = mode->hts - mode->width;
	ret = __v4l2_ctrl_modify_range(sensor->hblank,
				       h_blank, h_blank, 1, h_blank);
	if (ret)
		return ret;

	exposure_max = mode->vts_def - S5K4H7YX_EXPOSURE_MARGIN;
	ret = __v4l2_ctrl_modify_range(sensor->exposure,
				       S5K4H7YX_EXPOSURE_MIN, exposure_max, 1,
				       S5K4H7YX_EXPOSURE_DEFAULT);
	if (ret)
		return ret;

	return 0;
}

static int s5k4h7yx_set_format(struct v4l2_subdev *sd,
			       const struct v4l2_subdev_client_info *ci,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_format *fmt)
{
	struct s5k4h7yx *sensor = to_s5k4h7yx(sd);
	struct v4l2_mbus_framefmt *mbus_fmt;
	struct v4l2_rect *crop;
	const struct s5k4h7yx_mode *mode;

	mode = v4l2_find_nearest_size(s5k4h7yx_modes,
				      ARRAY_SIZE(s5k4h7yx_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);

	crop = v4l2_subdev_state_get_crop(state, 0);
	crop->width = mode->width;
	crop->height = mode->height;

	s5k4h7yx_update_pad_format(mode, &fmt->format);
	mbus_fmt = v4l2_subdev_state_get_format(state, 0);
	*mbus_fmt = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		return 0;

	sensor->cur_mode = mode;

	return s5k4h7yx_update_cur_mode_controls(sensor, mode);
}

static int s5k4h7yx_get_selection(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		break;
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = S5K4H7YX_NATIVE_WIDTH;
		sel->r.height = S5K4H7YX_NATIVE_HEIGHT;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int s5k4h7yx_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = 0,
		.format = {
			.code = S5K4H7YX_MBUS_CODE,
			.width = S5K4H7YX_NATIVE_WIDTH,
			.height = S5K4H7YX_NATIVE_HEIGHT,
		},
	};

	return s5k4h7yx_set_format(sd, NULL, state, &fmt);
}

static const struct v4l2_subdev_video_ops s5k4h7yx_video_ops = {
	.s_stream = s5k4h7yx_s_stream,
};

static const struct v4l2_subdev_pad_ops s5k4h7yx_pad_ops = {
	.enum_mbus_code = s5k4h7yx_enum_mbus_code,
	.enum_frame_size = s5k4h7yx_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k4h7yx_set_format,
	.get_selection = s5k4h7yx_get_selection,
};

static const struct v4l2_subdev_ops s5k4h7yx_subdev_ops = {
	.video = &s5k4h7yx_video_ops,
	.pad = &s5k4h7yx_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k4h7yx_internal_ops = {
	.init_state = s5k4h7yx_init_state,
};

static int s5k4h7yx_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k4h7yx *sensor =
		container_of(ctrl->handler, struct s5k4h7yx, ctrls);
	s64 exposure_max;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		exposure_max = sensor->cur_mode->height + ctrl->val -
			       S5K4H7YX_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum,
					 exposure_max, sensor->exposure->step,
					 exposure_max);
	}

	if (!pm_runtime_get_if_active(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(sensor->regmap, S5K4H7YX_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(sensor->regmap, S5K4H7YX_REG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(sensor->regmap, S5K4H7YX_REG_VTS,
				sensor->cur_mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_HFLIP:
		ret = cci_update_bits(sensor->regmap, S5K4H7YX_REG_FLIP,
				      S5K4H7YX_FLIP_H_MASK,
				      ctrl->val ? S5K4H7YX_FLIP_H_MASK : 0,
				      NULL);
		break;
	case V4L2_CID_VFLIP:
		ret = cci_update_bits(sensor->regmap, S5K4H7YX_REG_FLIP,
				      S5K4H7YX_FLIP_V_MASK,
				      ctrl->val ? S5K4H7YX_FLIP_V_MASK : 0,
				      NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->regmap, S5K4H7YX_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	default:
		break;
	}

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k4h7yx_ctrl_ops = {
	.s_ctrl = s5k4h7yx_set_ctrl,
};

static int s5k4h7yx_init_controls(struct s5k4h7yx *sensor)
{
	const struct s5k4h7yx_mode *mode = &s5k4h7yx_modes[0];
	const struct v4l2_ctrl_ops *ops = &s5k4h7yx_ctrl_ops;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *ctrl_hdlr = &sensor->ctrls;
	struct v4l2_ctrl *link_freq, *pixel_rate, *vblank, *hblank;
	s64 exposure_max, h_blank;
	int ret;

	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 9);
	if (ret)
		return ret;

	sensor->hflip = v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_HFLIP,
					  0, 1, 1, 0);
	sensor->vflip = v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_VFLIP,
					  0, 1, 1, 0);
	v4l2_ctrl_cluster(2, &sensor->hflip);

	link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, ops, V4L2_CID_LINK_FREQ,
					   ARRAY_SIZE(s5k4h7yx_link_freq_menu) - 1,
					   0, s5k4h7yx_link_freq_menu);
	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_PIXEL_RATE, 0,
				       S5K4H7YX_PIXEL_RATE, 1,
				       S5K4H7YX_PIXEL_RATE);
	if (pixel_rate)
		pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank = v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_VBLANK,
				   mode->vts_min - mode->height,
				   S5K4H7YX_VTS_MAX - mode->height, 1,
				   mode->vts_def - mode->height);
	sensor->vblank = vblank;

	h_blank = mode->hts - mode->width;
	hblank = v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_HBLANK, h_blank,
				   h_blank, 1, h_blank);
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->hblank = hblank;

	v4l2_ctrl_new_std(ctrl_hdlr, ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K4H7YX_GAIN_MIN, S5K4H7YX_GAIN_MAX, 1,
			  S5K4H7YX_GAIN_DEFAULT);

	exposure_max = mode->vts_def - S5K4H7YX_EXPOSURE_MARGIN;
	sensor->exposure = v4l2_ctrl_new_std(ctrl_hdlr, ops,
					     V4L2_CID_EXPOSURE,
					     S5K4H7YX_EXPOSURE_MIN,
					     exposure_max, 1,
					     S5K4H7YX_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k4h7yx_test_pattern_menu) - 1,
				     0, 0, s5k4h7yx_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		goto error_ctrls;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, ops, &props);
	if (ret)
		goto error_ctrls;

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error_ctrls;
	}

	sensor->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error_ctrls:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	return ret;
}

static int s5k4h7yx_parse_fwnode(struct s5k4h7yx *sensor)
{
	struct device *dev = sensor->dev;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *endpoint;
	int ret;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), 0, 0,
						   FWNODE_GRAPH_ENDPOINT_NEXT |
						   FWNODE_GRAPH_DEVICE_DISABLED);
	if (!endpoint) {
		dev_warn(dev, "no CSI-2 endpoint, using 4 lanes / 350 MHz defaults\n");
		sensor->link_freq_bitmap = BIT(0);
		return 0;
	}

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &bus_cfg);
	if (ret) {
		dev_err_probe(dev, ret, "failed to parse CSI-2 endpoint\n");
		goto out;
	}

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5K4H7YX_DATA_LANES) {
		dev_err(dev, "only %u-lane CSI-2 is supported\n",
			S5K4H7YX_DATA_LANES);
		ret = -EINVAL;
		goto out_free;
	}

	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k4h7yx_link_freq_menu,
				       ARRAY_SIZE(s5k4h7yx_link_freq_menu),
				       &sensor->link_freq_bitmap);

out_free:
	v4l2_fwnode_endpoint_free(&bus_cfg);
out:
	fwnode_handle_put(endpoint);
	return ret;
}

static int s5k4h7yx_get_regulators(struct device *dev,
				   struct s5k4h7yx *sensor)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(s5k4h7yx_supply_name); i++)
		sensor->supplies[i].supply = s5k4h7yx_supply_name[i];

	return devm_regulator_bulk_get(dev, ARRAY_SIZE(s5k4h7yx_supply_name),
				       sensor->supplies);
}

static int s5k4h7yx_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k4h7yx *sensor;
	int ret;

	sensor = devm_kzalloc_obj(dev, *sensor);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;

	ret = s5k4h7yx_parse_fwnode(sensor);
	if (ret)
		return ret;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init CCI\n");

	sensor->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       S5K4H7YX_DEFAULT_CLK_FREQ);
	if (IS_ERR(sensor->xclk))
		return dev_err_probe(dev, PTR_ERR(sensor->xclk),
				     "failed to get xclk\n");

	ret = s5k4h7yx_get_regulators(dev, sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset gpio\n");

	sensor->pwdn_gpio = devm_gpiod_get_optional(dev, "pwdn",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->pwdn_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->pwdn_gpio),
				     "failed to get pwdn gpio\n");

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5k4h7yx_subdev_ops);
	sensor->sd.internal_ops = &s5k4h7yx_internal_ops;
	sensor->cur_mode = &s5k4h7yx_modes[0];

	ret = s5k4h7yx_init_controls(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init controls\n");

	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	sensor->sd.dev = dev;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_media;

	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		goto err_pm;

	ret = s5k4h7yx_identify(sensor);
	pm_runtime_put_autosuspend(dev);
	if (ret)
		goto err_pm;

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		s5k4h7yx_power_off(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_media:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
	return ret;
}

static void s5k4h7yx_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k4h7yx *sensor = to_s5k4h7yx(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sensor->sd.entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5k4h7yx_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id s5k4h7yx_of_match[] = {
	{ .compatible = "samsung,s5k4h7yx" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k4h7yx_of_match);

static const struct dev_pm_ops s5k4h7yx_pm_ops = {
	RUNTIME_PM_OPS(s5k4h7yx_power_off, s5k4h7yx_power_on, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static struct i2c_driver s5k4h7yx_i2c_driver = {
	.driver = {
		.name = "s5k4h7yx",
		.of_match_table = s5k4h7yx_of_match,
		.pm = pm_ptr(&s5k4h7yx_pm_ops),
	},
	.probe = s5k4h7yx_probe,
	.remove = s5k4h7yx_remove,
};
module_i2c_driver(s5k4h7yx_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K4H7YX camera sensor driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony LYT-828 (0xa24a) and LYT-600 / IMX882 (0x8202) 50 MP MIPI CSI-2
 * 10-bit RAW image sensor driver.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define SONY_LYT_REG_FRAME_COUNT	CCI_REG8(0x0005)
#define SONY_LYT_REG_MODEL_ID		CCI_REG16(0x0016)
#define SONY_LYT_REG_STREAMING		CCI_REG8(0x0100)
#define SONY_LYT_REG_SW_RESET		CCI_REG8(0x0103)
#define SONY_LYT_REG_CSI_SIG_MODE	CCI_REG8(0x0111)
#define SONY_LYT_REG_CSI_DATA_FMT	CCI_REG16(0x0112)
#define SONY_LYT_REG_CSI_LANE_MODE	CCI_REG8(0x0114)
#define SONY_LYT_REG_EXTCLK_FREQ	CCI_REG16(0x0136)
#define SONY_LYT_REG_EXPOSURE		CCI_REG16(0x0202)
#define SONY_LYT_REG_AGAIN		CCI_REG16(0x0204)
#define SONY_LYT_REG_DGAIN		CCI_REG16(0x020e)
#define SONY_LYT_REG_VTS		CCI_REG16(0x0340)
#define SONY_LYT_REG_HTS		CCI_REG16(0x0342)
#define SONY_LYT_REG_X_START		CCI_REG16(0x0344)
#define SONY_LYT_REG_Y_START		CCI_REG16(0x0346)
#define SONY_LYT_REG_X_END		CCI_REG16(0x0348)
#define SONY_LYT_REG_Y_END		CCI_REG16(0x034a)
#define SONY_LYT_REG_X_OUT		CCI_REG16(0x034c)
#define SONY_LYT_REG_Y_OUT		CCI_REG16(0x034e)
#define SONY_LYT_REG_DIG_CROP_X_SIZE	CCI_REG16(0x040c)
#define SONY_LYT_REG_DIG_CROP_Y_SIZE	CCI_REG16(0x040e)
#define SONY_LYT_REG_TEST_PATTERN	CCI_REG16(0x0600)
#define SONY_LYT_REG_BINNING_MODE	CCI_REG8(0x0900)
#define SONY_LYT_REG_BINNING_TYPE	CCI_REG8(0x0901)
#define SONY_LYT_REG_BINNING_WEIGHT	CCI_REG8(0x0902)

#define SONY_LYT_DATA_LANES		4
#define SONY_LYT_XVCLK_RATE		19200000
#define SONY_LYT_NATIVE_WIDTH		8192
#define SONY_LYT_NATIVE_HEIGHT		6144
#define SONY_LYT_VTS_MAX		0xffff
#define SONY_LYT_EXPOSURE_MIN		4
#define SONY_LYT_EXPOSURE_MARGIN	24
#define SONY_LYT_EXPOSURE_DEFAULT	0x0400
/* Linear 1/16x V4L2 analogue gain mapped to Sony 14-bit SMIA 16384/(16384-X) */
#define SONY_LYT_AGAIN_MIN		16
#define SONY_LYT_AGAIN_DEFAULT		64

struct sony_lyt_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_min;
	u8 binning_mode;
	u8 binning_type;
};

struct sony_lyt_variant {
	const char *name;
	u16 chip_id;
	s64 link_freq;
	u32 again_max;
	u16 again_reg_max;
	const struct sony_lyt_mode *modes;
	unsigned int num_modes;
};

static const struct sony_lyt_mode lyt828_modes[] = {
	{
		.width = 4096,
		.height = 3072,
		.hts = 9424,
		.vts_min = 6400,
		.binning_mode = 0x01,
		.binning_type = 0x22,
	},
	{
		.width = 8192,
		.height = 6144,
		.hts = 9424,
		.vts_min = 10298,
		.binning_mode = 0x00,
		.binning_type = 0x11,
	},
};

static const struct sony_lyt_mode lyt600_modes[] = {
	{
		.width = 4096,
		.height = 3072,
		.hts = 8960,
		.vts_min = 3272,
		.binning_mode = 0x01,
		.binning_type = 0x22,
	},
	{
		.width = 8192,
		.height = 6144,
		.hts = 8960,
		.vts_min = 6500,
		.binning_mode = 0x00,
		.binning_type = 0x11,
	},
};

static const struct sony_lyt_variant sony_lyt828_data = {
	.name = "Sony LYT-828",
	.chip_id = 0xa24a,
	.link_freq = 3300000000LL,
	.again_max = 1024,	/* 64.0x */
	.again_reg_max = 0x3f00,
	.modes = lyt828_modes,
	.num_modes = ARRAY_SIZE(lyt828_modes),
};

static const struct sony_lyt_variant sony_lyt600_data = {
	.name = "Sony LYT-600",
	.chip_id = 0x8202,
	.link_freq = 2486400000LL,
	.again_max = 512,	/* 32.0x (avoids 0x3f00 pedestal jump) */
	.again_reg_max = 0x3e00,
	.modes = lyt600_modes,
	.num_modes = ARRAY_SIZE(lyt600_modes),
};

static const char * const sony_lyt_req_supplies[] = {
	"vddio",
	"vddd",
	"vdda",
};

static const char * const sony_lyt_opt_supplies[] = {
	"vdda2",
	"vaf",
};

static const char * const sony_lyt_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade To Grey Color Bars",
	"PN9",
};

struct sony_lyt {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *inclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data req_supplies[ARRAY_SIZE(sony_lyt_req_supplies)];
	struct regulator *opt_supplies[ARRAY_SIZE(sony_lyt_opt_supplies)];
	const struct sony_lyt_variant *variant;
	const struct sony_lyt_mode *cur_mode;
	bool is_cphy;
	u8 num_lanes;
	s64 link_freqs[1];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct sony_lyt *sd_to_sony_lyt(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sony_lyt, sd);
}

static u64 sony_lyt_pixel_rate(const struct sony_lyt *sensor)
{
	u64 freq = sensor->variant->link_freq;

	if (sensor->is_cphy)
		return div_u64(freq * 228ULL * sensor->num_lanes, 1000);

	return div_u64(freq * 2 * sensor->num_lanes, 10);
}

static int sony_lyt_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sony_lyt *sensor = sd_to_sony_lyt(sd);
	unsigned int i;
	int ret;

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(sony_lyt_req_supplies),
				    sensor->req_supplies);
	if (ret) {
		dev_err(dev, "failed to enable supplies: %d\n", ret);
		return ret;
	}

	for (i = 0; i < ARRAY_SIZE(sony_lyt_opt_supplies); i++) {
		if (!sensor->opt_supplies[i])
			continue;
		ret = regulator_enable(sensor->opt_supplies[i]);
		if (ret) {
			while (i--) {
				if (sensor->opt_supplies[i])
					regulator_disable(sensor->opt_supplies[i]);
			}
			regulator_bulk_disable(ARRAY_SIZE(sony_lyt_req_supplies),
					       sensor->req_supplies);
			return ret;
		}
	}

	usleep_range(5000, 6000);

	ret = clk_prepare_enable(sensor->inclk);
	if (ret) {
		dev_err(dev, "failed to enable mclk: %d\n", ret);
		goto err_regs;
	}

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(15000, 18000);

	return 0;

err_regs:
	for (i = 0; i < ARRAY_SIZE(sony_lyt_opt_supplies); i++) {
		if (sensor->opt_supplies[i])
			regulator_disable(sensor->opt_supplies[i]);
	}
	regulator_bulk_disable(ARRAY_SIZE(sony_lyt_req_supplies),
			       sensor->req_supplies);
	return ret;
}

static int sony_lyt_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sony_lyt *sensor = sd_to_sony_lyt(sd);
	unsigned int i;

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(2000, 3000);
	clk_disable_unprepare(sensor->inclk);

	for (i = 0; i < ARRAY_SIZE(sony_lyt_opt_supplies); i++) {
		if (sensor->opt_supplies[i])
			regulator_disable(sensor->opt_supplies[i]);
	}
	regulator_bulk_disable(ARRAY_SIZE(sony_lyt_req_supplies),
			       sensor->req_supplies);

	return 0;
}

static int sony_lyt_check_id(struct sony_lyt *sensor)
{
	struct device *dev = sensor->sd.dev;
	u64 chip_id = 0;
	int ret;

	ret = cci_read(sensor->regmap, SONY_LYT_REG_MODEL_ID, &chip_id, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read model ID\n");

	if (chip_id != sensor->variant->chip_id)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected model ID 0x%04llx, expected 0x%04x\n",
				     chip_id, sensor->variant->chip_id);

	dev_info(dev, "%s detected (model ID 0x%04llx)\n",
		 sensor->variant->name, chip_id);
	return 0;
}

static int sony_lyt_apply_mode(struct sony_lyt *sensor,
			       const struct sony_lyt_mode *mode)
{
	int err = 0;

	if (sensor->is_cphy) {
		/*
		 * Restore factory 3-trio C-PHY defaults (0x0111=3, 0x0114=2,
		 * calibrated C-PHY TX timings and 8192x6144 RAW10 readout),
		 * set 19.2 MHz EXCK_FREQ, then apply binning/crop if selected.
		 */
		cci_write(sensor->regmap, SONY_LYT_REG_SW_RESET, 0x01, &err);
		if (err)
			return err;
		usleep_range(10000, 12000);

		cci_write(sensor->regmap, SONY_LYT_REG_EXTCLK_FREQ, 0x1333, &err);
		if (mode->width != SONY_LYT_NATIVE_WIDTH ||
		    mode->height != SONY_LYT_NATIVE_HEIGHT) {
			cci_write(sensor->regmap, SONY_LYT_REG_BINNING_MODE,
				  mode->binning_mode, &err);
			cci_write(sensor->regmap, SONY_LYT_REG_BINNING_TYPE,
				  mode->binning_type, &err);
			cci_write(sensor->regmap, SONY_LYT_REG_BINNING_WEIGHT,
				  0x00, &err);
			cci_write(sensor->regmap, SONY_LYT_REG_DIG_CROP_X_SIZE,
				  mode->width, &err);
			cci_write(sensor->regmap, SONY_LYT_REG_DIG_CROP_Y_SIZE,
				  mode->height, &err);
			cci_write(sensor->regmap, SONY_LYT_REG_X_OUT,
				  mode->width, &err);
			cci_write(sensor->regmap, SONY_LYT_REG_Y_OUT,
				  mode->height, &err);
			cci_write(sensor->regmap, SONY_LYT_REG_VTS,
				  mode->vts_min, &err);
		}
		return err;
	}

	cci_write(sensor->regmap, SONY_LYT_REG_EXTCLK_FREQ, 0x1333, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_CSI_SIG_MODE, 0x02, &err); /* D-PHY */
	cci_write(sensor->regmap, SONY_LYT_REG_CSI_DATA_FMT, 0x0a0a, &err); /* RAW10 */
	cci_write(sensor->regmap, SONY_LYT_REG_CSI_LANE_MODE, 0x03, &err); /* 4 lanes */

	cci_write(sensor->regmap, SONY_LYT_REG_BINNING_MODE, mode->binning_mode, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_BINNING_TYPE, mode->binning_type, &err);

	cci_write(sensor->regmap, SONY_LYT_REG_X_START, 0, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_Y_START, 0, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_X_END, SONY_LYT_NATIVE_WIDTH - 1, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_Y_END, SONY_LYT_NATIVE_HEIGHT - 1, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_X_OUT, mode->width, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_Y_OUT, mode->height, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_HTS, mode->hts, &err);
	cci_write(sensor->regmap, SONY_LYT_REG_VTS, mode->vts_min, &err);

	return err;
}

static int sony_lyt_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sony_lyt *sensor =
		container_of(ctrl->handler, struct sony_lyt, ctrl_handler);
	const struct sony_lyt_mode *mode = sensor->cur_mode;
	struct device *dev = sensor->sd.dev;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		u32 exp_max = mode->height + ctrl->val - SONY_LYT_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sensor->exposure,
					       SONY_LYT_EXPOSURE_MIN, exp_max,
					       1, min_t(u32, SONY_LYT_EXPOSURE_DEFAULT, exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(sensor->regmap, SONY_LYT_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN: {
		u32 val = clamp_t(u32, ctrl->val, SONY_LYT_AGAIN_MIN,
				  sensor->variant->again_max);
		u32 reg = 16384U - DIV_ROUND_CLOSEST(16384U * SONY_LYT_AGAIN_MIN, val);

		reg = ALIGN(reg, 4);
		if (reg > sensor->variant->again_reg_max)
			reg = sensor->variant->again_reg_max;
		ret = cci_write(sensor->regmap, SONY_LYT_REG_AGAIN, reg, NULL);
		break;
	}
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(sensor->regmap, SONY_LYT_REG_DGAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(sensor->regmap, SONY_LYT_REG_VTS,
				mode->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->regmap, SONY_LYT_REG_TEST_PATTERN, ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(dev);
	return ret;
}

static const struct v4l2_ctrl_ops sony_lyt_ctrl_ops = {
	.s_ctrl = sony_lyt_s_ctrl,
};

static int sony_lyt_init_controls(struct sony_lyt *sensor)
{
	struct v4l2_ctrl_handler *hdlr = &sensor->ctrl_handler;
	const struct sony_lyt_mode *mode = sensor->cur_mode;
	struct v4l2_fwnode_device_properties props;
	u64 pixel_rate = sony_lyt_pixel_rate(sensor);
	u32 vblank_min, hblank;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->sd.dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdlr, 10);

	sensor->link_freqs[0] = sensor->variant->link_freq;
	sensor->link_freq = v4l2_ctrl_new_int_menu(hdlr, NULL, V4L2_CID_LINK_FREQ,
						   0, 0, sensor->link_freqs);
	sensor->pixel_rate = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_PIXEL_RATE,
					       0, pixel_rate, 1, pixel_rate);

	vblank_min = mode->vts_min - mode->height;
	sensor->vblank = v4l2_ctrl_new_std(hdlr, &sony_lyt_ctrl_ops, V4L2_CID_VBLANK,
					   vblank_min, SONY_LYT_VTS_MAX - mode->height,
					   1, vblank_min);

	hblank = mode->hts - mode->width;
	sensor->hblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);

	sensor->exposure = v4l2_ctrl_new_std(hdlr, &sony_lyt_ctrl_ops, V4L2_CID_EXPOSURE,
					     SONY_LYT_EXPOSURE_MIN,
					     mode->vts_min - SONY_LYT_EXPOSURE_MARGIN,
					     1, SONY_LYT_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdlr, &sony_lyt_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  SONY_LYT_AGAIN_MIN, sensor->variant->again_max, 1,
			  SONY_LYT_AGAIN_DEFAULT);
	v4l2_ctrl_new_std(hdlr, &sony_lyt_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  0x0100, 0x0fff, 1, 0x0100);
	v4l2_ctrl_new_std_menu_items(hdlr, &sony_lyt_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(sony_lyt_test_pattern_menu) - 1,
				     0, 0, sony_lyt_test_pattern_menu);

	ret = v4l2_ctrl_new_fwnode_properties(hdlr, &sony_lyt_ctrl_ops, &props);
	if (ret || hdlr->error) {
		ret = ret ? ret : hdlr->error;
		v4l2_ctrl_handler_free(hdlr);
		return ret;
	}

	sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sensor->sd.ctrl_handler = hdlr;

	return 0;
}

static int sony_lyt_enable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   u32 pad, u64 streams_mask)
{
	struct sony_lyt *sensor = sd_to_sony_lyt(sd);
	struct device *dev = sd->dev;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	ret = sony_lyt_apply_mode(sensor, sensor->cur_mode);
	if (ret) {
		dev_err(dev, "failed to configure mode: %d\n", ret);
		goto err_pm;
	}

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrl_handler);
	if (ret)
		goto err_pm;

	ret = cci_write(sensor->regmap, SONY_LYT_REG_STREAMING, 0x01, NULL);
	if (ret) {
		dev_err(dev, "failed to start streaming: %d\n", ret);
		goto err_pm;
	}

	{
		u64 fcnt = 0, sig = 0, lane = 0;

		usleep_range(40000, 45000);
		cci_read(sensor->regmap, SONY_LYT_REG_FRAME_COUNT, &fcnt, NULL);
		cci_read(sensor->regmap, SONY_LYT_REG_CSI_SIG_MODE, &sig, NULL);
		cci_read(sensor->regmap, SONY_LYT_REG_CSI_LANE_MODE, &lane, NULL);
		dev_info_ratelimited(dev, "stream on (%ux%u %s): fcnt=0x%02llx sig=0x%02llx lane=0x%02llx\n",
				     sensor->cur_mode->width, sensor->cur_mode->height,
				     sensor->is_cphy ? "cphy" : "dphy",
				     fcnt, sig, lane);
	}

	return 0;

err_pm:
	pm_runtime_put_autosuspend(dev);
	return ret;
}

static int sony_lyt_disable_streams(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    u32 pad, u64 streams_mask)
{
	struct sony_lyt *sensor = sd_to_sony_lyt(sd);
	struct device *dev = sd->dev;
	u64 fcnt = 0;
	int i;

	cci_write(sensor->regmap, SONY_LYT_REG_STREAMING, 0x00, NULL);
	for (i = 0; i < 15; i++) {
		usleep_range(3000, 4000);
		if (!cci_read(sensor->regmap, SONY_LYT_REG_FRAME_COUNT, &fcnt, NULL) &&
		    fcnt == 0xff)
			break;
	}
	pm_runtime_put_autosuspend(dev);

	return 0;
}

static void sony_lyt_fill_format(const struct sony_lyt_mode *mode,
				 struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int sony_lyt_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index != 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int sony_lyt_enum_frame_size(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	struct sony_lyt *sensor = sd_to_sony_lyt(sd);

	if (fse->code != MEDIA_BUS_FMT_SRGGB10_1X10 ||
	    fse->index >= sensor->variant->num_modes)
		return -EINVAL;

	fse->min_width = sensor->variant->modes[fse->index].width;
	fse->max_width = sensor->variant->modes[fse->index].width;
	fse->min_height = sensor->variant->modes[fse->index].height;
	fse->max_height = sensor->variant->modes[fse->index].height;
	return 0;
}

static int sony_lyt_set_fmt(struct v4l2_subdev *sd,
			    const struct v4l2_subdev_client_info *ci,
			    struct v4l2_subdev_state *state,
			    struct v4l2_subdev_format *fmt)
{
	struct sony_lyt *sensor = sd_to_sony_lyt(sd);
	const struct sony_lyt_mode *mode;
	struct v4l2_mbus_framefmt *format;

	mode = v4l2_find_nearest_size(sensor->variant->modes,
				      sensor->variant->num_modes,
				      width, height,
				      fmt->format.width, fmt->format.height);
	sony_lyt_fill_format(mode, &fmt->format);

	format = v4l2_subdev_state_get_format(state, 0);
	*format = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		u32 vblank_min = mode->vts_min - mode->height;
		u32 hblank = mode->hts - mode->width;

		sensor->cur_mode = mode;
		__v4l2_ctrl_modify_range(sensor->vblank, vblank_min,
					 SONY_LYT_VTS_MAX - mode->height, 1, vblank_min);
		__v4l2_ctrl_modify_range(sensor->hblank, hblank, hblank, 1, hblank);
	}

	return 0;
}

static int sony_lyt_get_selection(struct v4l2_subdev *sd,
				  const struct v4l2_subdev_client_info *ci,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = SONY_LYT_NATIVE_WIDTH;
		sel->r.height = SONY_LYT_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int sony_lyt_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	struct sony_lyt *sensor = sd_to_sony_lyt(sd);
	struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);

	sony_lyt_fill_format(&sensor->variant->modes[0], fmt);
	return 0;
}

static const struct v4l2_subdev_video_ops sony_lyt_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops sony_lyt_pad_ops = {
	.enum_mbus_code = sony_lyt_enum_mbus_code,
	.enum_frame_size = sony_lyt_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sony_lyt_set_fmt,
	.get_selection = sony_lyt_get_selection,
	.enable_streams = sony_lyt_enable_streams,
	.disable_streams = sony_lyt_disable_streams,
};

static const struct v4l2_subdev_ops sony_lyt_subdev_ops = {
	.video = &sony_lyt_video_ops,
	.pad = &sony_lyt_pad_ops,
};

static const struct v4l2_subdev_internal_ops sony_lyt_internal_ops = {
	.init_state = sony_lyt_init_state,
};

static int sony_lyt_check_hwcfg(struct device *dev, struct sony_lyt *sensor)
{
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_UNKNOWN,
	};
	u8 expected_lanes;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -EINVAL, "no endpoint found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse endpoint\n");

	if (bus_cfg.bus_type != V4L2_MBUS_CSI2_DPHY &&
	    bus_cfg.bus_type != V4L2_MBUS_CSI2_CPHY) {
		ret = dev_err_probe(dev, -EINVAL, "unsupported bus type %u\n",
				    bus_cfg.bus_type);
		goto out;
	}

	sensor->is_cphy = (bus_cfg.bus_type == V4L2_MBUS_CSI2_CPHY);
	expected_lanes = sensor->is_cphy ? 3 : SONY_LYT_DATA_LANES;
	sensor->num_lanes = bus_cfg.bus.mipi_csi2.num_data_lanes;

	if (sensor->num_lanes != expected_lanes)
		ret = dev_err_probe(dev, -EINVAL, "expected %u data lanes\n",
				    expected_lanes);

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int sony_lyt_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sony_lyt *sensor;
	unsigned int i;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->variant = device_get_match_data(dev);
	if (!sensor->variant)
		return -EINVAL;
	sensor->cur_mode = &sensor->variant->modes[0];

	ret = sony_lyt_check_hwcfg(dev, sensor);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&sensor->sd, client, &sony_lyt_subdev_ops);

	sensor->inclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->inclk))
		return dev_err_probe(dev, PTR_ERR(sensor->inclk),
				     "failed to get clock\n");

	clk_set_rate(sensor->inclk, SONY_LYT_XVCLK_RATE);

	sensor->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(sony_lyt_req_supplies); i++)
		sensor->req_supplies[i].supply = sony_lyt_req_supplies[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sony_lyt_req_supplies),
				      sensor->req_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	for (i = 0; i < ARRAY_SIZE(sony_lyt_opt_supplies); i++) {
		struct regulator *reg;

		reg = devm_regulator_get_optional(dev, sony_lyt_opt_supplies[i]);
		if (IS_ERR(reg)) {
			if (PTR_ERR(reg) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(reg),
					     "failed to get %s\n",
					     sony_lyt_opt_supplies[i]);
		}
		sensor->opt_supplies[i] = reg;
	}

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init CCI regmap\n");

	ret = sony_lyt_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = sony_lyt_check_id(sensor);
	if (ret)
		goto err_power_off;

	ret = sony_lyt_init_controls(sensor);
	if (ret)
		goto err_power_off;

	sensor->sd.internal_ops = &sony_lyt_internal_ops;
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_controls;

	sensor->sd.state_lock = sensor->ctrl_handler.lock;

	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret) {
		dev_err(dev, "failed to register subdev: %d\n", ret);
		goto err_pm;
	}

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
	v4l2_subdev_cleanup(&sensor->sd);
err_controls:
	v4l2_ctrl_handler_free(&sensor->ctrl_handler);
err_power_off:
	sony_lyt_power_off(dev);
	return ret;
}

static void sony_lyt_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct device *dev = &client->dev;

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
	media_entity_cleanup(&sd->entity);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);

	if (!pm_runtime_status_suspended(dev)) {
		sony_lyt_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static const struct dev_pm_ops sony_lyt_pm_ops = {
	SET_RUNTIME_PM_OPS(sony_lyt_power_off, sony_lyt_power_on, NULL)
};

static const struct of_device_id sony_lyt_of_match[] = {
	{ .compatible = "sony,lyt828", .data = &sony_lyt828_data },
	{ .compatible = "sony,lyt600", .data = &sony_lyt600_data },
	{ }
};
MODULE_DEVICE_TABLE(of, sony_lyt_of_match);

static struct i2c_driver sony_lyt_i2c_driver = {
	.driver = {
		.name = "sony-lyt",
		.pm = pm_ptr(&sony_lyt_pm_ops),
		.of_match_table = sony_lyt_of_match,
	},
	.probe = sony_lyt_probe,
	.remove = sony_lyt_remove,
};
module_i2c_driver(sony_lyt_i2c_driver);

MODULE_DESCRIPTION("Sony LYT-828 / LYT-600 MIPI CSI-2 image sensor driver");
MODULE_LICENSE("GPL");

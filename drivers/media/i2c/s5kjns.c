// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5KJNS (0x38ee, 50 MP) and S5K484F (0x484f, 32 MP) MIPI CSI-2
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

#include "s5k484f-regs.h"

#define S5KJNS_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5KJNS_REG_FRAME_COUNT		CCI_REG8(0x0005)
#define S5KJNS_REG_STREAMING		CCI_REG8(0x0100)
#define S5KJNS_REG_CSI_SIG_MODE		CCI_REG8(0x0111)
#define S5KJNS_REG_CSI_DATA_FMT		CCI_REG16(0x0112)
#define S5KJNS_REG_CSI_LANE_MODE	CCI_REG8(0x0114)
#define S5KJNS_REG_EXTCLK_FREQ		CCI_REG16(0x0136)
#define S5KJNS_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5KJNS_REG_AGAIN		CCI_REG16(0x0204)
#define S5KJNS_REG_DGAIN		CCI_REG16(0x020e)
#define S5KJNS_REG_VTS			CCI_REG16(0x0340)
#define S5KJNS_REG_HTS			CCI_REG16(0x0342)
#define S5KJNS_REG_X_START		CCI_REG16(0x0344)
#define S5KJNS_REG_Y_START		CCI_REG16(0x0346)
#define S5KJNS_REG_X_END		CCI_REG16(0x0348)
#define S5KJNS_REG_Y_END		CCI_REG16(0x034a)
#define S5KJNS_REG_X_OUT		CCI_REG16(0x034c)
#define S5KJNS_REG_Y_OUT		CCI_REG16(0x034e)
#define S5KJNS_REG_X_EVEN_INC		CCI_REG16(0x0380)
#define S5KJNS_REG_X_ODD_INC		CCI_REG16(0x0382)
#define S5KJNS_REG_Y_EVEN_INC		CCI_REG16(0x0384)
#define S5KJNS_REG_Y_ODD_INC		CCI_REG16(0x0386)
#define S5KJNS_REG_TEST_PATTERN		CCI_REG16(0x0600)
#define S5KJNS_REG_BINNING_MODE		CCI_REG8(0x0900)
#define S5KJNS_REG_BINNING_TYPE		CCI_REG8(0x0901)

#define S5KJNS_DATA_LANES		4
#define S5KJNS_XVCLK_RATE		24000000
#define S5KJNS_VTS_MAX			0xffff
#define S5KJNS_EXPOSURE_MIN		4
#define S5KJNS_EXPOSURE_MARGIN		12
#define S5KJNS_EXPOSURE_DEFAULT		0x0100

struct s5kjns_variant {
	const char *name;
	u16 chip_id;
	u32 xvclk_rate;
	u16 extclk_reg;
	u32 native_width;
	u32 native_height;
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_min;
	u32 again_max;
	u32 again_step;
	u64 pixel_rate;
	s64 link_freq;
	bool is_s5k484f;
};

static const struct s5kjns_variant s5kjns_data = {
	.name = "Samsung S5KJNS",
	.chip_id = 0x38ee,
	.xvclk_rate = 24000000,
	.extclk_reg = 0x1800,
	.native_width = 8192,
	.native_height = 6176,
	.width = 4096,
	.height = 3072,
	.hts = 5440,
	.vts_min = 3272,
	.again_max = 0x0800,
	.again_step = 1,
	.pixel_rate = 0,
	.link_freq = 501000000LL,
	.is_s5k484f = false,
};

static const struct s5kjns_variant s5k484f_data = {
	.name = "Samsung S5K484F",
	.chip_id = 0x484f,
	.xvclk_rate = 24000000,
	.extclk_reg = 0x1800,
	.native_width = 6560,
	.native_height = 4920,
	.width = 3280,
	.height = 2460,
	.hts = 3640,
	.vts_min = 5118,
	.again_max = 0x1000,
	.again_step = 2,
	.pixel_rate = 560000000ULL,
	.link_freq = 900000000LL,
	.is_s5k484f = true,
};

static const char * const s5kjns_req_supplies[] = {
	"vddio",
	"vddd",
	"vdda",
};

static const char * const s5kjns_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
	"Fade To Grey Color Bars",
	"PN9",
};

struct s5kjns {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *inclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5kjns_req_supplies)];
	struct regulator *vaf;
	const struct s5kjns_variant *variant;
	s64 link_freqs[1];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct s5kjns *sd_to_s5kjns(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5kjns, sd);
}

static u64 s5kjns_pixel_rate(const struct s5kjns_variant *v)
{
	if (v->pixel_rate)
		return v->pixel_rate;

	return div_u64((u64)v->link_freq * 2 * S5KJNS_DATA_LANES, 10);
}

static int s5kjns_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kjns *sensor = sd_to_s5kjns(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(s5kjns_req_supplies),
				    sensor->supplies);
	if (ret) {
		dev_err(dev, "failed to enable supplies: %d\n", ret);
		return ret;
	}

	if (sensor->vaf) {
		ret = regulator_enable(sensor->vaf);
		if (ret) {
			regulator_bulk_disable(ARRAY_SIZE(s5kjns_req_supplies),
					       sensor->supplies);
			return ret;
		}
	}

	usleep_range(5000, 6000);

	ret = clk_prepare_enable(sensor->inclk);
	if (ret) {
		dev_err(dev, "failed to enable mclk: %d\n", ret);
		if (sensor->vaf)
			regulator_disable(sensor->vaf);
		regulator_bulk_disable(ARRAY_SIZE(s5kjns_req_supplies),
				       sensor->supplies);
		return ret;
	}

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(15000, 18000);

	return 0;
}

static int s5kjns_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kjns *sensor = sd_to_s5kjns(sd);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(2000, 3000);
	clk_disable_unprepare(sensor->inclk);
	if (sensor->vaf)
		regulator_disable(sensor->vaf);
	regulator_bulk_disable(ARRAY_SIZE(s5kjns_req_supplies),
			       sensor->supplies);

	return 0;
}

static int s5kjns_check_id(struct s5kjns *sensor)
{
	struct device *dev = sensor->sd.dev;
	u64 chip_id = 0;
	int ret;

	ret = cci_read(sensor->regmap, S5KJNS_REG_CHIP_ID, &chip_id, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip ID\n");

	if (chip_id != sensor->variant->chip_id)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip ID 0x%04llx, expected 0x%04x\n",
				     chip_id, sensor->variant->chip_id);

	dev_info(dev, "%s detected (chip ID 0x%04llx)\n",
		 sensor->variant->name, chip_id);
	return 0;
}

static int s5k484f_write_seq(struct regmap *regmap, u16 start_reg,
			     const u16 *words, size_t count)
{
	size_t i;
	int err = 0;

	for (i = 0; i < count && !err; i++)
		cci_write(regmap, CCI_REG16(start_reg + 2 * i), words[i], &err);

	return err;
}

static int s5k484f_apply_mode(struct s5kjns *sensor)
{
	int err = 0;

	cci_write(sensor->regmap, CCI_REG16(0xfcfc), 0x4000, &err);
	cci_write(sensor->regmap, CCI_REG16(0x0000), 0x0000, &err);
	cci_write(sensor->regmap, CCI_REG16(0x0000), 0x484f, &err);
	cci_write(sensor->regmap, CCI_REG16(0x6010), 0x0001, &err);
	if (err)
		return err;
	usleep_range(8000, 10000);

	cci_write(sensor->regmap, CCI_REG16(0x6214), 0xff7d, &err);
	cci_write(sensor->regmap, CCI_REG16(0x6218), 0x0000, &err);
	cci_write(sensor->regmap, CCI_REG16(0x6226), 0x0001, &err);
	cci_write(sensor->regmap, CCI_REG16(0x0a02), 0x0078, &err);
	cci_write(sensor->regmap, CCI_REG16(0xfcfc), 0x2400, &err);
	if (err)
		return err;

	err = s5k484f_write_seq(sensor->regmap, 0x7b1c, s5k484f_init_part1,
				ARRAY_SIZE(s5k484f_init_part1));
	if (err)
		return err;

	err = s5k484f_write_seq(sensor->regmap, 0xa3fc, s5k484f_init_part2,
				ARRAY_SIZE(s5k484f_init_part2));
	if (err)
		return err;

	err = cci_multi_reg_write(sensor->regmap, s5k484f_init_part3,
				  ARRAY_SIZE(s5k484f_init_part3), NULL);
	if (err)
		return err;

	return cci_multi_reg_write(sensor->regmap, s5k484f_mode_3280x2460,
				   ARRAY_SIZE(s5k484f_mode_3280x2460), NULL);
}

static int s5kjns_apply_mode(struct s5kjns *sensor)
{
	const struct s5kjns_variant *v = sensor->variant;
	int err = 0;

	if (v->is_s5k484f)
		return s5k484f_apply_mode(sensor);

	cci_write(sensor->regmap, S5KJNS_REG_EXTCLK_FREQ, v->extclk_reg, &err);
	cci_write(sensor->regmap, S5KJNS_REG_CSI_SIG_MODE, 0x02, &err); /* D-PHY */
	cci_write(sensor->regmap, S5KJNS_REG_CSI_DATA_FMT, 0x0a0a, &err); /* RAW10 */
	cci_write(sensor->regmap, S5KJNS_REG_CSI_LANE_MODE, 0x03, &err); /* 4 lanes */

	/*
	 * Enable 2x2 analog binning with unit address increments and full
	 * native readout bounds (including the 32-row vertical filter margin
	 * on S5KJNS) so the sensor outputs all v->height lines cleanly.
	 */
	cci_write(sensor->regmap, S5KJNS_REG_BINNING_MODE, 0x01, &err);
	cci_write(sensor->regmap, S5KJNS_REG_BINNING_TYPE, 0x22, &err);
	cci_write(sensor->regmap, S5KJNS_REG_X_EVEN_INC, 0x0001, &err);
	cci_write(sensor->regmap, S5KJNS_REG_X_ODD_INC, 0x0001, &err);
	cci_write(sensor->regmap, S5KJNS_REG_Y_EVEN_INC, 0x0001, &err);
	cci_write(sensor->regmap, S5KJNS_REG_Y_ODD_INC, 0x0001, &err);

	cci_write(sensor->regmap, S5KJNS_REG_X_START, 0, &err);
	cci_write(sensor->regmap, S5KJNS_REG_Y_START, 0, &err);
	cci_write(sensor->regmap, S5KJNS_REG_X_END, v->native_width - 1, &err);
	cci_write(sensor->regmap, S5KJNS_REG_Y_END, v->native_height - 1, &err);
	cci_write(sensor->regmap, S5KJNS_REG_X_OUT, v->width, &err);
	cci_write(sensor->regmap, S5KJNS_REG_Y_OUT, v->height, &err);
	cci_write(sensor->regmap, S5KJNS_REG_HTS, v->hts, &err);
	cci_write(sensor->regmap, S5KJNS_REG_VTS, v->vts_min, &err);

	return err;
}

static int s5kjns_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kjns *sensor =
		container_of(ctrl->handler, struct s5kjns, ctrl_handler);
	const struct s5kjns_variant *v = sensor->variant;
	struct device *dev = sensor->sd.dev;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		u32 exp_max = v->height + ctrl->val - S5KJNS_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sensor->exposure,
					       S5KJNS_EXPOSURE_MIN, exp_max, 1,
					       min_t(u32, S5KJNS_EXPOSURE_DEFAULT, exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(sensor->regmap, S5KJNS_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(sensor->regmap, S5KJNS_REG_AGAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(sensor->regmap, S5KJNS_REG_DGAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(sensor->regmap, S5KJNS_REG_VTS,
				v->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(sensor->regmap, S5KJNS_REG_TEST_PATTERN, ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5kjns_ctrl_ops = {
	.s_ctrl = s5kjns_s_ctrl,
};

static int s5kjns_init_controls(struct s5kjns *sensor)
{
	struct v4l2_ctrl_handler *hdlr = &sensor->ctrl_handler;
	const struct s5kjns_variant *v = sensor->variant;
	struct v4l2_fwnode_device_properties props;
	u64 pixel_rate = s5kjns_pixel_rate(v);
	u32 vblank_min = v->vts_min - v->height;
	u32 hblank = v->hts - v->width;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->sd.dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdlr, 10);

	sensor->link_freqs[0] = v->link_freq;
	sensor->link_freq = v4l2_ctrl_new_int_menu(hdlr, NULL, V4L2_CID_LINK_FREQ,
						   0, 0, sensor->link_freqs);
	sensor->pixel_rate = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_PIXEL_RATE,
					       0, pixel_rate, 1, pixel_rate);
	sensor->vblank = v4l2_ctrl_new_std(hdlr, &s5kjns_ctrl_ops, V4L2_CID_VBLANK,
					   vblank_min, S5KJNS_VTS_MAX - v->height,
					   1, vblank_min);
	sensor->hblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	sensor->exposure = v4l2_ctrl_new_std(hdlr, &s5kjns_ctrl_ops, V4L2_CID_EXPOSURE,
					     S5KJNS_EXPOSURE_MIN,
					     v->vts_min - S5KJNS_EXPOSURE_MARGIN,
					     1, S5KJNS_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdlr, &s5kjns_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  0x0020, v->again_max, v->again_step, 0x0080);
	v4l2_ctrl_new_std(hdlr, &s5kjns_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  0x0100, 0x1000, 1, 0x0100);
	v4l2_ctrl_new_std_menu_items(hdlr, &s5kjns_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5kjns_test_pattern_menu) - 1,
				     0, 0, s5kjns_test_pattern_menu);

	ret = v4l2_ctrl_new_fwnode_properties(hdlr, &s5kjns_ctrl_ops, &props);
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

static int s5kjns_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct s5kjns *sensor = sd_to_s5kjns(sd);
	struct device *dev = sd->dev;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	ret = s5kjns_apply_mode(sensor);
	if (ret) {
		dev_err(dev, "failed to configure mode: %d\n", ret);
		goto err_pm;
	}

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrl_handler);
	if (ret)
		goto err_pm;

	ret = cci_write(sensor->regmap, S5KJNS_REG_STREAMING, 0x01, NULL);
	if (ret) {
		dev_err(dev, "failed to start streaming: %d\n", ret);
		goto err_pm;
	}

	{
		u64 fcnt = 0, mode_sel = 0, pll_m = 0;

		usleep_range(40000, 45000);
		cci_read(sensor->regmap, S5KJNS_REG_FRAME_COUNT, &fcnt, NULL);
		cci_read(sensor->regmap, S5KJNS_REG_STREAMING, &mode_sel, NULL);
		cci_read(sensor->regmap, CCI_REG16(0x0306), &pll_m, NULL);
		dev_info_ratelimited(dev, "stream on (%ux%u): fcnt=0x%02llx mode=0x%02llx pll_m=0x%04llx\n",
				     sensor->variant->width, sensor->variant->height,
				     fcnt, mode_sel, pll_m);
	}

	return 0;

err_pm:
	pm_runtime_put_autosuspend(dev);
	return ret;
}

static int s5kjns_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct s5kjns *sensor = sd_to_s5kjns(sd);
	struct device *dev = sd->dev;
	u64 val = 0;
	int i;

	cci_write(sensor->regmap, S5KJNS_REG_STREAMING, 0x00, NULL);
	for (i = 0; i < 30; i++) {
		usleep_range(5000, 6000);
		if (!cci_read(sensor->regmap, S5KJNS_REG_FRAME_COUNT, &val, NULL) &&
		    val == 0xff)
			break;
	}
	if (val != 0xff)
		dev_warn_ratelimited(dev, "stream off timeout: fcnt=0x%02llx\n", val);

	pm_runtime_put_autosuspend(dev);
	return 0;
}

static void s5kjns_fill_format(const struct s5kjns_variant *v,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = v->width;
	fmt->height = v->height;
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5kjns_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index != 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int s5kjns_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5kjns *sensor = sd_to_s5kjns(sd);

	if (fse->code != MEDIA_BUS_FMT_SGRBG10_1X10 || fse->index != 0)
		return -EINVAL;

	fse->min_width = sensor->variant->width;
	fse->max_width = sensor->variant->width;
	fse->min_height = sensor->variant->height;
	fse->max_height = sensor->variant->height;
	return 0;
}

static int s5kjns_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct s5kjns *sensor = sd_to_s5kjns(sd);
	struct v4l2_mbus_framefmt *format = v4l2_subdev_state_get_format(state, 0);

	s5kjns_fill_format(sensor->variant, &fmt->format);
	*format = fmt->format;
	return 0;
}

static int s5kjns_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct s5kjns *sensor = sd_to_s5kjns(sd);

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = sensor->variant->native_width;
		sel->r.height = sensor->variant->native_height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int s5kjns_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5kjns *sensor = sd_to_s5kjns(sd);
	struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);

	s5kjns_fill_format(sensor->variant, fmt);
	return 0;
}

static const struct v4l2_subdev_video_ops s5kjns_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5kjns_pad_ops = {
	.enum_mbus_code = s5kjns_enum_mbus_code,
	.enum_frame_size = s5kjns_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5kjns_set_fmt,
	.get_selection = s5kjns_get_selection,
	.enable_streams = s5kjns_enable_streams,
	.disable_streams = s5kjns_disable_streams,
};

static const struct v4l2_subdev_ops s5kjns_subdev_ops = {
	.video = &s5kjns_video_ops,
	.pad = &s5kjns_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5kjns_internal_ops = {
	.init_state = s5kjns_init_state,
};

static int s5kjns_check_hwcfg(struct device *dev)
{
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -EINVAL, "no endpoint found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != S5KJNS_DATA_LANES)
		ret = dev_err_probe(dev, -EINVAL, "expected %u data lanes\n",
				    S5KJNS_DATA_LANES);

	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int s5kjns_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5kjns *sensor;
	unsigned int i;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->variant = device_get_match_data(dev);
	if (!sensor->variant)
		return -EINVAL;

	ret = s5kjns_check_hwcfg(dev);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5kjns_subdev_ops);

	sensor->inclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->inclk))
		return dev_err_probe(dev, PTR_ERR(sensor->inclk),
				     "failed to get clock\n");

	clk_set_rate(sensor->inclk, sensor->variant->xvclk_rate);

	sensor->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(s5kjns_req_supplies); i++)
		sensor->supplies[i].supply = s5kjns_req_supplies[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(s5kjns_req_supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->vaf = devm_regulator_get_optional(dev, "vaf");
	if (IS_ERR(sensor->vaf)) {
		if (PTR_ERR(sensor->vaf) == -ENODEV)
			sensor->vaf = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(sensor->vaf),
					     "failed to get vaf\n");
	}

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init CCI regmap\n");

	ret = s5kjns_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = s5kjns_check_id(sensor);
	if (ret)
		goto err_power_off;

	ret = s5kjns_init_controls(sensor);
	if (ret)
		goto err_power_off;

	sensor->sd.internal_ops = &s5kjns_internal_ops;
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
	s5kjns_power_off(dev);
	return ret;
}

static void s5kjns_remove(struct i2c_client *client)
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
		s5kjns_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static const struct dev_pm_ops s5kjns_pm_ops = {
	SET_RUNTIME_PM_OPS(s5kjns_power_off, s5kjns_power_on, NULL)
};

static const struct of_device_id s5kjns_of_match[] = {
	{ .compatible = "samsung,s5kjns", .data = &s5kjns_data },
	{ .compatible = "samsung,s5k484f", .data = &s5k484f_data },
	{ }
};
MODULE_DEVICE_TABLE(of, s5kjns_of_match);

static struct i2c_driver s5kjns_i2c_driver = {
	.driver = {
		.name = "s5kjns",
		.pm = pm_ptr(&s5kjns_pm_ops),
		.of_match_table = s5kjns_of_match,
	},
	.probe = s5kjns_probe,
	.remove = s5kjns_remove,
};
module_i2c_driver(s5kjns_i2c_driver);

MODULE_DESCRIPTION("Samsung S5KJNS / S5K484F MIPI CSI-2 image sensor driver");
MODULE_LICENSE("GPL");

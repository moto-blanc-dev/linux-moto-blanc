// SPDX-License-Identifier: GPL-2.0-only
/*
 * OmniVision OV32D40 (0x563244) 32 MP MIPI CSI-2 10-bit RAW image sensor driver.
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

#include "ov32d40-regs.h"

#define OV32D40_REG_STREAMING		CCI_REG8(0x0100)
#define OV32D40_REG_SW_RESET		CCI_REG8(0x0103)
#define OV32D40_REG_CHIP_ID		CCI_REG24(0x300a)
#define OV32D40_CHIP_ID			0x563244
#define OV32D40_REG_EXPOSURE		CCI_REG24(0x3500)
#define OV32D40_REG_AGAIN		CCI_REG16(0x3508)
#define OV32D40_REG_VTS			CCI_REG16(0x380e)
#define OV32D40_REG_TEST_PATTERN	CCI_REG8(0x50c1)

#define OV32D40_XVCLK_RATE		19200000
#define OV32D40_DATA_LANES		4
#define OV32D40_LINK_FREQ		842400000LL
#define OV32D40_NATIVE_WIDTH		6592
#define OV32D40_NATIVE_HEIGHT		4960
#define OV32D40_PIXEL_ARRAY_LEFT	32
#define OV32D40_PIXEL_ARRAY_TOP		32
#define OV32D40_PIXEL_ARRAY_WIDTH	6528
#define OV32D40_PIXEL_ARRAY_HEIGHT	4896
#define OV32D40_WIDTH			3264
#define OV32D40_HEIGHT			2448
#define OV32D40_HTS			4728
#define OV32D40_VTS_MIN			2820
#define OV32D40_VTS_MAX			0xffff
#define OV32D40_EXPOSURE_MIN		4
#define OV32D40_EXPOSURE_MARGIN		12
#define OV32D40_EXPOSURE_DEFAULT	0x0400
/* 16-bit fixed-point in 1/256 units: Min 1.125x (288), Max 62.0x (15872) */
#define OV32D40_AGAIN_MIN		288
#define OV32D40_AGAIN_MAX		15872
#define OV32D40_AGAIN_DEFAULT		1024

static const char * const ov32d40_supply_names[] = {
	"vddio",
	"vddd",
	"vdda",
};

static const s64 ov32d40_link_freqs[] = {
	OV32D40_LINK_FREQ,
};

static const char * const ov32d40_test_pattern_menu[] = {
	"Disabled",
	"Color Bars",
};

struct ov32d40 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *inclk;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov32d40_supply_names)];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
};

static inline struct ov32d40 *sd_to_ov32d40(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov32d40, sd);
}

static int ov32d40_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov32d40 *sensor = sd_to_ov32d40(sd);
	int ret;

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(ov32d40_supply_names),
				    sensor->supplies);
	if (ret) {
		dev_err(dev, "failed to enable supplies: %d\n", ret);
		return ret;
	}

	usleep_range(5000, 6000);

	ret = clk_prepare_enable(sensor->inclk);
	if (ret) {
		dev_err(dev, "failed to enable mclk: %d\n", ret);
		regulator_bulk_disable(ARRAY_SIZE(ov32d40_supply_names),
				       sensor->supplies);
		return ret;
	}

	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(15000, 18000);

	return 0;
}

static int ov32d40_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov32d40 *sensor = sd_to_ov32d40(sd);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(2000, 3000);
	clk_disable_unprepare(sensor->inclk);
	regulator_bulk_disable(ARRAY_SIZE(ov32d40_supply_names),
			       sensor->supplies);

	return 0;
}

static int ov32d40_check_id(struct ov32d40 *sensor)
{
	struct device *dev = sensor->sd.dev;
	u64 chip_id = 0;
	int ret;

	ret = cci_read(sensor->regmap, OV32D40_REG_CHIP_ID, &chip_id, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip ID\n");

	if (chip_id != OV32D40_CHIP_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected chip ID 0x%06llx, expected 0x%06x\n",
				     chip_id, OV32D40_CHIP_ID);

	dev_info(dev, "OmniVision OV32D40 detected (chip ID 0x%06llx)\n", chip_id);
	return 0;
}

static int ov32d40_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov32d40 *sensor =
		container_of(ctrl->handler, struct ov32d40, ctrl_handler);
	struct device *dev = sensor->sd.dev;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		u32 exp_max = OV32D40_HEIGHT + ctrl->val - OV32D40_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sensor->exposure,
					       OV32D40_EXPOSURE_MIN, exp_max, 1,
					       min_t(u32, OV32D40_EXPOSURE_DEFAULT, exp_max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(sensor->regmap, OV32D40_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(sensor->regmap, OV32D40_REG_AGAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(sensor->regmap, OV32D40_REG_VTS,
				OV32D40_HEIGHT + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		if (ctrl->val)
			ret = cci_write(sensor->regmap, OV32D40_REG_TEST_PATTERN,
					0x01, NULL);
		else
			ret = 0;
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put_autosuspend(dev);
	return ret;
}

static const struct v4l2_ctrl_ops ov32d40_ctrl_ops = {
	.s_ctrl = ov32d40_s_ctrl,
};

static int ov32d40_init_controls(struct ov32d40 *sensor)
{
	struct v4l2_ctrl_handler *hdlr = &sensor->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	u64 pixel_rate = div_u64((u64)OV32D40_LINK_FREQ * 2 * OV32D40_DATA_LANES, 10);
	u32 vblank_min = OV32D40_VTS_MIN - OV32D40_HEIGHT;
	u32 hblank = OV32D40_HTS - OV32D40_WIDTH;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->sd.dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdlr, 8);

	sensor->link_freq = v4l2_ctrl_new_int_menu(hdlr, NULL, V4L2_CID_LINK_FREQ,
						   0, 0, ov32d40_link_freqs);
	sensor->pixel_rate = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_PIXEL_RATE,
					       0, pixel_rate, 1, pixel_rate);
	sensor->vblank = v4l2_ctrl_new_std(hdlr, &ov32d40_ctrl_ops, V4L2_CID_VBLANK,
					   vblank_min, OV32D40_VTS_MAX - OV32D40_HEIGHT,
					   1, vblank_min);
	sensor->hblank = v4l2_ctrl_new_std(hdlr, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	sensor->exposure = v4l2_ctrl_new_std(hdlr, &ov32d40_ctrl_ops, V4L2_CID_EXPOSURE,
					     OV32D40_EXPOSURE_MIN,
					     OV32D40_VTS_MIN - OV32D40_EXPOSURE_MARGIN,
					     1, OV32D40_EXPOSURE_DEFAULT);
	v4l2_ctrl_new_std(hdlr, &ov32d40_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV32D40_AGAIN_MIN, OV32D40_AGAIN_MAX, 1,
			  OV32D40_AGAIN_DEFAULT);
	v4l2_ctrl_new_std_menu_items(hdlr, &ov32d40_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(ov32d40_test_pattern_menu) - 1,
				     0, 0, ov32d40_test_pattern_menu);

	ret = v4l2_ctrl_new_fwnode_properties(hdlr, &ov32d40_ctrl_ops, &props);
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

static int ov32d40_apply_mode(struct ov32d40 *sensor)
{
	int err = 0;

	cci_write(sensor->regmap, CCI_REG8(0x1001), 0x04, &err);
	if (err)
		return err;
	usleep_range(500, 1000);

	cci_write(sensor->regmap, OV32D40_REG_SW_RESET, 0x01, &err);
	if (err)
		return err;
	usleep_range(5000, 6000);

	err = cci_multi_reg_write(sensor->regmap, ov32d40_init_regs,
				  ARRAY_SIZE(ov32d40_init_regs), NULL);
	if (err)
		return err;
	usleep_range(5000, 6000);

	return cci_multi_reg_write(sensor->regmap, ov32d40_3264x2448_regs,
				   ARRAY_SIZE(ov32d40_3264x2448_regs), NULL);
}

static int ov32d40_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct ov32d40 *sensor = sd_to_ov32d40(sd);
	struct device *dev = sd->dev;
	int ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		return ret;

	ret = ov32d40_apply_mode(sensor);
	if (ret) {
		dev_err(dev, "failed to configure mode: %d\n", ret);
		goto err_pm;
	}

	ret = __v4l2_ctrl_handler_setup(&sensor->ctrl_handler);
	if (ret)
		goto err_pm;

	ret = cci_multi_reg_write(sensor->regmap, ov32d40_streamon_regs,
				  ARRAY_SIZE(ov32d40_streamon_regs), NULL);
	if (ret) {
		dev_err(dev, "failed to start streaming: %d\n", ret);
		goto err_pm;
	}

	{
		u64 mode_sel = 0;

		usleep_range(30000, 35000);
		cci_read(sensor->regmap, OV32D40_REG_STREAMING, &mode_sel, NULL);
		dev_info_ratelimited(dev, "stream on (%ux%u): mode=0x%02llx\n",
				     OV32D40_WIDTH, OV32D40_HEIGHT, mode_sel);
	}

	return 0;

err_pm:
	pm_runtime_put_autosuspend(dev);
	return ret;
}

static int ov32d40_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   u32 pad, u64 streams_mask)
{
	struct ov32d40 *sensor = sd_to_ov32d40(sd);

	cci_multi_reg_write(sensor->regmap, ov32d40_streamoff_regs,
			    ARRAY_SIZE(ov32d40_streamoff_regs), NULL);
	/* Allow current frame (~34 ms at 29 fps) to finish before VFE teardown. */
	usleep_range(35000, 40000);
	pm_runtime_put_autosuspend(sd->dev);
	return 0;
}

static void ov32d40_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = OV32D40_WIDTH;
	fmt->height = OV32D40_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov32d40_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index != 0)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int ov32d40_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->code != MEDIA_BUS_FMT_SBGGR10_1X10 || fse->index != 0)
		return -EINVAL;
	fse->min_width = OV32D40_WIDTH;
	fse->max_width = OV32D40_WIDTH;
	fse->min_height = OV32D40_HEIGHT;
	fse->max_height = OV32D40_HEIGHT;
	return 0;
}

static int ov32d40_set_fmt(struct v4l2_subdev *sd,
			   const struct v4l2_subdev_client_info *ci,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format = v4l2_subdev_state_get_format(state, 0);

	ov32d40_fill_format(&fmt->format);
	*format = fmt->format;
	return 0;
}

static int ov32d40_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = OV32D40_PIXEL_ARRAY_LEFT;
		sel->r.top = OV32D40_PIXEL_ARRAY_TOP;
		sel->r.width = OV32D40_PIXEL_ARRAY_WIDTH;
		sel->r.height = OV32D40_PIXEL_ARRAY_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = OV32D40_NATIVE_WIDTH;
		sel->r.height = OV32D40_NATIVE_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int ov32d40_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	ov32d40_fill_format(v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static const struct v4l2_subdev_video_ops ov32d40_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov32d40_pad_ops = {
	.enum_mbus_code = ov32d40_enum_mbus_code,
	.enum_frame_size = ov32d40_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov32d40_set_fmt,
	.get_selection = ov32d40_get_selection,
	.enable_streams = ov32d40_enable_streams,
	.disable_streams = ov32d40_disable_streams,
};

static const struct v4l2_subdev_ops ov32d40_subdev_ops = {
	.video = &ov32d40_video_ops,
	.pad = &ov32d40_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov32d40_internal_ops = {
	.init_state = ov32d40_init_state,
};

static int ov32d40_check_hwcfg(struct device *dev)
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV32D40_DATA_LANES)
		ret = dev_err_probe(dev, -EINVAL, "expected %u data lanes\n",
				    OV32D40_DATA_LANES);

	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int ov32d40_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov32d40 *sensor;
	unsigned int i;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	ret = ov32d40_check_hwcfg(dev);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&sensor->sd, client, &ov32d40_subdev_ops);

	sensor->inclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->inclk))
		return dev_err_probe(dev, PTR_ERR(sensor->inclk),
				     "failed to get clock\n");

	clk_set_rate(sensor->inclk, OV32D40_XVCLK_RATE);

	sensor->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(ov32d40_supply_names); i++)
		sensor->supplies[i].supply = ov32d40_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov32d40_supply_names),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return dev_err_probe(dev, PTR_ERR(sensor->regmap),
				     "failed to init CCI regmap\n");

	ret = ov32d40_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = ov32d40_check_id(sensor);
	if (ret)
		goto err_power_off;

	ret = ov32d40_init_controls(sensor);
	if (ret)
		goto err_power_off;

	sensor->sd.internal_ops = &ov32d40_internal_ops;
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
	ov32d40_power_off(dev);
	return ret;
}

static void ov32d40_remove(struct i2c_client *client)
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
		ov32d40_power_off(dev);
		pm_runtime_set_suspended(dev);
	}
}

static const struct dev_pm_ops ov32d40_pm_ops = {
	SET_RUNTIME_PM_OPS(ov32d40_power_off, ov32d40_power_on, NULL)
};

static const struct of_device_id ov32d40_of_match[] = {
	{ .compatible = "ovti,ov32d40" },
	{ }
};
MODULE_DEVICE_TABLE(of, ov32d40_of_match);

static struct i2c_driver ov32d40_i2c_driver = {
	.driver = {
		.name = "ov32d40",
		.pm = pm_ptr(&ov32d40_pm_ops),
		.of_match_table = ov32d40_of_match,
	},
	.probe = ov32d40_probe,
	.remove = ov32d40_remove,
};
module_i2c_driver(ov32d40_i2c_driver);

MODULE_DESCRIPTION("OmniVision OV32D40 MIPI CSI-2 image sensor driver");
MODULE_LICENSE("GPL");

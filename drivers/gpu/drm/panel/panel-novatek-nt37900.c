// SPDX-License-Identifier: GPL-2.0-only
/*
 * Motorola Razr Fold (blanc) CSOT AMOLED DSI panel driver:
 * - Inner 8.09" CSOT NT37900 (2484x2232 @ 120Hz, DSC 1.1 10bpc/8bpp CMD)
 * - Outer 6.67" CSOT NT37707 (1080x2520 @ 120Hz, DSC 1.1 10bpc/8bpp CMD)
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

struct nt37900_panel_desc {
	const struct drm_display_mode mode;
	struct drm_dsc_config dsc;
	void (*init_sequence)(struct mipi_dsi_multi_context *dsi_ctx);
	u16 max_brightness;
	u16 default_brightness;
};

struct nt37900_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	const struct nt37900_panel_desc *desc;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	enum drm_panel_orientation orientation;
	bool prepared_once;
	bool prepared;
};

/* Exact stock blanc power-on sequence: vddio (1.8V) -> vdd (1.2V) -> vci (3.0V) */
static const struct regulator_bulk_data nt37900_supplies[] = {
	{ .supply = "vddio" },
	{ .supply = "vdd" },
	{ .supply = "vci" },
};

static int nt37900_power_on(struct nt37900_panel *ctx)
{
	int ret;

	ret = regulator_enable(ctx->supplies[0].consumer); /* vddio */
	if (ret < 0)
		return ret;
	usleep_range(2000, 3000);

	ret = regulator_enable(ctx->supplies[1].consumer); /* vdd */
	if (ret < 0)
		goto err_vdd;
	usleep_range(2000, 3000);

	ret = regulator_enable(ctx->supplies[2].consumer); /* vci */
	if (ret < 0)
		goto err_vci;
	usleep_range(5000, 6000);

	return 0;

err_vci:
	regulator_disable(ctx->supplies[1].consumer);
err_vdd:
	regulator_disable(ctx->supplies[0].consumer);
	return ret;
}

static void nt37900_power_off(struct nt37900_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(2000, 3000);

	regulator_disable(ctx->supplies[2].consumer); /* vci */
	usleep_range(2000, 3000);

	regulator_disable(ctx->supplies[1].consumer); /* vdd */
	usleep_range(2000, 3000);

	regulator_disable(ctx->supplies[0].consumer); /* vddio */
}

static inline struct nt37900_panel *to_nt37900_panel(struct drm_panel *panel)
{
	return container_of(panel, struct nt37900_panel, panel);
}

static void nt37900_reset(struct nt37900_panel *ctx)
{
	/* Exact blanc reset sequence: LOW 3ms, HIGH 1ms, LOW 1ms, HIGH 20ms */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(3000, 4000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);
}

static void csot_nt37900_init_seq(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc2, 0x12);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb5, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x03);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb5, 0x07);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x3b, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x03);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0xff, 0xdc);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x3c, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0xff, 0xdc);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x3d, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0xff, 0xdc);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9d, 0xaa);
	mipi_dsi_msleep(dsi_ctx, 20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc2, 0x11);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb5, 0x00, 0x14);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb6, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb6, 0x1c, 0xab, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x18);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb6, 0x1d, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x1b);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb6, 0x0d, 0xd5, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x03);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb5, 0x03);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x2b, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x03);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x0f, 0xfe);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x2b, 0x10, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x03, 0xa3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x2b, 0x20, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x00, 0x4f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x2b, 0x30, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x12);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb8, 0x03, 0xa3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x06);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb5, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfd, 0x40);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa3, 0x84, 0x4d, 0xbf, 0xcd, 0xbf);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc0, 0x38);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x59);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd5, 0x00, 0x1f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x1c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xba, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xdd, 0x5e);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x09, 0x60);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x03);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc7, 0x47);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x41);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbb, 0x57);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x47);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbb, 0x4a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x5f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbb, 0x57);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x65);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xbb, 0x4a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x29);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf8, 0x0b, 0xb5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf8, 0x01, 0x3e);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf6, 0x70, 0x07, 0x70, 0x70, 0x70, 0x70, 0x70);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x68, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6b, 0x01, 0xe8, 0x05, 0xd0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6d, 0x77);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfd, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfe, 0x83);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfe, 0x07, 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x82);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x11);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf8, 0x0f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x17, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x26, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5f, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2a, 0x00, 0x00, 0x09, 0xb3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2b, 0x00, 0x00, 0x08, 0xb7);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0xcc);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x90, 0x03, 0x43);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x91, 0xab, 0x28, 0x00, 0x08, 0xc2, 0x00, 0x03, 0x6d, 0x01, 0x01, 0x00, 0x11, 0x0d, 0xb7, 0x05, 0x87, 0x10, 0xf0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x84);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x15);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd8, 0x41);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc4, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x06);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x37, 0x3e, 0x37, 0x00, 0x38);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb4, 0x2d, 0x2c, 0x36, 0x3e, 0x3e);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb6, 0x37, 0x3e, 0x37, 0x08, 0x38);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xba, 0x2d, 0x2c, 0x36, 0x3e, 0x3e);
	mipi_dsi_dcs_exit_sleep_mode_multi(dsi_ctx);
	mipi_dsi_msleep(dsi_ctx, 120);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa3, 0x84, 0x4d, 0xbf, 0xcd, 0xbf);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa3, 0x02, 0x04, 0xb5, 0x02, 0x03, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x12);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa3, 0x01, 0x00, 0x9d, 0x00, 0x00, 0xaa);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0xa1);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa3, 0x02, 0x04, 0xb5, 0x02, 0x03, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0xae);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xa3, 0x01, 0x00, 0x9d, 0x00, 0x00, 0xaa);
	mipi_dsi_dcs_set_display_on_multi(dsi_ctx);
}

static void csot_nt37707_init_seq(struct mipi_dsi_multi_context *dsi_ctx)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x2f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x99, 0x29, 0x02, 0x60, 0xe3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x06);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x29);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x60, 0xe3);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0b);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x3f, 0x41, 0x2a, 0x3f, 0x52, 0xeb, 0x3f, 0x1d, 0xdf, 0x3f, 0x3b, 0xb0, 0x3f, 0x41, 0x95, 0x3f, 0x0d, 0x75, 0x3f, 0x4b, 0x9a, 0x3f, 0x4c, 0x43, 0x3f, 0x41, 0x95, 0x3f, 0x0d, 0x75, 0x01, 0x10, 0x00, 0x00, 0x10, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x00, 0xaa, 0x02, 0xaa, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0xdd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x07);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x09);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc3, 0x07);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc4, 0x00, 0x92, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x06);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x8d, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x09, 0x60);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb2, 0x05, 0x05);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x09);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0xff, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x06, 0x64);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x09, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x06);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x0d, 0xbf);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x0d, 0xc0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x1d, 0x24);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x2c, 0x50);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0e);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x14);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x10, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x1a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x26);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x2c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x1f, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x32);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x38);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xd0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x62, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x78);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x10, 0x00, 0x2a, 0x00, 0xc2, 0x01, 0xda, 0x03, 0x7c, 0x05, 0xb1, 0x08, 0x80, 0x0b, 0xee, 0x0f, 0xff, 0x05, 0x55, 0x05, 0x56, 0x05, 0x55);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x6f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x02, 0x1c, 0x04, 0x38, 0x02, 0x1c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0x8d, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0x9a, 0xf4, 0xb5, 0x0d, 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x23);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0x0d, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0x9a, 0xf4, 0xb5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x37);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0x0d, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xff, 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x4b);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0x0d, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0x9a, 0xf4, 0xb5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x5f);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0x0d, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xff, 0xff, 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x73);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0x0d, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0xdd, 0xff, 0xff, 0x9a, 0xf4, 0xb5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xba, 0x00, 0x01, 0x03, 0xa4, 0x03, 0xa4, 0x05, 0xb8, 0x05, 0xb8, 0x07, 0xd8, 0x07, 0xd8, 0x0a, 0x84);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xba, 0x0a, 0x84, 0x0d, 0xbf, 0x0d, 0xbf, 0x0d, 0xc0, 0x0d, 0xc0, 0x1d, 0x24, 0x1d, 0x24, 0x2c, 0x50);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xba, 0x2c, 0x50, 0x36, 0xe8, 0x36, 0xe8, 0x3c, 0x34, 0x3c, 0x34, 0x3f, 0xfc);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0x04, 0x52, 0xcd);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x1d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc1, 0x00, 0x80, 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x07);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x51, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc7, 0x22, 0x22);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x31);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc0, 0x00, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x35);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc0, 0x33, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x39);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc0, 0x00, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x3d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc0, 0x11, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x49);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xec, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc0, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb1, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb1, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x07);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb1, 0x00, 0x02, 0x1c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0b);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb1, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc4, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0a);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf6, 0x70, 0x70, 0x70, 0x70, 0x70);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x07);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf8, 0x4d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x23);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf8, 0x4d);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0xaa, 0x55, 0xa5, 0x81);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x0c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfd, 0x08);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x10);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x40);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x13);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf9, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x17, 0x30);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2a, 0x00, 0x00, 0x04, 0x37);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2b, 0x00, 0x00, 0x09, 0xd7);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x90, 0x03);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x90, 0x43);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x91, 0xab, 0xa8, 0x00, 0x14, 0xc2, 0x00, 0x02, 0x0e, 0x01, 0xe8, 0x00, 0x07, 0x05, 0x0e, 0x05, 0x16, 0x10, 0xf0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x06);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6d, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x2f, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x5f, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x51, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x04);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x51, 0x3f, 0xfc);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55, 0xaa, 0x52, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x6f, 0x02);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc7, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x26, 0x00);
	mipi_dsi_dcs_exit_sleep_mode_multi(dsi_ctx);
	mipi_dsi_msleep(dsi_ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(dsi_ctx);
}

static int nt37900_prepare(struct drm_panel *panel)
{
	struct nt37900_panel *ctx = to_nt37900_panel(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	struct drm_dsc_picture_parameter_set pps;
	int ret;

	ret = nt37900_power_on(ctx);
	if (ret < 0)
		return ret;

	/*
	 * If the bootloader (ABL/EDK2) left this panel active (continuous
	 * splash), a short 3ms reset pulse while ELVDD/ELVSS is running leaves
	 * NT37900 black until a full Sleep-In + reset cycle. Shut down cleanly
	 * before the initial reset on first prepare.
	 */
	if (!ctx->prepared_once && gpiod_get_value_cansleep(ctx->reset_gpio) == 0) {
		struct mipi_dsi_multi_context off_ctx = { .dsi = dsi };

		dev_info(&dsi->dev, "panel active from bootloader; sleeping and resetting cleanly\n");
		dsi->mode_flags |= MIPI_DSI_MODE_LPM;
		mipi_dsi_dcs_set_display_off_multi(&off_ctx);
		mipi_dsi_msleep(&off_ctx, 20);
		mipi_dsi_dcs_enter_sleep_mode_multi(&off_ctx);
		mipi_dsi_msleep(&off_ctx, 120);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		msleep(20);
	}
	ctx->prepared_once = true;

	nt37900_reset(ctx);

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	ctx->desc->init_sequence(&dsi_ctx);

	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	mipi_dsi_compression_mode_multi(&dsi_ctx, true);
	mipi_dsi_msleep(&dsi_ctx, 28);

	if (dsi_ctx.accum_err) {
		ret = dsi_ctx.accum_err;
		nt37900_power_off(ctx);
		return ret;
	}

	ctx->prepared = true;

	return 0;
}

static int nt37900_disable(struct drm_panel *panel)
{
	struct nt37900_panel *ctx = to_nt37900_panel(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	/* Stock blanc live.dts sends 0x28/0x10 off sequence in LPM */
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	return dsi_ctx.accum_err;
}

static int nt37900_unprepare(struct drm_panel *panel)
{
	struct nt37900_panel *ctx = to_nt37900_panel(panel);

	ctx->prepared = false;
	nt37900_power_off(ctx);

	return 0;
}

static int nt37900_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct nt37900_panel *ctx = to_nt37900_panel(panel);

	return drm_connector_helper_get_modes_fixed(connector, &ctx->desc->mode);
}

static enum drm_panel_orientation nt37900_get_orientation(struct drm_panel *panel)
{
	struct nt37900_panel *ctx = to_nt37900_panel(panel);

	return ctx->orientation;
}

static const struct drm_panel_funcs nt37900_panel_funcs = {
	.prepare = nt37900_prepare,
	.disable = nt37900_disable,
	.unprepare = nt37900_unprepare,
	.get_modes = nt37900_get_modes,
	.get_orientation = nt37900_get_orientation,
};

static int nt37900_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct nt37900_panel *ctx = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	if (!ctx || !ctx->prepared)
		return 0;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return ret < 0 ? ret : 0;
}

static const struct backlight_ops nt37900_bl_ops = {
	.update_status = nt37900_bl_update_status,
};

static struct backlight_device *
nt37900_create_backlight(struct mipi_dsi_device *dsi,
			 const struct nt37900_panel_desc *desc)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = desc->default_brightness,
		.max_brightness = desc->max_brightness,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &nt37900_bl_ops, &props);
}

static int nt37900_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct nt37900_panel_desc *desc;
	struct nt37900_panel *ctx;
	int ret;

	desc = of_device_get_match_data(dev);
	if (!desc)
		return -ENODEV;

	ctx = devm_drm_panel_alloc(dev, struct nt37900_panel, panel,
				   &nt37900_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(nt37900_supplies),
					    nt37900_supplies, &ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	ctx->desc = desc;
	ctx->dsc = desc->dsc;
	mipi_dsi_set_drvdata(dsi, ctx);

	ret = drm_of_get_panel_orientation(dev->of_node, &ctx->orientation);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get panel orientation\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB101010;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT;
	dsi->dsc = &ctx->dsc;

	ctx->panel.prepare_prev_first = true;
	ctx->panel.backlight = nt37900_create_backlight(dsi, desc);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void nt37900_remove(struct mipi_dsi_device *dsi)
{
	struct nt37900_panel *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct nt37900_panel_desc blanc_csot_nt37900_desc = {
	.mode = {
		.clock = (2484 + 42 + 16 + 32) * (2232 + 32 + 2 + 40) * 120 / 1000,
		.hdisplay = 2484,
		.hsync_start = 2484 + 42,
		.hsync_end = 2484 + 42 + 16,
		.htotal = 2484 + 42 + 16 + 32,
		.vdisplay = 2232,
		.vsync_start = 2232 + 32,
		.vsync_end = 2232 + 32 + 2,
		.vtotal = 2232 + 32 + 2 + 40,
		.width_mm = 152,
		.height_mm = 137,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	.dsc = {
		.dsc_version_major = 1,
		.dsc_version_minor = 1,
		.slice_height = 8,
		.slice_width = 1242,
		.slice_count = 2,
		.bits_per_component = 10,
		.bits_per_pixel = 8 << 4,
		.block_pred_enable = true,
		/* Novatek IC (qcom,mdss-dsc-novateck-ic) uses range_max_qp[0] = 8 */
		.rc_range_params = {
			[0] = { .range_max_qp = 8 },
		},
	},
	.init_sequence = csot_nt37900_init_seq,
	.max_brightness = 0x3cf0,
	.default_brightness = 0x1cc8,
};

static const struct nt37900_panel_desc blanc_csot_nt37707_desc = {
	.mode = {
		.clock = (1080 + 96 + 32 + 64) * (2520 + 44 + 4 + 28) * 120 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 96,
		.hsync_end = 1080 + 96 + 32,
		.htotal = 1080 + 96 + 32 + 64,
		.vdisplay = 2520,
		.vsync_start = 2520 + 44,
		.vsync_end = 2520 + 44 + 4,
		.vtotal = 2520 + 44 + 4 + 28,
		.width_mm = 66,
		.height_mm = 153,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	},
	.dsc = {
		.dsc_version_major = 1,
		.dsc_version_minor = 1,
		.slice_height = 20,
		.slice_width = 540,
		.slice_count = 2,
		.bits_per_component = 10,
		.bits_per_pixel = 8 << 4,
		.block_pred_enable = true,
		/* Novatek IC (qcom,mdss-dsc-novateck-ic) uses range_max_qp[0] = 8 */
		.rc_range_params = {
			[0] = { .range_max_qp = 8 },
		},
	},
	.init_sequence = csot_nt37707_init_seq,
	.max_brightness = 0x3cf0,
	.default_brightness = 0x1cc8,
};

static const struct of_device_id nt37900_of_match[] = {
	{ .compatible = "motorola,blanc-csot-nt37900", .data = &blanc_csot_nt37900_desc },
	{ .compatible = "motorola,blanc-csot-nt37707", .data = &blanc_csot_nt37707_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, nt37900_of_match);

static struct mipi_dsi_driver nt37900_driver = {
	.probe = nt37900_probe,
	.remove = nt37900_remove,
	.driver = {
		.name = "panel-novatek-nt37900",
		.of_match_table = nt37900_of_match,
	},
};
module_mipi_dsi_driver(nt37900_driver);

MODULE_DESCRIPTION("Motorola Razr Fold CSOT NT37900/NT37707 AMOLED DSI panel driver");
MODULE_LICENSE("GPL");

// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Goodix Berlin Touchscreen Driver
 *
 * Copyright (C) 2020 - 2021 Goodix, Inc.
 * Copyright (C) 2023 Linaro Ltd.
 *
 * Based on goodix_ts_berlin driver.
 */
#include <linux/unaligned.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/input.h>

#include "goodix_berlin.h"

struct goodix_berlin_spi_ctx {
	struct spi_device *spi;
	const struct goodix_berlin_ic_data *ic_data;
	struct mutex buf_lock;
	u8 *tx_buf;
	u8 *rx_buf;
	size_t buf_len;
};

#define GOODIX_BERLIN_SPI_TRANS_PREFIX_LEN	1
#define GOODIX_BERLIN_REGISTER_WIDTH		4
#define GOODIX_BERLIN_SPI_READ_DUMMY_LEN_A	4
#define GOODIX_BERLIN_SPI_READ_DUMMY_LEN_D	3
#define GOODIX_BERLIN_SPI_READ_PREFIX_LEN_A	(GOODIX_BERLIN_SPI_TRANS_PREFIX_LEN + \
						 GOODIX_BERLIN_REGISTER_WIDTH + \
						 GOODIX_BERLIN_SPI_READ_DUMMY_LEN_A)
#define GOODIX_BERLIN_SPI_READ_PREFIX_LEN_D	(GOODIX_BERLIN_SPI_TRANS_PREFIX_LEN + \
						 GOODIX_BERLIN_REGISTER_WIDTH + \
						 GOODIX_BERLIN_SPI_READ_DUMMY_LEN_D)
#define GOODIX_BERLIN_SPI_WRITE_PREFIX_LEN	(GOODIX_BERLIN_SPI_TRANS_PREFIX_LEN + \
						 GOODIX_BERLIN_REGISTER_WIDTH)

#define GOODIX_BERLIN_SPI_WRITE_FLAG		0xF0
#define GOODIX_BERLIN_SPI_READ_FLAG		0xF1

static int goodix_berlin_spi_ensure_bufs(struct goodix_berlin_spi_ctx *ctx,
					 size_t len)
{
	u8 *new_tx, *new_rx;

	if (ctx->buf_len >= len)
		return 0;

	new_tx = kmalloc(len, GFP_KERNEL);
	if (!new_tx)
		return -ENOMEM;

	new_rx = kmalloc(len, GFP_KERNEL);
	if (!new_rx) {
		kfree(new_tx);
		return -ENOMEM;
	}

	kfree(ctx->tx_buf);
	kfree(ctx->rx_buf);
	ctx->tx_buf = new_tx;
	ctx->rx_buf = new_rx;
	ctx->buf_len = len;

	return 0;
}

static void goodix_berlin_spi_free_bufs(void *data)
{
	struct goodix_berlin_spi_ctx *ctx = data;

	kfree(ctx->tx_buf);
	kfree(ctx->rx_buf);
	ctx->tx_buf = NULL;
	ctx->rx_buf = NULL;
	ctx->buf_len = 0;
}

static int goodix_berlin_spi_read(void *context, const void *reg_buf,
				  size_t reg_size, void *val_buf,
				  size_t val_size)
{
	struct goodix_berlin_spi_ctx *ctx = context;
	struct spi_device *spi = ctx->spi;
	const struct goodix_berlin_ic_data *ic_data = ctx->ic_data;
	struct spi_transfer xfers;
	struct spi_message spi_msg;
	const u32 *reg = reg_buf; /* reg is stored as native u32 at start of buffer */
	size_t total_len = ic_data->read_prefix_len + val_size;
	int error;

	if (reg_size != GOODIX_BERLIN_REGISTER_WIDTH)
		return -EINVAL;

	mutex_lock(&ctx->buf_lock);

	error = goodix_berlin_spi_ensure_bufs(ctx, total_len);
	if (error)
		goto out_unlock;

	spi_message_init(&spi_msg);
	memset(&xfers, 0, sizeof(xfers));

	/*
	 * Separate DMA-safe tx/rx buffers avoid DMA_MEM_TO_DEV / DMA_DEV_TO_MEM
	 * aliasing on QCOM GENI SPI DMA and eliminate per-IRQ heap allocations.
	 * Buffer format: 0xF1 + addr(4bytes) + dummy(3/4bytes) + data
	 */
	ctx->tx_buf[0] = GOODIX_BERLIN_SPI_READ_FLAG;
	put_unaligned_be32(*reg, ctx->tx_buf + GOODIX_BERLIN_SPI_TRANS_PREFIX_LEN);
	memset(ctx->tx_buf + GOODIX_BERLIN_SPI_TRANS_PREFIX_LEN + GOODIX_BERLIN_REGISTER_WIDTH,
	       0xff, ic_data->read_dummy_len);
	memset(ctx->tx_buf + ic_data->read_prefix_len, 0x00, val_size);

	xfers.tx_buf = ctx->tx_buf;
	xfers.rx_buf = ctx->rx_buf;
	xfers.len = total_len;
	xfers.cs_change = 0;
	spi_message_add_tail(&xfers, &spi_msg);

	error = spi_sync(spi, &spi_msg);
	if (error < 0) {
		dev_err_ratelimited(&spi->dev, "spi transfer error, %d\n", error);
		goto out_unlock;
	}

	memcpy(val_buf, ctx->rx_buf + ic_data->read_prefix_len, val_size);

out_unlock:
	mutex_unlock(&ctx->buf_lock);
	return error;
}

static int goodix_berlin_spi_write(void *context, const void *data,
				   size_t count)
{
	unsigned int len = count - GOODIX_BERLIN_REGISTER_WIDTH;
	struct goodix_berlin_spi_ctx *ctx = context;
	struct spi_device *spi = ctx->spi;
	struct spi_transfer xfers;
	struct spi_message spi_msg;
	const u32 *reg = data; /* reg is stored as native u32 at start of buffer */
	size_t total_len = GOODIX_BERLIN_SPI_WRITE_PREFIX_LEN + len;
	int error;

	mutex_lock(&ctx->buf_lock);

	error = goodix_berlin_spi_ensure_bufs(ctx, total_len);
	if (error)
		goto out_unlock;

	spi_message_init(&spi_msg);
	memset(&xfers, 0, sizeof(xfers));

	ctx->tx_buf[0] = GOODIX_BERLIN_SPI_WRITE_FLAG;
	put_unaligned_be32(*reg, ctx->tx_buf + GOODIX_BERLIN_SPI_TRANS_PREFIX_LEN);
	memcpy(ctx->tx_buf + GOODIX_BERLIN_SPI_WRITE_PREFIX_LEN,
	       data + GOODIX_BERLIN_REGISTER_WIDTH, len);

	xfers.tx_buf = ctx->tx_buf;
	xfers.len = total_len;
	xfers.cs_change = 0;
	spi_message_add_tail(&xfers, &spi_msg);

	error = spi_sync(spi, &spi_msg);
	if (error < 0)
		dev_err_ratelimited(&spi->dev, "spi transfer error, %d\n", error);

out_unlock:
	mutex_unlock(&ctx->buf_lock);
	return error;
}

static const struct regmap_config goodix_berlin_spi_regmap_conf = {
	.reg_bits = 32,
	.val_bits = 8,
	.read = goodix_berlin_spi_read,
	.write = goodix_berlin_spi_write,
};

/* vendor & product left unassigned here, should probably be updated from fw info */
static const struct input_id goodix_berlin_spi_input_id = {
	.bustype = BUS_SPI,
};

static int goodix_berlin_spi_probe(struct spi_device *spi)
{
	const struct goodix_berlin_ic_data *ic_data = spi_get_device_match_data(spi);
	struct goodix_berlin_spi_ctx *ctx;
	struct regmap_config regmap_config;
	struct regmap *regmap;
	size_t max_size;
	int error = 0;

	ctx = devm_kzalloc(&spi->dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->spi = spi;
	ctx->ic_data = ic_data;
	error = devm_mutex_init(&spi->dev, &ctx->buf_lock);
	if (error)
		return error;

	error = devm_add_action_or_reset(&spi->dev, goodix_berlin_spi_free_bufs, ctx);
	if (error)
		return error;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	error = spi_setup(spi);
	if (error)
		return error;

	max_size = spi_max_transfer_size(spi);

	regmap_config = goodix_berlin_spi_regmap_conf;
	regmap_config.max_raw_read = max_size - ic_data->read_prefix_len;
	regmap_config.max_raw_write = max_size - GOODIX_BERLIN_SPI_WRITE_PREFIX_LEN;

	regmap = devm_regmap_init(&spi->dev, NULL, ctx, &regmap_config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	error = goodix_berlin_probe(&spi->dev, spi->irq,
				    &goodix_berlin_spi_input_id, regmap,
				    ic_data);
	if (error)
		return error;

	return 0;
}

static const struct goodix_berlin_ic_data gt9897_data = {
	.fw_version_info_addr = GOODIX_BERLIN_FW_VERSION_INFO_ADDR_A,
	.ic_info_addr = GOODIX_BERLIN_IC_INFO_ADDR_A,
	.read_dummy_len = GOODIX_BERLIN_SPI_READ_DUMMY_LEN_A,
	.read_prefix_len = GOODIX_BERLIN_SPI_READ_PREFIX_LEN_A,
};

static const struct goodix_berlin_ic_data gt9916_data = {
	.fw_version_info_addr = GOODIX_BERLIN_FW_VERSION_INFO_ADDR_D,
	.ic_info_addr = GOODIX_BERLIN_IC_INFO_ADDR_D,
	.read_dummy_len = GOODIX_BERLIN_SPI_READ_DUMMY_LEN_D,
	.read_prefix_len = GOODIX_BERLIN_SPI_READ_PREFIX_LEN_D,
};

static const struct spi_device_id goodix_berlin_spi_ids[] = {
	{ .name = "gt9897", .driver_data = (long)&gt9897_data },
	{ .name = "gt9916", .driver_data = (long)&gt9916_data },
	{ },
};
MODULE_DEVICE_TABLE(spi, goodix_berlin_spi_ids);

static const struct of_device_id goodix_berlin_spi_of_match[] = {
	{ .compatible = "goodix,gt9897", .data = &gt9897_data },
	{ .compatible = "goodix,gt9916", .data = &gt9916_data },
	{ }
};
MODULE_DEVICE_TABLE(of, goodix_berlin_spi_of_match);

static void goodix_berlin_spi_shutdown(struct spi_device *spi)
{
	goodix_berlin_shutdown(&spi->dev);
}

static struct spi_driver goodix_berlin_spi_driver = {
	.driver = {
		.name = "goodix-berlin-spi",
		.of_match_table = goodix_berlin_spi_of_match,
		.pm = pm_sleep_ptr(&goodix_berlin_pm_ops),
		.dev_groups = goodix_berlin_groups,
	},
	.probe = goodix_berlin_spi_probe,
	.shutdown = goodix_berlin_spi_shutdown,
	.id_table = goodix_berlin_spi_ids,
};
module_spi_driver(goodix_berlin_spi_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Goodix Berlin SPI Touchscreen driver");
MODULE_AUTHOR("Neil Armstrong <neil.armstrong@linaro.org>");

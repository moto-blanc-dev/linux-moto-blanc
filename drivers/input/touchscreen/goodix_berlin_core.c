// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Goodix "Berlin" Touchscreen IC driver
 * Copyright (C) 2020 - 2021 Goodix, Inc.
 * Copyright (C) 2023 Linaro Ltd.
 *
 * Based on goodix_ts_berlin driver.
 *
 * This driver is distinct from goodix.c since hardware interface
 * is different enough to require a new driver.
 * None of the register address or data structure are close enough
 * to the previous generations.
 *
 * Currently the driver only handles Multitouch events with already
 * programmed firmware and "config" for "Revision A/D" Berlin IC.
 *
 * Support is missing for:
 * - ESD Management
 * - Firmware update/flashing
 * - "Config" update/flashing
 * - Stylus Events
 * - Gesture Events
 * - Support for revision B
 */

#include <drm/drm_panel.h>
#include <linux/bitfield.h>
#include <linux/export.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#include "goodix_berlin.h"

#define GOODIX_BERLIN_MAX_TOUCH			10

#define GOODIX_BERLIN_NORMAL_RESET_DELAY_MS	100

#define GOODIX_BERLIN_TOUCH_EVENT		BIT(7)
#define GOODIX_BERLIN_REQUEST_EVENT		BIT(6)
#define GOODIX_BERLIN_TOUCH_COUNT_MASK		GENMASK(3, 0)

#define GOODIX_BERLIN_REQUEST_CODE_RESET	3

#define GOODIX_BERLIN_POINT_TYPE_MASK		GENMASK(3, 0)
#define GOODIX_BERLIN_POINT_TYPE_STYLUS_HOVER	1
#define GOODIX_BERLIN_POINT_TYPE_STYLUS		3

#define GOODIX_BERLIN_TOUCH_ID_MASK		GENMASK(7, 4)

#define GOODIX_BERLIN_DEV_CONFIRM_VAL		0xAA
#define GOODIX_BERLIN_BOOTOPTION_ADDR		0x10000

#define GOODIX_BERLIN_IC_INFO_MAX_LEN		SZ_1K

#define GOODIX_BERLIN_CHECKSUM_SIZE		sizeof(u16)

/* THP (Touch Host Processing) raw mutual-capacitance frame processing */
#define GOODIX_BERLIN_THP_HDR_LEN		14
#define GOODIX_BERLIN_THP_MUTUAL_OFFSET		20
#define GOODIX_BERLIN_THP_MAX_CELLS		2048
#define GOODIX_BERLIN_THP_MAX_DRV		64
#define GOODIX_BERLIN_THP_MAX_SEN		64
#define GOODIX_BERLIN_THP_CAL_FRAMES		10
#define GOODIX_BERLIN_THP_THRESH_DOWN		72
#define GOODIX_BERLIN_THP_EDGE_THRESH_DOWN	54
#define GOODIX_BERLIN_THP_THRESH_UP		40
#define GOODIX_BERLIN_THP_THRESH_NEIGH		20
#define GOODIX_BERLIN_THP_MIN_NEIGH_PEAK	24
#define GOODIX_BERLIN_THP_EDGE_MIN_NEIGH_PEAK	16
#define GOODIX_BERLIN_THP_MIN_CLUSTER_W		85
#define GOODIX_BERLIN_THP_EDGE_MIN_CLUSTER_W	52
#define GOODIX_BERLIN_THP_NEG_PERSIST_FRAMES	12 /* ~90ms before fast neg recovery */
#define GOODIX_BERLIN_THP_NOISY_RECAL_FRAMES	8  /* ~60ms continuous noise -> recal */
#define GOODIX_BERLIN_THP_STUCK_FRAMES		1300 /* ~10s motionless weak touch */
#define GOODIX_BERLIN_THP_WEAK_STUCK_PEAK	140
#define GOODIX_BERLIN_THP_EDGE_PAD_Q8		112 /* ~0.44 cell border centroid compensation */

struct goodix_berlin_fw_version {
	u8 rom_pid[6];
	u8 rom_vid[3];
	u8 rom_vid_reserved;
	u8 patch_pid[8];
	u8 patch_vid[4];
	u8 patch_vid_reserved;
	u8 sensor_id;
	u8 reserved[2];
	__le16 checksum;
};

struct goodix_berlin_ic_info_version {
	u8 info_customer_id;
	u8 info_version_id;
	u8 ic_die_id;
	u8 ic_version_id;
	__le32 config_id;
	u8 config_version;
	u8 frame_data_customer_id;
	u8 frame_data_version_id;
	u8 touch_data_customer_id;
	u8 touch_data_version_id;
	u8 reserved[3];
} __packed;

struct goodix_berlin_ic_info_feature {
	__le16 freqhop_feature;
	__le16 calibration_feature;
	__le16 gesture_feature;
	__le16 side_touch_feature;
	__le16 stylus_feature;
} __packed;

struct goodix_berlin_ic_info_misc {
	__le32 cmd_addr;
	__le16 cmd_max_len;
	__le32 cmd_reply_addr;
	__le16 cmd_reply_len;
	__le32 fw_state_addr;
	__le16 fw_state_len;
	__le32 fw_buffer_addr;
	__le16 fw_buffer_max_len;
	__le32 frame_data_addr;
	__le16 frame_data_head_len;
	__le16 fw_attr_len;
	__le16 fw_log_len;
	u8 pack_max_num;
	u8 pack_compress_version;
	__le16 stylus_struct_len;
	__le16 mutual_struct_len;
	__le16 self_struct_len;
	__le16 noise_struct_len;
	__le32 touch_data_addr;
	__le16 touch_data_head_len;
	__le16 point_struct_len;
	__le16 reserved1;
	__le16 reserved2;
	__le32 mutual_rawdata_addr;
	__le32 mutual_diffdata_addr;
	__le32 mutual_refdata_addr;
	__le32 self_rawdata_addr;
	__le32 self_diffdata_addr;
	__le32 self_refdata_addr;
	__le32 iq_rawdata_addr;
	__le32 iq_refdata_addr;
	__le32 im_rawdata_addr;
	__le16 im_readata_len;
	__le32 noise_rawdata_addr;
	__le16 noise_rawdata_len;
	__le32 stylus_rawdata_addr;
	__le16 stylus_rawdata_len;
	__le32 noise_data_addr;
	__le32 esd_addr;
} __packed;

struct goodix_berlin_touch {
	u8 status;
	u8 reserved;
	__le16 x;
	__le16 y;
	__le16 w;
};
#define GOODIX_BERLIN_TOUCH_SIZE	sizeof(struct goodix_berlin_touch)

struct goodix_berlin_header {
	u8 status;
	u8 reserved1;
	u8 request_type;
	u8 reserved2[3];
	__le16 checksum;
};
#define GOODIX_BERLIN_HEADER_SIZE	sizeof(struct goodix_berlin_header)

struct goodix_berlin_event {
	struct goodix_berlin_header hdr;
	/* The data below is u16/__le16 aligned */
	u8 data[GOODIX_BERLIN_TOUCH_SIZE * GOODIX_BERLIN_MAX_TOUCH +
		GOODIX_BERLIN_CHECKSUM_SIZE];
};

struct goodix_berlin_core {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *avdd;
	struct regulator *vddio;
	struct gpio_desc *reset_gpio;
	struct touchscreen_properties props;
	struct goodix_berlin_fw_version fw_version;
	struct input_dev *input_dev;
	struct drm_panel_follower panel_follower;
	struct mutex pm_lock;
	bool powered;
	bool irq_enabled;
	bool panel_following;
	int irq;

	/* Runtime parameters extracted from IC_INFO buffer  */
	u32 touch_data_addr;
	u32 frame_data_addr;
	u16 frame_data_head_len;
	u16 fw_attr_len;
	u16 fw_log_len;
	u16 mutual_struct_len;
	u16 self_struct_len;
	u8 drv_num;
	u8 sen_num;

	/* THP raw-frame touch tracking (when IC firmware only streams THP frames) */
	bool thp_mode;
	u16 thp_n_cells;
	u16 thp_last_seq;
	bool thp_seq_valid;
	u8 thp_cal_frames;
	u8 thp_noisy_frames;
	u16 thp_still_frames;
	int thp_prev_touches;
	int thp_pend_touches;
	u8 *thp_buf;
	s32 *thp_base;
	s32 *thp_diff;
	u8 *thp_mask;
	u8 *thp_prev_mask;
	u8 *thp_neg_cnt;
	u16 thp_prev_r[GOODIX_BERLIN_MAX_TOUCH];
	u16 thp_prev_c[GOODIX_BERLIN_MAX_TOUCH];
	u16 thp_pend_r[GOODIX_BERLIN_MAX_TOUCH];
	u16 thp_pend_c[GOODIX_BERLIN_MAX_TOUCH];

	const struct goodix_berlin_ic_data *ic_data;

	struct goodix_berlin_event event;
};

static bool goodix_berlin_checksum_valid(const u8 *data, int size)
{
	u32 cal_checksum = 0;
	u16 r_checksum;
	int i;

	if (size < GOODIX_BERLIN_CHECKSUM_SIZE)
		return false;

	for (i = 0; i < size - GOODIX_BERLIN_CHECKSUM_SIZE; i++)
		cal_checksum += data[i];

	r_checksum = get_unaligned_le16(&data[i]);

	return (u16)cal_checksum == r_checksum;
}

static bool goodix_berlin_is_dummy_data(struct goodix_berlin_core *cd,
					const u8 *data, int size)
{
	int i;

	/*
	 * If the device is missing or doesn't respond the buffer
	 * could be filled with bus default line state, 0x00 or 0xff,
	 * so declare success the first time we encounter neither.
	 */
	for (i = 0; i < size; i++)
		if (data[i] > 0 && data[i] < 0xff)
			return false;

	return true;
}

static int goodix_berlin_dev_confirm(struct goodix_berlin_core *cd)
{
	u8 tx_buf[8], rx_buf[8];
	int retry = 3;
	int error;

	memset(tx_buf, GOODIX_BERLIN_DEV_CONFIRM_VAL, sizeof(tx_buf));
	while (retry--) {
		error = regmap_raw_write(cd->regmap,
					 GOODIX_BERLIN_BOOTOPTION_ADDR,
					 tx_buf, sizeof(tx_buf));
		if (error)
			return error;

		error = regmap_raw_read(cd->regmap,
					GOODIX_BERLIN_BOOTOPTION_ADDR,
					rx_buf, sizeof(rx_buf));
		if (error)
			return error;

		if (!memcmp(tx_buf, rx_buf, sizeof(tx_buf)))
			return 0;

		usleep_range(5000, 5100);
	}

	dev_err(cd->dev, "device confirm failed, rx_buf: %*ph\n",
		(int)sizeof(rx_buf), rx_buf);

	return -EINVAL;
}

static int goodix_berlin_power_on(struct goodix_berlin_core *cd)
{
	int error;

	error = regulator_enable(cd->vddio);
	if (error) {
		dev_err(cd->dev, "Failed to enable vddio: %d\n", error);
		return error;
	}

	/* Vendor waits 3ms for VDDIO to settle */
	usleep_range(3000, 3100);

	error = regulator_enable(cd->avdd);
	if (error) {
		dev_err(cd->dev, "Failed to enable avdd: %d\n", error);
		goto err_vddio_disable;
	}

	/* Vendor waits 15ms for AVDD to settle */
	usleep_range(15000, 15100);

	gpiod_set_value_cansleep(cd->reset_gpio, 0);

	/* Vendor waits 4ms for Firmware to initialize */
	usleep_range(4000, 4100);

	error = goodix_berlin_dev_confirm(cd);
	if (error)
		goto err_dev_reset;

	/* Vendor waits 100ms for Firmware to fully boot */
	msleep(GOODIX_BERLIN_NORMAL_RESET_DELAY_MS);

	return 0;

err_dev_reset:
	gpiod_set_value_cansleep(cd->reset_gpio, 1);
	regulator_disable(cd->avdd);
err_vddio_disable:
	regulator_disable(cd->vddio);
	return error;
}

static void goodix_berlin_power_off(struct goodix_berlin_core *cd)
{
	gpiod_set_value_cansleep(cd->reset_gpio, 1);
	regulator_disable(cd->avdd);
	regulator_disable(cd->vddio);
}

static int goodix_berlin_read_version(struct goodix_berlin_core *cd)
{
	int error;

	error = regmap_raw_read(cd->regmap, cd->ic_data->fw_version_info_addr,
				&cd->fw_version, sizeof(cd->fw_version));
	if (error) {
		dev_err(cd->dev, "error reading fw version, %d\n", error);
		return error;
	}

	if (!goodix_berlin_checksum_valid((u8 *)&cd->fw_version,
					  sizeof(cd->fw_version))) {
		dev_err(cd->dev, "invalid fw version: checksum error\n");
		return -EINVAL;
	}

	return 0;
}

/* Only extract necessary data for runtime */
static int goodix_berlin_parse_ic_info(struct goodix_berlin_core *cd,
				       const u8 *data, u16 length)
{
	struct goodix_berlin_ic_info_misc *misc;
	unsigned int offset = 0;

	offset += sizeof(__le16); /* length */
	offset += sizeof(struct goodix_berlin_ic_info_version);
	offset += sizeof(struct goodix_berlin_ic_info_feature);

	/* IC_INFO Parameters, variable width structure */
	if (offset + 4 >= length)
		goto invalid_offset;
	cd->drv_num = data[offset];
	cd->sen_num = data[offset + 1];
	offset += 4 * sizeof(u8); /* drv_num, sen_num, button_num, force_num */

#define ADVANCE_LE16_PARAMS()				\
	do {						\
		u8 param_num = data[offset++];		\
		offset += param_num * sizeof(__le16);	\
		if (offset >= length)			\
			goto invalid_offset;		\
	} while (0)
	ADVANCE_LE16_PARAMS(); /* active_scan_rate_num */
	ADVANCE_LE16_PARAMS(); /* mutual_freq_num*/
	ADVANCE_LE16_PARAMS(); /* self_tx_freq_num */
	ADVANCE_LE16_PARAMS(); /* self_rx_freq_num */
	ADVANCE_LE16_PARAMS(); /* stylus_freq_num */
#undef ADVANCE_LE16_PARAMS

	misc = (struct goodix_berlin_ic_info_misc *)&data[offset];
	cd->touch_data_addr = le32_to_cpu(misc->touch_data_addr);
	cd->frame_data_addr = le32_to_cpu(misc->frame_data_addr);
	cd->frame_data_head_len = le16_to_cpu(misc->frame_data_head_len);
	cd->fw_attr_len = le16_to_cpu(misc->fw_attr_len);
	cd->fw_log_len = le16_to_cpu(misc->fw_log_len);
	cd->mutual_struct_len = le16_to_cpu(misc->mutual_struct_len);
	cd->self_struct_len = le16_to_cpu(misc->self_struct_len);

	return 0;

invalid_offset:
	dev_err(cd->dev, "ic_info length is invalid (offset %d length %d)\n",
		offset, length);
	return -EINVAL;
}

static int goodix_berlin_get_ic_info(struct goodix_berlin_core *cd)
{
	u8 *afe_data __free(kfree) = NULL;
	__le16 length_raw;
	u16 length;
	int error;

	afe_data = kzalloc(GOODIX_BERLIN_IC_INFO_MAX_LEN, GFP_KERNEL);
	if (!afe_data)
		return -ENOMEM;

	error = regmap_raw_read(cd->regmap, cd->ic_data->ic_info_addr,
				&length_raw, sizeof(length_raw));
	if (error) {
		dev_err(cd->dev, "failed get ic info length, %d\n", error);
		return error;
	}

	length = le16_to_cpu(length_raw);
	if (length >= GOODIX_BERLIN_IC_INFO_MAX_LEN) {
		dev_err(cd->dev, "invalid ic info length %d\n", length);
		return -EINVAL;
	}

	error = regmap_raw_read(cd->regmap, cd->ic_data->ic_info_addr, afe_data,
				length);
	if (error) {
		dev_err(cd->dev, "failed get ic info data, %d\n", error);
		return error;
	}

	/* check whether the data is valid (ex. bus default values) */
	if (goodix_berlin_is_dummy_data(cd, afe_data, length)) {
		dev_err(cd->dev, "fw info data invalid\n");
		return -EINVAL;
	}

	if (!goodix_berlin_checksum_valid(afe_data, length)) {
		dev_err(cd->dev, "fw info checksum error\n");
		return -EINVAL;
	}

	error = goodix_berlin_parse_ic_info(cd, afe_data, length);
	if (error)
		return error;

	/* check some key info */
	if (!cd->touch_data_addr) {
		dev_err(cd->dev, "touch_data_addr is null\n");
		return -EINVAL;
	}

	return 0;
}

static int goodix_berlin_get_remaining_contacts(struct goodix_berlin_core *cd,
						int n)
{
	size_t offset = 2 * GOODIX_BERLIN_TOUCH_SIZE +
				GOODIX_BERLIN_CHECKSUM_SIZE;
	u32 addr = cd->touch_data_addr + GOODIX_BERLIN_HEADER_SIZE + offset;
	int error;

	error = regmap_raw_read(cd->regmap, addr,
				&cd->event.data[offset],
				(n - 2) * GOODIX_BERLIN_TOUCH_SIZE);
	if (error) {
		dev_err_ratelimited(cd->dev, "failed to get touch data, %d\n",
				    error);
		return error;
	}

	return 0;
}

static void goodix_berlin_report_state(struct goodix_berlin_core *cd, int n)
{
	struct goodix_berlin_touch *touch_data =
			(struct goodix_berlin_touch *)cd->event.data;
	struct goodix_berlin_touch *t;
	int i;
	u8 type, id;

	for (i = 0; i < n; i++) {
		t = &touch_data[i];

		type = FIELD_GET(GOODIX_BERLIN_POINT_TYPE_MASK, t->status);
		if (type == GOODIX_BERLIN_POINT_TYPE_STYLUS ||
		    type == GOODIX_BERLIN_POINT_TYPE_STYLUS_HOVER) {
			dev_warn_once(cd->dev, "Stylus event type not handled\n");
			continue;
		}

		id = FIELD_GET(GOODIX_BERLIN_TOUCH_ID_MASK, t->status);
		if (id >= GOODIX_BERLIN_MAX_TOUCH) {
			dev_warn_ratelimited(cd->dev, "invalid finger id %d\n", id);
			continue;
		}

		input_mt_slot(cd->input_dev, id);
		input_mt_report_slot_state(cd->input_dev, MT_TOOL_FINGER, true);

		touchscreen_report_pos(cd->input_dev, &cd->props,
				       __le16_to_cpu(t->x), __le16_to_cpu(t->y),
				       true);
		input_report_abs(cd->input_dev, ABS_MT_TOUCH_MAJOR,
				 __le16_to_cpu(t->w));
	}

	input_mt_sync_frame(cd->input_dev);
	input_sync(cd->input_dev);
}

static void goodix_berlin_touch_handler(struct goodix_berlin_core *cd)
{
	u8 touch_num;
	int error;

	touch_num = FIELD_GET(GOODIX_BERLIN_TOUCH_COUNT_MASK,
			      cd->event.hdr.request_type);
	if (touch_num > GOODIX_BERLIN_MAX_TOUCH) {
		dev_warn(cd->dev, "invalid touch num %d\n", touch_num);
		return;
	}

	if (touch_num > 2) {
		/* read additional contact data if more than 2 touch events */
		error = goodix_berlin_get_remaining_contacts(cd, touch_num);
		if (error)
			return;
	}

	if (touch_num) {
		int len = touch_num * GOODIX_BERLIN_TOUCH_SIZE +
			  GOODIX_BERLIN_CHECKSUM_SIZE;
		if (!goodix_berlin_checksum_valid(cd->event.data, len)) {
			dev_err(cd->dev, "touch data checksum error: %*ph\n",
				len, cd->event.data);
			return;
		}
	}

	goodix_berlin_report_state(cd, touch_num);
}

static int goodix_berlin_request_handle_reset(struct goodix_berlin_core *cd)
{
	gpiod_set_value_cansleep(cd->reset_gpio, 1);
	usleep_range(2000, 2100);
	gpiod_set_value_cansleep(cd->reset_gpio, 0);

	msleep(GOODIX_BERLIN_NORMAL_RESET_DELAY_MS);

	return 0;
}

static s32 goodix_berlin_thp_median_s32(s32 *vals, int len)
{
	int i, j;

	if (len <= 0)
		return 0;

	for (i = 1; i < len; i++) {
		s32 v = vals[i];

		j = i;
		while (j > 0 && vals[j - 1] > v) {
			vals[j] = vals[j - 1];
			j--;
		}
		vals[j] = v;
	}

	if (len & 1)
		return vals[len / 2];

	return (vals[len / 2 - 1] + vals[len / 2]) / 2;
}

static void goodix_berlin_thp_reset_baseline(struct goodix_berlin_core *cd)
{
	if (cd->thp_prev_touches > 0 && cd->input_dev) {
		input_mt_sync_frame(cd->input_dev);
		input_sync(cd->input_dev);
		cd->thp_prev_touches = 0;
	}
	memset(cd->thp_base, 0, cd->thp_n_cells * sizeof(*cd->thp_base));
	memset(cd->thp_prev_mask, 0, cd->thp_n_cells);
	memset(cd->thp_neg_cnt, 0, cd->thp_n_cells);
	cd->thp_cal_frames = 0;
	cd->thp_noisy_frames = 0;
	cd->thp_pend_touches = 0;
	cd->thp_still_frames = 0;
}

static int goodix_berlin_thp_find_near(const u16 *list_r, const u16 *list_c,
				       int count, int r_q8, int c_q8,
				       int max_dist_q8)
{
	int best = -1;
	int best_d = INT_MAX;
	int i;

	for (i = 0; i < count; i++) {
		int dr = abs(r_q8 - (int)list_r[i]);
		int dc = abs(c_q8 - (int)list_c[i]);

		if (dr <= max_dist_q8 && dc <= max_dist_q8) {
			int d = dr + dc;

			if (d < best_d) {
				best_d = d;
				best = i;
			}
		}
	}

	return best;
}

static bool goodix_berlin_thp_near_list(const u16 *list_r, const u16 *list_c,
					int count, int r_q8, int c_q8,
					int max_dist_q8)
{
	return goodix_berlin_thp_find_near(list_r, list_c, count,
					   r_q8, c_q8, max_dist_q8) >= 0;
}

static bool goodix_berlin_thp_is_edge_q8(int r_q8, int c_q8, int drv, int sen)
{
	int max_r_q8 = (drv - 1) << 8;
	int max_c_q8 = (sen - 1) << 8;

	return r_q8 <= 384 || r_q8 >= max_r_q8 - 384 ||
	       c_q8 <= 384 || c_q8 >= max_c_q8 - 384;
}

static bool goodix_berlin_thp_near_prev(struct goodix_berlin_core *cd,
					int r, int c)
{
	return goodix_berlin_thp_near_list(cd->thp_prev_r, cd->thp_prev_c,
					   cd->thp_prev_touches,
					   r << 8, c << 8, 512);
}

static void goodix_berlin_thp_process_frame(struct goodix_berlin_core *cd)
{
	int drv = cd->drv_num;
	int sen = cd->sen_num;
	int n = cd->thp_n_cells;
	size_t read_len = GOODIX_BERLIN_THP_MUTUAL_OFFSET + n * sizeof(u16);
	struct input_mt_pos pos[GOODIX_BERLIN_MAX_TOUCH];
	int slots[GOODIX_BERLIN_MAX_TOUCH];
	u16 majors[GOODIX_BERLIN_MAX_TOUCH];
	u16 new_r[GOODIX_BERLIN_MAX_TOUCH];
	u16 new_c[GOODIX_BERLIN_MAX_TOUCH];
	int new_peak[GOODIX_BERLIN_MAX_TOUCH];
	u16 next_pend_r[GOODIX_BERLIN_MAX_TOUCH];
	u16 next_pend_c[GOODIX_BERLIN_MAX_TOUCH];
	int cand_r[GOODIX_BERLIN_MAX_TOUCH * 2];
	int cand_c[GOODIX_BERLIN_MAX_TOUCH * 2];
	int cand_v[GOODIX_BERLIN_MAX_TOUCH * 2];
	u8 hdr_post[GOODIX_BERLIN_THP_HDR_LEN];
	int n_cand = 0, n_touches = 0, n_next_pend = 0;
	int disturbed_cells = 0, unmasked_cells = 0;
	u16 seq, seq_post, frame_len;
	int i, r, c, error;

	error = regmap_raw_read(cd->regmap, cd->frame_data_addr,
				cd->thp_buf, read_len);
	if (error) {
		dev_warn_ratelimited(cd->dev,
				     "failed to read THP frame: %d\n", error);
		return;
	}

	if (cd->thp_buf[0] != GOODIX_BERLIN_TOUCH_EVENT)
		return;

	if (!goodix_berlin_checksum_valid(cd->thp_buf,
					  GOODIX_BERLIN_THP_HDR_LEN))
		return;

	frame_len = get_unaligned_le16(&cd->thp_buf[6]);
	if (frame_len < read_len)
		return;

	seq = get_unaligned_le16(&cd->thp_buf[4]);
	if (cd->thp_seq_valid && seq == cd->thp_last_seq)
		return;

	/* Re-read header to discard any frame overwritten mid-SPI-read */
	error = regmap_raw_read(cd->regmap, cd->frame_data_addr,
				hdr_post, sizeof(hdr_post));
	if (error)
		return;
	if (hdr_post[0] != GOODIX_BERLIN_TOUCH_EVENT ||
	    !goodix_berlin_checksum_valid(hdr_post, sizeof(hdr_post)))
		return;
	seq_post = get_unaligned_le16(&hdr_post[4]);
	if (seq_post != seq)
		return;

	cd->thp_last_seq = seq;
	cd->thp_seq_valid = true;

	/*
	 * Initial baseline calibration: average row-median-removed unsigned
	 * u16 raw mutual-capacitance frames in Q8 fixed point. Subtracting the
	 * row median of raw values first removes DC offset, DPMS shifts, and
	 * 120Hz LTPO OLED row emission coupling without s16 wrap or clipping.
	 */
	if (cd->thp_cal_frames < GOODIX_BERLIN_THP_CAL_FRAMES) {
		for (r = 0; r < drv; r++) {
			s32 row_raw[GOODIX_BERLIN_THP_MAX_SEN];
			s32 row_sort[GOODIX_BERLIN_THP_MAX_SEN];
			s32 rmed;

			for (c = 0; c < sen; c++) {
				s32 v = (s32)get_unaligned_le16(
					&cd->thp_buf[GOODIX_BERLIN_THP_MUTUAL_OFFSET +
						     (r * sen + c) * 2]);
				row_raw[c] = v;
				row_sort[c] = v;
			}
			rmed = goodix_berlin_thp_median_s32(row_sort, sen);
			for (c = 0; c < sen; c++)
				cd->thp_base[r * sen + c] +=
					(row_raw[c] - rmed) << 8;
		}
		cd->thp_cal_frames++;
		if (cd->thp_cal_frames == GOODIX_BERLIN_THP_CAL_FRAMES) {
			for (i = 0; i < n; i++)
				cd->thp_base[i] /= GOODIX_BERLIN_THP_CAL_FRAMES;
		}
		return;
	}

	/*
	 * Pass 1a: compute row-median-removed raw values in s32 (unsigned u16
	 * input), subtract from Q8 baseline, and remove per-row masked median
	 * (excluding active touch neighborhoods so multi-finger/palm touches
	 * never shift untouched cells negative and poison the baseline).
	 */
	for (r = 0; r < drv; r++) {
		s32 row_raw[GOODIX_BERLIN_THP_MAX_SEN];
		s32 row_sort[GOODIX_BERLIN_THP_MAX_SEN];
		s32 row_d[GOODIX_BERLIN_THP_MAX_SEN];
		s32 raw_med, d_med;
		int mcnt = 0;

		for (c = 0; c < sen; c++) {
			int idx = r * sen + c;
			s32 v = (s32)get_unaligned_le16(
				&cd->thp_buf[GOODIX_BERLIN_THP_MUTUAL_OFFSET +
					     idx * 2]);
			row_raw[c] = v;
			row_sort[c] = v;
		}
		raw_med = goodix_berlin_thp_median_s32(row_sort, sen);

		for (c = 0; c < sen; c++) {
			int idx = r * sen + c;
			s32 norm = row_raw[c] - raw_med;
			s32 d = (cd->thp_base[idx] >> 8) - norm;

			row_d[c] = d;
			if (!cd->thp_prev_mask[idx])
				row_sort[mcnt++] = d;
		}
		if (mcnt < 8) {
			memcpy(row_sort, row_d, sen * sizeof(s32));
			mcnt = sen;
		}
		d_med = goodix_berlin_thp_median_s32(row_sort, mcnt);
		for (c = 0; c < sen; c++)
			cd->thp_diff[r * sen + c] = row_d[c] - d_med;
	}

	/*
	 * Pass 1b: remove per-column masked median to cancel vertical column-
	 * correlated OLED source-line / USB charger EMI noise.
	 */
	for (c = 0; c < sen; c++) {
		s32 col_sort[GOODIX_BERLIN_THP_MAX_DRV];
		s32 c_med;
		int mcnt = 0;

		for (r = 0; r < drv; r++) {
			int idx = r * sen + c;

			if (!cd->thp_prev_mask[idx])
				col_sort[mcnt++] = cd->thp_diff[idx];
		}
		if (mcnt >= 6) {
			c_med = goodix_berlin_thp_median_s32(col_sort, mcnt);
			for (r = 0; r < drv; r++)
				cd->thp_diff[r * sen + c] -= c_med;
		}
	}

	/*
	 * Reject abnormal frames (frequency hopping, EMI bursts, OLED mode
	 * transitions, full-palm cover). Do not touch baseline on transient
	 * bursts; recalibrate cleanly only if disturbance persists.
	 */
	for (i = 0; i < n; i++) {
		if (cd->thp_prev_mask[i])
			continue;
		unmasked_cells++;
		if (abs(cd->thp_diff[i]) >= 34)
			disturbed_cells++;
	}
	if (unmasked_cells > 0 && disturbed_cells * 6 > unmasked_cells) {
		if (++cd->thp_noisy_frames >= GOODIX_BERLIN_THP_NOISY_RECAL_FRAMES)
			goodix_berlin_thp_reset_baseline(cd);
		return;
	}
	cd->thp_noisy_frames = 0;

	/* Pass 2: detect 2D local maxima in [drv x sen] mutual-cap grid */
	for (r = 0; r < drv; r++) {
		bool border_r = (r == 0 || r == drv - 1);

		for (c = 0; c < sen; c++) {
			int idx = r * sen + c;
			s32 v = cd->thp_diff[idx];
			bool border = border_r || c == 0 || c == sen - 1;
			bool tracked = goodix_berlin_thp_near_prev(cd, r, c);
			s32 thresh = tracked ? GOODIX_BERLIN_THP_THRESH_UP :
				     (border ? GOODIX_BERLIN_THP_EDGE_THRESH_DOWN :
					       GOODIX_BERLIN_THP_THRESH_DOWN);
			bool is_peak = true;
			int dr, dc;

			if (v < thresh)
				continue;

			for (dr = -1; dr <= 1 && is_peak; dr++) {
				int nr = r + dr;

				if (nr < 0 || nr >= drv)
					continue;
				for (dc = -1; dc <= 1; dc++) {
					int nc = c + dc;
					s32 nv;

					if (nc < 0 || nc >= sen ||
					    (dr == 0 && dc == 0))
						continue;
					nv = cd->thp_diff[nr * sen + nc];
					if (nv > v ||
					    (nv == v &&
					     (nr < r || (nr == r && nc < c)))) {
						is_peak = false;
						break;
					}
				}
			}

			if (!is_peak)
				continue;

			/*
			 * Reject isolated 1-cell EMI spikes on new touch-down:
			 * a real finger on a ~3.8mm pitch grid always induces
			 * measurable coupling on at least one 4-neighbor.
			 * Border cells lose 1-2 neighbors, so relax proportionally.
			 */
			if (!tracked) {
				s32 max_n4 = 0;
				s32 min_neigh = border ?
					GOODIX_BERLIN_THP_EDGE_MIN_NEIGH_PEAK :
					GOODIX_BERLIN_THP_MIN_NEIGH_PEAK;

				if (r > 0)
					max_n4 = max(max_n4, cd->thp_diff[(r - 1) * sen + c]);
				if (r + 1 < drv)
					max_n4 = max(max_n4, cd->thp_diff[(r + 1) * sen + c]);
				if (c > 0)
					max_n4 = max(max_n4, cd->thp_diff[r * sen + (c - 1)]);
				if (c + 1 < sen)
					max_n4 = max(max_n4, cd->thp_diff[r * sen + (c + 1)]);
				if (max_n4 < min_neigh)
					continue;
			}

			/* Insert into top-K sorted candidate list */
			if (n_cand < ARRAY_SIZE(cand_v) ||
			    v > cand_v[n_cand - 1]) {
				int k = n_cand < ARRAY_SIZE(cand_v) ?
					n_cand++ : ARRAY_SIZE(cand_v) - 1;
				while (k > 0 && v > cand_v[k - 1]) {
					cand_r[k] = cand_r[k - 1];
					cand_c[k] = cand_c[k - 1];
					cand_v[k] = cand_v[k - 1];
					k--;
				}
				cand_r[k] = r;
				cand_c[k] = c;
				cand_v[k] = v;
			}
		}
	}

	/*
	 * Pass 3: NMS, 3x3 weighted centroid, and per-candidate spatial 2-frame
	 * debounce BEFORE freezing thp_mask so transient 1-frame spikes can
	 * neither emit ghost touches nor lock into the baseline mask.
	 */
	memset(cd->thp_mask, 0, n);
	for (i = 0; i < n_cand && n_touches < GOODIX_BERLIN_MAX_TOUCH; i++) {
		int pr = cand_r[i];
		int pc = cand_c[i];
		s64 sum_w = 0, sum_r = 0, sum_c = 0;
		s32 r_q8, c_q8, r_adj, c_adj, r_span, c_span;
		u32 x, y;
		bool too_close = false, tracked, confirmed;
		int j, dr, dc;

		for (j = 0; j < n_touches; j++) {
			if (abs((pr << 8) - (int)new_r[j]) <= 512 &&
			    abs((pc << 8) - (int)new_c[j]) <= 512) {
				too_close = true;
				break;
			}
		}
		if (too_close)
			continue;

		for (dr = -1; dr <= 1; dr++) {
			int nr = pr + dr;

			if (nr < 0 || nr >= drv)
				continue;
			for (dc = -1; dc <= 1; dc++) {
				int nc = pc + dc;
				s32 w;

				if (nc < 0 || nc >= sen)
					continue;
				w = cd->thp_diff[nr * sen + nc] -
				    GOODIX_BERLIN_THP_THRESH_NEIGH;
				if (w > 0) {
					sum_w += w;
					sum_r += (s64)w * (nr << 8);
					sum_c += (s64)w * (nc << 8);
				}
			}
		}

		if (sum_w <= 0)
			continue;

		r_q8 = (s32)div64_s64(sum_r, sum_w);
		c_q8 = (s32)div64_s64(sum_c, sum_w);

		tracked = goodix_berlin_thp_near_list(cd->thp_prev_r,
						      cd->thp_prev_c,
						      cd->thp_prev_touches,
						      r_q8, c_q8, 512);
		{
			bool border = (pr == 0 || pr == drv - 1 ||
				       pc == 0 || pc == sen - 1);
			s32 min_cluster = border ?
				GOODIX_BERLIN_THP_EDGE_MIN_CLUSTER_W :
				GOODIX_BERLIN_THP_MIN_CLUSTER_W;

			if (!tracked && sum_w < min_cluster)
				continue;
		}

		{
			int pend_idx = -1;
			s32 report_r_q8 = r_q8;
			s32 report_c_q8 = c_q8;

			if (!tracked) {
				pend_idx = goodix_berlin_thp_find_near(
					cd->thp_pend_r, cd->thp_pend_c,
					cd->thp_pend_touches, r_q8, c_q8, 512);
				if (pend_idx >= 0) {
					int pr_p = cd->thp_pend_r[pend_idx];
					int pc_p = cd->thp_pend_c[pend_idx];
					bool edge_pend = goodix_berlin_thp_is_edge_q8(
						pr_p, pc_p, drv, sen);
					int max_dist = edge_pend ? 512 : 384;

					if (abs(r_q8 - pr_p) > max_dist ||
					    abs(c_q8 - pc_p) > max_dist) {
						pend_idx = -1;
					} else if (edge_pend) {
						/*
						 * Preserve Frame-1 edge landing
						 * position on ACTION_DOWN so
						 * fast inward edge back-swipes
						 * are not shifted past the
						 * system edge gesture zone.
						 */
						report_r_q8 = pr_p;
						report_c_q8 = pc_p;
					}
				}
			}

			confirmed = tracked || (pend_idx >= 0);
			if (!confirmed) {
				if (n_next_pend < GOODIX_BERLIN_MAX_TOUCH) {
					next_pend_r[n_next_pend] = (u16)clamp_val(r_q8, 0, 65535);
					next_pend_c[n_next_pend] = (u16)clamp_val(c_q8, 0, 65535);
					n_next_pend++;
				}
				continue;
			}

			/* Mark 5x5 region around confirmed touch so baseline stays frozen */
			for (dr = -2; dr <= 2; dr++) {
				int nr = pr + dr;

				if (nr < 0 || nr >= drv)
					continue;
				for (dc = -2; dc <= 2; dc++) {
					int nc = pc + dc;

					if (nc >= 0 && nc < sen)
						cd->thp_mask[nr * sen + nc] = 1;
				}
			}

			r_span = max(1, (drv - 1) * 256 -
					2 * GOODIX_BERLIN_THP_EDGE_PAD_Q8);
			c_span = max(1, (sen - 1) * 256 -
					2 * GOODIX_BERLIN_THP_EDGE_PAD_Q8);
			r_adj = clamp_val(report_r_q8 - GOODIX_BERLIN_THP_EDGE_PAD_Q8,
					  0, r_span);
			c_adj = clamp_val(report_c_q8 - GOODIX_BERLIN_THP_EDGE_PAD_Q8,
					  0, c_span);

			x = (u32)div_u64((u64)r_adj * cd->props.max_x + (r_span / 2),
					 (u32)r_span);
			y = (u32)div_u64((u64)c_adj * cd->props.max_y + (c_span / 2),
					 (u32)c_span);

			touchscreen_set_mt_pos(&pos[n_touches], &cd->props, x, y);
			new_r[n_touches] = (u16)clamp_val(r_q8, 0, 65535);
			new_c[n_touches] = (u16)clamp_val(c_q8, 0, 65535);
			new_peak[n_touches] = cand_v[i];
			majors[n_touches] = (u16)clamp_val(sum_w >> 5, 1, 255);
			n_touches++;
		}
	}

	cd->thp_pend_touches = n_next_pend;
	for (i = 0; i < n_next_pend; i++) {
		cd->thp_pend_r[i] = next_pend_r[i];
		cd->thp_pend_c[i] = next_pend_c[i];
	}

	/*
	 * Pass 4: strictly bounded adaptive baseline tracking ONLY when idle
	 * (no confirmed or pending touches). Freezing baseline during touch
	 * prevents palm/multi-finger poisoning, clamping step size prevents
	 * glitch ratcheting, and slowing positive adaptation on border cells
	 * prevents edge grip/hover from desensitizing back-gesture swipes.
	 */
	if (n_touches == 0 && n_next_pend == 0) {
		for (r = 0; r < drv; r++) {
			bool border_r = (r == 0 || r == drv - 1);

			for (c = 0; c < sen; c++) {
				int idx = r * sen + c;
				s32 d = cd->thp_diff[idx];
				bool border = border_r || c == 0 || c == sen - 1;
				s32 step;

				if (d < -25) {
					if (cd->thp_neg_cnt[idx] < 255)
						cd->thp_neg_cnt[idx]++;
				} else {
					cd->thp_neg_cnt[idx] = 0;
				}

				if (cd->thp_neg_cnt[idx] >= GOODIX_BERLIN_THP_NEG_PERSIST_FRAMES)
					step = clamp_val(d * 8, -256, 0);
				else if (border && d > 12)
					step = clamp_val(d / 4, 0, 2);
				else
					step = clamp_val(d * 2, -32, 32);

				cd->thp_base[idx] -= step;
			}
		}
	}

	/*
	 * Watchdog: recover only from weak motionless phantom touches (e.g.
	 * thermal/moisture baseline drift), without cancelling firmly held
	 * fingers.
	 */
	if (n_touches > 0 && n_touches == cd->thp_prev_touches) {
		bool all_weak_still = true;

		for (i = 0; i < n_touches; i++) {
			if (new_peak[i] >= GOODIX_BERLIN_THP_WEAK_STUCK_PEAK ||
			    abs((int)new_r[i] - (int)cd->thp_prev_r[i]) > 160 ||
			    abs((int)new_c[i] - (int)cd->thp_prev_c[i]) > 160) {
				all_weak_still = false;
				break;
			}
		}
		if (all_weak_still) {
			if (++cd->thp_still_frames >=
			    GOODIX_BERLIN_THP_STUCK_FRAMES) {
				goodix_berlin_thp_reset_baseline(cd);
				return;
			}
		} else {
			cd->thp_still_frames = 0;
		}
	} else {
		cd->thp_still_frames = 0;
	}

	/* Pass 5: report multi-touch slots (skip idle no-op frames) */
	if (n_touches > 0 || cd->thp_prev_touches > 0) {
		input_mt_assign_slots(cd->input_dev, slots, pos, n_touches, 0);
		for (i = 0; i < n_touches; i++) {
			input_mt_slot(cd->input_dev, slots[i]);
			input_mt_report_slot_state(cd->input_dev,
						   MT_TOOL_FINGER, true);
			input_report_abs(cd->input_dev, ABS_MT_POSITION_X,
					 pos[i].x);
			input_report_abs(cd->input_dev, ABS_MT_POSITION_Y,
					 pos[i].y);
			input_report_abs(cd->input_dev, ABS_MT_TOUCH_MAJOR,
					 majors[i]);
		}
		input_mt_sync_frame(cd->input_dev);
		input_sync(cd->input_dev);
	}

	memcpy(cd->thp_prev_mask, cd->thp_mask, n);
	cd->thp_prev_touches = n_touches;
	for (i = 0; i < n_touches; i++) {
		cd->thp_prev_r[i] = new_r[i];
		cd->thp_prev_c[i] = new_c[i];
	}
}

static int goodix_berlin_thp_detect(struct goodix_berlin_core *cd)
{
	u8 hdr[GOODIX_BERLIN_THP_HDR_LEN];
	u16 n_cells, frame_len = 0;
	size_t read_len;
	bool valid = false;
	int retry, error;

	if (!cd->frame_data_addr || !cd->drv_num || !cd->sen_num ||
	    cd->drv_num > GOODIX_BERLIN_THP_MAX_DRV ||
	    cd->sen_num > GOODIX_BERLIN_THP_MAX_SEN)
		return 0;

	n_cells = (u16)cd->drv_num * cd->sen_num;
	if (n_cells == 0 || n_cells > GOODIX_BERLIN_THP_MAX_CELLS)
		return 0;

	read_len = GOODIX_BERLIN_THP_MUTUAL_OFFSET + n_cells * sizeof(u16);

	for (retry = 0; retry < 10; retry++) {
		error = regmap_raw_read(cd->regmap, cd->frame_data_addr,
					hdr, sizeof(hdr));
		if (error)
			return 0;

		if (hdr[0] == GOODIX_BERLIN_TOUCH_EVENT &&
		    goodix_berlin_checksum_valid(hdr, sizeof(hdr))) {
			frame_len = get_unaligned_le16(&hdr[6]);
			if (frame_len >= read_len) {
				valid = true;
				break;
			}
		}
		usleep_range(10000, 11000);
	}

	if (!valid)
		return 0;

	cd->thp_buf = devm_kzalloc(cd->dev, read_len, GFP_KERNEL);
	cd->thp_base = devm_kcalloc(cd->dev, n_cells, sizeof(*cd->thp_base),
				    GFP_KERNEL);
	cd->thp_diff = devm_kcalloc(cd->dev, n_cells, sizeof(*cd->thp_diff),
				    GFP_KERNEL);
	cd->thp_mask = devm_kcalloc(cd->dev, n_cells, sizeof(*cd->thp_mask),
				    GFP_KERNEL);
	cd->thp_prev_mask = devm_kcalloc(cd->dev, n_cells,
					 sizeof(*cd->thp_prev_mask), GFP_KERNEL);
	cd->thp_neg_cnt = devm_kcalloc(cd->dev, n_cells,
				       sizeof(*cd->thp_neg_cnt), GFP_KERNEL);
	if (!cd->thp_buf || !cd->thp_base || !cd->thp_diff ||
	    !cd->thp_mask || !cd->thp_prev_mask || !cd->thp_neg_cnt)
		return -ENOMEM;

	cd->thp_n_cells = n_cells;
	cd->thp_mode = true;

	dev_info(cd->dev,
		 "Goodix Berlin %.8s: THP raw-frame mode (%ux%u, frame@0x%x len=%u, hdr=%u attr=%u log=%u mut=%u self=%u)\n",
		 cd->fw_version.patch_pid, cd->drv_num, cd->sen_num,
		 cd->frame_data_addr, frame_len, cd->frame_data_head_len,
		 cd->fw_attr_len, cd->fw_log_len, cd->mutual_struct_len,
		 cd->self_struct_len);

	return 0;
}

static irqreturn_t goodix_berlin_irq(int irq, void *data)
{
	struct goodix_berlin_core *cd = data;
	int error;

	if (cd->thp_mode) {
		goodix_berlin_thp_process_frame(cd);
		return IRQ_HANDLED;
	}

	/*
	 * First, read buffer with space for 2 touch events:
	 * - GOODIX_BERLIN_HEADER_SIZE = 8 bytes
	 * - GOODIX_BERLIN_TOUCH_SIZE * 2 = 16 bytes
	 * - GOODIX_BERLIN_CHECKLSUM_SIZE = 2 bytes
	 * For a total of 26 bytes.
	 *
	 * If only a single finger is reported, we will read 8 bytes more than
	 * needed:
	 * - bytes 0-7:   Header (GOODIX_BERLIN_HEADER_SIZE)
	 * - bytes 8-15:  Finger 0 Data
	 * - bytes 24-25: Checksum
	 * - bytes 18-25: Unused 8 bytes
	 *
	 * If 2 fingers are reported, we would have read the exact needed
	 * amount of data and checksum would be at the end of the buffer:
	 * - bytes 0-7:   Header (GOODIX_BERLIN_HEADER_SIZE)
	 * - bytes 8-15:  Finger 0 Bytes 0-7
	 * - bytes 16-23: Finger 1 Bytes 0-7
	 * - bytes 24-25: Checksum
	 *
	 * If more than 2 fingers were reported, the "Checksum" bytes would
	 * in fact contain part of the next finger data, and then
	 * goodix_berlin_get_remaining_contacts() would complete the buffer
	 * with the missing bytes, including the trailing checksum.
	 * For example, if 3 fingers are reported, then we would do:
	 * Read 1:
	 * - bytes 0-7:   Header (GOODIX_BERLIN_HEADER_SIZE)
	 * - bytes 8-15:  Finger 0 Bytes 0-7
	 * - bytes 16-23: Finger 1 Bytes 0-7
	 * - bytes 24-25: Finger 2 Bytes 0-1
	 * Read 2 (with length of (3 - 2) * 8 = 8 bytes):
	 * - bytes 26-31: Finger 2 Bytes 2-7
	 * - bytes 32-33: Checksum
	 */
	error = regmap_raw_read(cd->regmap, cd->touch_data_addr,
				&cd->event,
				GOODIX_BERLIN_HEADER_SIZE +
					2 * GOODIX_BERLIN_TOUCH_SIZE +
					GOODIX_BERLIN_CHECKSUM_SIZE);
	if (error) {
		dev_warn_ratelimited(cd->dev,
				     "failed get event head data: %d\n", error);
		goto out;
	}

	if (cd->event.hdr.status == 0)
		goto out;

	if (!goodix_berlin_checksum_valid((u8 *)&cd->event.hdr,
					  GOODIX_BERLIN_HEADER_SIZE)) {
		dev_warn_ratelimited(cd->dev,
				     "touch head checksum error: %*ph\n",
				     (int)GOODIX_BERLIN_HEADER_SIZE,
				     &cd->event.hdr);
		goto out_clear;
	}

	if (cd->event.hdr.status & GOODIX_BERLIN_TOUCH_EVENT)
		goodix_berlin_touch_handler(cd);

	if (cd->event.hdr.status & GOODIX_BERLIN_REQUEST_EVENT) {
		switch (cd->event.hdr.request_type) {
		case GOODIX_BERLIN_REQUEST_CODE_RESET:
			if (cd->reset_gpio)
				goodix_berlin_request_handle_reset(cd);
			break;

		default:
			dev_warn(cd->dev, "unsupported request code 0x%x\n",
				 cd->event.hdr.request_type);
		}
	}


out_clear:
	/* Clear up status field */
	regmap_write(cd->regmap, cd->touch_data_addr, 0);

out:
	return IRQ_HANDLED;
}

static int goodix_berlin_input_dev_config(struct goodix_berlin_core *cd,
					  const struct input_id *id)
{
	struct input_dev *input_dev;
	char pid_str[9];
	int error;

	input_dev = devm_input_allocate_device(cd->dev);
	if (!input_dev)
		return -ENOMEM;

	cd->input_dev = input_dev;
	input_set_drvdata(input_dev, cd);

	memcpy(pid_str, cd->fw_version.patch_pid, 8);
	pid_str[8] = '\0';
	strim(pid_str);

	if (pid_str[0]) {
		input_dev->name = devm_kasprintf(cd->dev, GFP_KERNEL,
						 "Goodix Berlin %s TouchScreen",
						 pid_str);
		if (!input_dev->name)
			return -ENOMEM;
	} else {
		input_dev->name = "Goodix Berlin Capacitive TouchScreen";
	}

	input_dev->phys = devm_kasprintf(cd->dev, GFP_KERNEL, "%s/input0",
					 dev_name(cd->dev));
	if (!input_dev->phys)
		return -ENOMEM;

	input_dev->id = *id;
	if (!input_dev->id.vendor)
		input_dev->id.vendor = 0x27c6;
	if (!input_dev->id.product) {
		if (!strncmp(pid_str, "9916", 4))
			input_dev->id.product = 0x9916;
		else if (!strncmp(pid_str, "9966", 4))
			input_dev->id.product = 0x9966;
		else if (pid_str[0])
			input_dev->id.product =
				((u16)pid_str[0] << 8) | (u8)pid_str[1];
	}

	input_set_abs_params(cd->input_dev, ABS_MT_POSITION_X,
			     0, SZ_64K - 1, 0, 0);
	input_set_abs_params(cd->input_dev, ABS_MT_POSITION_Y,
			     0, SZ_64K - 1, 0, 0);
	input_set_abs_params(cd->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);

	/*
	 * Match physical resolution (~16 units/mm for ~415 PPI panels) so
	 * compositors computing physical size from ABS_MT_POSITION_X/Y match
	 * the corresponding DRM panel dimensions accurately.
	 */
	input_abs_set_res(cd->input_dev, ABS_MT_POSITION_X, 16);
	input_abs_set_res(cd->input_dev, ABS_MT_POSITION_Y, 16);

	touchscreen_parse_properties(cd->input_dev, true, &cd->props);

	error = input_mt_init_slots(cd->input_dev, GOODIX_BERLIN_MAX_TOUCH,
				    INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;

	error = input_register_device(cd->input_dev);
	if (error)
		return error;

	return 0;
}

static int goodix_berlin_do_suspend(struct goodix_berlin_core *cd)
{
	guard(mutex)(&cd->pm_lock);

	if (!cd->powered)
		return 0;

	if (cd->irq_enabled) {
		disable_irq(cd->irq);
		cd->irq_enabled = false;
	}

	if (cd->thp_mode)
		goodix_berlin_thp_reset_baseline(cd);
	else if (cd->input_dev) {
		input_mt_sync_frame(cd->input_dev);
		input_sync(cd->input_dev);
	}

	goodix_berlin_power_off(cd);
	cd->powered = false;

	return 0;
}

static int goodix_berlin_do_resume(struct goodix_berlin_core *cd)
{
	int error;

	guard(mutex)(&cd->pm_lock);

	if (cd->powered)
		return 0;

	error = goodix_berlin_power_on(cd);
	if (error)
		return error;

	cd->powered = true;
	if (cd->thp_mode) {
		goodix_berlin_thp_reset_baseline(cd);
		cd->thp_seq_valid = false;
	}

	if (!cd->irq_enabled) {
		enable_irq(cd->irq);
		cd->irq_enabled = true;
	}

	return 0;
}

static int goodix_berlin_panel_prepared(struct drm_panel_follower *follower)
{
	struct goodix_berlin_core *cd =
		container_of(follower, struct goodix_berlin_core, panel_follower);

	return goodix_berlin_do_resume(cd);
}

static int goodix_berlin_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct goodix_berlin_core *cd =
		container_of(follower, struct goodix_berlin_core, panel_follower);

	return goodix_berlin_do_suspend(cd);
}

static const struct drm_panel_follower_funcs goodix_berlin_panel_follower_funcs = {
	.panel_prepared = goodix_berlin_panel_prepared,
	.panel_unpreparing = goodix_berlin_panel_unpreparing,
};

static int goodix_berlin_suspend(struct device *dev)
{
	struct goodix_berlin_core *cd = dev_get_drvdata(dev);

	if (cd->panel_following)
		return 0;

	return goodix_berlin_do_suspend(cd);
}

static int goodix_berlin_resume(struct device *dev)
{
	struct goodix_berlin_core *cd = dev_get_drvdata(dev);

	if (cd->panel_following)
		return 0;

	return goodix_berlin_do_resume(cd);
}

EXPORT_GPL_SIMPLE_DEV_PM_OPS(goodix_berlin_pm_ops,
			     goodix_berlin_suspend, goodix_berlin_resume);

void goodix_berlin_shutdown(struct device *dev)
{
	struct goodix_berlin_core *cd = dev_get_drvdata(dev);

	if (cd)
		goodix_berlin_do_suspend(cd);
}
EXPORT_SYMBOL_GPL(goodix_berlin_shutdown);

static void goodix_berlin_power_off_act(void *data)
{
	struct goodix_berlin_core *cd = data;

	guard(mutex)(&cd->pm_lock);
	if (cd->powered) {
		goodix_berlin_power_off(cd);
		cd->powered = false;
	}
}

static ssize_t registers_read(struct file *filp, struct kobject *kobj,
			      const struct bin_attribute *bin_attr,
			      char *buf, loff_t off, size_t count)
{
	struct device *dev = kobj_to_dev(kobj);
	struct goodix_berlin_core *cd = dev_get_drvdata(dev);
	int error;

	guard(mutex)(&cd->pm_lock);
	if (!cd->powered)
		return -EIO;

	error = regmap_raw_read(cd->regmap, off, buf, count);

	return error ? error : count;
}

static ssize_t registers_write(struct file *filp, struct kobject *kobj,
			       const struct bin_attribute *bin_attr,
			       char *buf, loff_t off, size_t count)
{
	struct device *dev = kobj_to_dev(kobj);
	struct goodix_berlin_core *cd = dev_get_drvdata(dev);
	int error;

	guard(mutex)(&cd->pm_lock);
	if (!cd->powered)
		return -EIO;

	error = regmap_raw_write(cd->regmap, off, buf, count);

	return error ? error : count;
}

static const BIN_ATTR_ADMIN_RW(registers, 0);

static const struct bin_attribute *const goodix_berlin_bin_attrs[] = {
	&bin_attr_registers,
	NULL,
};

static const struct attribute_group goodix_berlin_attr_group = {
	.bin_attrs = goodix_berlin_bin_attrs,
};

const struct attribute_group *goodix_berlin_groups[] = {
	&goodix_berlin_attr_group,
	NULL,
};
EXPORT_SYMBOL_GPL(goodix_berlin_groups);

int goodix_berlin_probe(struct device *dev, int irq, const struct input_id *id,
			struct regmap *regmap,
			const struct goodix_berlin_ic_data *ic_data)
{
	struct goodix_berlin_core *cd;
	int error;

	if (irq <= 0) {
		dev_err(dev, "Missing interrupt number\n");
		return -EINVAL;
	}

	cd = devm_kzalloc_obj(dev, *cd);
	if (!cd)
		return -ENOMEM;

	cd->dev = dev;
	cd->regmap = regmap;
	cd->irq = irq;
	cd->ic_data = ic_data;

	error = devm_mutex_init(dev, &cd->pm_lock);
	if (error)
		return error;

	cd->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cd->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(cd->reset_gpio),
				     "Failed to request reset gpio\n");

	cd->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(cd->avdd))
		return dev_err_probe(dev, PTR_ERR(cd->avdd),
				     "Failed to request avdd regulator\n");

	cd->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(cd->vddio))
		return dev_err_probe(dev, PTR_ERR(cd->vddio),
				     "Failed to request vddio regulator\n");

	error = goodix_berlin_power_on(cd);
	if (error) {
		dev_err(dev, "failed power on");
		return error;
	}
	cd->powered = true;

	error = devm_add_action_or_reset(dev, goodix_berlin_power_off_act, cd);
	if (error)
		return error;

	error = goodix_berlin_read_version(cd);
	if (error) {
		dev_err(dev, "failed to get version info");
		return error;
	}

	error = goodix_berlin_get_ic_info(cd);
	if (error) {
		dev_err(dev, "invalid ic info, abort");
		return error;
	}

	error = goodix_berlin_thp_detect(cd);
	if (error)
		return error;

	error = goodix_berlin_input_dev_config(cd, id);
	if (error) {
		dev_err(dev, "failed set input device");
		return error;
	}

	error = devm_request_threaded_irq(dev, cd->irq, NULL, goodix_berlin_irq,
					  IRQF_ONESHOT, "goodix-berlin", cd);
	if (error) {
		dev_err(dev, "request threaded irq failed: %d\n", error);
		return error;
	}
	cd->irq_enabled = true;

	dev_set_drvdata(dev, cd);

	if (drm_is_panel_follower(dev)) {
		cd->panel_follower.funcs = &goodix_berlin_panel_follower_funcs;
		error = devm_drm_panel_add_follower(dev, &cd->panel_follower);
		if (error)
			return dev_err_probe(dev, error,
					     "Failed to add panel follower\n");
		cd->panel_following = true;
	}

	dev_dbg(dev, "Goodix Berlin %s Touchscreen Controller",
		cd->fw_version.patch_pid);

	return 0;
}
EXPORT_SYMBOL_GPL(goodix_berlin_probe);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Goodix Berlin Core Touchscreen driver");
MODULE_AUTHOR("Neil Armstrong <neil.armstrong@linaro.org>");

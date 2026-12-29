/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __MEDIA_IRIS_PLATFORM_ALOR_H__
#define __MEDIA_IRIS_PLATFORM_ALOR_H__

static const char * const alor_clk_reset_table[] = {
	"bus0", "bus1", "core", "vcodec0_core",
};

static const char * const alor_pmdomain_table[] = {
	"venus", "vcodec0", "vpp0",
};

static const struct platform_clk_data alor_clk_table[] = {
	{IRIS_AXI_CLK,		"iface"			},
	{IRIS_AXI1_CLK,		"iface1"		},
	{IRIS_CTRL_CLK,		"core"			},
	{IRIS_CTRL_FREERUN_CLK,	"core_freerun"		},
	{IRIS_HW_CLK,		"vcodec0_core"		},
	{IRIS_HW_FREERUN_CLK,	"vcodec0_core_freerun"	},
	{IRIS_BSE_HW_CLK,	"vcodec0_bse"		},
	{IRIS_VPP0_HW_CLK,	"vcodec0_vpp0"		},
};

static const char * const alor_opp_clk_table[] = {
	"vcodec0_core",
	"vcodec0_bse",
	"core",
	NULL,
};

static struct platform_inst_caps platform_inst_cap_alor = {
	.min_frame_width = 96,
	.max_frame_width = 8192,
	.min_frame_height = 96,
	.max_frame_height = 8192,
	.max_mbpf = ((4096 * 2176) / 256) * 4,
	.mb_cycles_vpp = 200,
	.mb_cycles_fw = 489583,
	.mb_cycles_fw_vpp = 66234,
	.max_frame_rate = MAXIMUM_FPS,
	.max_operating_rate = MAXIMUM_FPS,
};

#endif

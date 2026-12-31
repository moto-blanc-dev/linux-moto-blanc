// SPDX-License-Identifier: GPL-2.0
/*
 * Motorola Razr Fold (blanc / SM8845) early framebuffer console: draws kernel
 * boot messages directly onto the bootloader's continuous-splash framebuffer
 * (0xFC800000) from early_initcall until DRM/fbcon takes over.
 *
 * Enable with cmdline: blanc.fb=0x<phys>,<stride_px>,<height>,<width>,<bpp>
 */
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/gfp.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/spinlock.h>
#include <asm/barrier.h>
#include <asm/cacheflush.h>

#include "blanc_font.h"

#define BLANC_TEXT_X	32
#define BLANC_TEXT_Y	112
#define BLANC_TEXT_SCALE	2
#define BLANC_TEXT_LH	36
#define BLANC_TEXT_MAX	60

static phys_addr_t blanc_fb_base;
static unsigned int blanc_fb_stride, blanc_fb_width, blanc_fb_height;
static bool blanc_fb_valid, blanc_fb_cached, blanc_cons_registered;
static void *blanc_fb_lin;
static DEFINE_RAW_SPINLOCK(blanc_cons_lock);
static unsigned int blanc_text_line;
static char blanc_cons_buf[BLANC_TEXT_MAX];
static unsigned int blanc_cons_len;

static int __init blanc_fb_param(char *str)
{
	unsigned long long base;
	unsigned int stride, height, width, bpp;

	if (str && sscanf(str, "0x%llx,%u,%u,%u,%u",
			  &base, &stride, &height, &width, &bpp) == 5 &&
	    stride && height && width && bpp == 32) {
		blanc_fb_base = base;
		blanc_fb_stride = stride;
		blanc_fb_width = width;
		blanc_fb_height = height;
		blanc_fb_valid = true;
	}
	return 0;
}
early_param("blanc.fb", blanc_fb_param);

static inline void blanc_flush_span(u32 *p, unsigned int npx)
{
	if (blanc_fb_cached)
		dcache_clean_poc((unsigned long)p, (unsigned long)(p + npx));
	else
		wmb();
}

static void blanc_clear_rows(unsigned int y, unsigned int nrows, u32 fill)
{
	unsigned int r, x;
	unsigned int span = blanc_fb_width - BLANC_TEXT_X * 2;

	for (r = 0; r < nrows && y + r < blanc_fb_height; r++) {
		u32 *p = (u32 *)blanc_fb_lin +
			 (phys_addr_t)(y + r) * blanc_fb_stride + BLANC_TEXT_X;
		for (x = 0; x < span; x++)
			p[x] = fill;
		blanc_flush_span(p, span);
	}
}

static void blanc_draw_line(const char *s, unsigned int len)
{
	unsigned int span = blanc_fb_width - BLANC_TEXT_X * 2;
	unsigned int maxc = span / (8 * BLANC_TEXT_SCALE);
	unsigned int row, sy, ch, col, sc, x, y;

	len = min3(len, maxc, (unsigned int)BLANC_TEXT_MAX);
	y = BLANC_TEXT_Y + blanc_text_line * BLANC_TEXT_LH;
	if (y + BLANC_TEXT_LH > blanc_fb_height - 80) {
		blanc_text_line = 0;
		y = BLANC_TEXT_Y;
	}
	for (row = 0; row < 16; row++) {
		for (sy = 0; sy < BLANC_TEXT_SCALE; sy++) {
			u32 *p = (u32 *)blanc_fb_lin +
				 (phys_addr_t)(y + row * BLANC_TEXT_SCALE + sy) *
				 blanc_fb_stride + BLANC_TEXT_X;

			for (x = 0; x < span; x++)
				p[x] = 0;
			for (ch = 0; ch < len; ch++) {
				unsigned char c = s[ch];
				unsigned char bits;

				if (c < 32 || c > 126)
					c = ' ';
				bits = blanc_font8x16[c - 32][row];
				for (col = 0; col < 8; col++) {
					u32 color = (bits & (0x80u >> col)) ? 0x00ffffffu : 0;

					for (sc = 0; sc < BLANC_TEXT_SCALE; sc++)
						p[(ch * 8 + col) * BLANC_TEXT_SCALE + sc] = color;
				}
			}
			blanc_flush_span(p, span);
		}
	}
	blanc_clear_rows(y + 16 * BLANC_TEXT_SCALE, BLANC_TEXT_LH - 16 * BLANC_TEXT_SCALE, 0);
	if (y + BLANC_TEXT_LH + 4 < blanc_fb_height - 80) {
		blanc_clear_rows(y + BLANC_TEXT_LH, 2, 0x00226688u);
		blanc_clear_rows(y + BLANC_TEXT_LH + 2, BLANC_TEXT_LH - 2, 0);
	}
	blanc_text_line++;
}

static void blanc_console_write(struct console *co, const char *s,
				unsigned int count)
{
	unsigned long flags;
	unsigned int i;

	raw_spin_lock_irqsave(&blanc_cons_lock, flags);
	if (!blanc_fb_lin) {
		raw_spin_unlock_irqrestore(&blanc_cons_lock, flags);
		return;
	}
	for (i = 0; i < count; i++) {
		if (s[i] == '\r')
			continue;
		if (s[i] == '\n' || blanc_cons_len >= BLANC_TEXT_MAX) {
			blanc_draw_line(blanc_cons_buf, blanc_cons_len);
			blanc_cons_len = 0;
			if (s[i] == '\n')
				continue;
		}
		blanc_cons_buf[blanc_cons_len++] = s[i];
	}
	raw_spin_unlock_irqrestore(&blanc_cons_lock, flags);
}

static struct console blanc_console = {
	.name	= "blancfb",
	.write	= blanc_console_write,
	.flags	= CON_PRINTBUFFER | CON_ENABLED,
	.index	= -1,
};

static int __init blanc_console_init(void)
{
	size_t size = (size_t)blanc_fb_stride * blanc_fb_height * 4;
	unsigned int y;

	if (!blanc_fb_valid)
		return 0;
	if (pfn_is_map_memory(PHYS_PFN(blanc_fb_base))) {
		blanc_fb_lin = phys_to_virt(blanc_fb_base);
		blanc_fb_cached = true;
	} else {
		blanc_fb_lin = (void __force *)ioremap_wc(blanc_fb_base, size);
		blanc_fb_cached = false;
	}
	if (!blanc_fb_lin)
		return -ENOMEM;
	for (y = 0; y < blanc_fb_height; y++) {
		u32 *p = (u32 *)blanc_fb_lin + (phys_addr_t)y * blanc_fb_stride;

		memset(p, 0, blanc_fb_width * 4);
		blanc_flush_span(p, blanc_fb_width);
	}
	blanc_cons_registered = true;
	register_console(&blanc_console);
	return 0;
}
early_initcall(blanc_console_init);

static int __init blanc_console_handover(void)
{
	unsigned long flags;
	void __iomem *unmap_ptr = NULL;

	if (blanc_cons_registered) {
		pr_info("blanc: handing early screen console over to DRM/fbcon\n");
		unregister_console(&blanc_console);
		raw_spin_lock_irqsave(&blanc_cons_lock, flags);
		blanc_cons_registered = false;
		if (!blanc_fb_cached && blanc_fb_lin)
			unmap_ptr = (void __iomem *)blanc_fb_lin;
		blanc_fb_lin = NULL;
		raw_spin_unlock_irqrestore(&blanc_cons_lock, flags);
		if (unmap_ptr)
			iounmap(unmap_ptr);
	}
	return 0;
}
late_initcall_sync(blanc_console_handover);

static int __init blanc_dsi_send_lp_cmd(void __iomem *dsi_base, u8 *buf,
					u32 dma_addr, const u8 *pkt, u32 len)
{
	u32 ctrl, dma_ctrl, intr;
	int i;

	memcpy(buf, pkt, len);
	dcache_clean_poc((unsigned long)buf, (unsigned long)buf + 64);
	wmb();

	writel(0x23f, dsi_base + 0x118);

	dma_ctrl = readl(dsi_base + 0x038);
	dma_ctrl &= ~BIT(31);
	dma_ctrl |= BIT(28) | BIT(26);
	writel(dma_ctrl, dsi_base + 0x038);

	/* SW trigger for DMA, no TE wait, MDP trigger disabled */
	writel(0x4, dsi_base + 0x080);

	ctrl = readl(dsi_base + 0x000);
	writel(ctrl | BIT(2) | BIT(0), dsi_base + 0x000);

	writel(BIT(0), dsi_base + 0x10c);
	wmb();

	writel(dma_addr, dsi_base + 0x044);
	writel(len, dsi_base + 0x048);
	wmb();
	writel(1, dsi_base + 0x08c);
	wmb();

	for (i = 0; i < 500; i++) {
		intr = readl(dsi_base + 0x10c);
		if (intr & BIT(0)) {
			writel(BIT(0), dsi_base + 0x10c);
			return 0;
		}
		udelay(100);
	}

	return -ETIMEDOUT;
}

/*
 * Quiesce ABL/EDK2 continuous splash and put bootloader-active AMOLED panels
 * into Brightness=0 + Display Off (0x28) + Sleep In (0x10) as early as
 * core_initcall (~20ms into boot), before dispcc/interconnect/arm-smmu/mdss
 * touch any display clocks, bandwidth votes, SMMU streams, or MDSS resets.
 */
static int __init blanc_early_quiesce_splash(void)
{
	static const phys_addr_t dsi_phys[2] = { 0x09ac0000, 0x09ac3000 };
	static const u8 pkt_bl_zero[8] = {
		0x03, 0x00, 0x39, 0xc0, 0x51, 0x00, 0x00, 0xff
	};
	static const u8 pkt_disp_off[4] = { 0x28, 0x00, 0x05, 0x80 };
	static const u8 pkt_sleep_in[4] = { 0x10, 0x00, 0x05, 0x80 };
	void __iomem *gdsc_map, *intf = NULL;
	void __iomem *dsi_map[2] = { NULL, NULL };
	u32 gdscr, cfg_gdscr;
	u32 auto_cfg[2] = { 0, 0 }, te_en[2] = { 0, 0 };
	u32 dsi_ctrl[2] = { 0, 0 }, dsi_clk[2] = { 0, 0 };
	bool active_dsi[2] = { false, false };
	bool any_intf_active = false, any_dsi_active = false;
	int r_bl[2] = { -1, -1 }, r_off[2] = { -1, -1 }, r_slp[2] = { -1, -1 };
	u8 *buf = NULL;
	phys_addr_t phys = 0;
	int i, poll;

	if (blanc_fb_valid || !of_machine_is_compatible("motorola,blanc"))
		return 0;

	gdsc_map = ioremap(0x09bab000, 0x10);
	if (!gdsc_map)
		return 0;
	gdscr = readl(gdsc_map + 0x0);
	cfg_gdscr = readl(gdsc_map + 0x4);
	iounmap(gdsc_map);

	/* Only touch MDSS/DSI registers if DISP_CC_MDSS_CORE_GDSC is powered on */
	if (!(gdscr & BIT(31)) && !(cfg_gdscr & BIT(16)))
		return 0;

	intf = ioremap(0x0998f000, 0x2000);
	for (i = 0; i < 2; i++)
		dsi_map[i] = ioremap(dsi_phys[i], 0x1000);

	/*
	 * 1. Disconnect external TE and disable CMD autorefresh without
	 *    clearing TEAR_CHECK_EN mid-frame, then poll wr_ptr_line_count
	 *    until the in-flight black frame completes cleanly into LP11.
	 */
	if (intf) {
		for (i = 0; i < 2; i++) {
			u32 off = i * 0x1000;
			u32 vsync_cfg;

			te_en[i] = readl(intf + off + 0x284);
			auto_cfg[i] = readl(intf + off + 0x2b4);
			if ((auto_cfg[i] & BIT(31)) || (te_en[i] & BIT(0))) {
				any_intf_active = true;
				vsync_cfg = readl(intf + off + 0x288);
				writel(vsync_cfg & ~BIT(20), intf + off + 0x288);
				writel(auto_cfg[i] & ~BIT(31), intf + off + 0x2b4);
			}
		}
		if (any_intf_active) {
			wmb();
			for (poll = 0; poll < 350; poll++) {
				u32 l0 = readl(intf + 0x02b0) & 0xffff;
				u32 l1 = readl(intf + 0x12b0) & 0xffff;

				if ((l0 == 0 || l0 >= 2520) &&
				    (l1 == 0 || l1 >= 2232))
					break;
				udelay(100);
			}
		}
	}

	for (i = 0; i < 2; i++) {
		void __iomem *base;

		if (!dsi_map[i])
			continue;
		base = dsi_map[i] + 4; /* DSI_6G_REG_SHIFT */
		dsi_ctrl[i] = readl(base + 0x000);
		if (dsi_ctrl[i] & BIT(0)) {
			writel(0x23f, base + 0x118);
			wmb();
			udelay(10);
		}
		dsi_clk[i] = readl(base + 0x11c);
		if ((dsi_ctrl[i] & BIT(0)) && (dsi_clk[i] & BIT(8))) {
			active_dsi[i] = true;
			any_dsi_active = true;
			for (poll = 0; poll < 200; poll++) {
				if (!(readl(base + 0x004) & 0x6))
					break;
				udelay(100);
			}
		}
	}

	/* Now safe to disable TEAR_CHECK_EN after frame transfer is idle */
	if (intf) {
		if (any_intf_active) {
			writel(0, intf + 0x0284);
			writel(0, intf + 0x1284);
			wmb();
		}
		iounmap(intf);
	}

	/*
	 * 2. Blank and sleep both active DSI panels in parallel (DSI1 inner
	 *    first, then DSI0 outer) with shared 20ms + 120ms delays.
	 */
	if (any_dsi_active) {
		buf = (u8 *)__get_free_page(GFP_KERNEL | GFP_DMA32);
		if (buf)
			phys = virt_to_phys(buf);
		if (buf && phys <= U32_MAX) {
			for (i = 1; i >= 0; i--) {
				if (!active_dsi[i])
					continue;
				r_bl[i] = blanc_dsi_send_lp_cmd(dsi_map[i] + 4,
								buf, (u32)phys,
								pkt_bl_zero,
								sizeof(pkt_bl_zero));
				r_off[i] = blanc_dsi_send_lp_cmd(dsi_map[i] + 4,
								 buf, (u32)phys,
								 pkt_disp_off,
								 sizeof(pkt_disp_off));
			}
			msleep(20);
			for (i = 1; i >= 0; i--) {
				if (!active_dsi[i])
					continue;
				r_slp[i] = blanc_dsi_send_lp_cmd(dsi_map[i] + 4,
								 buf, (u32)phys,
								 pkt_sleep_in,
								 sizeof(pkt_sleep_in));
			}
			msleep(120);
			for (i = 1; i >= 0; i--) {
				if (!active_dsi[i])
					continue;
				writel(0, dsi_map[i] + 4 + 0x000);
			}
			wmb();
		}
		if (buf)
			free_page((unsigned long)buf);
	}

	pr_info("blanc-early: quiesced splash (gdsc=0x%x/0x%x intf=0x%x,0x%x phys=0x%08x dsi1=%d/%d/%d dsi0=%d/%d/%d)\n",
		gdscr, cfg_gdscr, auto_cfg[0], auto_cfg[1], (u32)phys,
		r_bl[1], r_off[1], r_slp[1], r_bl[0], r_off[0], r_slp[0]);

	for (i = 0; i < 2; i++)
		if (dsi_map[i])
			iounmap(dsi_map[i]);

	return 0;
}
core_initcall(blanc_early_quiesce_splash);

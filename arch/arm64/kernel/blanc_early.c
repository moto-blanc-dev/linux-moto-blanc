// SPDX-License-Identifier: GPL-2.0
/*
 * Motorola Razr Fold (blanc / SM8845) early framebuffer console: draws kernel
 * boot messages directly onto the bootloader's continuous-splash framebuffer
 * (0xFC800000) from early_initcall until DRM/fbcon takes over.
 *
 * Enable with cmdline: blanc.fb=0x<phys>,<stride_px>,<height>,<width>,<bpp>
 */
#include <linux/console.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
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

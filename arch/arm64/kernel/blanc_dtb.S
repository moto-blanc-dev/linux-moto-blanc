/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Motorola Razr Fold (blanc / SM8845 / alor): embed the mainline board DTB
 * directly into the kernel image so ABL keeps validating/overlaying the
 * untouched stock vendor_boot DTB + dtbo while Linux boots our clean mainline
 * DTB and built-in initramfs via non-destructive `fastboot boot`.
 */
	.section .rodata, "a"
	.balign	8
	.globl	blanc_dtb
blanc_dtb:
	.incbin	BLANC_DTB_FILE
	.globl	blanc_dtb_end
blanc_dtb_end:

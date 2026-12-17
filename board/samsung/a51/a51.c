// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Galaxy A51 (SM-A515F, Exynos 9611) board support
 *
 * U-Boot runs as the payload of Samsung's S-Boot, in the "kernel" slot of
 * the boot image, the same way uniLoader does. There is no serial console
 * on this phone, so everything goes to the framebuffer S-Boot leaves
 * scanning out. Milestone 2 adds the volume keys (driving the boot menu),
 * an on-screen key test and reboot through the PMU. Milestone 3 adds the
 * USB port (a51-usb.c): a USB serial console and fastboot from RAM.
 *
 * Based on board/samsung/exynos-mobile (Kaustabh Chakraborty).
 */

#include <asm/armv8/mmu.h>
#include <button.h>
#include <command.h>
#include <asm/io.h>
#include <asm/sections.h>
#include <asm/system.h>
#include <dm.h>
#include <dm/ofnode.h>
#include <fdtdec.h>
#include <init.h>
#include <linux/libfdt.h>
#include <linux/sizes.h>
#include <linux/delay.h>
#include <stdio.h>
#include <string.h>
#include <sysreset.h>
#include <time.h>
#include <timestamp.h>
#include <version.h>
#include <video.h>

#include "a51.h"

DECLARE_GLOBAL_DATA_PTR;

/* DECON-F (display controller), vendor exynos9610.dts decon_f@0x148B0000 */
#define A51_DECON_F_BASE		0x148b0000
#define A51_HW_SW_TRIG_CONTROL		0x70
#define A51_HW_SW_TRIG_VAL		0x1281	/* as uniLoader board-a51.c */

/*
 * GPA1 bank of the ALIVE pin controller (vendor exynos9610.dts and kernel
 * pin tables): Volume Up is pin 5, Volume Down pin 6, Power pin 7.
 */
#define A51_ALIVE_PINCTRL_BASE		0x11850000
#define A51_GPA1_OFFSET			0x40
#define A51_GPIO_CON			0x0
#define A51_GPIO_DAT			0x4
#define A51_GPIO_PUD			0x8

/*
 * PMU (vendor exynos9610.dts system-controller@11860000). Reboot the way
 * the stock kernel does (exynos-reboot.c, sec_reboot.c): tell S-Boot why
 * in INFORM3, mark a normal reboot in INFORM2 so S-Boot does not fall into
 * the charge-only mode, then pull SWRESET.
 */
#define A51_PMU_BASE			0x11860000
#define A51_PMU_SWRESET			0x0400
#define A51_PMU_INFORM2			0x0808
#define A51_PMU_INFORM3			0x080c
#define A51_REBOOT_MAGIC_SHIFT		16
#define A51_REBOOT_MAGIC_NORMAL		0x4e
#define A51_RESET_REASON_UNKNOWN	0x12345670
#define A51_RESET_REASON_DOWNLOAD	0x12345671

/* Framebuffer S-Boot leaves running (also in the device tree) */
#define A51_FB_BASE			0xca000000UL
#define A51_FB_WIDTH			1080
#define A51_FB_HEIGHT			2400
#define A51_FB_STRIDE			(A51_FB_WIDTH * 4)

/*
 * Values taken before relocation. They live in .data on purpose: .bss is
 * not usable before relocation, while .data is copied along with the image.
 */
static ulong a51_load_addr __section(".data") = 1;
static ulong a51_entry_el __section(".data") = 1;

/*
 * Peripheral block, one entry per DRAM bank, and a terminator. The banks
 * are filled in from the device tree in board_early_init_f().
 */
static struct mm_region a51_mem_map[CONFIG_NR_DRAM_BANKS + 2] = {
	{
		/* Peripheral MMIO block (DECON-F is at 0x148b0000) */
		.virt = 0x10000000UL,
		.phys = 0x10000000UL,
		.size = 0x10000000UL,
		.attrs = PTE_BLOCK_MEMTYPE(MT_DEVICE_NGNRNE) |
			 PTE_BLOCK_NON_SHARE | PTE_BLOCK_PXN | PTE_BLOCK_UXN,
	},
};

struct mm_region *mem_map = a51_mem_map;

/*
 * Fill a band of the framebuffer straight in memory. Only used before
 * relocation, with the MMU still off, so no cache maintenance is needed.
 * It gives a sign of life on the panel even if U-Boot hangs before its
 * video console is up.
 */
static void a51_fb_band(unsigned int y0, unsigned int y1,
			unsigned int x0, unsigned int x1, u32 argb)
{
	unsigned int x, y;

	for (y = y0; y < y1 && y < A51_FB_HEIGHT; y++) {
		u32 *line = (u32 *)(A51_FB_BASE + (ulong)y * A51_FB_STRIDE);

		for (x = x0; x < x1 && x < A51_FB_WIDTH; x++)
			writel(argb, &line[x]);
	}
}

static void a51_parse_dram_banks(const void *fdt_base)
{
	u64 mem_addr, mem_size = 0;
	u32 na, ns, i;
	int index = 1;
	int offset;

	if (fdt_check_header(fdt_base) < 0)
		return;

	na = fdt_address_cells(fdt_base, 0);
	ns = fdt_size_cells(fdt_base, 0);

	fdt_for_each_subnode(offset, fdt_base, 0) {
		if (strncmp(fdt_get_name(fdt_base, offset, NULL), "memory", 6))
			continue;

		for (i = 0; index <= CONFIG_NR_DRAM_BANKS; i++) {
			mem_addr = fdtdec_get_addr_size_fixed(fdt_base, offset,
							      "reg", i, na, ns,
							      &mem_size, false);
			if (mem_addr == FDT_ADDR_T_NONE)
				break;

			if (!mem_size)
				continue;

			mem_map[index].phys = mem_addr;
			mem_map[index].virt = mem_addr;
			mem_map[index].size = mem_size;
			mem_map[index].attrs = PTE_BLOCK_MEMTYPE(MT_NORMAL) |
					       PTE_BLOCK_INNER_SHARE;
			index++;
		}
	}
}

static bool a51_addr_in_dram(ulong addr, ulong len)
{
	unsigned int i;

	for (i = 0; i < CONFIG_NR_DRAM_BANKS; i++) {
		ulong start = mem_map[i + 1].phys;
		ulong size = mem_map[i + 1].size;

		if (size && addr >= start && addr + len <= start + size)
			return true;
	}

	return false;
}

int board_fdt_blob_setup(void **fdtp)
{
	/*
	 * Always use the device tree built into u-boot.bin. What S-Boot
	 * passes in x0 is only reported, not trusted, in milestone 1.
	 */
	return 0;
}

int timer_init(void)
{
	ofnode timer_node;

	timer_node = ofnode_by_compatible(ofnode_null(), "arm,armv8-timer");
	gd->arch.timer_rate_hz = ofnode_read_u32_default(timer_node,
							 "clock-frequency",
							 26000000);

	return 0;
}

int board_early_init_f(void)
{
	unsigned int el = current_el();

	/*
	 * Latch the framebuffer so the panel shows what we draw. This is
	 * the same write uniLoader makes before it draws anything.
	 */
	writel(A51_HW_SW_TRIG_VAL, A51_DECON_F_BASE + A51_HW_SW_TRIG_CONTROL);

	a51_entry_el = el;
	a51_load_addr = (ulong)__image_copy_start;

	/*
	 * Sign of life before relocation: a green band at the top, with one
	 * white block per exception level under it. The video console clears
	 * this once it comes up, so seeing it on a photo means U-Boot hung
	 * between here and the console.
	 */
	a51_fb_band(0, 96, 0, A51_FB_WIDTH, 0xff00c000);
	a51_fb_band(96, 160, 0, A51_FB_WIDTH, 0xff000000);
	for (unsigned int i = 0; i < el && i < 4; i++)
		a51_fb_band(104, 152, 40 + i * 120, 140 + i * 120, 0xffffffff);

	a51_parse_dram_banks(gd->fdt_blob);

	return 0;
}

int dram_init(void)
{
	unsigned int i;

	/* Run U-Boot from the largest bank (above 4 GiB, clear of carve-outs). */
	for (i = 0; i < CONFIG_NR_DRAM_BANKS; i++) {
		if (gd->ram_size < mem_map[i + 1].size) {
			gd->ram_base = mem_map[i + 1].phys;
			gd->ram_size = mem_map[i + 1].size;
		}
	}

	return 0;
}

int dram_init_banksize(void)
{
	unsigned int i;

	for (i = 0; i < CONFIG_NR_DRAM_BANKS; i++) {
		gd->dram[i].start = mem_map[i + 1].phys;
		gd->dram[i].size = mem_map[i + 1].size;
	}

	return 0;
}

int board_init(void)
{
	return 0;
}

void a51_sync_video(void)
{
	struct udevice *dev;

	if (!uclass_first_device_err(UCLASS_VIDEO, &dev))
		video_sync(dev, true);
}

/* GPA1 registers, at the address the GPIO driver uses (from the DT) */
static ulong a51_gpa1_base(void)
{
	ofnode node;
	fdt_addr_t base;

	node = ofnode_by_compatible(ofnode_null(),
				    "samsung,exynos9610-pinctrl");
	base = ofnode_get_addr(node);
	if (base == FDT_ADDR_T_NONE)
		base = A51_ALIVE_PINCTRL_BASE;

	return base + A51_GPA1_OFFSET;
}

int board_late_init(void)
{
	ulong prev_fdt = get_prev_bl_fdt_addr();
	unsigned int el = current_el();
	unsigned int i;
	ulong gpa1;
	u64 cntfrq;

	asm volatile("mrs %0, cntfrq_el0" : "=r" (cntfrq));

	printf("\n");
	printf("================================================\n");
	printf("  U-Boot A51 M4.1 %s\n", PLAIN_VERSION);
	printf("  Samsung Galaxy A51 (SM-A515F, Exynos 9611)\n");
	printf("  built %s %s\n", U_BOOT_DATE, U_BOOT_TIME);
	printf("================================================\n\n");
	printf("  CurrentEL = %u\n\n", el);
	if (el != a51_entry_el)
		printf("  (entered at EL%lu)\n\n", a51_entry_el);
	printf("  loaded at     0x%lx\n", a51_load_addr);
	printf("  relocated to  0x%lx\n", (ulong)gd->relocaddr);
	printf("  CNTFRQ_EL0    %llu Hz\n", cntfrq);
	printf("  timer rate    %lu Hz\n", (ulong)gd->arch.timer_rate_hz);
	printf("  S-Boot x0     0x%lx\n", prev_fdt);
	printf("  DRAM banks:\n");
	for (i = 0; i < CONFIG_NR_DRAM_BANKS; i++) {
		if (!gd->dram[i].size)
			continue;
		printf("    0x%09llx + 0x%09llx\n",
		       (unsigned long long)gd->dram[i].start,
		       (unsigned long long)gd->dram[i].size);
	}
	printf("\n");
	a51_sync_video();

	/*
	 * Only look at what x0 points to if it lies inside a DRAM bank the
	 * kernel is known to use, so a bad pointer cannot fault us.
	 */
	if (prev_fdt && a51_addr_in_dram(prev_fdt, SZ_64)) {
		const void *fdt = (const void *)prev_fdt;

		if (!fdt_check_header(fdt))
			printf("  x0 holds a device tree (%u bytes)\n",
			       fdt_totalsize(fdt));
		else
			printf("  x0 is not a device tree\n");
	} else {
		printf("  x0 is outside DRAM, not read\n");
	}

	/* How S-Boot left the key pins, before U-Boot touches them */
	gpa1 = a51_gpa1_base();
	printf("  GPA1 from S-Boot: CON 0x%08x DAT 0x%02x PUD 0x%08x\n",
	       readl(gpa1 + A51_GPIO_CON), readl(gpa1 + A51_GPIO_DAT) & 0xff,
	       readl(gpa1 + A51_GPIO_PUD));
	printf("\n");
	a51_usb_print_boot_status();
	printf("\n");
	a51_sync_video();

	return 0;
}

static void __noreturn a51_pmu_reset(u32 reason)
{
	ulong pmu = A51_PMU_BASE;
	u32 val;

	val = readl(pmu + A51_PMU_INFORM2);
	val &= ~(0xffU << A51_REBOOT_MAGIC_SHIFT);
	val |= A51_REBOOT_MAGIC_NORMAL << A51_REBOOT_MAGIC_SHIFT;
	writel(val, pmu + A51_PMU_INFORM2);
	writel(reason, pmu + A51_PMU_INFORM3);
	writel(0x1, pmu + A51_PMU_SWRESET);

	for (;;)
		;
}

static int a51_sysreset_request(struct udevice *dev, enum sysreset_t type)
{
	if (type != SYSRESET_WARM && type != SYSRESET_COLD)
		return -EPROTONOSUPPORT;

	a51_pmu_reset(A51_RESET_REASON_UNKNOWN);
}

static struct sysreset_ops a51_sysreset_ops = {
	.request = a51_sysreset_request,
};

U_BOOT_DRIVER(a51_sysreset) = {
	.name	= "a51_sysreset",
	.id	= UCLASS_SYSRESET,
	.ops	= &a51_sysreset_ops,
};

U_BOOT_DRVINFO(a51_sysreset) = {
	.name	= "a51_sysreset",
};

static int do_a51reboot(struct cmd_tbl *cmdtp, int flag, int argc,
			char *const argv[])
{
	u32 reason = A51_RESET_REASON_UNKNOWN;

	if (argc > 2)
		return CMD_RET_USAGE;
	if (argc == 2) {
		if (strcmp(argv[1], "download"))
			return CMD_RET_USAGE;
		reason = A51_RESET_REASON_DOWNLOAD;
	}

	printf("Rebooting%s...\n", argc == 2 ? " to download mode" : "");
	a51_sync_video();
	mdelay(300);
	a51_pmu_reset(reason);
}

U_BOOT_CMD(a51reboot, 2, 0, do_a51reboot,
	   "reboot the phone through the PMU",
	   "          - normal reboot\n"
	   "a51reboot download - reboot to Samsung download mode (Odin)");

static const char *a51_button_state(struct udevice *dev)
{
	if (!dev)
		return "n/a ";

	switch (button_get_state(dev)) {
	case BUTTON_ON:
		return "DOWN";
	case BUTTON_OFF:
		return "up  ";
	default:
		return "err ";
	}
}

/*
 * Show the raw GPA1 pin register next to what the button driver makes of
 * it, so a photo of the screen tells whether the keys are read at all and
 * which bit moves for which key.
 */
static int do_a51keys(struct cmd_tbl *cmdtp, int flag, int argc,
		      char *const argv[])
{
	struct udevice *up = NULL, *down = NULL;
	ulong secs = 10, start, now;
	u32 con, dat, last_dat = ~0U;
	unsigned int presses = 0;
	ulong last_print = 0;
	ulong gpa1 = a51_gpa1_base();

	if (argc > 1)
		secs = dectoul(argv[1], NULL);

	if (button_get_by_label("Volume Up", &up))
		printf("  Volume Up button: not found\n");
	if (button_get_by_label("Volume Down", &down))
		printf("  Volume Down button: not found\n");

	printf("\n  KEY TEST: press the volume keys (%lu s)\n", secs);
	printf("  GPA1 bit 5 = Vol Up, bit 6 = Vol Down, bit 7 = Power\n");
	printf("  (bit 0 = pressed, active low)\n\n");

	start = get_timer(0);
	do {
		now = get_timer(start);
		con = readl(gpa1 + A51_GPIO_CON);
		dat = readl(gpa1 + A51_GPIO_DAT) & 0xff;

		if (dat != last_dat || now - last_print >= 250) {
			if (last_dat != ~0U && dat != last_dat)
				presses++;
			printf("\r  DAT 0x%02x CON 0x%08x  Up %s  Down %s  %2lus ",
			       dat, con, a51_button_state(up),
			       a51_button_state(down),
			       (secs * 1000 - min(now, secs * 1000)) / 1000);
			a51_sync_video();
			last_dat = dat;
			last_print = now;
		}
		mdelay(10);
	} while (now < secs * 1000);

	printf("\n  %u changes seen\n\n", presses);
	a51_sync_video();

	return CMD_RET_SUCCESS;
}

U_BOOT_CMD(a51keys, 2, 0, do_a51keys,
	   "show the raw volume key pins on screen",
	   "[seconds] - live GPA1 register and button state, default 10 s");

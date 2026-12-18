// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Galaxy A51: USB serial console, fastboot from RAM and chain
 * loading a payload from RAM
 *
 * The phone has no serial port, so the USB serial console is started from
 * board code with a timeout and an on-screen status line: f_acm itself
 * would wait forever for a host when the console is switched to it. The
 * screen console and the boot menu stay as they are, so nothing is lost
 * when no PC is attached.
 */

#include <button.h>
#include <command.h>
#include <console.h>
#include <cpu_func.h>
#include <dm.h>
#include <env.h>
#include <fastboot-internal.h>
#include <g_dnl.h>
#include <init.h>
#include <stdio.h>
#include <stdio_dev.h>
#include <string.h>
#include <time.h>
#include <asm/io.h>
#include <asm/system.h>
#include <asm/unaligned.h>
#include <dm/device-internal.h>
#include <dm/uclass-internal.h>
#include <linux/delay.h>
#include <linux/sizes.h>
#include <linux/usb/ch9.h>
#include <usb.h>

#include "a51.h"

/* Registers read for the on-screen status (vendor exynos9610.dts) */
#define A51_PMU_BASE			0x11860000
#define A51_PMU_USBDRD_PHY_CONTROL	0x0704

#define A51_CMU_USB_BASE		0x13030000
#define A51_CMU_USB_QCH_USB30		0x3028
#define A51_CMU_USB_QCH_USBPHY_20CTRL	0x302c
#define A51_CMU_USB_GATE_PHYCTRL_20	0x2034

#define A51_CMU_TOP_BASE		0x12100000
#define A51_CMU_TOP_GATE_USB30DRD	0x2098

#define A51_USBCON_BASE			0x131d0000
#define A51_USBCON_LINK_CTRL		0x04
#define A51_USBCON_CLKRST		0x20
#define A51_USBCON_UTMI			0x50
#define A51_USBCON_HSP			0x54
#define A51_USBCON_HSP_TEST		0x5c

#define A51_DWC3_BASE			0x13200000
#define A51_DWC3_GSNPSID		0xc120
#define A51_DWC3_DCFG			0xc700
#define A51_DWC3_DCTL			0xc704
#define A51_DWC3_DSTS			0xc70c
#define DCFG_DEVADDR(x)			(((x) >> 3) & 0x7f)
#define DSTS_CONNECTSPD(x)		((x) & 0x7)
#define DSTS_USBLNKST(x)		(((x) >> 18) & 0xf)

/*
 * USB IDs: CDC ACM as the Linux serial gadget, mass storage as the Linux
 * storage gadget, fastboot as Google's. Mass storage needs IDs of its own:
 * a Windows PC that has the fastboot driver installed binds it to every
 * device with fastboot's IDs, so a disk under those IDs never shows up.
 */
#define A51_ACM_VENDOR_NUM		0x0525
#define A51_ACM_PRODUCT_NUM		0xa4a7
#define A51_UMS_VENDOR_NUM		0x0525
#define A51_UMS_PRODUCT_NUM		0xa4a5
/* Bulk-only mass storage wants a serial number of 12 hex digits or more */
#define A51_USB_SERIAL			"A515F0000001"

#define A51_STDIN_SCREEN		"serial,button-kbd"
#define A51_STDOUT_SCREEN		"serial,vidconsole"
#define A51_STDIN_USB			"serial,button-kbd,usbacm"
#define A51_STDOUT_USB			"serial,vidconsole,usbacm"

/* Set by "a51chain -d" from fastboot's boot command, acted on after it */
static ulong a51_chain_pending;
static bool a51_in_fastboot;

int g_dnl_bind_fixup(struct usb_device_descriptor *dev, const char *name)
{
	if (!env_get("serial#"))
		g_dnl_set_serialnumber(A51_USB_SERIAL);

	if (!strcmp(name, "usb_serial_acm")) {
		put_unaligned(cpu_to_le16(A51_ACM_VENDOR_NUM), &dev->idVendor);
		put_unaligned(cpu_to_le16(A51_ACM_PRODUCT_NUM), &dev->idProduct);
	} else if (!strcmp(name, "usb_dnl_ums")) {
		put_unaligned(cpu_to_le16(A51_UMS_VENDOR_NUM), &dev->idVendor);
		put_unaligned(cpu_to_le16(A51_UMS_PRODUCT_NUM), &dev->idProduct);
	} else {
		put_unaligned(cpu_to_le16(CONFIG_USB_GADGET_VENDOR_NUM),
			      &dev->idVendor);
		put_unaligned(cpu_to_le16(CONFIG_USB_GADGET_PRODUCT_NUM),
			      &dev->idProduct);
	}

	return 0;
}

static const char *a51_usb_speed(u32 dsts)
{
	switch (DSTS_CONNECTSPD(dsts)) {
	case 0:
		return "high";
	case 1:
	case 3:
		return "full";
	case 2:
		return "low";
	default:
		return "super";
	}
}

static bool a51_usbacm_active(void)
{
	const char *out = env_get("stdout");

	return out && strstr(out, "usbacm");
}

static struct udevice *a51_udc_if_active(void)
{
	struct udevice *dev;

	if (uclass_find_first_device(UCLASS_USB_GADGET_GENERIC, &dev) || !dev)
		return NULL;

	return device_active(dev) ? dev : NULL;
}

/*
 * Clock and power state only: these blocks are always reachable. The PHY
 * and DWC3 registers are read only once the controller is up, as reading
 * them with their clocks off could stall the bus.
 */
static void a51_usb_print_clocks(void)
{
	printf("  PMU 0x%08x  TOP 0x%08x  GATE 0x%08x\n",
	       readl(A51_PMU_BASE + A51_PMU_USBDRD_PHY_CONTROL),
	       readl(A51_CMU_TOP_BASE + A51_CMU_TOP_GATE_USB30DRD),
	       readl(A51_CMU_USB_BASE + A51_CMU_USB_GATE_PHYCTRL_20));
	printf("  QCH USB30 0x%08x  QCH PHY20 0x%08x\n",
	       readl(A51_CMU_USB_BASE + A51_CMU_USB_QCH_USB30),
	       readl(A51_CMU_USB_BASE + A51_CMU_USB_QCH_USBPHY_20CTRL));
}

static void a51_usb_print_controller(void)
{
	u32 dsts = readl(A51_DWC3_BASE + A51_DWC3_DSTS);
	u32 dcfg = readl(A51_DWC3_BASE + A51_DWC3_DCFG);

	printf("  PHY  LINK 0x%08x CLKRST 0x%08x UTMI 0x%08x\n",
	       readl(A51_USBCON_BASE + A51_USBCON_LINK_CTRL),
	       readl(A51_USBCON_BASE + A51_USBCON_CLKRST),
	       readl(A51_USBCON_BASE + A51_USBCON_UTMI));
	printf("       HSP 0x%08x HSP_TEST 0x%08x (line %u)\n",
	       readl(A51_USBCON_BASE + A51_USBCON_HSP),
	       readl(A51_USBCON_BASE + A51_USBCON_HSP_TEST),
	       (readl(A51_USBCON_BASE + A51_USBCON_HSP_TEST) >> 20) & 3);
	printf("  DWC3 ID 0x%08x DCTL 0x%08x DSTS 0x%08x\n",
	       readl(A51_DWC3_BASE + A51_DWC3_GSNPSID),
	       readl(A51_DWC3_BASE + A51_DWC3_DCTL), dsts);
	printf("       address %u, link state %u, %s speed\n",
	       DCFG_DEVADDR(dcfg), DSTS_USBLNKST(dsts), a51_usb_speed(dsts));
}

void a51_usb_print_boot_status(void)
{
	printf("  USB as S-Boot left it:\n");
	a51_usb_print_clocks();
}

static void a51_usb_console_off(void)
{
	if (!a51_usbacm_active())
		return;

	env_set("stdin", A51_STDIN_SCREEN);
	env_set("stdout", A51_STDOUT_SCREEN);
	env_set("stderr", A51_STDOUT_SCREEN);
}

/* Drain what the volume keys queued, so one press only acts once */
static void a51_flush_keys(void)
{
	mdelay(50);
	while (tstc())
		getchar();
}

static bool a51_volume_key_held(void)
{
	static const char * const labels[] = { "Volume Up", "Volume Down" };
	struct udevice *dev;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(labels); i++) {
		if (!button_get_by_label(labels[i], &dev) &&
		    button_get_state(dev) == BUTTON_ON)
			return true;
	}

	return false;
}

static int a51_usb_console_on(ulong secs, bool at_boot)
{
	ulong start, seen = 0, last = 0, now;
	bool skipped = false;
	struct udevice *udc;
	u32 dcfg, dsts;
	int ret;

	if (a51_usbacm_active()) {
		printf("  USB console is already on\n");
		return CMD_RET_SUCCESS;
	}

	/* A key held while U-Boot starts keeps USB off, should it ever hang */
	if (at_boot && a51_volume_key_held()) {
		printf("\n  Volume key held: USB not started\n");
		a51_flush_keys();
		a51_sync_video();
		return CMD_RET_SUCCESS;
	}

	printf("\n  USB: starting the PHY and the controller...\n");
	a51_usb_print_clocks();
	a51_sync_video();

	ret = udc_device_get_by_index(0, &udc);
	if (ret) {
		printf("  USB: controller did not start (%d)\n", ret);
		a51_sync_video();
		return CMD_RET_FAILURE;
	}

	printf("  USB: controller up\n");
	a51_usb_print_clocks();
	a51_usb_print_controller();
	a51_sync_video();

	g_dnl_clear_detach();
	ret = g_dnl_register("usb_serial_acm");
	if (ret) {
		printf("  USB: serial gadget failed to register (%d)\n", ret);
		udc_device_put(udc);
		a51_sync_video();
		return CMD_RET_FAILURE;
	}

	/*
	 * Wait for a host to give us an address. f_acm would wait forever,
	 * so it is only switched on once a PC has answered.
	 */
	printf("\n  Waiting for a PC on USB (%lu s, any key skips)\n", secs);
	a51_flush_keys();
	start = get_timer(0);
	do {
		dm_usb_gadget_handle_interrupts(udc);
		now = get_timer(start);
		dcfg = readl(A51_DWC3_BASE + A51_DWC3_DCFG);
		dsts = readl(A51_DWC3_BASE + A51_DWC3_DSTS);

		if (DCFG_DEVADDR(dcfg) && !seen)
			seen = now ? now : 1;
		/* Give the host time to finish setting the device up */
		if (seen && now - seen > 500)
			break;

		if (tstc()) {
			skipped = true;
			break;
		}

		if (now - last >= 250 || !last) {
			printf("\r  addr %3u  link %2u  %s speed  %2lus left ",
			       DCFG_DEVADDR(dcfg), DSTS_USBLNKST(dsts),
			       a51_usb_speed(dsts),
			       (secs * 1000 - min(now, secs * 1000)) / 1000);
			a51_sync_video();
			last = now ? now : 1;
		}
	} while (now < secs * 1000);
	printf("\n");

	g_dnl_unregister();

	if (!seen) {
		if (skipped)
			printf("  USB console skipped\n");
		else
			printf("  No PC answered on USB. Check the cable and\n"
			       "  that the PC end is a data port, then pick\n"
			       "  \"USB serial console\" in the menu again.\n");
		a51_usb_print_controller();
		udc_device_put(udc);
		a51_flush_keys();
		a51_sync_video();
		return CMD_RET_FAILURE;
	}

	printf("  PC found: address %u, %s speed\n", DCFG_DEVADDR(dcfg),
	       a51_usb_speed(dsts));
	printf("  Switching the console to USB (the PC sees a\n"
	       "  reconnect). Linux: /dev/ttyACM0, Windows: COMx\n");
	a51_sync_video();

	/* Let the host notice the disconnect before f_acm reconnects */
	mdelay(500);

	env_set("stdout", A51_STDOUT_USB);
	env_set("stderr", A51_STDOUT_USB);
	env_set("stdin", A51_STDIN_USB);

	printf("\n  USB serial console is on (screen stays on too)\n\n");
	a51_sync_video();

	return CMD_RET_SUCCESS;
}

static int a51_chain_prepare(ulong addr, ulong *entry)
{
	u8 *p = (u8 *)addr;

	if (!memcmp(p, "ANDROID!", 8)) {
		u32 ksize = get_unaligned_le32(p + 8);
		u32 version = get_unaligned_le32(p + 40);
		u32 page = version >= 3 ? 4096 : get_unaligned_le32(p + 36);

		if (!ksize || page < 2048 || page > SZ_64K) {
			printf("Bad boot image header (kernel %u, page %u)\n",
			       ksize, page);
			return -EINVAL;
		}

		printf("Boot image v%u: payload %u bytes at +0x%x\n", version,
		       ksize, page);
		/* Move the payload to the start of the buffer, 4 KiB aligned */
		memmove(p, p + page, ksize);
	}

	if (addr & (SZ_4K - 1)) {
		printf("Payload at 0x%lx is not 4 KiB aligned\n", addr);
		return -EINVAL;
	}

	if (!memcmp(p + 0x38, "ARM\x64", 4))
		printf("arm64 Image header found\n");
	else
		printf("No arm64 Image header, jumping anyway\n");

	*entry = addr;

	return 0;
}

void a51_usb_quiesce(void)
{
	struct udevice *dev;
	struct uclass *uc;

	/* The USB console goes first, then the controller (no DMA left) */
	a51_usb_console_off();
	uclass_id_foreach_dev(UCLASS_USB_GADGET_GENERIC, dev, uc)
		device_remove(dev, DM_REMOVE_NORMAL);
}

static void __noreturn a51_chain_jump(ulong entry)
{
	void (*payload)(ulong, ulong, ulong, ulong) = (void *)entry;
	ulong x0 = get_prev_bl_fdt_addr();

	a51_usb_quiesce();

	printf("Jumping to 0x%lx (x0 = 0x%lx, as S-Boot passed it)\n\n",
	       entry, x0);
	a51_sync_video();
	mdelay(100);

	cleanup_before_linux();
	payload(x0, 0, 0, 0);

	for (;;)
		;
}

static int a51_usb_fastboot(bool ufs)
{
	bool had_console = a51_usbacm_active();
	ulong entry;
	int ret;

	/* UFS first, while the USB console (if on) still shows progress */
	if (ufs && a51_ufs_start()) {
		printf("  UFS is not available: fastboot stays RAM only\n");
		ufs = false;
	}

	if (had_console) {
		printf("Leaving the USB console for fastboot...\n");
		a51_usb_console_off();
	}

	if (ufs) {
		printf("\n  FASTBOOT (RAM + flash to UFS, no write protection)\n");
		printf("  On the PC:  fastboot devices\n");
		printf("              fastboot getvar partition-size:<name>\n");
		printf("              fastboot flash <name> <file>\n");
		printf("              fastboot boot u-boot.bin\n");
	} else {
		printf("\n  FASTBOOT (RAM only, nothing is written to flash)\n");
		printf("  On the PC:  fastboot devices\n");
		printf("              fastboot boot u-boot.bin\n");
	}
	printf("  Press a key to leave fastboot.\n\n");
	a51_sync_video();
	a51_flush_keys();

	a51_chain_pending = 0;
	a51_in_fastboot = true;
	ret = run_command("fastboot usb 0", 0);
	a51_in_fastboot = false;

	if (a51_chain_pending) {
		ulong addr = a51_chain_pending;

		a51_chain_pending = 0;
		if (a51_linux_bootimg(addr))
			a51_linux_boot_bootimg(addr);
		else if (!a51_chain_prepare(addr, &entry))
			a51_chain_jump(entry);
		printf("Not booting the downloaded image\n");
	}

	printf("  Left fastboot\n");
	a51_flush_keys();
	a51_sync_video();

	if (had_console)
		a51_usb_console_on(15, false);

	return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

static int a51_usb_ums(void)
{
	bool had_console = a51_usbacm_active();
	char lus[64], cmd[96];
	int ret;

	/* Start UFS while the USB console (if on) still shows progress */
	ret = a51_ufs_lu_list(lus, sizeof(lus));
	if (ret) {
		printf("  UFS is not available (%d)\n", ret);
		a51_sync_video();
		return CMD_RET_FAILURE;
	}

	if (had_console) {
		printf("Leaving the USB console for USB mass storage...\n");
		a51_usb_console_off();
	}

	printf("\n  USB MASS STORAGE: every UFS logical unit (%s)\n", lus);
	printf("  is now a disk on the PC, writable, with no protection.\n");
	printf("  USB ID 0525:a4a5. Linux: lsblk. Windows: Disk Management\n");
	printf("  (no drive letters: the partitions are not FAT/NTFS).\n");
	printf("  Eject the disks on the PC, then press a key.\n\n");
	a51_sync_video();
	a51_flush_keys();

	snprintf(cmd, sizeof(cmd), "ums 0 scsi %s", lus);
	ret = run_command(cmd, 0);

	printf("  Left USB mass storage\n");
	a51_flush_keys();
	a51_sync_video();

	if (had_console)
		a51_usb_console_on(15, false);

	return ret ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
}

static int do_a51usb(struct cmd_tbl *cmdtp, int flag, int argc,
		     char *const argv[])
{
	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "console") || !strcmp(argv[1], "boot")) {
		ulong secs = argc > 2 ? dectoul(argv[2], NULL) : 30;

		return a51_usb_console_on(secs, !strcmp(argv[1], "boot"));
	}

	if (!strcmp(argv[1], "off")) {
		a51_usb_console_off();
		printf("USB console is off\n");
		return CMD_RET_SUCCESS;
	}

	if (!strcmp(argv[1], "fastboot"))
		return a51_usb_fastboot(argc > 2 && !strcmp(argv[2], "ufs"));

	if (!strcmp(argv[1], "ums"))
		return a51_usb_ums();

	if (!strcmp(argv[1], "status")) {
		a51_usb_print_clocks();
		if (a51_udc_if_active())
			a51_usb_print_controller();
		else
			printf("  controller is off\n");
		printf("  console: %s\n", a51_usbacm_active() ? "USB + screen" :
		       "screen only");
		a51_sync_video();
		return CMD_RET_SUCCESS;
	}

	return CMD_RET_USAGE;
}

U_BOOT_CMD(a51usb, 3, 0, do_a51usb,
	   "USB serial console and fastboot on the A51",
	   "console [secs] - start the USB serial console, waiting up to secs\n"
	   "                 (default 30) for a PC; any key skips\n"
	   "a51usb boot [secs]    - the same, but not if a volume key is held\n"
	   "a51usb off            - back to the screen-only console\n"
	   "a51usb fastboot       - fastboot over USB, RAM only\n"
	   "a51usb fastboot ufs   - fastboot with flash/erase to UFS partitions\n"
	   "a51usb ums            - every UFS logical unit as a USB disk\n"
	   "a51usb status         - USB clock, PHY and controller registers");

static int do_a51chain(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	ulong addr, entry;

	if (argc == 2 && !strcmp(argv[1], "-d")) {
		/* From fastboot's "boot": run once fastboot has let go */
		if (!a51_in_fastboot) {
			printf("Start fastboot with \"a51usb fastboot\" to boot\n"
			       "from it; the image is at 0x%lx\n",
			       (ulong)fastboot_buf_addr);
			return CMD_RET_FAILURE;
		}
		a51_chain_pending = (ulong)fastboot_buf_addr;
		printf("Downloaded image will start once fastboot exits\n");
		return CMD_RET_SUCCESS;
	}

	if (argc != 2)
		return CMD_RET_USAGE;

	addr = hextoul(argv[1], NULL);
	if (a51_linux_bootimg(addr)) {
		a51_linux_boot_bootimg(addr);
		return CMD_RET_FAILURE;
	}
	if (a51_chain_prepare(addr, &entry))
		return CMD_RET_FAILURE;

	a51_chain_jump(entry);
}

U_BOOT_CMD(a51chain, 2, 0, do_a51chain,
	   "start a U-Boot (or other payload) loaded in RAM",
	   "addr - start the payload at addr; an Android boot image there\n"
	   "       is unpacked first. x0 is what S-Boot passed. A boot image\n"
	   "       holding Linux is booted with booti instead.\n"
	   "a51chain -d   - (fastboot) start the downloaded image after fastboot");

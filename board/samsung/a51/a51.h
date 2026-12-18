/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Galaxy A51 board helpers shared between the board files
 */

#ifndef __BOARD_SAMSUNG_A51_H
#define __BOARD_SAMSUNG_A51_H

#include <linux/types.h>

/* Push what the console drew so far to the panel */
void a51_sync_video(void);

/* One-line USB state for the boot screen */
void a51_usb_print_boot_status(void);

/* Start internal UFS once (a51-ufs.c); 0 when its logical units are ready */
int a51_ufs_start(void);

/* Comma separated SCSI device numbers of every UFS logical unit */
int a51_ufs_lu_list(char *buf, size_t len);

/* Drop the USB console and stop the gadget controller (a51-usb.c) */
void a51_usb_quiesce(void);

/* Record S-Boot's reserved memory from the DT it passed (a51-linux.c) */
void a51_linux_capture(const void *sboot_fdt);

/* True if the Android boot image at addr holds Linux, not a U-Boot */
bool a51_linux_bootimg(ulong addr);

/* Boot the Linux boot image at addr with booti; returns only on failure */
int a51_linux_boot_bootimg(ulong addr);

#endif /* __BOARD_SAMSUNG_A51_H */

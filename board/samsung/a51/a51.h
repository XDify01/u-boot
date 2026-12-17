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

#endif /* __BOARD_SAMSUNG_A51_H */

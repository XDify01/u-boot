/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Galaxy A51 board helpers shared between the board files
 */

#ifndef __BOARD_SAMSUNG_A51_H
#define __BOARD_SAMSUNG_A51_H

/* Push what the console drew so far to the panel */
void a51_sync_video(void);

/* One-line USB state for the boot screen */
void a51_usb_print_boot_status(void);

#endif /* __BOARD_SAMSUNG_A51_H */

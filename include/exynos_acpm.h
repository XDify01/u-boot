/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Samsung Exynos ACPM (APM firmware) IPC, as used on Exynos 9610/9611
 */

#ifndef __EXYNOS_ACPM_H
#define __EXYNOS_ACPM_H

#include <linux/bitops.h>
#include <linux/types.h>

struct udevice;

/* Words in one ACPM command */
#define ACPM_CMD_WORDS		4

/* Command word 0 */
#define ACPM_PROTOCOL_STOP	BIT(22)

/* PMIC (MFD) commands, word 0 = type << 8 | reg, word 1 = function */
#define ACPM_MFD_READ		0
#define ACPM_MFD_WRITE		1
#define ACPM_MFD_UPDATE		2

/**
 * exynos_acpm_get() - find and probe the ACPM device
 * @devp:	where to put the device
 * Return: 0 if ACPM's shared memory looks sane, -ve on error
 */
int exynos_acpm_get(struct udevice **devp);

/**
 * exynos_acpm_xfer() - send one command and wait for its answer
 * @dev:	ACPM device
 * @chan:	AP channel index (acpm-ipc-channel in the vendor device tree)
 * @cmd:	four command words, replaced by the answer
 * @response:	wait for the answer
 * Return: 0 on success, -ETIMEDOUT if the firmware did not answer
 */
int exynos_acpm_xfer(struct udevice *dev, unsigned int chan,
		     u32 cmd[ACPM_CMD_WORDS], bool response);

/**
 * exynos_acpm_pmic_rw() - read, write or update a PMIC register via APM
 * @dev:	ACPM device
 * @chan:	the PMIC's AP channel
 * @func:	ACPM_MFD_READ, ACPM_MFD_WRITE or ACPM_MFD_UPDATE
 * @addr:	register block (type) << 8 | register
 * @val:	value to write; on read, the value read
 * @mask:	bits to change for ACPM_MFD_UPDATE
 * Return: 0 on success, -EIO if the PMIC bus failed, -ve on IPC error
 */
int exynos_acpm_pmic_rw(struct udevice *dev, unsigned int chan,
			unsigned int func, uint addr, u8 *val, u8 mask);

/**
 * exynos_acpm_stop() - ask the APM firmware to stop (park in WFI)
 *
 * The stock kernel does this right before it resets or powers off the
 * SoC, so the APM is not in the middle of a PMIC transfer. After it the
 * PMIC can no longer be reached.
 * Return: 0 on success, -ve on error
 */
int exynos_acpm_stop(struct udevice *dev);

/* Print the shared memory layout and the AP channels */
void exynos_acpm_print_info(struct udevice *dev);

#endif /* __EXYNOS_ACPM_H */

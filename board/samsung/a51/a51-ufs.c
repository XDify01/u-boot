// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung Galaxy A51: internal UFS storage
 *
 * Starts the UFS host (drivers/ufs/ufs-exynos9610.c), scans its logical
 * units as SCSI disks and lists what is on them. Each logical unit (LU)
 * shows up as one "scsi" block device with its own partition table; LU 0
 * holds the main GPT with boot, recovery, super, userdata and the rest.
 *
 * Nothing here is write protected: fastboot flash and USB mass storage
 * can write every logical unit, the bootloader ones included.
 */

#include <blk.h>
#include <command.h>
#include <dm.h>
#include <env.h>
#include <part.h>
#include <scsi.h>
#include <stdio.h>
#include <ufs.h>
#include <linux/sizes.h>

#include "a51.h"

#define A51_UFS_MAX_LUS		16

static bool a51_ufs_up;

static void a51_ufs_print_size(u64 bytes)
{
	if (bytes >= SZ_1G)
		printf("%llu.%llu GiB", bytes / SZ_1G,
		       (bytes % SZ_1G) * 10 / SZ_1G);
	else if (bytes >= SZ_1M)
		printf("%llu MiB", bytes / SZ_1M);
	else
		printf("%llu KiB", bytes / SZ_1K);
}

static struct blk_desc *a51_ufs_lu(int i)
{
	return blk_get_dev("scsi", i);
}

static int a51_ufs_count_parts(struct blk_desc *desc)
{
	struct disk_partition info;
	int p, n = 0;

	for (p = 1; p <= 128; p++)
		if (!part_get_info(desc, p, &info))
			n++;

	return n;
}

static const char *a51_ufs_part_type(struct blk_desc *desc)
{
	switch (desc->part_type) {
	case PART_TYPE_EFI:
		return "GPT";
	case PART_TYPE_DOS:
		return "MBR";
	case PART_TYPE_UNKNOWN:
		return "no partition table";
	default:
		return "other";
	}
}

static void a51_ufs_summary(void)
{
	struct blk_desc *desc;
	int i, found = 0;

	for (i = 0; i < A51_UFS_MAX_LUS; i++) {
		desc = a51_ufs_lu(i);
		if (!desc)
			continue;
		if (!found)
			printf("  UFS device: %s %s (rev %s)\n", desc->vendor,
			       desc->product, desc->revision);
		printf("  scsi %d = LU %d: ", i, desc->lun);
		a51_ufs_print_size((u64)desc->lba * desc->blksz);
		printf(", %lu B blocks, %s", desc->blksz,
		       a51_ufs_part_type(desc));
		if (desc->part_type != PART_TYPE_UNKNOWN)
			printf(", %d partitions", a51_ufs_count_parts(desc));
		printf("\n");
		found++;
	}

	if (!found)
		printf("  UFS is up but no logical unit was found\n");
}

static int a51_ufs_probe_once(void)
{
	int ret;

	ret = ufs_probe_dev(0);
	if (ret)
		return ret;

	printf("  Scanning logical units...\n");
	a51_sync_video();

	return scsi_scan(false);
}

int a51_ufs_start(void)
{
	int ret;

	if (a51_ufs_up)
		return 0;

	printf("\n  UFS: starting (progress also on the USB console)\n");
	a51_sync_video();

	ret = a51_ufs_probe_once();
	if (ret && env_get_ulong("ufs_gear", 10, 3)) {
		/* Retry without the switch to high speed */
		printf("  UFS: failed (%d), retrying in PWM-G1 (ufs_gear=0)\n",
		       ret);
		a51_sync_video();
		env_set("ufs_gear", "0");
		ret = a51_ufs_probe_once();
	}

	if (ret) {
		printf("  UFS: not available (%d)\n", ret);
		a51_sync_video();
		return ret;
	}

	a51_ufs_up = true;
	a51_ufs_summary();
	a51_sync_video();

	return 0;
}

static void a51_ufs_list_lu(int i, struct blk_desc *desc)
{
	struct disk_partition info;
	int p, shown = 0;

	printf("\n  scsi %d = LU %d, ", i, desc->lun);
	a51_ufs_print_size((u64)desc->lba * desc->blksz);
	printf(", %s\n", a51_ufs_part_type(desc));

	for (p = 1; p <= 128; p++) {
		if (part_get_info(desc, p, &info))
			continue;
		printf("  %3d %-20s ", p, (const char *)info.name);
		a51_ufs_print_size((u64)info.size * info.blksz);
		printf("  @ block 0x%llx\n", (unsigned long long)info.start);
		shown++;
		/* Keep the screen in step on long tables */
		if (!(shown % 16))
			a51_sync_video();
	}
}

static int a51_ufs_list(int only)
{
	struct blk_desc *desc;
	int i;

	if (a51_ufs_start())
		return CMD_RET_FAILURE;

	for (i = 0; i < A51_UFS_MAX_LUS; i++) {
		if (only >= 0 && i != only)
			continue;
		desc = a51_ufs_lu(i);
		if (desc)
			a51_ufs_list_lu(i, desc);
	}
	printf("\n  fastboot flash <name> writes the partition of that name,\n"
	       "  whichever logical unit it is on.\n");
	a51_sync_video();

	return CMD_RET_SUCCESS;
}

/* "0,1,2" for every logical unit, for ums */
int a51_ufs_lu_list(char *buf, size_t len)
{
	size_t used = 0;
	int i, n = 0;

	if (a51_ufs_start())
		return -ENODEV;

	buf[0] = '\0';
	for (i = 0; i < A51_UFS_MAX_LUS; i++) {
		if (!a51_ufs_lu(i))
			continue;
		used += snprintf(buf + used, len - used, "%s%d", n ? "," : "",
				 i);
		if (used >= len)
			return -ENOSPC;
		n++;
	}

	return n ? 0 : -ENODEV;
}

static int do_a51ufs(struct cmd_tbl *cmdtp, int flag, int argc,
		     char *const argv[])
{
	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "init")) {
		if (a51_ufs_up) {
			a51_ufs_summary();
			a51_sync_video();
			return CMD_RET_SUCCESS;
		}
		return a51_ufs_start() ? CMD_RET_FAILURE : CMD_RET_SUCCESS;
	}

	if (!strcmp(argv[1], "parts"))
		return a51_ufs_list(argc > 2 ? dectoul(argv[2], NULL) : -1);

	return CMD_RET_USAGE;
}

U_BOOT_CMD(a51ufs, 3, 0, do_a51ufs,
	   "internal UFS storage on the A51",
	   "init        - start UFS and show its logical units\n"
	   "a51ufs parts [n] - list the partitions (of scsi device n only)\n"
	   "env: ufs_gear=0..3 (HS gear, 0 = stay in PWM-G1), ufs_fmp=0|1");

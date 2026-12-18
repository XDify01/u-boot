// SPDX-License-Identifier: GPL-2.0+
/*
 * Booting Linux with booti on the Samsung Galaxy A51 (SM-A515F)
 *
 * U-Boot runs at EL1 here (S-Boot hands over at EL1, the hypervisor keeps
 * EL2), so Linux is entered at EL1 as well, the same way uniLoader does.
 *
 * What this file adds on top of the generic booti path:
 *
 *  - The reserved-memory regions S-Boot describes in the device tree it
 *    passes in x0 are recorded at start-up, before anything can reuse
 *    that memory, and are carried into the Linux device tree as no-map
 *    regions, as env linux_sboot_rsv selects: 0 none (the default, the
 *    same memory map uniLoader gives), 1 all, or a list of region names
 *    ("modem_if gnss_if" carries only those, "-modem_if" all but that).
 *  - The panel's simple-framebuffer is kept: a Linux device tree without
 *    one gets a /chosen/framebuffer node built from U-Boot's own.
 *  - U-Boot's own device tree is refused for Linux, since it has no CPUs
 *    or interrupt controller and the kernel would hang without a word.
 *  - "a51linux" boots an Android boot image holding Linux (header v0-v2,
 *    DTB in the dtb or second section) from RAM or from a UFS partition,
 *    or falls back to standard boot (extlinux.conf, EFI) on UFS.
 *
 * The memory banks themselves are fixed up by the generic code from
 * U-Boot's own bank list (ARCH_FIXUP_FDT_MEMORY).
 */

#include <blk.h>
#include <bootm.h>
#include <command.h>
#include <console.h>
#include <cyclic.h>
#include <env.h>
#include <fdt_support.h>
#include <fdtdec.h>
#include <image.h>
#include <part.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <vsprintf.h>
#include <asm/global_data.h>
#include <asm/unaligned.h>
#include <linux/delay.h>
#include <linux/kernel.h>
#include <linux/libfdt.h>
#include <linux/sizes.h>

#include "a51.h"

DECLARE_GLOBAL_DATA_PTR;

/* Root property that marks U-Boot's own device tree (see the board DTS) */
#define A51_OWN_DT_PROP		"u-boot,a51-own-dt"

/* Default load addresses; the env values (kernel_addr_r, ...) win */
#define A51_KERNEL_ADDR		0xa0000000UL
#define A51_KERNEL_MAX		SZ_256M
#define A51_RAMDISK_ADDR	0xb0000000UL
#define A51_RAMDISK_MAX		0x0ab00000UL	/* to the end of bank 0 */
#define A51_FDT_ADDR		0x8f000000UL
#define A51_FDT_MAX		SZ_16M

/* Boot images are staged in the fastboot buffer */
#define A51_STAGE_ADDR		((ulong)CONFIG_FASTBOOT_BUF_ADDR)
#define A51_STAGE_MAX		((ulong)CONFIG_FASTBOOT_BUF_SIZE)

#define A51_UFS_MAX_LUS		16

/* Android boot image header, versions 0 to 2 (all little endian) */
#define ABI_KERNEL_SIZE		8
#define ABI_RAMDISK_SIZE	16
#define ABI_SECOND_SIZE		24
#define ABI_PAGE_SIZE		36
#define ABI_VERSION		40
#define ABI_CMDLINE		64
#define ABI_CMDLINE_LEN		512
#define ABI_EXTRA_CMDLINE	608
#define ABI_EXTRA_CMDLINE_LEN	1024
#define ABI_DTBO_SIZE		1632	/* v1 and later */
#define ABI_DTB_SIZE		1648	/* v2 */

struct a51_bootimg {
	u32 version;
	u32 page;
	ulong kernel_off, kernel_size;
	ulong ramdisk_off, ramdisk_size;
	ulong second_off, second_size;
	ulong dtb_off, dtb_size;
	ulong total;
};

/* Reserved memory as S-Boot described it */
#define A51_RSV_MAX		48

struct a51_rsv {
	u64 base;
	u64 size;
	bool memreserve;	/* a /memreserve/ entry, not a node */
	char name[32];
};

static struct a51_rsv a51_rsv[A51_RSV_MAX];
static int a51_rsv_count;
static bool a51_rsv_full;

static bool a51_overlap(u64 a, u64 alen, u64 b, u64 blen)
{
	return a < b + blen && b < a + alen;
}

static void a51_rsv_add(const char *name, u64 base, u64 size, bool memrsv)
{
	struct a51_rsv *r;
	int len;

	if (!size)
		return;
	if (a51_rsv_count >= A51_RSV_MAX) {
		a51_rsv_full = true;
		return;
	}

	r = &a51_rsv[a51_rsv_count++];
	r->base = base;
	r->size = size;
	r->memreserve = memrsv;
	/* The node name without its unit address */
	len = strcspn(name, "@");
	if (len >= sizeof(r->name))
		len = sizeof(r->name) - 1;
	memcpy(r->name, name, len);
	r->name[len] = '\0';
}

/* Record every static region of a reserved-memory node and its children */
static void a51_rsv_scan(const void *fdt, int parent, int node, int depth)
{
	const char *name = fdt_get_name(fdt, node, NULL);
	int ac = fdt_address_cells(fdt, parent);
	int sc = fdt_size_cells(fdt, parent);
	const fdt32_t *reg;
	int len, sub;

	if (!fdtdec_get_is_enabled(fdt, node))
		return;

	reg = fdt_getprop(fdt, node, "reg", &len);
	if (reg && ac >= 1 && ac <= 2 && sc >= 1 && sc <= 2) {
		int n = len / (int)(sizeof(*reg) * (ac + sc));

		for (; n > 0; n--, reg += ac + sc)
			a51_rsv_add(name ? name : "region",
				    fdt_read_number(reg, ac),
				    fdt_read_number(reg + ac, sc), false);
	}

	/* debug_snapshot keeps its logs one level down */
	if (depth < 2) {
		fdt_for_each_subnode(sub, fdt, node)
			a51_rsv_scan(fdt, node, sub, depth + 1);
	}
}

static void a51_rsv_capture(const void *fdt)
{
	int i, n, rsv, node;
	u64 base, size;

	a51_rsv_count = 0;
	a51_rsv_full = false;

	n = fdt_num_mem_rsv(fdt);
	for (i = 0; i < n; i++) {
		if (!fdt_get_mem_rsv(fdt, i, &base, &size))
			a51_rsv_add("memreserve", base, size, true);
	}

	rsv = fdt_path_offset(fdt, "/reserved-memory");
	if (rsv < 0)
		return;

	fdt_for_each_subnode(node, fdt, rsv)
		a51_rsv_scan(fdt, rsv, node, 1);
}

/* Called once from board_late_init() with the device tree S-Boot passed */
void a51_linux_capture(const void *sboot_fdt)
{
	a51_rsv_capture(sboot_fdt);
	printf("  S-Boot reserved memory: %d region%s recorded for Linux%s\n",
	       a51_rsv_count, a51_rsv_count == 1 ? "" : "s",
	       a51_rsv_full ? " (list full)" : "");
}

/* Is [base, base + size) part of the RAM U-Boot hands to Linux? */
static bool a51_in_linux_ram(struct bd_info *bd, u64 base, u64 size)
{
	int i;

	for (i = 0; i < CONFIG_NR_DRAM_BANKS; i++) {
		if (gd->dram[i].size &&
		    a51_overlap(base, size, gd->dram[i].start,
				gd->dram[i].size))
			return true;
	}

	return false;
}

/* Does the Linux device tree already keep [base, base + size) away? */
static bool a51_fdt_reserved(const void *blob, u64 base, u64 size)
{
	int i, n, rsv, node, ac, sc;
	u64 b, s;

	n = fdt_num_mem_rsv(blob);
	for (i = 0; i < n; i++) {
		if (!fdt_get_mem_rsv(blob, i, &b, &s) &&
		    a51_overlap(base, size, b, s))
			return true;
	}

	rsv = fdt_path_offset(blob, "/reserved-memory");
	if (rsv < 0)
		return false;

	ac = fdt_address_cells(blob, rsv);
	sc = fdt_size_cells(blob, rsv);
	if (ac < 1 || ac > 2 || sc < 1 || sc > 2)
		return false;

	fdt_for_each_subnode(node, blob, rsv) {
		const fdt32_t *reg;
		int len, cnt;

		if (!fdtdec_get_is_enabled(blob, node))
			continue;
		reg = fdt_getprop(blob, node, "reg", &len);
		if (!reg)
			continue;
		cnt = len / (int)(sizeof(*reg) * (ac + sc));
		for (; cnt > 0; cnt--, reg += ac + sc) {
			b = fdt_read_number(reg, ac);
			s = fdt_read_number(reg + ac, sc);
			if (a51_overlap(base, size, b, s))
				return true;
		}
	}

	return false;
}

static int a51_add_nomap(void *blob, const char *name, u64 base, u64 size)
{
	struct fdt_memory mem = {
		.start = base,
		.end = base + size - 1,
	};

	return fdtdec_add_reserved_memory(blob, name, &mem, NULL, 0, NULL,
					  FDTDEC_RESERVED_MEMORY_NO_MAP);
}

/* Would reserving [base, base + size) take away the kernel or initramfs? */
static const char *a51_hits_payload(u64 base, u64 size)
{
	if (images.os.end > images.os.start &&
	    a51_overlap(base, size, images.os.start,
			images.os.end - images.os.start))
		return "kernel";
	if (images.initrd_end > images.initrd_start &&
	    a51_overlap(base, size, images.initrd_start,
			images.initrd_end - images.initrd_start))
		return "initramfs";

	return NULL;
}

/* Is @name in @list: 1 as a plain entry, -1 as "-name", 0 not at all */
static int a51_rsv_listed(const char *list, const char *name)
{
	size_t nlen = strlen(name);
	const char *p = list;
	int found = 0;	/* 1 listed, -1 listed with '-' */

	while (*p) {
		bool minus = false;
		size_t len;

		p += strspn(p, " ,");
		if (*p == '-') {
			minus = true;
			p++;
		}
		len = strcspn(p, " ,");
		if (len && len == nlen && !strncmp(p, name, len))
			found = minus ? -1 : 1;
		p += len;
	}

	return found;
}

/* Does the list hold any name without a '-'? */
static bool a51_rsv_list_has_plus(const char *list)
{
	const char *p = list;

	while (*p) {
		size_t len;

		p += strspn(p, " ,");
		len = strcspn(p, " ,");
		if (len && *p != '-')
			return true;
		p += len;
	}

	return false;
}

/*
 * linux_sboot_rsv: unset or "0" carries nothing, "1" everything, anything
 * else is a list of region names: plain names are carried, "-name" are
 * not, and a list made only of "-name" entries starts from everything.
 */
static bool a51_rsv_wanted(const char *name)
{
	const char *list = env_get("linux_sboot_rsv");
	int listed;

	if (!list || !*list || !strcmp(list, "0") || !strcmp(list, "n") ||
	    !strcmp(list, "no"))
		return false;
	if (!strcmp(list, "1") || !strcmp(list, "y") || !strcmp(list, "yes"))
		return true;

	listed = a51_rsv_listed(list, name);
	if (listed)
		return listed > 0;

	return !a51_rsv_list_has_plus(list);
}

static void a51_fixup_sboot_rsv(void *blob, struct bd_info *bd)
{
	int i, added = 0, kept = 0, outside = 0, skipped = 0;
	const char *hit;
	char name[48];
	int ret;

	for (i = 0; i < a51_rsv_count; i++) {
		struct a51_rsv *r = &a51_rsv[i];

		if (!a51_rsv_wanted(r->name)) {
			skipped++;
			continue;
		}
		if (!a51_in_linux_ram(bd, r->base, r->size)) {
			outside++;
			continue;
		}
		if (a51_fdt_reserved(blob, r->base, r->size)) {
			kept++;
			continue;
		}
		hit = a51_hits_payload(r->base, r->size);
		if (hit) {
			printf("   S-Boot %s 0x%llx+0x%llx overlaps the %s: not reserved,\n"
			       "   move kernel_addr_r / ramdisk_addr_r away from it\n",
			       r->name, (unsigned long long)r->base,
			       (unsigned long long)r->size, hit);
			continue;
		}

		if (r->memreserve) {
			ret = fdt_add_mem_rsv(blob, r->base, r->size);
		} else {
			snprintf(name, sizeof(name), "sboot-%s", r->name);
			ret = a51_add_nomap(blob, name, r->base, r->size);
		}
		if (ret) {
			printf("   S-Boot %s 0x%llx+0x%llx not added: %s\n",
			       r->name, (unsigned long long)r->base,
			       (unsigned long long)r->size, fdt_strerror(ret));
			continue;
		}
		added++;
	}

	if (!added && !kept && !outside) {
		printf("   S-Boot reserved memory: not carried (linux_sboot_rsv=%s)\n",
		       env_get("linux_sboot_rsv") ?: "0");
		return;
	}
	printf("   S-Boot reserved memory: %d added, %d already in the DT, %d outside RAM, %d left out\n",
	       added, kept, outside, skipped);
}

/* Cells a child of @node uses, the way Linux reads them (parents upward) */
static int a51_cells(const void *blob, int node, const char *prop, int def)
{
	const fdt32_t *val;

	while (node >= 0) {
		val = fdt_getprop(blob, node, prop, NULL);
		if (val)
			return fdt32_to_cpu(*val);
		if (!node)
			break;
		node = fdt_parent_offset(blob, node);
	}

	return def;
}

static int a51_fixup_simplefb(void *blob)
{
	const void *own = gd->fdt_blob;
	fdt32_t cells[4], *p = cells;
	int src, node, chosen, ac, sc, ret;
	const char *status;
	fdt_addr_t base;
	fdt_size_t size;
	char name[32];

	node = fdt_node_offset_by_compatible(blob, -1, "simple-framebuffer");
	if (node >= 0) {
		status = fdt_getprop(blob, node, "status", NULL);
		if (status && strcmp(status, "okay") && strcmp(status, "ok")) {
			fdt_setprop_string(blob, node, "status", "okay");
			printf("   simplefb: %s enabled\n",
			       fdt_get_name(blob, node, NULL));
		} else {
			printf("   simplefb: %s kept\n",
			       fdt_get_name(blob, node, NULL));
		}
		return 0;
	}

	/* None in the Linux DT: describe the panel from U-Boot's own */
	src = fdt_node_offset_by_compatible(own, -1, "simple-framebuffer");
	if (src < 0)
		return 0;
	base = fdtdec_get_addr_size_auto_parent(own, fdt_parent_offset(own, src),
						src, "reg", 0, &size, false);
	if (base == FDT_ADDR_T_NONE || !size)
		return 0;

	chosen = fdt_find_or_add_subnode(blob, 0, "chosen");
	if (chosen < 0)
		return chosen;
	ac = a51_cells(blob, chosen, "#address-cells", 2);
	sc = a51_cells(blob, chosen, "#size-cells", 1);
	if (ac < 1 || ac > 2 || sc < 1 || sc > 2)
		return -FDT_ERR_BADNCELLS;

	/* Linux only translates the address if /chosen maps 1:1 */
	ret = fdt_setprop_u32(blob, chosen, "#address-cells", ac);
	ret = ret ?: fdt_setprop_u32(blob, chosen, "#size-cells", sc);
	if (!ret && !fdt_getprop(blob, chosen, "ranges", NULL))
		ret = fdt_setprop_empty(blob, chosen, "ranges");
	if (ret)
		return ret;
	chosen = fdt_path_offset(blob, "/chosen");
	if (chosen < 0)
		return chosen;

	snprintf(name, sizeof(name), "framebuffer@%llx", (unsigned long long)base);
	node = fdt_add_subnode(blob, chosen, name);
	if (node < 0)
		return node;

	if (ac == 2)
		*p++ = cpu_to_fdt32(upper_32_bits(base));
	*p++ = cpu_to_fdt32(lower_32_bits(base));
	if (sc == 2)
		*p++ = cpu_to_fdt32(upper_32_bits(size));
	*p++ = cpu_to_fdt32(lower_32_bits(size));

	ret = fdt_setprop_string(blob, node, "compatible", "simple-framebuffer");
	ret = ret ?: fdt_setprop(blob, node, "reg", cells,
				 (p - cells) * sizeof(*cells));
	ret = ret ?: fdt_setprop_u32(blob, node, "width",
				     fdtdec_get_uint(own, src, "width", 0));
	ret = ret ?: fdt_setprop_u32(blob, node, "height",
				     fdtdec_get_uint(own, src, "height", 0));
	ret = ret ?: fdt_setprop_u32(blob, node, "stride",
				     fdtdec_get_uint(own, src, "stride", 0));
	ret = ret ?: fdt_setprop_string(blob, node, "format",
					fdt_getprop(own, src, "format", NULL) ?:
					"a8r8g8b8");
	ret = ret ?: fdt_setprop_string(blob, node, "status", "okay");
	if (ret)
		return ret;

	if (!a51_fdt_reserved(blob, base, size)) {
		ret = a51_add_nomap(blob, "framebuffer", base, size);
		if (ret)
			return ret;
	}

	printf("   simplefb: added /chosen/%s\n", name);

	return 0;
}

int ft_board_setup(void *blob, struct bd_info *bd)
{
	int ret;

	if (fdt_getprop(blob, 0, A51_OWN_DT_PROP, NULL)) {
		ulong start = get_timer(0);

		printf("\n   This is U-Boot's own device tree; it has no CPUs or\n"
		       "   interrupt controller, so Linux would hang. Give booti\n"
		       "   the Linux DTB (exynos9611-a51.dtb) instead.\n"
		       "   (booti resets the phone after this; any key goes on)\n\n");
		a51_sync_video();
		/* Leave time to read this before booti gives up and resets */
		while (get_timer(start) < 15000 && !tstc())
			mdelay(10);
		while (tstc())
			getchar();
		return -EINVAL;
	}

	printf("   A51 fixups:\n");
	ret = a51_fixup_simplefb(blob);
	if (ret) {
		printf("   simplefb fixup failed: %s\n", fdt_strerror(ret));
		return ret;
	}
	a51_fixup_sboot_rsv(blob, bd);

	return 0;
}

/* Stop USB and push the last lines to the panel before the jump */
void board_quiesce_devices(void)
{
	a51_sync_video();
	a51_usb_quiesce();
}

static int a51_bootimg_parse(const void *img, struct a51_bootimg *bi)
{
	const u8 *h = img;
	ulong off, dtbo = 0;

	if (memcmp(h, "ANDROID!", 8))
		return -ENOENT;

	memset(bi, 0, sizeof(*bi));
	bi->version = get_unaligned_le32(h + ABI_VERSION);
	if (bi->version > 2) {
		printf("Boot image header v%u carries no DTB; make it with\n"
		       "--header-version 2 --dtb exynos9611-a51.dtb\n",
		       bi->version);
		return -EINVAL;
	}

	bi->page = get_unaligned_le32(h + ABI_PAGE_SIZE);
	if (bi->page < 2048 || bi->page > SZ_64K ||
	    (bi->page & (bi->page - 1))) {
		printf("Boot image page size %u is not supported\n", bi->page);
		return -EINVAL;
	}

	bi->kernel_size = get_unaligned_le32(h + ABI_KERNEL_SIZE);
	bi->ramdisk_size = get_unaligned_le32(h + ABI_RAMDISK_SIZE);
	bi->second_size = get_unaligned_le32(h + ABI_SECOND_SIZE);
	if (bi->version >= 1)
		dtbo = get_unaligned_le32(h + ABI_DTBO_SIZE);
	if (bi->version == 2)
		bi->dtb_size = get_unaligned_le32(h + ABI_DTB_SIZE);

	off = bi->page;
	bi->kernel_off = off;
	off += ALIGN(bi->kernel_size, bi->page);
	bi->ramdisk_off = off;
	off += ALIGN(bi->ramdisk_size, bi->page);
	bi->second_off = off;
	off += ALIGN(bi->second_size, bi->page);
	off += ALIGN(dtbo, bi->page);
	bi->dtb_off = off;
	off += ALIGN(bi->dtb_size, bi->page);
	bi->total = off;

	if (!bi->kernel_size) {
		printf("Boot image has no kernel\n");
		return -EINVAL;
	}

	return 0;
}

/* Look for U-Boot's version string, which a Linux Image does not carry */
static bool a51_has_uboot_string(const u8 *p, ulong len)
{
	static const char tag[] = "U-Boot 20";
	ulong i;

	if (len < sizeof(tag))
		return false;
	len -= sizeof(tag) - 1;
	for (i = 0; i < len; i++) {
		if (p[i] == 'U' && !memcmp(p + i, tag, sizeof(tag) - 1))
			return true;
	}

	return false;
}

/* Does the boot image at @addr hold Linux (rather than a U-Boot to chain)? */
bool a51_linux_bootimg(ulong addr)
{
	struct a51_bootimg bi;
	const u8 *k;

	if (memcmp((void *)addr, "ANDROID!", 8) ||
	    get_unaligned_le32((u8 *)addr + ABI_VERSION) > 2)
		return false;
	if (a51_bootimg_parse((void *)addr, &bi))
		return false;
	if (bi.total > A51_STAGE_MAX)
		return false;

	/*
	 * Only the kernel section tells: the Odin images that carry U-Boot
	 * keep the stock dtb and ramdisk sections too.
	 */
	k = (const u8 *)addr + bi.kernel_off;
	/* gzip, lz4, lzma, lzo, zstd and bzip2 compressed Image */
	if (image_decomp_type(k, 2) > 0)
		return true;
	if (bi.kernel_size < 0x40 || memcmp(k + 0x38, "ARM\x64", 4))
		return false;
	/* Linux with the EFI stub starts with "MZ"; U-Boot does not */
	if (k[0] == 'M' && k[1] == 'Z')
		return true;

	return !a51_has_uboot_string(k, min(bi.kernel_size, (ulong)SZ_8M));
}

/* Boot the Linux boot image at @addr; only returns if that fails */
int a51_linux_boot_bootimg(ulong addr)
{
	ulong kaddr = env_get_hex("kernel_addr_r", A51_KERNEL_ADDR);
	ulong raddr = env_get_hex("ramdisk_addr_r", A51_RAMDISK_ADDR);
	ulong faddr = env_get_hex("fdt_addr_r", A51_FDT_ADDR);
	char cmdline[ABI_CMDLINE_LEN + ABI_EXTRA_CMDLINE_LEN + 1];
	const u8 *h = (const u8 *)addr;
	ulong dtb_off = 0, dtb_size = 0;
	struct a51_bootimg bi;
	char cmd[128];
	int ret, len;

	ret = a51_bootimg_parse(h, &bi);
	if (ret == -ENOENT)
		printf("No Android boot image at 0x%lx\n", addr);
	if (ret)
		return ret;

	if (bi.dtb_size) {
		dtb_off = bi.dtb_off;
		dtb_size = bi.dtb_size;
	} else if (bi.second_size >= sizeof(struct fdt_header) &&
		   fdt_magic(h + bi.second_off) == FDT_MAGIC) {
		dtb_off = bi.second_off;
		dtb_size = bi.second_size;
	}
	if (!dtb_size) {
		printf("The boot image has no Linux DTB. Make it with\n"
		       "  fastboot --header-version 2 --dtb exynos9611-a51.dtb boot Image\n");
		return -ENOENT;
	}
	if (fdt_check_header(h + dtb_off) ||
	    fdt_totalsize(h + dtb_off) > dtb_size) {
		printf("The DTB in the boot image is damaged\n");
		return -EINVAL;
	}
	dtb_size = fdt_totalsize(h + dtb_off);

	if (bi.kernel_size > A51_KERNEL_MAX || bi.ramdisk_size > A51_RAMDISK_MAX ||
	    dtb_size > A51_FDT_MAX - SZ_64K) {
		printf("Boot image parts too big (kernel %lu, ramdisk %lu, dtb %lu)\n",
		       bi.kernel_size, bi.ramdisk_size, dtb_size);
		return -E2BIG;
	}

	/* The staged image must not sit where its parts are copied to */
	if (a51_overlap(addr, bi.total, kaddr, bi.kernel_size) ||
	    (bi.ramdisk_size &&
	     a51_overlap(addr, bi.total, raddr, bi.ramdisk_size)) ||
	    a51_overlap(addr, bi.total, faddr, A51_FDT_MAX)) {
		printf("Boot image at 0x%lx overlaps kernel_addr_r, ramdisk_addr_r\n"
		       "or fdt_addr_r; load it at 0x%lx\n", addr, A51_STAGE_ADDR);
		return -EINVAL;
	}

	memmove((void *)faddr, h + dtb_off, dtb_size);
	if (bi.ramdisk_size)
		memmove((void *)raddr, h + bi.ramdisk_off, bi.ramdisk_size);
	memmove((void *)kaddr, h + bi.kernel_off, bi.kernel_size);

	/* booti needs the size when the Image is compressed */
	env_set_hex("kernel_comp_size", bi.kernel_size);

	/* The header's command line, if any, replaces the DT's bootargs */
	len = strnlen((const char *)h + ABI_CMDLINE, ABI_CMDLINE_LEN);
	memcpy(cmdline, h + ABI_CMDLINE, len);
	ret = strnlen((const char *)h + ABI_EXTRA_CMDLINE, ABI_EXTRA_CMDLINE_LEN);
	memcpy(cmdline + len, h + ABI_EXTRA_CMDLINE, ret);
	cmdline[len + ret] = '\0';
	env_set("bootargs", cmdline[0] ? cmdline : NULL);

	printf("Linux boot image v%u at 0x%lx:\n", bi.version, addr);
	printf("  kernel   %9lu bytes -> 0x%lx\n", bi.kernel_size, kaddr);
	if (bi.ramdisk_size)
		printf("  ramdisk  %9lu bytes -> 0x%lx\n", bi.ramdisk_size, raddr);
	else
		printf("  ramdisk  none (the kernel's built-in one is used)\n");
	printf("  dtb      %9lu bytes -> 0x%lx (from the %s section)\n",
	       dtb_size, faddr, bi.dtb_size ? "dtb" : "second");
	printf("  cmdline  %s\n", cmdline[0] ? cmdline : "(none, the DTB's bootargs)");
	a51_sync_video();

	if (bi.ramdisk_size)
		snprintf(cmd, sizeof(cmd), "booti 0x%lx 0x%lx:0x%lx 0x%lx", kaddr,
			 raddr, bi.ramdisk_size, faddr);
	else
		snprintf(cmd, sizeof(cmd), "booti 0x%lx - 0x%lx", kaddr, faddr);
	run_command(cmd, 0);

	printf("Linux did not start\n");
	a51_sync_video();

	return -EIO;
}

/* Read the boot image in partition @name (any UFS LU) into the stage area */
static int a51_linux_read_part(const char *name, ulong *addrp)
{
	struct blk_desc *desc = NULL;
	struct disk_partition info;
	struct a51_bootimg bi;
	ulong addr = A51_STAGE_ADDR;
	lbaint_t blocks;
	int i, ret;

	if (a51_ufs_start()) {
		printf("UFS is not available\n");
		return -ENODEV;
	}

	for (i = 0; i < A51_UFS_MAX_LUS; i++) {
		struct blk_desc *d = blk_get_dev("scsi", i);

		if (d && part_get_info_by_name(d, name, &info) >= 0) {
			desc = d;
			break;
		}
	}
	if (!desc) {
		printf("No UFS partition named \"%s\"\n", name);
		return -ENOENT;
	}

	blocks = DIV_ROUND_UP(SZ_4K, info.blksz);
	if (blk_dread(desc, info.start, blocks, (void *)addr) != blocks) {
		printf("Reading %s failed\n", name);
		return -EIO;
	}

	ret = a51_bootimg_parse((void *)addr, &bi);
	if (ret == -ENOENT)
		printf("Partition %s does not start with a boot image\n", name);
	if (ret)
		return ret;
	if (bi.total > A51_STAGE_MAX ||
	    bi.total > (ulong)info.size * info.blksz) {
		printf("Boot image in %s claims %lu bytes, too big\n", name,
		       bi.total);
		return -E2BIG;
	}

	blocks = DIV_ROUND_UP(bi.total, info.blksz);
	printf("Reading %lu bytes of %s (scsi %d) to 0x%lx\n", bi.total, name,
	       i, addr);
	if (blk_dread(desc, info.start, blocks, (void *)addr) != blocks) {
		printf("Reading %s failed\n", name);
		return -EIO;
	}

	*addrp = addr;

	return 0;
}

static int a51_linux_auto(void)
{
	const char *part = env_get("linux_part");
	ulong addr;

	if (part && *part) {
		if (!a51_linux_read_part(part, &addr))
			a51_linux_boot_bootimg(addr);
		return CMD_RET_FAILURE;
	}

	if (a51_ufs_start()) {
		printf("UFS is not available\n");
		return CMD_RET_FAILURE;
	}

	printf("Looking for extlinux.conf or EFI boot files on UFS...\n");
	a51_sync_video();
	run_command("bootflow scan -lb", 0);

	printf("\nNothing booted. Put /boot/extlinux/extlinux.conf (with an FDT\n"
	       "line) on an ext4 or FAT partition, set linux_part to a partition\n"
	       "holding a Linux boot image, or use \"fastboot boot\".\n");
	a51_sync_video();

	return CMD_RET_FAILURE;
}

static void a51_linux_info(void)
{
	struct bd_info *bd = gd->bd;
	int i;

	printf("S-Boot reserved memory (%d region%s%s):\n", a51_rsv_count,
	       a51_rsv_count == 1 ? "" : "s", a51_rsv_full ? ", list full" : "");
	for (i = 0; i < a51_rsv_count; i++) {
		struct a51_rsv *r = &a51_rsv[i];

		printf("  0x%09llx + 0x%08llx  %-20s %-11s %s\n",
		       (unsigned long long)r->base, (unsigned long long)r->size,
		       r->name,
		       !a51_in_linux_ram(bd, r->base, r->size) ? "outside RAM" :
		       r->memreserve ? "memreserve" : "no-map",
		       a51_rsv_wanted(r->name) ? "carried" : "-");
	}
	printf("linux_sboot_rsv: %s (0 none, 1 all, or names; \"-name\" leaves one out)\n",
	       env_get("linux_sboot_rsv") ?: "0");
	printf("Load addresses: kernel 0x%lx, ramdisk 0x%lx, fdt 0x%lx, stage 0x%lx\n",
	       env_get_hex("kernel_addr_r", A51_KERNEL_ADDR),
	       env_get_hex("ramdisk_addr_r", A51_RAMDISK_ADDR),
	       env_get_hex("fdt_addr_r", A51_FDT_ADDR), A51_STAGE_ADDR);
	printf("linux_part: %s\n", env_get("linux_part") ?: "(unset: standard boot)");
}

/*
 * Print a Linux ramoops zone (struct persistent_ram_buffer: signature,
 * start, size, then the text) as plain text. The kernel's A51 device tree
 * puts the console log at 0xf9d90000. Records in this area come back with
 * a few flipped bits after a reset, so the header is only shown, not
 * trusted: the text runs from the start of the data to the first long
 * stretch of erased (0xff) or empty bytes.
 */
static void a51_linux_log(ulong addr, ulong max)
{
	const u8 *p = (const u8 *)addr;
	ulong i, end, run = 0;
	int col = 0;

	printf("ramoops zone at 0x%lx: signature 0x%08x start 0x%x size 0x%x\n",
	       addr, get_unaligned_le32(p), get_unaligned_le32(p + 4),
	       get_unaligned_le32(p + 8));

	for (end = 12; end < max; end++) {
		if (p[end] == 0xff || p[end] == 0x00) {
			if (++run >= 64) {
				end -= run - 1;
				break;
			}
		} else {
			run = 0;
		}
	}

	for (i = 12; i < end; i++) {
		char c = p[i] & 0x7f;	/* most damage is in bit 7 */

		if (c == '\n') {
			putc('\n');
			col = 0;
			continue;
		}
		putc(c >= 0x20 && c < 0x7f ? c : '.');
		if (++col >= 160) {
			putc('\n');
			col = 0;
		}
		if (!(i & 0xfff))
			schedule();
	}
	printf("\n-- %lu bytes --\n", end > 12 ? end - 12 : 0);
	a51_sync_video();
}

static int do_a51linux(struct cmd_tbl *cmdtp, int flag, int argc,
		       char *const argv[])
{
	ulong addr;

	if (argc < 2)
		return CMD_RET_USAGE;

	if (!strcmp(argv[1], "auto"))
		return a51_linux_auto();

	if (!strcmp(argv[1], "ram")) {
		addr = argc > 2 ? hextoul(argv[2], NULL) : A51_STAGE_ADDR;
		a51_linux_boot_bootimg(addr);
		return CMD_RET_FAILURE;
	}

	if (!strcmp(argv[1], "part") && argc > 2) {
		if (!a51_linux_read_part(argv[2], &addr))
			a51_linux_boot_bootimg(addr);
		return CMD_RET_FAILURE;
	}

	if (!strcmp(argv[1], "log")) {
		addr = argc > 2 ? hextoul(argv[2], NULL) : 0xf9d90000;
		a51_linux_log(addr, argc > 3 ? hextoul(argv[3], NULL) : 0x80000);
		return CMD_RET_SUCCESS;
	}

	if (!strcmp(argv[1], "info")) {
		if (argc > 2) {
			addr = hextoul(argv[2], NULL);
			if (fdt_check_header((void *)addr)) {
				printf("No device tree at 0x%lx\n", addr);
				return CMD_RET_FAILURE;
			}
			a51_rsv_capture((void *)addr);
		}
		a51_linux_info();
		return CMD_RET_SUCCESS;
	}

	return CMD_RET_USAGE;
}

U_BOOT_CMD(a51linux, 4, 0, do_a51linux,
	   "boot Linux on the A51",
	   "auto          - boot the image in ${linux_part}, else extlinux/EFI\n"
	   "                found on UFS (standard boot)\n"
	   "a51linux ram [addr] - boot a Linux boot image (header v0-v2, DTB in\n"
	   "                the dtb or second section) loaded at addr\n"
	   "a51linux part <name> - the same, read from a UFS partition\n"
	   "a51linux info [fdt] - S-Boot reserved memory and load addresses\n"
	   "                (fdt: read the list from that device tree instead)\n"
	   "a51linux log [addr [len]] - the last Linux console log kept in\n"
	   "                ramoops (default 0xf9d90000, 0x80000 bytes)");

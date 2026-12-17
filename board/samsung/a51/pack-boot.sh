#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0
#
# Pack u-boot.bin into a flashable Galaxy A51 boot image, the same way the
# A51 builder packs uniLoader (scripts/build-boot.sh): the binary replaces
# the kernel of a cleaned stock boot image (header v2) using
# galaxy-a51-mainline/tools/repack_bootimg.py. Header, ramdisk and dtb of
# the template are kept byte for byte.
#
# Usage: pack-boot.sh <builder root> <u-boot.bin> <output dir>
#   <builder root>  checkout of archlinuxarm-a515f-exynos9611 holding
#                   firmware/boot-clean.img and galaxy-a51-mainline/
#
# Writes <output dir>/u-boot-a51.img and <output dir>/u-boot-a51.tar (Odin,
# BOOT slot: the tar holds a single boot.img).
set -Eeuo pipefail

die() { printf 'ERROR: %s\n' "$*" >&2; exit 1; }

[[ $# -eq 3 ]] || die "usage: $0 <builder root> <u-boot.bin> <output dir>"
root=$1 bin=$2 out=$3
template=$root/firmware/boot-clean.img
repack=$root/galaxy-a51-mainline/tools/repack_bootimg.py

[[ -s $template ]] || die "missing $template (see the builder README)"
[[ -f $repack ]] || die "missing $repack"
[[ -s $bin ]] || die "missing $bin"
# u-boot.bin starts with an arm64 Image header ("ARMd" at offset 0x38).
[[ $(od -An -c -j 56 -N 4 "$bin" | tr -d ' ') == ARMd ]] ||
	die "$bin has no arm64 Image header; build with a51_defconfig"

mkdir -p "$out"
img=$out/u-boot-a51.img
python3 "$repack" "$template" "$bin" "$img.tmp"

# BOOT partition capacity, as in the builder.
max=$((15104 * 4096))
size=$(stat -c %s "$img.tmp")
(( size <= max )) || die "image is $size bytes, BOOT holds $max"
mv "$img.tmp" "$img"

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cp "$img" "$tmp/boot.img"
tar --format=ustar -C "$tmp" -cf "$out/u-boot-a51.tar" boot.img
sha256sum "$img" "$out/u-boot-a51.tar"

#!/bin/bash
# Build drivers/gpu/mi8_a630_fw.h: the four A630 images pulled off the phone, then the GMU patch
# table on top of the first of them. The header is in .gitignore -- it is Qualcomm's firmware, not
# ours -- so this runs once on every machine that builds the kernel, after pull-firmware.sh.
#
#    devices/polaris/pull-firmware.sh      (phone in Android, adb)
#    devices/polaris/mk-fw.sh              (needs python3 and capstone)
#
# The result is checked against the image the phone is known to boot: tools/patch-gmu-fw.py reads
# the two patched instructions and the three caves back out of the header after writing it.
set -e -o pipefail
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/../.."

[ -d tmp/fw-a630 ] || { echo "mk-fw.sh: run devices/polaris/pull-firmware.sh first (no tmp/fw-a630/)" >&2; exit 1; }

python3 tools/mk-a630-fw-header.py --fw-dir tmp/fw-a630 --out drivers/gpu/mi8_a630_fw.h
python3 tools/patch-gmu-fw.py
echo "mk-fw.sh: drivers/gpu/mi8_a630_fw.h is built and patched"

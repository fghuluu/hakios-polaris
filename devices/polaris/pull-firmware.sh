#!/bin/bash
# Pull the A630 firmware images off the phone into tmp/fw-a630/, for devices/polaris/mk-fw.sh to
# turn into drivers/gpu/mi8_a630_fw.h. They are Qualcomm's and are never committed: the header is
# in .gitignore, so every machine builds its own copy from its own phone.
#
# The names are what the vendor image carries under /firmware/ (the mount of vendor.img); some ROMs
# keep them under /firmware/image/ instead, and some let only root read /vendor/firmware -- the
# fallback below stages the file under /data/local/tmp with su and removes it again, the same way
# pull-soc.sh reads the device tree. Needs the phone in Android with adb.
set -e -o pipefail
here=$(cd "$(dirname "$0")" && pwd)             # before the cd: $0 may be a relative path
cd "$here/../.."
out=tmp/fw-a630
mkdir -p "$out"

if ! adb get-state >/dev/null 2>&1; then
	echo "pull-firmware.sh: no phone over adb (adb get-state failed)" >&2
	exit 1
fi

pull_one() {
	local name=$1 dir got=1 stage=/data/local/tmp/hakios-$1
	for dir in /vendor/firmware /firmware/image /vendor/firmware_mnt/image; do
		if adb shell "test -f $dir/$name" >/dev/null 2>&1; then
			if adb pull "$dir/$name" "$out/$name" >/dev/null 2>&1; then
				got=0
				break
			fi
		fi
	done
	if [ $got -ne 0 ]; then
		adb shell "su -c 'cat /vendor/firmware/$name > $stage && chmod 644 $stage'" >/dev/null 2>&1 || true
		adb pull "$stage" "$out/$name" >/dev/null 2>&1 && got=0
		adb shell "rm -f $stage" >/dev/null 2>&1 || true
	fi
	[ $got -eq 0 ] || { echo "pull-firmware.sh: $name is not on the phone" >&2; return 1; }
	printf '%-16s %8s B\n' "$name" "$(wc -c < "$out/$name")"
}

for f in a630_gmu.bin a630_sqe.fw a630_zap.mdt a630_zap.b02; do
	pull_one "$f"
done

echo "pull-firmware.sh: wrote $out/; now run devices/polaris/mk-fw.sh"

#!/usr/bin/env python3
"""Assemble drivers/gpu/mi8_a630_fw.h out of the phone's own A630 firmware images.

The four images are Qualcomm's and are pulled from the phone by
devices/polaris/pull-firmware.sh into tmp/fw-a630/; this script only turns them into the C arrays
the driver includes. The GMU image is then patched by tools/patch-gmu-fw.py, which rewrites the
first array in place -- devices/polaris/mk-fw.sh runs both, in that order.

Nothing here is committed: the header is the vendor's firmware plus our patch table, and each
user's copy has to come from their own phone (tools/provenance.allow calls that kind of file
"vendor"; .gitignore keeps it out of the tree).

    devices/polaris/pull-firmware.sh
    devices/polaris/mk-fw.sh
"""
import argparse
import os
import sys

# The order matters: tools/patch-gmu-fw.py replaces the first array in the file by name.
IMAGES = [
    ("fw_a630_gmu_bin", "a630_gmu.bin"),
    ("fw_a630_sqe_fw",  "a630_sqe.fw"),
    ("fw_a630_zap_mdt", "a630_zap.mdt"),
    ("fw_a630_zap_b02", "a630_zap.b02"),
]

HEAD = """/* A630 firmware, pulled from the phone's own /firmware/ by devices/polaris/pull-firmware.sh
 * and assembled here by tools/mk-a630-fw-header.py; the GMU image then carries the patches of
 * tools/patch-gmu-fw.py. Not committed: this is Qualcomm's firmware, not ours. */
#ifndef MI8_A630_FW_H
#define MI8_A630_FW_H
"""


def array(name, data):
    lines = ["static const uint8_t %s[%d] = {" % (name, len(data))]
    for i in range(0, len(data), 16):
        lines.append("\t" + " ".join("0x%02x," % b for b in data[i:i + 16]))
    lines.append("};")
    return lines


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--fw-dir", default="tmp/fw-a630", help="where pull-firmware.sh put the images")
    ap.add_argument("--out", default="drivers/gpu/mi8_a630_fw.h", help="the header to write")
    args = ap.parse_args()

    blocks, missing = [], []
    for name, filename in IMAGES:
        path = os.path.join(args.fw_dir, filename)
        try:
            data = open(path, "rb").read()
        except OSError:
            missing.append(path)
            continue
        if not data:
            missing.append(path + " (empty)")
            continue
        blocks.append(array(name, data))
        print("%-16s %8d B  %s" % (filename, len(data), path))
    if missing:
        for p in missing:
            print("missing: " + p, file=sys.stderr)
        print("mk-a630-fw-header.py: run devices/polaris/pull-firmware.sh first", file=sys.stderr)
        return 1

    body = [HEAD]
    for block in blocks:
        body.append("\n".join(block) + "\n")
    body.append("#endif /* MI8_A630_FW_H */\n")

    # The header has always been CRLF (it was first written by a script on Windows); keep it so,
    # that rebuilding it on another machine does not show up as a whole-file change.
    with open(args.out, "w", encoding="utf-8", newline="\r\n") as f:
        f.write("\n".join(body))
    print("mk-a630-fw-header.py: wrote %s (%d images)" % (args.out, len(blocks)))
    return 0


if __name__ == "__main__":
    sys.exit(main())

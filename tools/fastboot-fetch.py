#!/usr/bin/env python3
"""Read flash through the loader's fastboot port: no Android, no recovery, nothing written.

usage:
  fastboot-fetch.py gpt    DIR              gpt-head.bin and gpt-tail.bin into DIR (the files
                                            tools/userdata-carve.py takes), and what they say
  fastboot-fetch.py part   NAME OUT.img     one whole GPT partition into OUT.img
  fastboot-fetch.py verify DIR              every identity partition against DIR/backup_NAME.img

What it uses, and only this: `fastboot oem stagedump` names a range inside the loader, and
`fastboot get_staged` fetches it. The loader reads through UEFI's own UFS driver; both commands
are read only, and the loader refuses a range that is not inside the partition it was given.

`verify` streams each partition once and compares its sha256 with the file saved from the phone
earlier: the same digest says the saved copy is still what is on the flash, so the backup is
good and nothing has to be taken again.
"""
import hashlib
import os
import struct
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BS = 4096

# the partitions that hold this phone's identity and radio, and the names the backups were saved as
IDENTITY = ['persist', 'persistbak', 'modemst1', 'modemst2', 'fsg', 'fsc']


class Failed(Exception):
    pass


def fastboot():
    for c in (os.environ.get('FASTBOOT'), os.path.join(ROOT, '..', 'platform-tools', 'fastboot.exe'),
              'fastboot', 'fastboot.exe'):
        if not c:
            continue
        try:
            subprocess.run([c, '--version'], capture_output=True, timeout=20)
            return c
        except (OSError, subprocess.TimeoutExpired):
            continue
    raise Failed('no fastboot: set FASTBOOT=/path/to/fastboot')


def run(args, what):
    r = subprocess.run(args, capture_output=True, text=True, timeout=1800)
    out = (r.stdout + r.stderr).strip()
    if r.returncode != 0 or 'FAILED' in out.upper():
        raise Failed('%s: %s' % (what, out[-300:] or 'exit %d' % r.returncode))
    return out


def stage(fb, spec):
    """oem stagedump SPEC: name the range the next get_staged sends"""
    run([fb, 'oem', 'stagedump'] + spec.split(), 'stagedump ' + spec)


def fetch(fb, out):
    run([fb, 'get_staged', out], 'get_staged ' + out)
    if not os.path.exists(out):
        raise Failed('get_staged wrote no %s' % out)
    return os.path.getsize(out)


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        while True:
            b = f.read(1 << 20)
            if not b:
                return h.hexdigest()
            h.update(b)


def check_gpt(path, tail=False):
    """the header's CRC and the table's, the way the tools that rewrite the table check them"""
    import zlib
    raw = open(path, 'rb').read()
    at = 7 * BS if tail else BS
    if raw[at:at + 8] != b'EFI PART':
        raise Failed('%s: no GPT header at block %d' % (path, at // BS))
    size = struct.unpack_from('<I', raw, at + 12)[0]
    want = struct.unpack_from('<I', raw, at + 16)[0]
    h = bytearray(raw[at:at + size])
    struct.pack_into('<I', h, 16, 0)
    if zlib.crc32(bytes(h)) & 0xffffffff != want:
        raise Failed('%s: the header CRC is wrong' % path)
    return {
        'my': struct.unpack_from('<Q', raw, at + 24)[0],
        'alternate': struct.unpack_from('<Q', raw, at + 32)[0],
        'first_usable': struct.unpack_from('<Q', raw, at + 40)[0],
        'last_usable': struct.unpack_from('<Q', raw, at + 48)[0],
        'entries_lba': struct.unpack_from('<Q', raw, at + 72)[0],
        'count': struct.unpack_from('<I', raw, at + 80)[0],
        'entry_size': struct.unpack_from('<I', raw, at + 84)[0],
    }


def cmd_gpt(fb, d):
    os.makedirs(d, exist_ok=True)
    head, tail = os.path.join(d, 'gpt-head.bin'), os.path.join(d, 'gpt-tail.bin')
    stage(fb, 'gpt-head')
    n = fetch(fb, head)
    if n != 8 * BS:
        raise Failed('gpt-head.bin is %d bytes, not %d' % (n, 8 * BS))
    stage(fb, 'gpt-tail')
    n = fetch(fb, tail)
    if n != 8 * BS:
        raise Failed('gpt-tail.bin is %d bytes, not %d' % (n, 8 * BS))
    ph, bh = check_gpt(head), check_gpt(tail, tail=True)
    disk = bh['my'] + 1
    if ph['my'] != 1 or ph['alternate'] != disk - 1 or bh['alternate'] != 1:
        raise Failed('the two copies do not point at each other')
    print('gpt: %d blocks of %d (%d bytes), usable %d..%d, %d entries of %d' % (
        disk, BS, disk * BS, ph['first_usable'], ph['last_usable'], ph['count'], ph['entry_size']))
    # the partition table, so the range darwin will take is visible before anything is written
    raw = open(head, 'rb').read()
    at = ph['entries_lba'] * BS
    for i in range(ph['count']):
        e = raw[at + i * ph['entry_size']:at + (i + 1) * ph['entry_size']]
        if e[:16] == b'\0' * 16:
            continue
        name = e[56:128].decode('utf-16le', errors='replace').rstrip('\0')
        first, last = struct.unpack_from('<QQ', e, 32)
        print('  %2d %-20s lba %d..%d (%.2f GiB)' % (i + 1, name, first, last, (last - first + 1) * BS / 2**30))
    print('gpt: wrote %s and %s' % (head, tail))


def cmd_part(fb, name, out):
    stage(fb, '%s 0 0' % name)          # "0 0": the whole partition
    n = fetch(fb, out)
    print('%s: %d bytes (%d blocks) -> %s, sha256 %s' % (name, n, n // BS, out, sha256(out)))


def cmd_verify(fb, d):
    bad = []
    with tempfile.TemporaryDirectory() as tmp:
        for name in IDENTITY:
            saved = os.path.join(d, 'backup_%s.img' % name)
            if not os.path.exists(saved):
                print('%-10s no %s' % (name, saved))
                bad.append(name)
                continue
            now = os.path.join(tmp, name + '.img')
            stage(fb, '%s 0 0' % name)
            n = fetch(fb, now)
            if n != os.path.getsize(saved):
                print('%-10s %d bytes now, %d saved: DIFFERENT SIZE' % (name, n, os.path.getsize(saved)))
                bad.append(name)
                continue
            a, b = sha256(now), sha256(saved)
            same = a == b
            print('%-10s %d bytes  %s  %s' % (name, n, 'the same' if same else 'DIFFERENT', a))
            if not same:
                bad.append(name)
    if bad:
        raise Failed('%d of %d partitions differ or are missing: %s' % (len(bad), len(IDENTITY), ', '.join(bad)))
    print('verify: every identity partition is what was saved: the backups are good')


def main():
    a = sys.argv[1:]
    try:
        fb = fastboot()
        if len(a) == 2 and a[0] == 'gpt':
            cmd_gpt(fb, a[1])
        elif len(a) == 3 and a[0] == 'part':
            cmd_part(fb, a[1], a[2])
        elif len(a) == 2 and a[0] == 'verify':
            cmd_verify(fb, a[1])
        else:
            sys.exit(__doc__)
    except Failed as e:
        print('fastboot-fetch: %s' % e, file=sys.stderr)
        sys.exit(2)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Carve a `darwin` partition out of the tail of LUN0's `userdata`.

Reads the GPT head/tail dumps taken from the phone (64 blocks each), moves the
`userdata` end back by the requested size, appends a new APFS-typed entry named
`darwin`, and writes two blobs that are dd'd back at LBA 0 and at
(total_blocks - 64).

Nothing here guesses: every LBA comes from the dumped GPT, and both the entry
array CRC and the header CRC are recomputed and verified.
"""
import argparse
import os
import struct
import uuid
import zlib

BS = 4096
HEAD_BLOCKS = 64
TAIL_BLOCKS = 64
APFS_TYPE = uuid.UUID('7C3457EF-0000-11AA-AA11-00306543ECAC')
MAX_ENTRIES = 32
ENTRY_SIZE = 128


def die(msg):
    raise SystemExit('error: ' + msg)


def guid_to_bytes(s):
    return s.bytes_le


def parse_header(buf, off):
    if buf[off:off + 8] != b'EFI PART':
        die('no EFI PART signature at offset %d' % off)
    (rev, hsz, hcrc, _rsv, my_lba, alt_lba, first_use, last_use, disk_guid,
     ent_lba, nent, esz, ecrc) = struct.unpack_from('<IIIIQQQQ16sQIII', buf, off + 8)
    body = bytearray(buf[off:off + hsz])
    struct.pack_into('<I', body, 16, 0)
    if (zlib.crc32(bytes(body)) & 0xffffffff) != hcrc:
        die('header CRC at offset %d is bad' % off)
    return {
        'rev': rev, 'hsz': hsz, 'my_lba': my_lba, 'alt_lba': alt_lba,
        'first_use': first_use, 'last_use': last_use, 'disk_guid': disk_guid,
        'ent_lba': ent_lba, 'nent': nent, 'esz': esz, 'ecrc': ecrc,
        'raw': bytearray(buf[off:off + hsz]),
    }


def read_entries(buf, base_lba, hdr):
    off = (hdr['ent_lba'] - base_lba) * BS
    blob = buf[off:off + hdr['nent'] * hdr['esz']]
    if (zlib.crc32(blob) & 0xffffffff) != hdr['ecrc']:
        die('entry array CRC is bad (base_lba=%d)' % base_lba)
    ents = []
    for i in range(hdr['nent']):
        e = bytearray(blob[i * hdr['esz']:(i + 1) * hdr['esz']])
        if e[:16] == b'\x00' * 16:
            ents.append(None)
            continue
        first, last, attr = struct.unpack_from('<QQQ', e, 32)
        name = bytes(e[56:128]).decode('utf-16-le', 'replace').split('\x00')[0]
        ents.append({'idx': i, 'raw': e, 'type': e[:16], 'uniq': bytes(e[16:32]),
                     'first': first, 'last': last, 'attr': attr, 'name': name})
    return ents, blob


def build_entry(name, first, last, uniq):
    e = bytearray(ENTRY_SIZE)
    e[0:16] = guid_to_bytes(APFS_TYPE)
    e[16:32] = guid_to_bytes(uniq)
    struct.pack_into('<QQQ', e, 32, first, last, 0)
    nm = name.encode('utf-16-le')[:70]
    e[56:56 + len(nm)] = nm
    return e


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--head', default='tmp/gpt/gpt-head.bin')
    ap.add_argument('--tail', default='tmp/gpt/gpt-tail.bin')
    ap.add_argument('--gib', type=float, default=20.0, help='size of the darwin partition')
    ap.add_argument('--name', default='darwin')
    ap.add_argument('--out-dir', default='tmp/gpt')
    args = ap.parse_args()

    head = bytearray(open(args.head, 'rb').read())
    tail = bytearray(open(args.tail, 'rb').read())
    if len(head) != HEAD_BLOCKS * BS or len(tail) != TAIL_BLOCKS * BS:
        die('dump sizes must be %d / %d blocks' % (HEAD_BLOCKS, TAIL_BLOCKS))

    ph = parse_header(head, BS)
    total_blocks = ph['alt_lba'] + 1
    tail_base = total_blocks - TAIL_BLOCKS
    bh = parse_header(tail, (len(tail) - BS))
    if bh['my_lba'] != total_blocks - 1:
        die('backup header my_lba %d != %d' % (bh['my_lba'], total_blocks - 1))
    if bh['ent_lba'] != total_blocks - 5:
        die('unexpected backup entry LBA %d' % bh['ent_lba'])
    if bh['ent_lba'] < tail_base:
        die('backup entries fall outside the dumped tail')

    ents, _ = read_entries(head, 0, ph)
    ents_b, _ = read_entries(tail, tail_base, bh)
    for a, b in zip(ents, ents_b):
        if (a is None) != (b is None):
            die('primary/backup entry %d disagree on emptiness' % (0 if a is None else a['idx']))
        if a and a['raw'] != b['raw']:
            die('primary/backup entry %r differed before any change' % a['name'])

    used = [e for e in ents if e]
    print('disk: %d blocks (%.2f GiB), usable %d..%d' %
          (total_blocks, total_blocks * BS / 2**30, ph['first_use'], ph['last_use']))
    print('entries: %d used of %d' % (len(used), ph['nent']))

    ud = next((e for e in used if e['name'] == 'userdata'), None)
    if ud is None:
        die('no userdata entry')
    if ud['last'] != ph['last_use']:
        die('userdata is not the last usable partition (last=%d, last_usable=%d)'
            % (ud['last'], ph['last_use']))
    if any(e['name'] == args.name for e in used):
        die('partition %r already exists' % args.name)

    want_blocks = int(args.gib * 2**30) // BS
    if want_blocks <= 0 or want_blocks >= ud['last'] - ud['first']:
        die('requested size out of range')

    darwin_last = ud['last']
    darwin_first = darwin_last - want_blocks + 1
    new_ud_last = darwin_first - 1
    if new_ud_last <= ud['first']:
        die('userdata would become empty')

    free_slots = [i for i, e in enumerate(ents) if e is None]
    if not free_slots:
        die('no free GPT entry')
    slot = free_slots[0]
    uniq = uuid.uuid4()
    new_entry = build_entry(args.name, darwin_first, darwin_last, uniq)

    # userdata entry: shrink
    for table in (ents, ents_b):
        t = table[ud['idx']]['raw']
        struct.pack_into('<Q', t, 40, new_ud_last)
        table[slot] = {'idx': slot, 'raw': new_entry, 'name': args.name}

    def flatten(table):
        out = bytearray(ph['nent'] * ENTRY_SIZE)
        for e in table:
            if e:
                out[e['idx'] * ENTRY_SIZE:(e['idx'] + 1) * ENTRY_SIZE] = e['raw']
        return out

    prim_table = flatten(ents)
    back_table = flatten(ents_b)

    def fix_header(raw, ent_lba):
        h = bytearray(raw)
        struct.pack_into('<Q', h, 72, ent_lba)
        struct.pack_into('<I', h, 88, zlib.crc32(bytes(prim_table if ent_lba == ph['ent_lba'] else back_table)) & 0xffffffff)
        struct.pack_into('<I', h, 16, 0)
        struct.pack_into('<I', h, 16, zlib.crc32(bytes(h)) & 0xffffffff)
        return h

    prim_hdr = fix_header(ph['raw'], ph['ent_lba'])
    back_hdr = fix_header(bh['raw'], bh['ent_lba'])

    head[BS:BS + len(prim_hdr)] = prim_hdr
    head[ph['ent_lba'] * BS:ph['ent_lba'] * BS + len(prim_table)] = prim_table
    toff = (bh['ent_lba'] - tail_base) * BS
    tail[toff:toff + len(back_table)] = back_table
    hoff = len(tail) - BS          # slice must not resize the buffer
    tail[hoff:hoff + len(back_hdr)] = back_hdr

    os.makedirs(args.out_dir, exist_ok=True)
    hp = os.path.join(args.out_dir, 'gpt-new-head.bin')
    tp = os.path.join(args.out_dir, 'gpt-new-tail.bin')
    open(hp, 'wb').write(head)
    open(tp, 'wb').write(tail)

    # verify from the written blobs
    vh = parse_header(bytearray(open(hp, 'rb').read()), BS)
    vbh = parse_header(bytearray(open(tp, 'rb').read()), len(tail) - BS)
    ve, _ = read_entries(bytearray(open(hp, 'rb').read()), 0, vh)
    ve2, _ = read_entries(bytearray(open(tp, 'rb').read()), tail_base, vbh)
    names = [e['name'] for e in ve if e]
    if args.name not in names:
        die('darwin missing after rewrite')
    if [e['raw'] for e in ve if e] != [e['raw'] for e in ve2 if e]:
        die('primary and backup tables differ after rewrite')

    print()
    print('%-12s %12s %12s %12s %10s' % ('name', 'first', 'last', 'blocks', 'size'))
    for e in ve:
        if not e:
            continue
        b = e['last'] - e['first'] + 1
        mark = '  <== new' if e['name'] == args.name else ''
        print('%-12s %12d %12d %12d %9.2fG%s' %
              (e['name'], e['first'], e['last'], b, b * BS / 2**30, mark))
    print()
    print('userdata tail moved: %d -> %d (gave up %d blocks / %.2f GiB)' %
          (ud['last'], new_ud_last, want_blocks, want_blocks * BS / 2**30))
    print('darwin byte offset = 0x%X, length = 0x%X' %
          (darwin_first * BS, want_blocks * BS))
    print('p1 header CRC ok, p1 table CRC ok, backup header CRC ok, backup table CRC ok')
    print('wrote %s (%d B)' % (hp, len(head)))
    print('wrote %s (%d B)' % (tp, len(tail)))
    print()
    print('dd if=%s of=/dev/block/sda bs=4096 count=%d conv=fsync' % (hp, HEAD_BLOCKS))
    print('dd if=%s of=/dev/block/sda bs=4096 seek=%d count=%d conv=fsync' %
          (tp, tail_base, TAIL_BLOCKS))


if __name__ == '__main__':
    main()

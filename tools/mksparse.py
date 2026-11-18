#!/usr/bin/env python3
"""Wrap a raw image in the Android sparse format.

`fastboot flash` on Windows reads the whole file into one buffer, so a 2.3 GiB
raw image dies with std::bad_alloc. A sparse image is streamed chunk by chunk,
which keeps the host allocation at one chunk. All-zero chunks become FILL
chunks (zeros are actually written) so the partition never keeps stale data.
"""
import argparse
import os
import struct

MAGIC = 0xED26FF3A
CHUNK_RAW = 0xCAC1
CHUNK_FILL = 0xCAC2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('dst')
    ap.add_argument('--chunk-mib', type=int, default=4)
    args = ap.parse_args()

    blk = 4096
    chunk_bytes = args.chunk_mib * 2**20
    size = os.path.getsize(args.src)
    if size % blk:
        raise SystemExit('image size %d is not a multiple of %d' % (size, blk))
    total_blks = size // blk
    chunk_blks = chunk_bytes // blk

    chunks = []
    zero = bytes(chunk_bytes)
    with open(args.src, 'rb') as f:
        left = size
        while left:
            want = min(chunk_bytes, left)
            data = f.read(want)
            if len(data) != want:
                raise SystemExit('short read at offset %d' % (size - left))
            nblk = (want + blk - 1) // blk
            if data == zero[:want]:
                chunks.append((CHUNK_FILL, nblk, b''))
            else:
                chunks.append((CHUNK_RAW, nblk, data))
            left -= want

    with open(args.dst, 'wb') as out:
        out.write(struct.pack('<IHHHHIIII', MAGIC, 1, 0, 28, 12, blk,
                              total_blks, len(chunks), 0))
        for ctype, nblk, data in chunks:
            if ctype == CHUNK_FILL:
                out.write(struct.pack('<HHII', ctype, 0, nblk, 12 + 4))
                out.write(struct.pack('<I', 0))
            else:
                out.write(struct.pack('<HHII', ctype, 0, nblk, 12 + len(data)))
                out.write(data)

    raw = sum(len(d) for t, _, d in chunks if t == CHUNK_RAW)
    fill = sum(n for t, n, _ in chunks if t == CHUNK_FILL)
    print('%s: %d bytes, %d blocks, %d chunks (%d raw, %d fill blocks)' %
          (args.dst, os.path.getsize(args.dst), total_blks, len(chunks),
           raw // blk, fill))
    print('raw payload %d MiB, sparse file %d MiB' %
          (raw // 2**20, os.path.getsize(args.dst) // 2**20))


if __name__ == '__main__':
    main()

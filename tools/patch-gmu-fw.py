#!/usr/bin/env python3
"""fw141: the GMU image's patch table -- and the cave's numbers in GMU memory.

Run from the repository root by devices/polaris/mk-fw.sh, after tools/mk-a630-fw-header.py has
assembled drivers/gpu/mi8_a630_fw.h from the images pulled off the phone:

    A630_GMU=tmp/fw-a630/a630_gmu.bin A630_HDR=drivers/gpu/mi8_a630_fw.h python3 tools/patch-gmu-fw.py

The image is Qualcomm's and stays out of the repository; only this patch logic is ours. The rest
of the docstring below is the note written when these patches were made (esp-touch145):

The esp144 photograph (10:43) put the whole run in one picture:

    19.418  scr 0>5a5aa5a5                        the scratch page is real
    19.448  poison itcm00043f80 want00043f80 ...   fw and tables installed
    19.554  now q1 i1 st1 n0 efffffff rbabeface    handshake, FW_INIT_RESULT ok
    19.604  now q1 i1 st1 n0 455>211f              CM3 running: 7370 passes in 20 ms
    19.936  q rd0 wr5 | p60009018 io6000a000 w0 r0 r20 m0 c0/0 hb10017 pg0 f400
    21.200  bell h29>29 n0 q0>0 r0>0 f1 i0
    21.208  cave p60009018 io6000a000 w0 r0 r20 m0 c0/0 hb10017 pg0 f400
    21.331  hfi init cq 0/5 rq 0/0 w0 00000000
    21.331  hfi start FAILED

Two things stand out. The cave read p60009018 and io6000a000 correctly, so the CM3
does reach the queue object. But hb went 0x455 -> 0x211f at 19.55 and then froze at
0x2721 by 19.93 -- and the step right between those two photographs is step 16,
gmu_gfx_rail_on, which writes BOOT_SLUMBER_OPTION and then asks the firmware for
boot slumber (OOB 22). The firmware never acknowledges (`rail gx222001`), the CM3
stops taking idle passes, and every later register this driver asks about comes
back from a core that is parked. HFI start then runs at step 17 against a sleeping
core, three seconds after the request.

That order is backwards. Upstream a6xx brings HFI up -- queue, INIT, FW_VERSION,
perf and bandwidth tables -- and only then asks for the GX rail, because the
firmware needs a working command queue to answer a rail request at all. This build
swaps steps 16 and 17 and nothing else in the sequence.

The scratch moves too. hb froze at 0x2721 while earlier readings had been 0x347c and
0x7096 -- a counter that walks backwards is a counter sitting in someone else's
stack, and 0x41f0x/0x43f8x are both inside the DTCM the firmware uses for frames.
So the cave now writes its samples into the GMU's own memory at 0x6000d000, a page
this driver allocates and maps through the GMU SMMU like the queue:

    0x6000d000  passes        (only the CM3 writes this page)
    0x6000d004  mirror of the DTCM heartbeat at 0x43f80
    0x6000d008  dispatcher calls
    0x6000d00c  dispatcher returns
    0x6000d010  q0 pointer read from the firmware's table
    0x6000d014  [q0+0x04]  iova
    0x6000d018  [q0+0x2c]  write index
    0x6000d01c  [q0+0x28]  read index
    0x6000d020  [q0+0x28] again after the dispatcher
    0x6000d028  progress: 0 none, 1 iova read, 2 wr read, 3 rd read

The DTCM heartbeat stays, one increment per pass, because it separates two worlds
that used to look identical on the photograph: passes climbing while the DTCM number
jumps around means the DTCM copy is stack garbage; passes stuck at 0 with the DTCM
number climbing means the CM3 cannot write GMU memory at all.
"""
import os
import struct

import capstone

SRC = os.environ.get('A630_GMU', 'tmp/fw-a630/a630_gmu.bin')
HDR = os.environ.get('A630_HDR', 'drivers/gpu/mi8_a630_fw.h')

SITE_INIT = 0x2c78        # mov r0,r5 ; pop {r4,r5,r6,pc}   end of 0x2a78
SITE_IDLE = 0x4a4         # wfi       ; bx lr               tail of main loop
SITE_WAIT = 0x22b2        # ldr r0,[pc,#0x1c] ; ldr r1,[r0]  head of the spin

CAVE_A = 0x3f00
CAVE_B = 0x3f20           # the idle hook: counter, sample, dispatch, sample
CAVE_C = 0x3fa0           # bounded wait for HFI_CTRL_INIT

MAGIC = 0xa5a5a5a5
STAMP = 0x41f00
COUNT = 0x41f04
FLAG = 0x41f0c
WAITREG = 0x81618
QOBJ = 0x60009018

md = capstone.Cs(capstone.CS_ARCH_ARM, capstone.CS_MODE_THUMB + capstone.CS_MODE_MCLASS)


def h(v):
    return struct.pack('<H', v)


def w(v):
    return struct.pack('<I', v)


class Asm:
    """Tiny sequential assembler: literal loads and branch targets are patched
    once the pools are placed, so no hand-counted offsets."""

    def __init__(self, base):
        self.base = base
        self.code = bytearray()
        self.labels = {}
        self.fixups = []          # (pos, kind, argument)

    @property
    def pc(self):
        return self.base + len(self.code)

    def emit(self, b):
        self.code += b

    def label(self, name):
        self.labels[name] = self.pc

    def ldr_lit(self, rt, label):
        self.fixups.append((len(self.code), 'lit', (rt, label)))
        self.code += bytes([0x00, 0x48 | rt])

    def beq(self, label):
        self.fixups.append((len(self.code), 'beq', label))
        self.code += h(0xd000)

    def bl(self, target):
        self.fixups.append((len(self.code), 'bl', target))
        self.code += b'\x00\x00\x00\x00'

    def b_w(self, target):
        self.fixups.append((len(self.code), 'bw', target))
        self.code += b'\x00\x00\x00\x00'

    def finish(self, pools):
        """pools: {label: [words]} appended after the code, in dict order."""
        while len(self.code) % 4:
            self.code += h(0xbf00)
        placed = {}
        for name, words in pools.items():
            placed[name] = self.base + len(self.code)
            for word in words:
                self.code += w(word)
        for pos, kind, arg in self.fixups:
            pc = self.base + pos
            if kind == 'lit':
                rt, name = arg
                off = placed[name] - ((pc + 4) & ~3)
                assert off % 4 == 0 and 0 <= off < 0x400, (hex(pc), hex(placed[name]), off)
                self.code[pos] = off // 4
            elif kind == 'beq':
                target = self.labels[arg]
                imm = (target - (pc + 4)) // 2
                assert 0 <= imm < 256, (hex(pc), hex(target), imm)
                self.code[pos:pos + 2] = h(0xd000 | imm)
            elif kind == 'bl':
                self.code[pos:pos + 4] = enc_bl(pc, arg)
            else:
                self.code[pos:pos + 4] = enc_bw(pc, arg)
        return bytes(self.code)


def enc_bw(pc, target):
    off = target - (pc + 4)
    assert -0x1000000 <= off < 0x1000000, hex(off)
    for s in (0, 1):
        for j1 in (0, 1):
            for j2 in (0, 1):
                hi = 0xf000 | (s << 10) | ((off >> 12) & 0x3ff)
                lo = 0x9000 | (j1 << 13) | (j2 << 11) | ((off >> 1) & 0x7ff)
                cand = bytes([hi & 0xff, hi >> 8, lo & 0xff, lo >> 8])
                got = list(md.disasm(cand, pc))
                if len(got) == 1 and got[0].mnemonic == 'b.w':
                    try:
                        if int(got[0].op_str.lstrip('#'), 16) == target:
                            return cand
                    except ValueError:
                        pass
    raise SystemExit('cannot encode b.w %#x from %#x' % (target, pc))


def enc_bl(pc, target):
    off = target - (pc + 4)
    assert -0x1000000 <= off < 0x1000000, hex(off)
    for sgn in (0, 1):
        for j1 in (0, 1):
            for j2 in (0, 1):
                hi = 0xf000 | (sgn << 10) | ((off >> 12) & 0x3ff)
                lo = 0xd000 | (j1 << 13) | (j2 << 11) | ((off >> 1) & 0x7ff)
                cand = bytes([hi & 0xff, hi >> 8, lo & 0xff, lo >> 8])
                got = list(md.disasm(cand, pc))
                if len(got) == 1 and got[0].mnemonic == 'bl':
                    try:
                        if int(got[0].op_str.lstrip('#'), 16) == target:
                            return cand
                    except ValueError:
                        pass
    raise SystemExit('cannot encode bl %#x from %#x' % (target, pc))


def ldr_lit(rt, pc, pool):
    """ldr rt,[pc,#imm8*4] that lands exactly on pool."""
    base = (pc + 4) & ~3
    off = pool - base
    assert off % 4 == 0 and 0 <= off < 0x400, (hex(pc), hex(pool), off)
    enc = bytes([0x00 | (off // 4), 0x48 | rt])
    got = list(md.disasm(enc, pc))
    assert got and got[0].mnemonic == 'ldr', (hex(pc), got)
    return enc


def ldr_off(rt, rn, imm):
    assert 0 <= imm <= 124 and imm % 4 == 0, hex(imm)
    return struct.pack('<H', 0x6800 | ((imm // 4) << 6) | (rn << 3) | rt)


def str_off(rt, rn, imm):
    assert 0 <= imm <= 124 and imm % 4 == 0, hex(imm)
    return struct.pack('<H', 0x6000 | ((imm // 4) << 6) | (rn << 3) | rt)


def show(addr, code, label):
    print('%s at %#x (%d bytes):' % (label, addr, len(code)))
    off = 0
    while off < len(code):
        got = list(md.disasm(bytes(code[off:off + 4]), addr + off))
        if not got:
            print('  %04x  .byte %02x' % (addr + off, code[off]))
            off += 1
            continue
        i = got[0]
        print('  %04x  %-6s %s' % (i.address, i.mnemonic, i.op_str))
        off += i.size


def build_caves():
    # ---- cave A: init tail. clear the masks once, stamp, then do the work
    # we displaced. Unchanged from esp-touch91.
    cave_a = (h(0xb662)              # cpsie i
              + h(0x2100)            # movs r1,#0
              + w(0x8811f381)        # msr basepri,r1
              + h(0x4a02)            # ldr r2,[pc,#8]  -> STAMP
              + h(0x4b03)            # ldr r3,[pc,#12] -> MAGIC
              + h(0x6013)            # str r3,[r2]
              + h(0x4628)            # mov r0,r5
              + h(0xbd70)            # pop {r4,r5,r6,pc}
              + h(0xbf00)
              + w(STAMP) + w(MAGIC))

    # ---- cave B: the idle hook at 0x4a4. Samples go to 0x6000d000, a page in
    # the GMU's address space that this driver owns; the DTCM slot at 0x43f80
    # keeps a single heartbeat so the two channels can be compared.
    a = Asm(CAVE_B)
    a.emit(h(0xb530))                        # push {r4,r5,lr}
    a.ldr_lit(4, 'base')                     # ldr r4,=0x6000d000
    a.ldr_lit(5, 'hb')                       # ldr r5,=0x43f80
    a.emit(ldr_off(1, 5, 0x00))              # ldr r1,[r5]      DTCM heartbeat
    a.emit(h(0x3101))                        # adds r1,#1
    a.emit(str_off(1, 5, 0x00))              # str r1,[r5]
    a.emit(ldr_off(0, 4, 0x00))              # ldr r0,[r4]      passes
    a.emit(h(0x3001))                        # adds r0,#1
    a.emit(str_off(0, 4, 0x00))              # str r0,[r4]
    a.emit(str_off(1, 4, 0x04))              # mirror the heartbeat
    a.emit(h(0x2000))                        # movs r0,#0
    a.emit(str_off(0, 4, 0x28))              # progress = 0
    a.ldr_lit(3, 'qtbl')                     # ldr r3,=0x400d8
    a.emit(h(0x681b))                        # ldr r3,[r3]      q0 object
    a.emit(str_off(3, 4, 0x10))              # str r3,[r4,#0x10]
    a.emit(ldr_off(0, 3, 0x04))              # ldr r0,[r3,#4]   iova
    a.emit(str_off(0, 4, 0x14))
    a.emit(h(0x2001))                        # movs r0,#1
    a.emit(str_off(0, 4, 0x28))              # progress = 1
    a.emit(ldr_off(0, 3, 0x2c))              # ldr r0,[r3,#0x2c] wr
    a.emit(str_off(0, 4, 0x18))
    a.emit(h(0x2002))                        # movs r0,#2
    a.emit(str_off(0, 4, 0x28))
    a.emit(ldr_off(0, 3, 0x28))              # ldr r0,[r3,#0x28] rd
    a.emit(str_off(0, 4, 0x1c))
    a.emit(h(0x2003))                        # movs r0,#3
    a.emit(str_off(0, 4, 0x28))
    a.emit(ldr_off(1, 4, 0x18))              # wr
    a.emit(ldr_off(2, 4, 0x1c))              # rd
    a.emit(h(0x4291))                        # cmp r1,r2
    a.beq('skip')
    a.emit(ldr_off(1, 4, 0x08))              # calls
    a.emit(h(0x3101))
    a.emit(str_off(1, 4, 0x08))
    a.emit(h(0x2001))                        # movs r0,#1
    a.bl(0x1e54)                             # the firmware's own dispatcher
    a.ldr_lit(4, 'base')                     # r4 may not survive the call
    a.ldr_lit(3, 'qtbl')
    a.emit(h(0x681b))                        # ldr r3,[r3]
    a.emit(ldr_off(0, 3, 0x28))              # rd after
    a.emit(str_off(0, 4, 0x20))
    a.emit(ldr_off(1, 4, 0x0c))              # returns
    a.emit(h(0x3101))
    a.emit(str_off(1, 4, 0x0c))
    a.label('skip')
    a.emit(h(0xbd30))                        # pop {r4,r5,pc}
    cave_b = a.finish({'base': [0x6000d000], 'hb': [0x43f80], 'qtbl': [0x400d8]})

    # ---- cave C: bounded wait for HFI_CTRL_INIT bit 0, recording whether it
    # came, then continue into the firmware's own table walk at 0x22ba.
    pool_c = CAVE_C + 0x20
    cave_c = (ldr_lit(0, CAVE_C + 0x00, pool_c)        # ldr r0,=WAITREG
              + ldr_lit(3, CAVE_C + 0x02, pool_c + 4)  # ldr r3,=0x00200000
              + h(0x2200)                              # movs r2,#0
              + h(0x6801)                              # loop: ldr r1,[r0]
              + h(0x07c9)                              # lsls r1,r1,#31
              + h(0xd103)                              # bne seen
              + h(0x3b01)                              # subs r3,#1
              + h(0xd1fa)                              # bne loop
              + h(0xe001)                              # b store
              + h(0xbf00)
              + h(0x2201)                              # seen: movs r2,#1
              + ldr_lit(1, CAVE_C + 0x16, pool_c + 8)  # store: ldr r1,=FLAG
              + h(0x600a)                              # str r2,[r1]
              + enc_bw(CAVE_C + 0x1a, 0x22ba)
              + h(0xbf00)                              # pad to a 4-byte pool
              + w(WAITREG) + w(0x00200000) + w(FLAG))

    return cave_a, cave_b, cave_c


def main():
    data = bytearray(open(SRC, 'rb').read())
    assert len(data) == 32768, len(data)
    print('source', SRC, len(data), 'bytes')

    assert bytes(data[SITE_INIT:SITE_INIT + 4]) == bytes.fromhex('284670bd'), \
        data[SITE_INIT:SITE_INIT + 4].hex(' ')
    assert bytes(data[SITE_IDLE:SITE_IDLE + 4]) == bytes.fromhex('30bf7047'), \
        data[SITE_IDLE:SITE_IDLE + 4].hex(' ')
    assert bytes(data[SITE_WAIT:SITE_WAIT + 8]) == bytes.fromhex('07480168c907fcd0'), \
        data[SITE_WAIT:SITE_WAIT + 8].hex(' ')
    assert not any(data[0x3f00:0x4000]), 'cave area is not empty in the pristine image'
    print('pristine sites verified')

    cave_a, cave_b, cave_c = build_caves()
    show(CAVE_A, cave_a, 'cave A')
    show(CAVE_B, cave_b, 'cave B (idle)')
    show(CAVE_C, cave_c, 'cave C')

    br_a = enc_bw(SITE_INIT, CAVE_A)
    br_b = enc_bw(SITE_IDLE, CAVE_B)
    br_c = enc_bw(SITE_WAIT, CAVE_C)
    show(SITE_INIT, br_a, 'site init')
    show(SITE_IDLE, br_b, 'site idle')
    show(SITE_WAIT, br_c, 'site wait')

    assert len(cave_b) <= 0x80, hex(len(cave_b))
    assert CAVE_B + len(cave_b) <= CAVE_C, hex(CAVE_B + len(cave_b))
    assert len(cave_c) == 0x2c, hex(len(cave_c))
    assert CAVE_C + len(cave_c) <= 0x4000

    data[SITE_INIT:SITE_INIT + 4] = br_a
    data[SITE_IDLE:SITE_IDLE + 4] = br_b
    data[SITE_WAIT:SITE_WAIT + 4] = br_c
    data[CAVE_A:CAVE_A + len(cave_a)] = cave_a
    data[CAVE_B:CAVE_B + len(cave_b)] = cave_b
    data[CAVE_C:CAVE_C + len(cave_c)] = cave_c

    # the pools must land exactly where the ldr instructions look for them
    body = bytes(data[CAVE_B:CAVE_B + len(cave_b)])
    n = len(cave_b)
    for word_at, want in ((n - 12, 0x6000d000), (n - 8, 0x43f80), (n - 4, 0x400d8)):
        got = struct.unpack_from('<I', body, word_at)[0]
        assert got == want, 'cave B pool %#x: %#x != %#x' % (word_at, got, want)
    for i, want in enumerate((WAITREG, 0x00200000, FLAG)):
        got = struct.unpack_from('<I', data, CAVE_C + 0x20 + 4 * i)[0]
        assert got == want, 'cave C pool: %#x != %#x' % (got, want)
    print('literal pools verified in place')

    txt = open(HDR, encoding='utf-8').read()
    head = txt[:txt.index('{') + 1]
    tail = txt[txt.index('};'):]
    lines = ['\t' + ' '.join('0x%02x,' % b for b in data[i:i + 16])
             for i in range(0, len(data), 16)]
    open(HDR, 'w', encoding='utf-8').write(head + '\n' + '\n'.join(lines) + '\n' + tail)

    body = open(HDR, encoding='utf-8').read()
    back = bytearray(int(v, 16) for v in
                     [m for m in __import__('re').findall(r'0x([0-9a-fA-F]{2})',
                                                          body[body.index('{') + 1:body.index('};')])])
    assert back == data, 'header round-trip mismatch'
    print('header written and round-trip verified (%d bytes)' % len(back))


if __name__ == '__main__':
    main()

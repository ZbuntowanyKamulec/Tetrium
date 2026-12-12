#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
"""Random real-mode 386/486 program generator for the 86Box lockstep test.

Usage: rgen386.py <out.bin> <seed> [nretire] [--pm | --pg] [--irq]

--d32 (with --pm / --pg, 'RPMD' / 'RPGD' file): the program runs in a 32-bit code segment
(selector 1000, D set): each instruction gets its 66 / 67 prefixes toggled, so it keeps its
operand / address size; 70 % of the operands and 60 % of the addresses are 32-bit, most
instructions without a size prefix.  The handlers stay 16-bit code: the IDT gates point to
selector 38 (16-bit, same base).

--r3 / --r2 / --r1 (with --pm / --pg, 4th letter U / P / X, with --d32 W / Q / Y): the program
runs at ring 3 / 2 / 1 (code, stack and data segments of that DPL, CS / SS RPL the ring), entered
by IRET with a random IOPL; the handlers run at ring 0 (stack from the TSS).

--v86 (alone or with --pg, 'RPMV' / 'RPGV' file): the real-mode programs in virtual-8086 mode:
the prologue enters V86 by IRETD (random IOPL 0 / 3), the handlers run at ring 0 through 32-bit
gates (32-bit frames, IRETD).

--irq: for runs with INTR (the testbench's -i): IF set at the start, CLI is always followed by
STI, PUSH imm / POPF sets IF 80 % of the time.  INTR uses vector 8 (an IRET stub).

--pg: --pm with paging ('RPG3' file): the testbench maps the first MB (directory 8D000,
table 8E000) with random not-present, read-only (CR0.WP set), aliased and PCD data
pages and not-present code pages; a #PF handler at FE00 sets P and W in the PTE,
INVLPGs and restarts.  MOV CR3 only reloads it, MOV CR0 keeps PE / PG / WP.

--pm: the same programs in 16-bit protected mode ('RPM3' file): the testbench builds a
GDT whose selectors equal the real-mode segment values (same bases, 64 KB limits; for 7
seeds in 8 the code segment's base is 1FFF8h + 1..7, not a multiple of 8, a copy of the program) plus
test descriptors (TSTSEL), and an IDT of 16-bit interrupt gates to the IVT handlers;
a prologue at FF00 sets PE and jumps to the program.  Segment loads also use the test
selectors (faults are resumed as usual), system items keep PE and the tables.

16-bit real-mode code with random 66 / 67 / segment / LOCK / REP prefixes: the
8086 set plus the 186 / 386 / 486 user instructions, 32-bit operands and
32-bit (SIB) addressing.

Memory map
  0x00000  IVT (written by the testbench from the header)
  0x10000  CS=1000  code;  F000 fault handler, F100 resume table, F300 counter, FFF0 IRET stub
  0x30000  DS=3000, 0x40000 FS=4000, 0x50000 GS=5000, 0xB0000 ES=B000 (uncacheable)  random data
  0x70000  SS=7000  stack
Rules that keep a program alive under faults (#DE #BR #UD #SS #GP restart the
instruction, so the handler resumes at an instruction start from a table):
  * SP stays even (no word/dword register operand is SP, ESP's upper half is 0)
  * segment registers are only loaded with the data / stack segments above,
    nothing writes through CS, far transfers stay in CS
  * TF is never set
  * jump targets are always item starts; multi-instruction items are atomic

File: 'R386' u32 seed, nretire, gpr[8] (AX CX DX BX SP BP SI DI), u16 seg[6] (ES CS SS DS FS GS),
      u32 eip, eflags, u16 ivt[256] (handler offsets in CS), u8 code[65536]
"""
import random, struct, sys

CS, SS, DS, ES, FS, GS = 0x1000, 0x7000, 0x3000, 0xB000, 0x4000, 0x5000
DSEGS = [DS, ES, FS, GS, SS]
SEGPFX = [0x26, 0x36, 0x3E, 0x64, 0x65]      # never CS
H_FAULT, H_TABLE, H_CTR, H_IRET = 0xF000, 0xF100, 0xF300, 0xFFF0
FAULT_VECS = (0, 5, 6, 7, 12, 13)
PG = '--pg' in sys.argv
IRQ = '--irq' in sys.argv          # IF set at the start, CLI always followed by STI, POPF mostly with IF
X87 = '--x87' in sys.argv          # x87 items and handlers (the FPU build), see Gen.x87(); IF kept set as --irq does
IFON = IRQ or X87
H_MF, H_I13, H_NM = 0xF310, 0xF318, 0xF330      # --x87: #MF, IRQ 13 (vector 75h), #NM handlers
D32 = '--d32' in sys.argv          # (with --pm / --pg) a 32-bit code segment: see xform()
RING = 3 if '--r3' in sys.argv else 2 if '--r2' in sys.argv else 1 if '--r1' in sys.argv else 0
R3 = RING > 0                      # (with --pm / --pg) the program runs at an outer ring
if R3:
    SS = 0x7000 | RING             # (a stack selector has the RPL of the ring)
    DSEGS = [DS, ES, FS, GS, SS]
PO, PA = (0.7, 0.6) if D32 else (0.3, 0.12)     # chance of a 32-bit operand / address (before xform)


def ilen16(b):
    """length of the 16-bit-code instruction at the start of b (len(b) if not decodable)"""
    i, os_, as_ = 0, 0, 0
    while i < len(b) and b[i] in (0x66, 0x67, 0xF0, 0xF2, 0xF3, 0x26, 0x2E, 0x36, 0x3E, 0x64, 0x65):
        os_ ^= b[i] == 0x66
        as_ ^= b[i] == 0x67
        i += 1
    if i >= len(b):
        return len(b)
    op = b[i]
    i += 1
    z = 4 if os_ else 2
    mr, imm = 0, 0
    if op == 0x0F:
        if i >= len(b):
            return len(b)
        op = b[i]
        i += 1
        if op <= 3 or 0x20 <= op <= 0x26 or 0x90 <= op <= 0x9F or op in (0xA3, 0xA5, 0xAB, 0xAD, 0xAF) or \
                0xB0 <= op <= 0xB7 or 0xBB <= op <= 0xC1:
            mr = 1
        elif op in (0xA4, 0xAC, 0xBA):
            mr, imm = 1, 1
        elif 0x80 <= op <= 0x8F:
            imm = z
        elif op in (0x06, 0x08, 0x09) or 0xA0 <= op <= 0xA2 or 0xA8 <= op <= 0xAA or 0xC8 <= op <= 0xCF:
            pass
        else:
            return len(b)
    elif op < 0x40:
        mr, imm = (op & 7) < 4, {4: 1, 5: z}.get(op & 7, 0)
    elif op < 0x62:
        pass
    elif op in (0x62, 0x63, 0xC4, 0xC5, 0xFE, 0xFF) or 0x84 <= op <= 0x8F or 0xD0 <= op <= 0xD3 or 0xD8 <= op <= 0xDF:
        mr = 1
    elif op in (0x68, 0xA9, 0xE8, 0xE9) or 0xB8 <= op <= 0xBF:
        imm = z
    elif op in (0x69, 0x81, 0xC7):
        mr, imm = 1, z
    elif op in (0x6A, 0xA8, 0xCD, 0xD4, 0xD5, 0xEB) or 0x70 <= op <= 0x7F or 0xB0 <= op <= 0xB7 or 0xE0 <= op <= 0xE7:
        imm = 1
    elif op in (0x6B, 0x80, 0x82, 0x83, 0xC0, 0xC1, 0xC6):
        mr, imm = 1, 1
    elif op in (0x9A, 0xEA):
        imm = z + 2
    elif 0xA0 <= op <= 0xA3:
        imm = 4 if as_ else 2
    elif op in (0xC2, 0xCA):
        imm = 2
    elif op == 0xC8:
        imm = 3
    elif op in (0xF6, 0xF7):
        mr = 2
    if mr:
        m = b[i]
        i += 1
        mod, rm = m >> 6, m & 7
        if mr == 2 and ((m >> 3) & 7) < 2:
            imm = 1 if op == 0xF6 else z
        if mod != 3:
            if as_:
                if rm == 4:
                    if mod == 0 and (b[i] & 7) == 5:
                        i += 4
                    i += 1
                elif mod == 0 and rm == 5:
                    i += 4
                i += {1: 1, 2: 4}.get(mod, 0)
            else:
                i += (2 if mod == 0 and rm == 6 else 0) + {1: 1, 2: 2}.get(mod, 0)
    return min(i + imm, len(b))


def tog(b):
    """one instruction for a 32-bit code segment: 66 and 67 toggled (same operand / address size)"""
    i = 0
    while i < len(b) and b[i] in (0x66, 0x67, 0xF0, 0xF2, 0xF3, 0x26, 0x2E, 0x36, 0x3E, 0x64, 0x65):
        i += 1
    p = list(b[:i])
    q = [x for x in p if x not in (0x66, 0x67)]
    q += ([] if 0x66 in p else [0x66]) + ([] if 0x67 in p else [0x67])
    return bytes(q) + bytes(b[i:])


def xform(b):
    """16-bit code bytes -> the same instructions for a 32-bit code segment (D32)"""
    if not D32:
        return bytes(b)
    out, i = b'', 0
    while i < len(b):
        n = ilen16(b[i:])
        out += tog(b[i:i + n])
        i += n
    return out
V86 = '--v86' in sys.argv          # real-mode style programs in virtual-8086 mode (with or without --pg)
PM = ('--pm' in sys.argv) or PG or V86       # (the protected-mode machinery: tables, handlers, prologue)
# protected mode: test selectors (see tb/tb_main.cpp: rpm_tables) and the GDT limit
TSTSEL = [0x0000, 0x0003, 0x0008, 0x0010, 0x0018, 0x0020, 0x0028, 0x0030, 0x0038, 0x0040, 0x004B, 0xFFF8]
H_PRO, H_GDTR, H_IDTR, H_EC1, H_EC2 = 0xFF00, 0xFFC0, 0xFFC8, 0xFFE0, 0xFFE8
H_PF, PD_ADDR, SEL_FLAT, SEL_PT = 0xFE00, 0x8D000, 0x50, 0x58      # paging (--pg)


class Gen:
    def __init__(self, seed):
        self.r = random.Random(seed)
        # CR0.NW set by this program?  (then no locked RMW to memory: an i486 locked read
        # skips the cache, which holds stores that memory does not; 86Box has no cache)
        self.nw = random.Random(seed * 7919 + 1).random() < 0.5
        # --x87: what IRQ 13's handler does: FNCLEX / OUT F0h (IGNNE#) / both
        self.i13 = random.Random(seed * 31 + 7).randrange(3)
        self.items = []        # ('b', bytes) | ('br', opcode bytes, displacement size)
                               # | ('abs', prefix bytes, suffix bytes)  16-bit absolute target between them

    # ------------------------------------------------------------ helpers
    def rw(self):
        """a word / dword register that is not SP"""
        return self.r.choice([0, 1, 2, 3, 5, 6, 7])

    def imm(self, n):
        r = self.r
        if r.random() < 0.2:
            return list(r.choice([0, 1, 0xFF, 0x7F, 0x80]).to_bytes(1, 'little') * n)
        return [r.randrange(256) for _ in range(n)]

    def ea(self, reg, as32, mode='any', rmw=True):
        """modrm (+SIB, displacement) bytes and clean-up instructions for a 32-bit address.
        mode: 'any' | 'mem' | 'reg';  rmw: a register r/m is a word / dword register"""
        r = self.r
        pre = []
        if mode == 'reg' or (mode == 'any' and r.random() < 0.3):
            rm = self.rw() if rmw else r.randrange(8)
            return pre, [0xC0 | (reg << 3) | rm]
        mod = r.randrange(3)
        if not as32:
            rm = r.randrange(8)
            b = [(mod << 6) | (reg << 3) | rm]
            if mod == 1:
                b += self.imm(1)
            elif mod == 2 or (mod == 0 and rm == 6):
                b += self.imm(2)
            return pre, b
        used = []
        rm = r.randrange(8)
        b = [(mod << 6) | (reg << 3) | rm]
        base = rm
        if rm == 4:
            idx = r.randrange(8)
            scale = r.randrange(4) if idx != 4 else 0      # (no index with a scale is undefined)
            base = r.randrange(8)
            b.append((scale << 6) | (idx << 3) | base)
            if idx != 4:
                used.append(idx)
        nobase = (mod == 0 and base == 5)
        if not nobase:
            used.append(base)
        if mod == 1:
            b += self.imm(1)
        elif mod == 2 or nobase:
            b += [r.randrange(256), r.randrange(256), 0, 0] if r.random() < 0.9 else self.imm(4)
        # mostly make the registers of the address 16-bit clean, so it has a chance to be in range
        if r.random() < 0.75:
            for x in set(used):
                if x != 4:
                    pre += [0x66, 0x0F, 0xB7, 0xC0 | (x << 3) | x]      # movzx e?x, ?x
        return pre, b

    def emit(self, b):
        self.items.append(('b', bytes(b)))

    def ins(self, opc, reg=None, mode=None, w=True, regw=None, rmw=None, imm=None, seg=True,
            a66=True, a67=True, lock=False, os=None, as_=None, pre=None):
        """one instruction with random prefixes.
        opc: opcode bytes;  mode: None (no modrm) / 'any' / 'mem' / 'reg';  w: word-sized operation
        (66 applies);  regw / rmw: the reg / rm register operand is word-sized (default w);
        imm: None, 'b', 'w', 'z' (operand size), or a list of bytes"""
        r = self.r
        regw = w if regw is None else regw
        rmw = w if rmw is None else rmw
        os32 = (a66 and r.random() < PO) if os is None else os
        as32 = (a67 and mode is not None and r.random() < PA) if as_ is None else as_
        p = []
        if os32:
            p.append(0x66)
        if as32:
            p.append(0x67)
        b = list(opc)
        cl = list(pre or [])
        ismem = False
        if mode is not None:
            if reg is None:
                reg = self.rw() if regw else r.randrange(8)
            c, m = self.ea(reg, as32, mode, rmw)
            cl += c
            b += m
            ismem = (m[0] >> 6) != 3
        if ismem and seg and r.random() < 0.2:
            p.append(r.choice(SEGPFX))
        if lock and ismem and not self.nw and r.random() < 0.3:
            p.append(0xF0)
        if imm == 'b':
            b += self.imm(1)
        elif imm == 'w':
            b += self.imm(2)
        elif imm == 'z':
            b += self.imm(4 if os32 else 2)
        elif imm is not None:
            b += list(imm)
        r.shuffle(p)
        self.emit(cl + p + b)
        return os32

    def branch(self, op, size):
        self.items.append(('br', bytes(op), size))

    # ------------------------------------------------------------ straight-line instructions
    def simple(self):
        """one instruction that neither transfers control nor uses the stack"""
        r = self.r
        k = r.random()
        if k < 0.22:      # ALU
            op = r.choice([0x00, 0x08, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38]) | r.randrange(6)
            if op & 7 < 4:
                self.ins([op], mode='any', w=bool(op & 1), lock=(op & 2 == 0 and op < 0x38))
            else:
                self.ins([op], w=bool(op & 1), imm='z' if op & 1 else 'b')
        elif k < 0.29:    # group 1 immediate
            op = r.choice([0x80, 0x81, 0x82, 0x83])
            reg = r.randrange(8)
            self.ins([op], reg=reg, mode='any', w=bool(op & 1), imm='z' if op == 0x81 else 'b', lock=(reg != 7))
        elif k < 0.40:    # MOV forms
            c = r.randrange(8)
            if c == 0:
                op = r.choice([0x88, 0x89, 0x8A, 0x8B])
                self.ins([op], mode='any', w=bool(op & 1))
            elif c == 1:
                self.ins([0xB0 + r.randrange(8)], w=False, imm='b')
            elif c == 2:
                self.ins([0xB8 + self.rw()], imm='z')
            elif c == 3:
                op = r.choice([0xC6, 0xC7])
                self.ins([op], reg=0, mode='any', w=bool(op & 1), imm='z' if op & 1 else 'b')
            elif c == 4:
                op = r.choice([0xA0, 0xA1, 0xA2, 0xA3])
                as32 = r.random() < 0.12
                p = ([0x67] if as32 else []) + ([r.choice(SEGPFX)] if r.random() < 0.2 else [])
                os32 = bool(op & 1) and r.random() < 0.3
                if os32:
                    p.append(0x66)
                r.shuffle(p)
                self.emit(p + [op] + self.imm(2) + ([0, 0] if as32 else []))
            elif c == 5:
                self.ins([0x8C], reg=r.randrange(6), mode='any')
            elif c == 6:
                self.ins([0x8D], mode='mem', seg=False)
            else:         # mov ax, seg ; mov sreg, ax
                sel = r.choice(TSTSEL) if PM and not V86 and r.random() < 0.3 else r.choice(DSEGS)
                self.emit([0xB8] + list(struct.pack('<H', sel)) +
                          [0x8E, 0xC0 | (r.choice([0, 3, 4, 5]) << 3)])
        elif k < 0.46:    # INC / DEC / group 3
            c = r.randrange(3)
            if c == 0:
                self.ins([r.choice([0x40, 0x48]) + self.rw()])
            elif c == 1:
                op = r.choice([0xFE, 0xFF])
                self.ins([op], reg=r.randrange(2), mode='any', w=bool(op & 1), lock=True)
            else:
                op = r.choice([0xF6, 0xF7])
                reg = r.randrange(8)
                self.ins([op], reg=reg, mode='any', w=bool(op & 1),
                         imm=None if reg >= 2 else ('z' if op & 1 else 'b'), lock=(reg in (2, 3)))
        elif k < 0.53:    # shifts / rotates
            op = r.choice([0xD0, 0xD1, 0xD2, 0xD3, 0xC0, 0xC1])
            self.ins([op], reg=r.randrange(8), mode='any', w=bool(op & 1), imm='b' if op < 0xD0 else None)
        elif k < 0.58:    # one-byte
            op = r.choice([0x27, 0x2F, 0x37, 0x3F, 0x9E, 0x9F, 0xD6, 0xF5, 0xF8, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD,
                           0x90, 0x9B, 0x98, 0x99, 0x98, 0x99] + [0x90 + x for x in (1, 2, 3, 5, 6, 7)])
            if IFON and op == 0xFA:
                self.emit([0xFA, 0xFB])                     # cli ; sti  (STI holds INTR off for one instruction)
            else:
                self.ins([op], a66=(op >= 0x91 and op <= 0x99))
        elif k < 0.62:
            c = r.randrange(5)
            if c == 0:
                self.emit([0xD4] + self.imm(1))
            elif c == 1:
                self.emit([0xD5] + self.imm(1))
            elif c == 2:
                # (with 67 EBX is cleaned first: 86Box does not limit-check XLAT, hardware does)
                a32 = r.random() < 0.1
                p = ([0x67] if a32 else []) + ([r.choice(SEGPFX)] if r.random() < 0.3 else [])
                self.emit(([0x66, 0x0F, 0xB7, 0xDB] if a32 else []) + p + [0xD7])
            elif c == 3:
                op = r.choice([0x84, 0x85, 0x86, 0x87, 0xA8, 0xA9])
                if op >= 0xA8:
                    self.ins([op], w=bool(op & 1), imm='z' if op & 1 else 'b')
                else:
                    self.ins([op], mode='reg' if op >= 0x86 and self.nw else 'any', w=bool(op & 1),
                             lock=(op >= 0x86))
            else:
                self.ins([0xD8 + r.randrange(8)], reg=r.randrange(8), mode='any', a66=False)
        elif k < 0.70:    # string ops with a small count
            op = r.choice([0xA4, 0xA5, 0xA6, 0xA7, 0xAA, 0xAB, 0xAC, 0xAD, 0xAE, 0xAF, 0x6C, 0x6D, 0x6E, 0x6F])
            as32 = r.random() < 0.1
            cnt = r.randrange(0, 12)
            p = [r.choice([0xF2, 0xF3])] if r.random() < 0.7 else []
            if r.random() < 0.3:
                p.append(r.choice(SEGPFX))
            if (op & 1) and r.random() < 0.3:
                p.append(0x66)
            if as32:
                p.append(0x67)
            r.shuffle(p)
            # (mov ecx with a 67 prefix: the count register is ECX)
            ld = [0x66, 0xB9, cnt, 0, 0, 0] if as32 else [0xB9, cnt, 0]
            self.emit(ld + p + [op])
        elif k < 0.76:    # 186: IMUL imm, BOUND
            c = r.randrange(3)
            if c == 0:
                self.ins([0x69], mode='any', imm='z')
            elif c == 1:
                self.ins([0x6B], mode='any', imm='b')
            else:
                self.ins([0x62], mode='mem')
        elif k < 0.775:   # system registers (real mode)
            self.system()
        elif k < 0.97:    # 386 / 486 two-byte opcodes
            c = r.randrange(12)
            if c == 0:
                self.ins([0x0F, 0x90 + r.randrange(16)], reg=r.randrange(8), mode='any', w=False, a66=False)
            elif c == 1:
                op = r.choice([0xB6, 0xB7, 0xBE, 0xBF])
                self.ins([0x0F, op], mode='any', regw=True, rmw=bool(op & 1))
            elif c == 2:
                self.ins([0x0F, r.choice([0xA3, 0xAB, 0xB3, 0xBB])], mode='any', lock=True)
            elif c == 3:
                self.ins([0x0F, 0xBA], reg=r.randrange(4, 8), mode='any', imm='b', lock=True)
            elif c == 4:
                self.ins([0x0F, r.choice([0xBC, 0xBD])], mode='any')
            elif c == 5:  # SHLD / SHRD imm8: a 16-bit count above 16 is undefined
                os32 = r.random() < 0.4
                self.ins([0x0F, r.choice([0xA4, 0xAC])], mode='any', os=os32,
                         imm=[r.randrange(32) if os32 else r.randrange(17)])
            elif c == 6:  # ... by CL
                os32 = r.random() < 0.4
                self.ins([0x0F, r.choice([0xA5, 0xAD])], mode='any', os=os32,
                         pre=[0xB1, r.randrange(32) if os32 else r.randrange(17)])
            elif c == 7:
                self.ins([0x0F, 0xAF], mode='any')
            elif c == 8:
                op = r.choice([0xC0, 0xC1])
                self.ins([0x0F, op], mode='any', w=bool(op & 1), lock=True)
            elif c == 9:
                op = r.choice([0xB0, 0xB1])
                self.ins([0x0F, op], mode='any', w=bool(op & 1), lock=True)
            elif c == 10:
                self.emit([0x66, 0x0F, 0xC8 + self.rw()])
            else:         # LES / LDS / LSS / LFS / LGS from a far pointer built at DS:a
                os32 = r.random() < 0.3
                a = r.randrange(0xFFF0)
                op, sg = r.choice([([0xC4], None), ([0xC5], None), ([0x0F, 0xB4], None), ([0x0F, 0xB5], None),
                                   ([0x0F, 0xB2], SS)])
                sg = sg or r.choice(DSEGS)
                sa = a + (4 if os32 else 2)
                self.emit([0xC7, 0x06] + list(struct.pack('<HH', sa, sg)) + ([0x66] if os32 else []) + op +
                          [0x06 | (self.rw() << 3)] + list(struct.pack('<H', a)))
        elif k < 0.985:   # I/O
            c = r.randrange(2)
            if c == 0:
                op = 0xE4 + r.randrange(4)
                self.ins([op], w=bool(op & 1), imm='b')
            else:
                op = r.choice([0xEC, 0xED, 0xEE, 0xEF])
                self.ins([op], w=bool(op & 1))
        else:             # invalid forms: #UD
            c = r.randrange(4)
            if c == 0:
                self.emit([0x0F, 0xFF])
            elif c == 1:
                self.ins([0x63], mode='any', a66=False)                       # ARPL in real mode
            elif c == 2:
                self.ins([0xFE], reg=r.randrange(2, 8), mode='any', w=False)
            else:
                self.emit([0xF0, r.choice([0x90, 0x40, 0xF8, 0x9F])])         # LOCK on a non-lockable instruction

    def system(self):
        r = self.r
        a = r.randrange(0x7FF0)
        o = [0x66] if r.random() < 0.3 else []
        c = r.randrange(10)
        if PM and not R3 and not V86 and c in (1, 2):
            c = 0       # (protected mode: the tables stay; at ring 3 LGDT / LIDT fault)
        if c == 0:      # SGDT / SIDT
            self.emit(o + [0x0F, 0x01, 0x06 | (r.randrange(2) << 3)] + list(struct.pack('<H', a)))
        elif c == 1:    # LGDT (any value: no effect in real mode)
            self.emit([0xC7, 0x06] + list(struct.pack('<HH', a, r.randrange(65536))) +
                      [0x66, 0xC7, 0x06] + list(struct.pack('<HI', a + 2, r.randrange(1 << 32))) +
                      o + [0x0F, 0x01, 0x16] + list(struct.pack('<H', a)))
        elif c == 2:    # LIDT: one of the two vector tables (0, 0x800)
            self.emit([0xC7, 0x06] + list(struct.pack('<HH', a, r.choice([0x3FF, 0xFFFF]))) +
                      [0x66, 0xC7, 0x06] + list(struct.pack('<HI', a + 2, r.choice([0, 0x800]))) +
                      o + [0x0F, 0x01, 0x1E] + list(struct.pack('<H', a)))
        elif c == 3:    # SMSW r / m
            if r.random() < 0.5:
                self.emit(o + [0x0F, 0x01, 0xE0 | self.rw()])
            else:
                self.emit([0x0F, 0x01, 0x26] + list(struct.pack('<H', a)))
        elif c == 4:    # LMSW (PE stays clear; MP / EM / TS random: ESC / WAIT may raise #NM)
            self.emit([0xB8] + list(struct.pack('<H', r.randrange(65536) & 0xFFFE)) + [0x0F, 0x01, 0xF0])
        elif c == 5:
            self.emit([0x0F, 0x06])                                         # CLTS
        elif c == 6:    # MOV r32, CR0 / CR2 / CR3
            self.emit([0x0F, 0x20, 0xC0 | (r.choice([0, 2, 3]) << 3) | self.rw()])
        elif c == 7:    # MOV CR0, r32: PE / PG clear, CD / NW valid
            v = r.randrange(1 << 32) & ~0x80000001
            if PM:
                v |= 1
            if PG:
                v |= 0x80010000
            if (v >> 29) & 3 == 1 or not self.nw:
                v &= ~(1 << 29)
            self.emit([0x66, 0xB8] + list(struct.pack('<I', v)) + [0x0F, 0x22, 0xC0])
        elif c == 8:    # MOV CR2 / CR3, r32
            if PG and r.random() < 0.6:     # (paging: CR3 reloaded with its value)
                x = self.rw()
                self.emit([0x0F, 0x20, 0xD8 | x, 0x0F, 0x22, 0xD8 | x])
            else:
                self.emit([0x0F, 0x22, 0xC0 | ((2 if PG else r.choice([2, 3])) << 3) | self.rw()])
        else:           # undefined CR, INVLPG, ESC / WAIT
            self.emit(r.choice([[0x0F, 0x20, 0xC8 | r.randrange(8)], [0x0F, 0x22, 0xE0 | r.randrange(8)],
                                [0x0F, 0x01, 0x3E] + list(struct.pack('<H', a)), [0x9B],
                                [0xD9, 0xC0 | r.randrange(64)]]))

    # ------------------------------------------------------------ everything
    def one(self):
        r = self.r
        if X87 and r.random() < 0.12:
            return self.x87()
        k = r.random()
        if k < 0.70:
            self.simple()
        elif k < 0.80:    # stack
            c = r.randrange(11)
            if c == 0:
                self.ins([0x50 + r.randrange(8)])
            elif c == 1:
                self.ins([0x58 + self.rw()])
            elif c == 2:
                self.ins([r.choice([[0x06], [0x0E], [0x16], [0x1E], [0x0F, 0xA0], [0x0F, 0xA8]])][0])
            elif c == 3:  # push seg ; pop data seg  (same operand size)
                os = [0x66] if r.random() < 0.3 else []
                self.emit(os + r.choice([[0x06], [0x16], [0x1E], [0x0F, 0xA0], [0x0F, 0xA8]]) +
                          os + r.choice([[0x07], [0x1F], [0x0F, 0xA1], [0x0F, 0xA9]]))
            elif c == 4:
                self.emit([0x16, 0x17] + [r.choice([0x40, 0x90, 0xF8])])       # push ss ; pop ss ; (inhibited boundary)
            elif c == 5:
                self.ins([0xFF], reg=6, mode='any')
            elif c == 6:  # (16-bit addressing: 86Box does not undo the pop when the store faults,
                          #  the 386EX captures of the 80386 suite and the core do)
                if r.random() < 0.5:
                    self.ins([0x8F], reg=0, mode='reg')
                else:
                    self.emit(([r.choice(SEGPFX)] if r.random() < 0.2 else []) + [0x8F, 0x06] +
                              list(struct.pack('<H', r.randrange(0xFFF0))))
            elif c == 7:
                self.ins([r.choice([0x68, 0x6A, 0x9C])][0:1], imm=None) if False else None
                op = r.choice([0x68, 0x6A, 0x9C])
                self.ins([op], imm={0x68: 'z', 0x6A: 'b', 0x9C: None}[op])
            elif c == 8:  # push imm ; popf   (TF clear)
                fl = r.randrange(65536) & ~0x0100
                if IFON and (X87 or r.random() < 0.8):     # (--x87: always, a NE = 0 freeze needs IRQ 13)
                    fl |= 0x0200
                if r.random() < 0.3:
                    self.emit([0x66, 0x68] + list(struct.pack('<I', fl | (r.randrange(4) << 16))) + [0x66, 0x9D])
                else:
                    self.emit([0x68] + list(struct.pack('<H', fl)) + [0x9D])
            elif c == 9:
                self.ins([r.choice([0x60, 0x61])])
            else:         # enter n, level ; leave
                os = [0x66] if r.random() < 0.3 else []
                # (level > 1 reads the old frame at BP - 2k / 4k: BP is set from SP so that it does not
                #  wrap, 86Box does not limit-check those reads)
                lv = r.choice([0, 0, 1, 1, 2, 3, 5])
                self.emit(([0x89, 0xE5] if lv > 1 else []) + os + [0xC8, r.randrange(0, 64) * 2, 0, lv] + os + [0xC9])
        elif k < 0.90:    # conditional / loop branches
            c = r.randrange(6)
            if c == 0:
                self.branch([0x70 + r.randrange(16)], 1)
            elif c == 1:
                self.branch([0x0F, 0x80 + r.randrange(16)], 2)
            elif c == 2:
                self.branch([0x66, 0x0F, 0x80 + r.randrange(16)], 4)
            elif c == 3:
                self.emit([0xB9, r.randrange(0, 6), 0])
                self.branch([0xE0 + r.randrange(4)], 1)
            elif c == 4:
                self.emit([0x66, 0xB9, r.randrange(0, 6), 0, 0, 0])
                self.branch([0x67, 0xE0 + r.randrange(4)], 1)
            else:
                self.branch([0xEB], 1)
        elif k < 0.96:    # jumps / calls
            c = r.randrange(8)
            if c == 0:
                self.branch([0xE9], 2)
            elif c == 1:
                self.branch([0x66, 0xE9], 4)
            elif c == 2:
                self.branch([0xE8], 2)
            elif c == 3:  # mov bx, target ; jmp / call bx
                self.items.append(('abs', bytes([0xBB]), bytes([0xFF, r.choice([0xD3, 0xE3])])))
            elif c == 4:  # jmp far CS:target
                self.items.append(('abs', bytes([0xEA]), struct.pack('<H', CS)))
            elif c == 5:  # call L ; jmp over ; L: body ; ret
                self.callret(False, r.random() < 0.3)
            elif c == 6:  # push cs ; call L ; jmp over ; L: body ; retf
                self.callret(True, False)
            else:         # mov [disp16], target ; jmp / call [disp16]
                a = r.randrange(0xFFF0)
                self.items.append(('abs', bytes([0xC7, 0x06]) + struct.pack('<H', a),
                                   bytes([0xFF, r.choice([0x16, 0x26])]) + struct.pack('<H', a)))
        else:             # software interrupts
            c = r.randrange(3)
            if c == 0:
                self.emit([0xCC])
            elif c == 1:
                # (protected mode: not the vectors of exceptions with an error code, whose handlers
                # drop one that INT n does not push)
                v = r.randrange(256)
                while PM and v in (8, 10, 11, 12, 13, 14, 17):
                    v = r.randrange(256)
                self.emit([0xCD, v])
            else:
                self.emit([0xCE])

    # ------------------------------------------------------------ x87 (--x87)
    def fval(self, fmt):
        """operand bytes with a chosen value: 's' / 'l' / 't' real m32 / m64 / m80, 'w' / 'd' / 'q'
        integer m16 / m32 / m64, 'b' packed BCD m80"""
        r = self.r
        if fmt in 'wdq':
            n = {'w': 2, 'd': 4, 'q': 8}[fmt] * 8
            c = r.randrange(6)
            v = (r.choice([0, 1, -1, 2, 10, -10]) if c == 0 else -(1 << (n - 1)) if c == 1 else
                 (1 << (n - 1)) - 1 if c == 2 else r.randrange(-1000, 1000) if c == 3 else
                 r.randrange(-(1 << (n - 1)), 1 << (n - 1)))
            return list((v & ((1 << n) - 1)).to_bytes(n // 8, 'little'))
        if fmt == 'b':      # (valid digits; an invalid one is undefined on the 486)
            nd = r.choice([0, 1, 2, 5, 9, 17, 18, 18])
            d = [r.randrange(10) if i < nd else 0 for i in range(18)]
            v = sum(x << (4 * i) for i, x in enumerate(d)) | (r.randrange(2) << 79)
            return list(v.to_bytes(10, 'little'))
        E, M = {'s': (8, 23), 'l': (11, 52), 't': (15, 63)}[fmt]
        bias, emax = (1 << (E - 1)) - 1, (1 << E) - 1
        j = (1 << 63) if fmt == 't' else 0           # (m80: the explicit integer bit)
        frac = r.randrange(1 << M) if r.random() < 0.7 else r.randrange(256) << (M - 8)
        c = r.randrange(17)
        if c < 6:
            e, f = bias + r.randrange(-40, 40), j | frac
        elif c < 8:     # anywhere, mostly at the ends of the range
            e = r.choice([1, 2, emax - 1, emax - 2, r.randrange(1, emax)])
            f = j | frac
        elif c == 8:    # at the m32 / m64 range ends (overflow / underflow when rounded to them)
            e = bias + r.choice([127, 128, -126, -127, -149, -150, 1023, 1024, -1022, -1023, -1074, -1075])
            e = min(max(e, 1), emax - 1)
            f = j | frac
        elif c == 9:
            e, f = 0, 0
        elif c == 10:   # denormal (m80: J clear, else a pseudo-denormal)
            e, f = 0, (frac or 1) | (j if r.random() < 0.2 else 0)
        elif c == 11:
            e, f = emax, j
        elif c == 12:   # QNaN
            e, f = emax, j | (1 << (M - 1)) | (frac >> 1)
        elif c == 13:   # SNaN
            e, f = emax, j | ((frac >> 1) or 1)
        elif c == 14:   # m80 unsupported: unnormal, pseudo-infinity / NaN (else any bits)
            if fmt == 't':
                e, f = r.choice([emax, r.randrange(1, emax)]), frac
            else:
                e, f = r.randrange(emax + 1), frac
        elif c == 15:   # small exact values
            v = r.choice([1, 2, 3, 5, 10, 100])
            e, f = bias + v.bit_length() - 1, (j | (v << (M + 1 - v.bit_length()))) & ((1 << (M + (1 if j else 0))) - 1) | j
        else:
            return [r.randrange(256) for _ in range({'s': 4, 'l': 8, 't': 10}[fmt])]
        v = (r.randrange(2) << (E + M + (1 if j else 0))) | (e << (M + (1 if j else 0))) | f
        return list(v.to_bytes({'s': 4, 'l': 8, 't': 10}[fmt], 'little'))

    def x87cw(self):
        """a control word: exception masks all / none / some, random PC / RC"""
        r = self.r
        if r.random() < 0.08:
            return r.randrange(65536)
        c = r.randrange(4)
        m = 0x3F if c == 0 else 0 if c == 1 else r.randrange(64) if c == 2 else 0x3F & ~(1 << r.randrange(6))
        return m | 0x40 | (r.choice([0, 2, 3, 3]) << 8) | (r.randrange(4) << 10)

    def wr(self, sp, a, v):
        """MOVs that write the bytes v at sp:[a]"""
        b, i = [], 0
        while i < len(v):
            if len(v) - i >= 4:
                b += sp + [0x66, 0xC7, 0x06] + list(struct.pack('<H', a + i)) + v[i:i + 4]
                i += 4
            elif len(v) - i >= 2:
                b += sp + [0xC7, 0x06] + list(struct.pack('<H', a + i)) + v[i:i + 2]
                i += 2
            else:
                b += sp + [0xC6, 0x06] + list(struct.pack('<H', a + i)) + v[i:i + 1]
                i += 1
        return b

    def x87op(self, sp, a):
        """one x87 instruction at sp:[a] (with the operand it loads written first)"""
        r = self.r
        m = lambda reg: [(reg << 3) | 6] + list(struct.pack('<H', a))
        w = [0x9B] if r.random() < 0.3 else []      # (the waiting form of a no-wait one)
        o = [0x66] if r.random() < 0.4 else []      # (env / save: the 32-bit format)
        c = r.randrange(24)
        if c < 5:       # loads
            k = r.choice('slttwdqb')
            op, reg = {'s': (0xD9, 0), 'l': (0xDD, 0), 't': (0xDB, 5), 'w': (0xDF, 0), 'd': (0xDB, 0),
                       'q': (0xDF, 5), 'b': (0xDF, 4)}[k]
            return self.wr(sp, a, self.fval(k)) + sp + [op] + m(reg)
        if c < 9:       # arithmetic / compare with a memory operand
            k = r.choice('slwd')
            return self.wr(sp, a, self.fval(k)) + sp + [{'s': 0xD8, 'l': 0xDC, 'w': 0xDE, 'd': 0xDA}[k]] + \
                m(r.randrange(8))
        if c < 14:      # register forms (mostly defined ones)
            op = r.choice([0xD8, 0xD8, 0xDC, 0xDC, 0xDE, 0xDE, 0xD9, 0xD9, 0xD9, 0xDD, 0xDA, 0xDB, 0xDF])
            mr = 0xC0 | r.randrange(64)
            if op == 0xDA and r.random() < 0.7:
                mr = 0xE9
            elif op == 0xDB and r.random() < 0.7:
                mr = 0xE0 | r.randrange(5)
            elif op == 0xDF and r.random() < 0.5:
                mr = 0xE0
            return [op, mr]
        if c < 18:      # stores
            op, reg = r.choice([(0xD9, 2), (0xD9, 3), (0xDD, 2), (0xDD, 3), (0xDB, 7), (0xDF, 2), (0xDF, 3),
                                (0xDB, 2), (0xDB, 3), (0xDF, 7), (0xDF, 6)])
            return sp + [op] + m(reg)
        if c == 18:     # status / control word
            return w + r.choice([[0xDF, 0xE0], sp + [0xDD] + m(7), sp + [0xD9] + m(7)])
        if c == 19:     # FLDCW
            return self.wr(sp, a, list(struct.pack('<H', self.x87cw()))) + sp + [0xD9] + m(5)
        if c == 20:     # FNINIT / FNCLEX
            return w + [0xDB, r.choice([0xE2, 0xE3])]
        if c == 21:     # FNSTENV / FNSAVE, a new CW / SW (in the image) maybe, FLDENV / FRSTOR
            sv = r.random() < 0.4
            b = w + o + sp + [0xDD if sv else 0xD9] + m(6)
            if r.random() < 0.5:
                b += self.wr(sp, a, list(struct.pack('<H', self.x87cw())))
            if r.random() < 0.3:
                b += self.wr(sp, a + (4 if o else 2), list(struct.pack('<H', r.randrange(65536))))
            return b + o + sp + [0xDD if sv else 0xD9] + m(4)
        if c == 22:     # FLDENV / FRSTOR from what is there
            return o + sp + [r.choice([0xD9, 0xDD])] + m(4)
        return [0x9B]   # WAIT

    def x87(self):
        """an x87 item: (FNINIT / FLDCW) 1-4 instructions at one or two addresses (FNSTSW AX / WAIT),
        sometimes CR0.NE flipped (ring 0)"""
        r = self.r
        sp = [r.choice([0x26, 0x3E, 0x64, 0x65])] if r.random() < 0.3 else []
        a = r.randrange(0xFF00)
        b = []
        if r.random() < 0.15:
            b += r.choice([[0xDB, 0xE3], [0x9B, 0xDB, 0xE3]])
            if r.random() < 0.7:
                b += self.wr(sp, a, list(struct.pack('<H', self.x87cw()))) + sp + [0xD9, 0x2E] + list(struct.pack('<H', a))
        for _ in range(r.randrange(1, 5)):
            if r.random() < 0.3:
                a = r.randrange(0xFF00)
            b += self.x87op(sp, a)
        if r.random() < 0.2:
            b += r.choice([[0x9B], [0xDF, 0xE0]])
        if r.random() < 0.06 and not R3 and not V86:      # mov eax, cr0 ; xor eax, 20h (NE) ; mov cr0, eax
            b += [0x0F, 0x20, 0xC0, 0x66, 0x35, 0x20, 0, 0, 0, 0x0F, 0x22, 0xC0]
        self.emit(b)

    def callret(self, far, os32):
        r = self.r
        g2 = Gen(r.randrange(1 << 30))
        g2.nw = self.nw
        for _ in range(r.randrange(0, 4)):
            g2.simple()
        body = b''.join(xform(x[1]) for x in g2.items)
        o = [0x66] if os32 else []
        n = 4 if os32 else 2
        pk = '<i' if os32 else '<h'
        ret = xform(bytes(o + [0xCB if far else 0xC3]))
        jmp = xform(bytes(o + [0xE9] + [0] * n))
        jmp = jmp[:-n] + struct.pack(pk, len(body) + len(ret))
        call = xform(bytes(o + [0xE8] + [0] * n))
        call = (xform(bytes([0x0E])) if far else b'') + call[:-n] + struct.pack(pk, len(jmp))
        self.items.append(('bx', call + jmp + body + ret))         # (already in final form)

    def final(self, it):
        """an item in its final form ('bx' -> 'b'; D32: prefixes toggled, see xform)"""
        if it[0] == 'bx':
            return ('b', it[1])
        if not D32:
            return it
        if it[0] == 'b':
            return ('b', xform(it[1]))
        if it[0] == 'br':
            return ('br', tog(it[1]), it[2])
        pre, suf = it[1], it[2]                 # 'abs': the suffix of a far JMP is its selector
        far = pre[-1] == 0xEA
        return ('abs', tog(pre), suf if far else tog(suf))

    def build(self, limit):
        r = self.r
        size = 0
        while size < limit:
            n = len(self.items)
            self.one()
            self.items[n:] = [self.final(it) for it in self.items[n:]]
            for it in self.items[n:]:
                size += len(it[1]) + (it[2] if it[0] == 'br' else 2 + len(it[2]) if it[0] == 'abs' else 0)
        addr = 0
        starts = []
        for it in self.items:
            starts.append(addr)
            addr += len(it[1]) + (it[2] if it[0] == 'br' else 2 + len(it[2]) if it[0] == 'abs' else 0)
        assert addr < H_FAULT - 16, addr
        self.starts, self.end = starts, addr       # (tests/rstate.py: its own resume table)
        code = bytearray(b'\x90' * 0x10000)
        for a, it in zip(starts, self.items):
            if it[0] == 'b':
                code[a:a + len(it[1])] = it[1]
            elif it[0] == 'br':
                nxt = a + len(it[1]) + it[2]
                cands = [s for s in starts if -128 <= s - nxt <= 127] if it[2] == 1 else starts
                d = r.choice(cands) - nxt
                # (a 16-bit displacement wraps inside the 64 KB segment)
                code[a:nxt] = it[1] + (struct.pack('<b', d) if it[2] == 1 else struct.pack('<H', d & 0xFFFF)
                                       if it[2] == 2 else struct.pack('<i', d))
            else:
                b = it[1] + struct.pack('<H', r.choice(starts)) + it[2]
                code[a:a + len(b)] = b
        if D32:     # (jmp rel16 with 66 in 32-bit code)
            code[addr:addr + 4] = bytes([0x66, 0xE9]) + struct.pack('<H', -(addr + 4) & 0xFFFF)
        else:
            code[addr:addr + 3] = bytes([0xE9]) + struct.pack('<H', -(addr + 3) & 0xFFFF)   # back to the start
        # fault handler: resume at the next entry of a table of instruction starts
        h = bytes([0x53, 0x55, 0x89, 0xE5,                                  # push bx ; push bp ; mov bp, sp
                   0x2E, 0x8B, 0x1E]) + struct.pack('<H', H_CTR) + \
            bytes([0x43, 0x43, 0x81, 0xE3, 0xFE, 0x01,                      # inc bx ; inc bx ; and bx, 1FE
                   0x2E, 0x89, 0x1E]) + struct.pack('<H', H_CTR) + \
            bytes([0x2E, 0x8B, 0x9F]) + struct.pack('<H', H_TABLE) + \
            bytes([0x89, 0x5E, 0x04, 0x5D, 0x5B, 0xCF])                     # mov [bp+4], bx ; pop bp ; pop bx ; iret
        if PM:
            # (protected mode: CS is not writable; the counter lives in the data segment 3000)
            h = bytes([0x53, 0x55, 0x1E, 0x89, 0xE5,                    # push bx ; push bp ; push ds ; mov bp, sp
                       0xBB, 0x00, 0x30, 0x8E, 0xDB,                      # mov bx, 3000 ; mov ds, bx
                       0x8B, 0x1E]) + struct.pack('<H', H_CTR) + \
                bytes([0x43, 0x43, 0x81, 0xE3, 0xFE, 0x01,                  # inc bx ; inc bx ; and bx, 1FE
                       0x89, 0x1E]) + struct.pack('<H', H_CTR) + \
                bytes([0x2E, 0x8B, 0x9F]) + struct.pack('<H', H_TABLE) + \
                bytes([0x89, 0x5E, 0x06, 0x1F, 0x5D, 0x5B, 0xCF])         # mov [bp+6], bx ; pop ds ; pop bp ; pop bx ; iret
            if V86:     # (32-bit gates: EIP, CS, EFLAGS, ESP, SS, ES, DS, FS, GS; back to V86 by IRETD)
                h = h[:-1] + bytes([0x66, 0xCF])
        code[H_FAULT:H_FAULT + len(h)] = h
        for i in range(256):
            code[H_TABLE + 2 * i:H_TABLE + 2 * i + 2] = struct.pack('<H', r.choice(starts))
        code[H_CTR:H_CTR + 2] = b'\0\0'
        if X87:     # #MF: FNCLEX, restart;  IRQ 13: FNCLEX / OUT F0h (IGNNE#) / both;  #NM: CR0.EM / TS cleared, restart
            ir = [0x66, 0xCF] if V86 else [0xCF]
            code[H_MF:H_MF + 2 + len(ir)] = bytes([0xDB, 0xE2] + ir)
            i13 = [[0xDB, 0xE2], [0x50, 0xB0, 0x00, 0xE6, 0xF0, 0x58],
                   [0x50, 0xB0, 0x00, 0xE6, 0xF0, 0x58, 0xDB, 0xE2]][self.i13] + ir
            code[H_I13:H_I13 + len(i13)] = bytes(i13)
            nm = [0x66, 0x50, 0x0F, 0x20, 0xC0, 0x66, 0x83, 0xE0, 0xF3, 0x0F, 0x22, 0xC0, 0x66, 0x58] + ir
            code[H_NM:H_NM + len(nm)] = bytes(nm)
        code[H_IRET] = 0xCF
        if V86:
            code[H_IRET:H_IRET + 2] = bytes([0x66, 0xCF])
        if PM:
            # prologue: pushf, cli, push eax, lgdt / lidt cs:[..], CR0.PE, pop eax, then 1000:0000 and the
            # flags by IRET (no interrupt between LIDT and the program: in real mode the IDTR moves the
            # vector table; between POPF and a far JMP CS would still be the real-mode one)
            pro = bytes([0x9C, 0xFA, 0x66, 0x50, 0x2E, 0x66, 0x0F, 0x01, 0x16]) + struct.pack('<H', H_GDTR) + \
                  bytes([0x2E, 0x66, 0x0F, 0x01, 0x1E]) + struct.pack('<H', H_IDTR)
            if PG:      # CR3, then PE | WP | PG
                pro += bytes([0x66, 0xB8]) + struct.pack('<I', PD_ADDR) + bytes([0x0F, 0x22, 0xD8]) + \
                       bytes([0x0F, 0x20, 0xC0, 0x66, 0x0D]) + struct.pack('<I', 0x80010001)
            else:
                pro += bytes([0x0F, 0x20, 0xC0, 0x0C, 0x01])
            if V86:     # TR, then V86 by IRETD: GS FS DS ES SS ESP, EFLAGS (VM, random IOPL), CS, EIP (EAX not kept)
                fl = 0x20002 | (0x0200 if IFON else 0) | (r.randrange(2) << 10) | (r.choice([0, 3]) << 12)
                pro = bytes([0xFA]) + pro[4:]
                pro += bytes([0x0F, 0x22, 0xC0, 0xB8, 0x68, 0x00, 0x0F, 0x00, 0xD8, 0x66, 0x0F, 0xB7, 0xC4])
                for sg in (GS, FS, DS, ES, SS):
                    pro += bytes([0x66, 0x68]) + struct.pack('<I', sg)
                pro += bytes([0x66, 0x50, 0x66, 0x68]) + struct.pack('<I', fl) + bytes([0x66, 0x68]) + \
                       struct.pack('<I', CS) + bytes([0x66, 0x6A, 0x00, 0x66, 0xCF])
            elif R3:    # TR, then the ring by IRET: SS 700r, SP, flags (random IOPL), CS 100r, IP 0 (EAX not kept)
                fl = 0x0002 | (0x0200 if IFON else 0) | (r.randrange(2) << 10) | (r.choice([0, 3]) << 12)
                pro = bytes([0xFA]) + pro[4:]       # (cli; no PUSHF / PUSH EAX: the frame is built below)
                pro += bytes([0x0F, 0x22, 0xC0, 0xB8, 0x68, 0x00, 0x0F, 0x00, 0xD8, 0x89, 0xE0,
                              0x68]) + struct.pack('<H', SS) + bytes([0x50, 0x68]) + struct.pack('<H', fl) + \
                       bytes([0x68]) + struct.pack('<H', CS | RING) + bytes([0x6A, 0x00, 0xCF])
            else:
                pro += bytes([0x0F, 0x22, 0xC0, 0x66, 0x58, 0x68]) + struct.pack('<H', CS) + bytes([0x6A, 0x00, 0xCF])
            assert len(pro) <= H_GDTR - H_PRO, len(pro)
            code[H_PRO:H_PRO + len(pro)] = pro
            code[H_GDTR:H_GDTR + 6] = struct.pack('<HI', 0xB007, 0x80000)
            code[H_IDTR:H_IDTR + 6] = struct.pack('<HI', 0x7FF, 0x8C000)
            # error code stubs: drop it, then the fault handler / IRET
            ec = 4 if V86 else 2            # (a 32-bit gate pushes a dword)
            code[H_EC1:H_EC1 + 6] = bytes([0x83, 0xC4, ec, 0xE9]) + struct.pack('<h', H_FAULT - (H_EC1 + 6))
            code[H_EC2:H_EC2 + 5] = bytes([0x83, 0xC4, ec]) + (bytes([0x66, 0xCF]) if V86 else bytes([0xCF, 0x90]))
        if PG:
            # #PF: PTE of CR2 |= P | W (table through selector 58), INVLPG (flat 50), restart
            pf = bytes([0x66, 0x50, 0x1E,                                   # push eax ; push ds
                        0xB8]) + struct.pack('<H', SEL_PT) + bytes([0x8E, 0xD8,   # mov ax, 58 ; mov ds, ax
                        0x0F, 0x20, 0xD0, 0x66, 0xC1, 0xE8, 0x0C,               # mov eax, cr2 ; shr eax, 12
                        0x67, 0x66, 0x83, 0x0C, 0x85, 0, 0, 0, 0, 0x07,         # or dword [eax*4], 7 (P W U)
                        0xB8]) + struct.pack('<H', SEL_FLAT) + bytes([0x8E, 0xD8,  # mov ax, 50 ; mov ds, ax
                        0x0F, 0x20, 0xD0, 0x67, 0x0F, 0x01, 0x38,               # mov eax, cr2 ; invlpg [eax]
                        0x1F, 0x66, 0x58, 0x83, 0xC4, 0x02, 0xCF])              # pop ds ; pop eax ; add sp, 2 ; iret
            if V86:     # (error code dword; IRETD)
                pf = pf[:-4] + bytes([0x83, 0xC4, 0x04, 0x66, 0xCF])
            code[H_PF:H_PF + len(pf)] = pf
        return bytes(code)


def main():
    av = [x for x in sys.argv if not x.startswith('--')]
    out, seed = av[1], int(av[2])
    nret = int(av[3]) if len(av) > 3 else 3000
    g = Gen(seed)
    code = g.build(0xC000)
    r = random.Random(seed ^ 0x5A5A)
    gpr = [r.randrange(1 << 32) if r.random() < 0.5 else r.randrange(1 << 16) for _ in range(8)]
    gpr[4] = r.randrange(65536) & 0xFFFE
    seg = [ES, CS, SS, DS, FS, GS]
    ivt = [H_FAULT if v in FAULT_VECS else H_IRET for v in range(256)]
    if PM:          # (vectors with an error code: through a stub that drops it)
        # (#TS #NP #SS #GP #AC: drop the error code and resume elsewhere; a restart would fault again)
        ivt = [H_EC1 if v in (10, 11, 12, 13, 17) else H_EC2 if v == 14 else ivt[v] for v in range(256)]
    if PG:
        ivt[14] = H_PF
    if X87:
        ivt[7], ivt[16], ivt[0x75] = H_NM, H_MF, H_I13
    with open(out, 'wb') as f:
        kind = b'V' if V86 else (b'WQY' if D32 else b'UPX')[3 - RING:4 - RING] if R3 else b'D' if D32 else b'3'
        f.write(((b'RPG' if PG else b'RPM') + kind if PM else b'R386') + struct.pack('<II', seed, nret) + struct.pack('<8I', *gpr) +
                struct.pack('<6H', *seg) + struct.pack('<II', H_PRO if PM else 0, 0x0002 | (r.randrange(2) << 10) | (0x0200 if IFON else 0)) +
                struct.pack('<256H', *ivt) + code)


if __name__ == '__main__':
    main()

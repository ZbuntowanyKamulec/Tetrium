#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
"""TetriumDX x87 FPU: bit-accurate model of the datapath and microsequencer.

This is the specification of rtl/tetrium_fpu*.sv: every microcode operation below is one
hardware operation.  It runs the microcode of fpucode.py against x87vec vectors (86Box).

Datapath registers X, Y, R (unpacked): sign s, exponent e (extended bias 16383, 18-bit signed),
significand m (68 bits: m[67] carry, m[66] integer bit J, m[65:3] fraction, m[2:0] guard, round,
sticky), class c.  X and Y also keep the raw 80-bit word they were loaded from (copies).
Multiplier (MS): 68 x 68 bits, written 2 cycles after the launch.  Shifter: 68 bits right (sticky) or left
(NORM, by bit reversal), written 1 cycle after the launch; NORM R / RX / RY in the word's own cycle when
the registered leading-zero count of R is valid (lz_ok: no R.m write and no MS operation the cycle before).

usage: fpmodel.py vectors.txt [-v] [-n N]
"""
import sys
import fpucode as F

M68 = (1 << 68) - 1
TRACE = bool(__import__('os').environ.get('FPTRACE'))
ZERO, DEN, NORM, INF, QNAN, SNAN, UNS = range(7)
CLSN = ['zero', 'den', 'norm', 'inf', 'qnan', 'snan', 'uns']
MUL_LAT = 2                     # (MUL: written 2 cycles after the launch)
SH_LAT = 1                      # (a shift: ALIGN, DENR, MOV R,Y; NORM R / RX / RY without lz_ok)
NRM_LAT = 2                     # (NORM X / Y: the count of the operand first)
# (operations whose executed word may write R.m: lz_ok cleared for the next word)
RW_OPS = ('ADD', 'NEGR', 'DIVL', 'RND', 'RNDF', 'KON', 'MOV', 'QUIET', 'OVFR', 'DIVI', 'RNDW')
MS_OPS = ('ALIGN', 'NORM', 'MUL', 'DENR', 'MOV')


class Reg:
    __slots__ = ('s', 'e', 'm', 'c', 'raw')

    def __init__(self, s=0, e=0, m=0, c=ZERO, raw=0):
        self.s, self.e, self.m, self.c, self.raw = s, e, m, c, raw

    def copy(self):
        return Reg(self.s, self.e, self.m, self.c, self.raw)


def unpack80(se, sig):
    s, E, J = se >> 15, se & 0x7FFF, sig >> 63
    raw = (se << 64) | sig
    if E == 0:
        return Reg(s, 0 if sig == 0 else 1, sig << 3, ZERO if sig == 0 else DEN, raw)
    if not J:
        return Reg(s, E, sig << 3, UNS, raw)
    if E == 0x7FFF:
        if (sig << 1) & ((1 << 64) - 1) == 0:
            return Reg(s, E, sig << 3, INF, raw)
        return Reg(s, E, sig << 3, QNAN if (sig >> 62) & 1 else SNAN, raw)
    return Reg(s, E, sig << 3, NORM, raw)


def mem_format(op, modrm):
    """the memory operand of an instruction: 32 / 64 / 80 (float), 'i16' / 'i32' / 'i64', None"""
    reg = (modrm >> 3) & 7
    if modrm >= 0xC0:
        return None
    return {0: 32, 4: 64, 2: 'i32', 6: 'i16'}.get(op) or \
        {(1, 0): 32, (5, 0): 64, (3, 5): 80, (3, 0): 'i32', (7, 0): 'i16', (7, 5): 'i64', (7, 4): 'bcd'}.get((op, reg))


def int_size(op, modrm):
    """FIST(P) / FILD: integer size in bits"""
    return {7: 16, 3: 32, 2: 32, 6: 16}[op] if not (op == 7 and (modrm >> 3) & 7 in (5, 6, 7)) else 64


def unpack_int(v, fmt):
    """integer memory operand -> DEN-class value: m16 / m32 sign-extended in the high dword (the
    integration's layout), the sign also in m[67]; exponent 403Eh - 32 / 403Eh"""
    bits = int(fmt[1:])
    v &= (1 << bits) - 1
    if v >> (bits - 1):
        v -= 1 << bits
    if bits < 64:
        v64, e = (v << 32) & ((1 << 64) - 1), 0x403E - 32
    else:
        v64, e = v & ((1 << 64) - 1), 0x403E
    if v64 == 0:
        return Reg(0, 0, 0, ZERO)
    return Reg(0, e, (v64 << 3) | ((v64 >> 63) << 67), DEN)


def unpack_mem(v, bits):
    """32 / 64-bit memory operand -> unpacked extended (denormals unnormalized, class DEN)"""
    eb, mb = (8, 23) if bits == 32 else (11, 52)
    bias, emax = (1 << (eb - 1)) - 1, (1 << eb) - 1
    s, e, f = v >> (bits - 1), (v >> mb) & emax, v & ((1 << mb) - 1)
    sh = 63 - mb
    if e == 0:
        if f == 0:
            return Reg(s, 0, 0, ZERO)
        return Reg(s, 16383 - bias + 1, (f << sh) << 3, DEN)
    sig = (1 << 63) | (f << sh)
    if e == emax:
        if f == 0:
            return Reg(s, 0x7FFF, sig << 3, INF)
        return Reg(s, 0x7FFF, sig << 3, QNAN if (f >> (mb - 1)) & 1 else SNAN)
    return Reg(s, e - bias + 16383, sig << 3, NORM)


def pack80(r):
    J = (r.m >> 66) & 1
    s = r.s
    if r.e == 0x7FFF:
        ex = 0x7FFF
    else:
        # (an unmasked underflow beyond the bias: softfloat ORs the 16-bit exponent into the sign / exponent)
        ex = (r.e & 0x7FFF) if J else 0
        s |= (r.e >> 15) & J
    return (s << 15) | ex, (r.m >> 3) & ((1 << 64) - 1)


def pack_mem(r, fmt):
    """S32 / S64 / S80 -> (value, bytes)"""
    if fmt == 3:
        se, sig = pack80(r)
        return (se << 64) | sig, 10
    eb, mb, nb = (8, 23, 4) if fmt == 1 else (11, 52, 8)
    bias, emax = (1 << (eb - 1)) - 1, (1 << eb) - 1
    J = (r.m >> 66) & 1
    frac = (r.m >> (66 - mb)) & ((1 << mb) - 1)
    if r.e == 0x7FFF:
        ex = emax
    else:
        B = r.e - 16383 + bias
        ex = B if J else 0
        assert 0 <= ex < emax, 'pack_mem exponent %d' % B
    return (r.s << (eb + mb)) | (ex << mb) | frac, nb


def unpack83(w):
    """a register RAM word (s, e[14:0], m[66:0]): the 80-bit unpacker and the three low bits"""
    r = unpack80(w >> 67, (w >> 3) & ((1 << 64) - 1))
    r.m |= w & 7
    return r


def jam(m, d):
    if d <= 0:
        return m
    if d >= 68:
        return 1 if m else 0
    return (m >> d) | (1 if m & ((1 << d) - 1) else 0)


# rounding format -> (precision, format bias, emax, register destination, unmasked bias adjust)
def rfmt(fmt, cw):
    if fmt == 5:                    # (FIX: no rounding, RNDF renormalizes the carry)
        return None, 1, 0x7FFF, True, 0
    if fmt == 3:                    # (integer store: 64 bits at the integer position, exponent 403Eh)
        return 64, -62, 0x7FFF, False, 0
    if fmt == 0:
        return {0: 24, 1: 64, 2: 53, 3: 64}[(cw >> 8) & 3], 16383, 0x7FFF, True, 0x6000
    if fmt in (4, 7):               # (P64: extended, 64 bits; P64C: also chopped)
        return 64, 16383, 0x7FFF, True, 0x6000
    if fmt == 1:
        return 24, 127, 0xFF, False, 192
    return 53, 1023, 0x7FF, False, 1536


def swbits(pend):
    """pending exceptions (C1 in bit 7) -> status word bits"""
    return (pend & 0x7F) | ((pend & 0x80) << 2)


def would_write(pend, cw, store):
    """86Box FPU_exception_record() == 0 for these pending exceptions"""
    exc = swbits(pend)
    unm = exc & ~cw & 0x3F
    if exc & (F.IE | F.ZE):
        return (unm & (F.IE | F.ZE)) == 0
    if exc & F.DE and unm & F.DE:
        return False
    unm &= ~F.PE
    return not (store and unm & (F.UE | F.OE))


def commit(swd, pend, cw, store):
    """the status word after the instruction (C1 cleared at its start, then FPU_exception_record)"""
    swd &= ~0x200
    old = swd
    exc = swbits(pend)
    unm = exc & ~cw & 0x3F
    if exc & (F.IE | F.ZE):
        unm &= F.IE | F.ZE
    if unm:
        swd |= 0x8080
    if exc & F.IE:
        swd |= exc
        if exc & F.SF and not exc & 0x200:
            swd &= ~0x200
        return swd
    if exc & F.ZE:
        return swd | F.ZE
    if exc & F.DE:
        swd |= F.DE
        if unm & F.DE:
            return swd
    swd |= exc
    if exc & F.PE and not exc & 0x200:
        swd &= ~0x200
    unm &= ~F.PE
    if unm & (F.UE | F.OE) and store:
        swd &= ~0x200
        if not old & F.PE:
            swd &= ~F.PE
    return swd


class FPU:
    def __init__(self, words, labels):
        self.words, self.labels = words, labels
        self.disp = F.dispatch_table(labels)

    # ------------------------------------------------ one instruction
    def run(self, st, op, modrm, mem, items=()):
        """st: dict(cw, sw, top, empty, regs[8] as (se, sig)); op: 0-7 (D8-DF); mem: 80-bit int; items: the
        stream in (FLDENV / FRSTOR: MIN). Returns (state, memory bytes written or None, cycles); self.outs:
        every store (FSTENV / FSAVE: the stream out)"""
        self.items, self.outs, self.std = list(items), [], 0     # (std: the store data register, cleared)
        self.lm, self.b0r, self.idirty, self.min_cyc = 0, 0, -9, -9
        self.ld2_cyc = -9               # (the last executed LD2: a MUL X * Y right after has its operands in the multiplier)
        self.ld2_al = False             # (... and X.e >= Y.e, both raw exponents nonzero: an ALIGN right after shifts at once)
        self.ibig = False               # (LD XR PD: X.e > 403Eh, the RTL's ibig_q: STM INTN stores the indefinite)
        self.cw, self.sw, self.top, self.empty = st['cw'], st['sw'], st['top'], st['empty']
        self.rf = list(st['regs'])
        self.i, self.mem = F.dispatch_ii(op, modrm), mem
        self.fmt, self.fmt_cyc = F.dispatch_fmt(op, modrm), -9     # (the rounding format and its last change)
        self.qh, self.rem, self.cnt, self.rzf = 0, False, 0, False
        self.um = None                  # (XEXP: the memory operand replaced)
        self.kmode = op == 1 and (modrm >> 3) == 0x1D     # (FLD constant: ST(i) reads the constant table)
        self.mf = mem_format(op, modrm)
        self.isize = int_size(op, modrm) if op in (2, 3, 6, 7) else 16 if (op, modrm) == (1, 0xFD) else 0
        self.istore = modrm < 0xC0 and (op, (modrm >> 3) & 7) in ((3, 2), (3, 3), (7, 2), (7, 3), (7, 7))
        self.mcls = self.ldmem().c
        self.X, self.Y, self.R = Reg(), Reg(), Reg()
        self.pend, self.sf, self.ovf, self.denc, self.dmode, self.tiny = 0, False, False, False, False, False
        self.rnf = False                # (RND: the largest exponent without overflow: rounded by RNDF)
        self.uadj = self.oadj = self.cmpq = self.negp = False
        self.sq, self.dstk, self.md = False, False, 0      # (DIVI / DIVL: sqrt, sticky, shift counter ms_d)
        self.last_rw = None
        self.zadd = False
        self.lzc = True
        self.lzok = True                # (lz_ok: the registered leading-zero count of R.m is valid)
        self.rcyc = -9                  # (the last cycle of the last operation that wrote R)
        self.dirty = -9                 # (cycle of the last register stack / TOP change)
        self.lt = self.gt = self.borrow = False
        self.S, self.snb = None, 0
        self.ka = self.kb = False       # (the ports read the K table at kpa / kpb)
        self.kpa = self.kpb = 0
        self.temps, self.tdirty = {}, -9    # (T0-T3 written by this instruction; the last write)
        self.uf = [0, 0, 0]             # (the microcode flags f0-f2)
        self.ebig = False               # (EBIG: registered from the exponent adder, FSCALE's MOV R,X)
        self.d67 = False
        self.qh = 0                     # (cleared at dispatch, as the RTL: KP AQ / BQ)
        is_reg = 1 if modrm >= 0xC0 else 0
        pc = self.disp[F.dispatch_index(is_reg, op, (modrm >> 3) & 7, modrm & 7)]
        self.swp = F.entry_swap(self.words, pc)     # (X reads ST(0) or ST(i) for the whole instruction)
        stack, cyc = [], 1
        while True:
            w = self.words[pc]
            self.cyc = cyc
            c = self.cond(w['cond'])
            sq0 = F.SEQ[w['seq']]
            if not (c and sq0 in ('BR', 'CALLC', 'ENDC')):   # (cancelled when the branch / call is taken)
                p0 = self.pend
                opx = F.OPS[w['op']]
                if opx == 'RNDW':       # (RND PC: CW.PC, or P64 / P64C)
                    assert self.fmt in (0, 4, 7), 'RNDW: the instruction has format %d' % self.fmt
                    assert cyc >= self.fmt_cyc + 2, 'RNDW too soon after FMT'
                if opx in ('RND', 'RNDF', 'DENR', 'OVFR', 'BIAS') and not (opx == 'DENR' and w['b'] == 1):
                    # (the hardware takes the format from the instruction / FMT, registered: RND, RNDF,
                    #  BIAS two cycles after FMT, DENR / OVFR three)
                    assert w['a'] == self.fmt or (w['a'] == 0 and self.fmt in (4, 7)), \
                        '%s format %d, the instruction has %d' % (opx, w['a'], self.fmt)   # (PC: also P64 / P64C, rnd_pc)
                    assert cyc >= self.fmt_cyc + (3 if opx in ('DENR', 'OVFR') else 2), '%s too soon after FMT' % opx
                # (lz_ok off in the two cycles after an executed LD2: the shifter set to its ALIGN)
                self.lzc = self.lzok and self.cyc not in (self.ld2_cyc + 1, self.ld2_cyc + 2)
                n = self.exec(w)
                cyc += n
                self.lzok = not (opx in RW_OPS or (opx == 'NORM' and w['a'] == 2) or (n and opx in MS_OPS) or
                                 (opx == 'LD' and w['imm'] & F.LDXR))
                # (zadd: the word before was an ADD (not HADD) with an exact zero sum: RND gives it the
                #  sign of CW.RC; registered in the RTL from the adder, kept over annulled words)
                self.zadd = opx == 'ADD' and w['a'] == 0 and self.R.m == 0
                if TRACE:
                    u = w['src']
                    print('  %4d %4d %-5s %-5s %-5s %-4s %-5s | X %d %05x %018x  Y %d %05x %018x  R %d %05x %018x' % (
                        cyc, pc, u.op, u.a if u.a is not None else '', u.b if u.b is not None else '', u.seq, u.cond,
                        self.X.s, self.X.e & 0x3FFFF, self.X.m, self.Y.s, self.Y.e & 0x3FFFF, self.Y.m,
                        self.R.s, self.R.e & 0x3FFFF, self.R.m))
                # (the commit at the end uses the exceptions pending before the last word)
                # (STM INTN: its range check replaces the pending flags by IE alone, in the RTL as pend_e)
                # (RNDW: RND's PE / C1 go straight into the commit, pend_e in the RTL)
                assert sq0 not in ('END', 'ENDC') or self.pend == p0 or (opx == 'STM' and w['a'] == 7) or opx == 'RNDW', \
                    'exception flags set in the END word'
                opn = F.OPS[w['op']]
                if opn in ('ADD', 'NEGR', 'MOV', 'KON', 'MUL', 'RND', 'RNDF', 'DENR', 'OVFR', 'BIAS', 'SGN',
                           'DIVI', 'DIVL', 'RNDW') or \
                        (opn in ('NORM', 'QUIET') and w['a'] == 2):
                    self.last_rw = opn          # (the last operation that wrote R)
                    self.rcyc = cyc
                elif opn == 'LD' and w['imm'] & F.LDXR:     # (MOV R,X merged; PD: DENR INT too)
                    self.last_rw = 'DENR' if w['imm'] & F.LDPD else 'MOV'
                    self.rcyc = cyc
            else:
                self.lzok = True        # (an annulled word: no write, the unit idle)
            cyc += 1
            sq = F.SEQ[w['seq']]
            if sq == 'NEXT':
                pc += 1
            elif sq == 'JMP':
                pc = w['addr']
            elif sq == 'BR':
                pc = w['addr'] if c else pc + 1
            elif sq == 'CALLC':
                if c:
                    stack.append(pc + 1)
                    assert len(stack) <= 2, 'call depth'
                pc = w['addr'] if c else pc + 1
            elif sq == 'ENDC':
                if c:
                    stack.append(pc)
                    assert len(stack) <= 2, 'call depth'
                    pc = w['addr']
                else:
                    if not w['imm'] & 8:
                        self.sw = commit(self.sw, self.pend, self.cw, w['imm'] & 1)
                    break
            elif sq == 'CALL':
                stack.append(pc + 1)
                assert len(stack) <= 2, 'call depth'
                pc = w['addr']
            elif sq == 'RET':
                assert stack, 'RET with an empty call stack'
                pc = stack.pop()
            else:
                if not w['imm'] & 8:
                    self.sw = commit(self.sw, self.pend, self.cw, w['imm'] & 1)
                break
            assert cyc < 2000, 'runaway microcode'
        self.sw = (self.sw & ~0x3800) | (self.top << 11)
        return dict(cw=self.cw, sw=self.sw, top=self.top, empty=self.empty, regs=self.rf), \
            (self.S, self.snb) if self.S is not None else None, cyc

    # ------------------------------------------------ conditions
    def cond(self, n):
        X, Y = self.X, self.Y
        nm = F.CONDS[n]
        nan = (QNAN, SNAN)
        if nm == 'RZ':
            return self.rz_ok() and self.R.m == 0
        if nm in ('E0', 'EI'):
            return self.eread(0 if nm == 'E0' else self.i)
        if nm == 'PUSHE':              # (FLD ST(i): a push overflow or ST(i) empty, registered)
            return bool(not (self.empty >> ((self.top - 1) & 7)) & 1) or self.eread(self.i)
        n = self.isize
        if nm == 'RNEG':
            assert self.last_rw in ('MOV', 'ADD'), 'RNEG after %s' % self.last_rw
            return bool(self.R.m >> 67)
        if nm == 'SQX':
            return self.sf or X.c != NORM or bool(X.s)
        d = X.e - Y.e
        if nm in ('DLT', 'DM1', 'DBIG'):
            return {'DLT': d < -1, 'DM1': d == -1, 'DBIG': d >= 64}[nm]
        if nm == 'QODD':
            return bool(self.qh & 1)
        if nm == 'XPD':
            return X.c == DEN and bool((X.m >> 66) & 1)
        if nm == 'YS':
            return bool(Y.s)
        if nm == 'EBIG':
            # (the RTL's flag from the last exponent-adder write: only right after it does it equal R.e's)
            assert self.ebig == (self.R.e > 0xDFFE), 'EBIG not after the MOV R,X that set R.e'
            return self.ebig
        if nm == 'XS':
            return bool(X.s)
        if nm == 'IBIG':
            return X.e > 0x403E
        if nm in ('IHI', 'ISGN'):
            assert self.cyc >= self.rcyc + 2, '%s: registered, two words after R is written' % nm
        if nm == 'IHI':
            assert not self.R.m >> 67
            return bool(self.R.e & 1) or (self.R.m >> (n + 3)) != 0
        if nm == 'ISGN':
            b = (self.R.m >> (n + 2)) & 1
            if X.s:
                assert self.last_rw == 'NEGR', 'ISGN (negative) after %s' % self.last_rw
                return self.R.m != 0 and not b
            return bool(b)
        if nm == 'BZR':
            # (BZN, or R nonzero and special for RND at CW.PC: B <= 0 or B >= emax - 1 before the rounding carry;
            #  the RTL's R = 0 is the registered flag of ADD / NEGR (the sum) / MUL X * Y (a zero operand), reset
            #  at the command)
            assert self.rzf == (self.R.m == 0), 'BZR: the R = 0 flag (%s) out of step with R' % self.last_rw
            if self.borrow or (self.R.m and not self.R.m >> 66):
                return True
            if not self.R.m:
                return False
            p, bias, emax, regd, adj = rfmt(self.fmt, self.cw)
            B = self.R.e + (self.R.m >> 67) - 16383 + bias
            return B <= 0 or B >= emax - 1
        if nm == 'BZN':                 # (a borrow, or a nonzero R not normalized: a cancellation)
            return self.borrow or (self.rz_ok() and self.R.m != 0 and not self.R.m >> 66)
        if nm in ('XGE1', 'XGEH', 'XOOR', 'XTNY', 'XLTQ', 'XLTE'):
            return {'XGE1': X.e >= 0x3FFF, 'XGEH': X.e >= 0x3FFE, 'XOOR': X.e >= 0x403E, 'XTNY': X.e <= 0x3FBB,
                    'XLTQ': X.e <= 0x3FFC, 'XLTE': X.e <= 0x3FFB}[nm]
        if nm == 'WRB':                 # (the pending exceptions would block a register write)
            return not would_write(self.pend, self.cw, 0)
        if nm == 'Q1':
            return bool(self.qh & 2)
        if nm in ('F0', 'F1', 'F2'):
            return bool(self.uf[int(nm[1])])
        return {
            'T': True, 'SF': self.sf, 'PUSHF': not (self.empty >> ((self.top - 1) & 7)) & 1,
            'XZ': X.c == ZERO, 'YZ': Y.c == ZERO, 'XD': X.c == DEN, 'YD': Y.c == DEN,
            'XI': X.c == INF, 'YI': Y.c == INF, 'XN': X.c in nan, 'YN': Y.c in nan,
            'XSN': X.c == SNAN, 'YSN': Y.c == SNAN, 'XU': X.c == UNS,
            'UNS2': UNS in (X.c, Y.c), 'NAN2': X.c in nan or Y.c in nan, 'XSPC': X.c != NORM,
            'DEN2': DEN in (X.c, Y.c), 'ZERO2': ZERO in (X.c, Y.c), 'BORROW': self.borrow,
 'OVF': self.ovf, 'DENC': self.denc, 'SGNNE': X.s != Y.s,
            'LT': self.lt, 'GT': self.gt, 'IEUM': not self.cw & 1,
            'SPEC2': self.sf or X.c != NORM or Y.c != NORM,
            'SPCZ': self.sf or X.c not in (NORM, ZERO) or Y.c not in (NORM, ZERO) or X.c == Y.c == ZERO,
            'RSPC': self.ovf or self.denc or self.uadj or self.oadj or self.rnf, 'BADJ': self.uadj or self.oadj,
            'FLDU': (not (self.empty >> ((self.top - 1) & 7)) & 1) or self.mcls not in (NORM, ZERO),
            'SFX': self.sf or X.c != NORM,
            'SFXZ': self.sf or X.c not in (NORM, ZERO),
            'PUSHSF': (not (self.empty >> ((self.top - 1) & 7)) & 1) or self.sf,
        }[nm]

    def ldmem(self):
        if getattr(self, 'um', None) is not None:
            return self.um.copy()
        mf, mem = self.mf, self.mem
        if mf == 'bcd':                 # (FBLD: DEN class, exponent 16449, significand 0 (the loop reads the bits); the sign)
            return Reg(mem >> 79, 16449, 0, DEN)
        if isinstance(mf, str):
            return unpack_int(mem, mf)
        if mf in (32, 64):
            return unpack_mem(mem & ((1 << mf) - 1), mf)
        return unpack80(mem >> 64, mem & ((1 << 64) - 1))

    def kread(self, port, strict=True):
        """the K table at the port's pointer (a: kpa, b: kpb); not strict: HADD's prefetch (may run past a table)"""
        assert (self.ka if port == 0 else self.kb), 'LD K: port %s not in K mode' % 'ab'[port]
        adr = self.kpa if port == 0 else self.kpb
        if not strict and not (8 <= adr < 12 or 16 <= adr < 32 or adr in F.KTAB):
            return Reg()
        if 8 <= adr < 12:
            assert adr in self.temps, 'LD K: temporary T%d not written' % (adr - 8)
            assert self.cyc > self.tdirty + 1, 'LD K: a temporary right after its write'
            return unpack83(self.temps[adr])
        assert 16 <= adr < 32 or adr in F.KTAB, 'LD K: address %d empty' % adr
        return unpack83(F.kword(adr))

    def sread(self, port, src):
        """a register stack read through a port (a: ST(0), ST(i) when swapped; b: the other)"""
        assert not (self.ka if port == 0 else self.kb), 'LD: port %s in K mode' % 'ab'[port]
        assert (src == self.swp) if port == 0 else (src != self.swp), 'LD: ST(0) / ST(i) against the port swap'

    def eread(self, k):
        # (registered empty bits of ST(0) / ST(i): not right after a stack change)
        assert self.cyc > self.dirty + 1, 'E0 / EI right after a register stack / TOP change'
        assert k == 0 or self.cyc > self.idirty + 1, 'EI right after a change of i'
        return bool((self.empty >> ((self.top + k) & 7)) & 1)

    def rz_ok(self):
        # (the hardware registers R = 0 when ADD / NEGR write R: RZ / BZ may only follow them)
        assert self.last_rw in ('ADD', 'NEGR'), 'RZ / BZ after %s' % self.last_rw
        return True

    def reg(self, n):
        return [self.X, self.Y, self.R][n]

    # ------------------------------------------------ operations (returns extra stall cycles)
    def exec(self, w):
        op, a, b, imm = F.OPS[w['op']], w['a'], w['b'], w['imm']
        X, Y, R = self.X, self.Y, self.R
        if op == 'NOP':
            return 0
        if op == 'LD2':
            self.exec(dict(op=F.OP['LD'], a=0, b=a, imm=0, cond=0))
            self.exec(dict(op=F.OP['LD'], a=1, b=b, imm=0, cond=0))
            self.cmpq = True            # (the adder is set to X - Y: CMP / CMPM)
            self.ld2_cyc = self.cyc     # (and ms_a / ms_b <= the loaded Y.m / X.m: mu_q in the RTL)
            # (ms_d <= X.e - Y.e: al_q, from the raw exponent fields, zero / DEN classes excluded)
            lx, ly = self.X, self.Y     # (LD replaced them)
            self.ld2_al = lx.c not in (ZERO, DEN) and ly.c not in (ZERO, DEN) and lx.e >= ly.e
            if imm & F.IINC:
                self.i, self.idirty = (self.i + 1) & 7, self.cyc
            if imm & F.KINC:
                self.kpa = (self.kpa + 1) & 0xFF
            return 0
        if op == 'RND':                 # an ordinary result is rounded, else flags for the microcode
            if self.zadd:               # (an exact zero sum: +0, -0 when rounding down)
                R.s = int(((self.cw >> 10) & 3) == 1)
            self.rnd('RND', self.fmt)
            return 0
        if op == 'RNDW':                # RND PC and WR a R (after ENDC BZR: an ordinary result)
            if self.zadd:
                R.s = int(((self.cw >> 10) & 3) == 1)
            self.rnd('RND', self.fmt)
            assert not (self.ovf or self.denc or self.uadj or self.oadj or self.rnf), 'RNDW: a special result'
            assert not imm & ~4, 'RNDW: imm[2] (pop) only'
            return self.exec(dict(op=F.OP['WR'], a=a, b=F.WRSRC['R'], imm=imm, cond=0))
        if op == 'BIAS':                # unmasked under / overflow: exponent biased by the format
            p, bias, emax, regd, adj = rfmt(self.fmt, self.cw)
            if self.uadj:
                self.pend |= F.UE
                R.e += adj
            else:
                self.pend |= F.OE
                R.e -= 0x6000
            self.uadj = self.oadj = False
            return 0
        if op == 'LD':
            assert b == 5 or self.cyc > self.dirty + 1, 'LD right after a register stack / TOP change'
            assert b != 1 or self.cyc > self.idirty + 1, 'LD ST(i) right after a change of i'
            assert b < 2 or b == 5 or self.cyc >= self.min_cyc + 2, 'LD M right after MIN (the memory operand unpacked)'
            if b <= 1 and not (b == 1 and self.kmode and a == 0):
                self.sread(a, b)
            if b == 5:
                v = self.kread(a)
            elif b == 1 and self.kmode:
                v = unpack80(*F.konst(((self.cw >> 10) & 3) == 2 if self.i == 1 else (self.cw >> 10) & 1, self.i))
            elif b <= 1:
                ph = (self.top + (self.i if b == 1 else 0)) & 7
                if (self.empty >> ph) & 1:
                    self.sf = True
                v = unpack80(*self.rf[ph])
            else:                       # (memory: the format is the instruction's)
                v = self.ldmem()
            if a == 0:
                self.X = v
            else:
                self.Y = v
            if imm & F.IINC:
                self.i, self.idirty = (self.i + 1) & 7, self.cyc
            if imm & F.KINC:
                self.kpa = (self.kpa + 1) & 0xFF
            if imm & F.LDXR:            # XR: R = X as well (MOV R,X merged)
                assert a == 0, 'LD XR into Y'
                self.exec(dict(op=F.OP['MOV'], a=2, b=0, imm=0, cond=0))
            if imm & F.LDPD:            # PD: DENR INT launched from the load (the amount from the raw exponent)
                assert imm & F.LDXR and self.fmt == 3 and not self.tiny, 'LD PD: XR, the integer format'
                R = self.R
                e = 0 if R.c == ZERO else R.e
                self.ibig = e > 0x403E
                R.m = jam(R.m, 127 if self.ibig else 0x403E - e)
                R.e = 0x403E
                return SH_LAT
            return 0
        if op == 'KP':
            if a in (0, 2):
                self.kpa, self.ka = imm, True
            if a == 1:
                self.kpb, self.kb = imm, True
            if a == 2:
                self.kpb, self.kb = imm ^ 1, True
            if a == 3:
                self.ka = self.kb = False
            if a in (4, 5):             # (AQ / BQ: imm | qh)
                assert not imm & 7, 'KP AQ / BQ: an 8-aligned table'
                if a == 4:
                    self.kpa, self.ka = imm | self.qh, True
                else:
                    self.kpb, self.kb = imm | self.qh, True
            return 0
        if op == 'UFC':
            c = [X.s, Y.s, (self.qh >> 1) & 1, self.qh & 1, self.uf[1], self.uf[2], 1, self.uf[0]][b]
            self.uf[a] = (self.uf[a] ^ int(c)) if imm & 1 else int(c)
            return 0
        if op == 'MIN':
            assert self.items, 'MIN: no item'
            assert self.cyc > self.min_cyc + 1, 'MIN in two consecutive words'
            self.mem, self.um, self.min_cyc = self.items.pop(0), None, self.cyc
            if imm & F.IINC:
                self.i, self.idirty = (self.i + 1) & 7, self.cyc
            return 0
        if op == 'WR':
            if a >= 4 and b in (3, 4):  # T0-T3 from XRAW / XINT: the stack word (as wr_val), low bits 0
                if b == 4:
                    e = X.e - (16382 if imm & 0o200 else 16383)
                    se, sig = (int(e < 0) << 15) | 0x403E, abs(e)
                else:
                    assert X.c in (NORM, DEN) and not imm & 0o60, 'WR T XRAW: a finite X'
                    se = (X.s << 15) | ((0x3FFE if imm & 0o200 else 0x3FFF) if imm & 0o300 else X.raw >> 64 & 0x7FFF)
                    sig = (X.m >> 3) & ((1 << 64) - 1)
                assert sig < (1 << 64)
                self.temps[8 + (a & 3)] = (se << 67) | (sig << 3)
                self.tdirty = self.cyc
                return 0
            if a >= 4:                  # T0-T3: R / Y normalized, 67 bits (not gated by the exceptions)
                assert b in (1, 2), 'WR T: R or YRAW'
                v = self.reg(b)
                # (garbage is harmless when the result will not be written: FPATAN's exchange suppressed by
                #  an unmasked DE)
                assert (v.m >> 66 == 1 and 0 < v.e < 0x7FFF) or not would_write(self.pend, self.cw, 0), \
                    'WR T: an unnormalized / out of range value %r' % ((v.e, v.m),)
                self.temps[8 + (a & 3)] = (v.s << 82) | ((v.e & 0x7FFF) << 67) | (v.m & ((1 << 67) - 1))
                self.tdirty = self.cyc
                return 0
            ok = not (self.pend & ~self.cw & F.IE) if imm & 2 else would_write(self.pend, self.cw, 0)
            if not ok:
                return 0
            if b == 4:                  # (XINT: X.e - 16383 (16382: imm[7]), sign / exponent 403Eh / magnitude)
                e = X.e - (16382 if imm & 0o200 else 16383)
                se_sig = ((int(e < 0) << 15) | 0x403E, abs(e))
            elif b == 0 or b == 2:
                se_sig = pack80(self.reg(b))
            elif b == 5:                # (MEM: the registered operand, m32 / m64 converted (exact: normal / zero))
                assert self.cyc >= self.min_cyc + 2, 'WR MEM right after MIN'
                if self.mf in (32, 64):
                    v = self.ldmem()
                    assert v.c in (NORM, ZERO), 'WR MEM: m%d neither normal nor zero' % self.mf
                    se_sig = pack80(v)
                else:
                    assert self.mf == 80, 'WR MEM: not a float operand'
                    se_sig = (self.mem >> 64 & 0xFFFF, self.mem & ((1 << 64) - 1))
            elif b in (6, 7):           # (RA / RB: the RAM port as read, low bits 0; RA: the FCHS / FABS bits)
                port = b - 6
                assert self.cyc > self.dirty + 1, 'WR RA / RB right after a register stack / TOP change'
                assert self.cyc > self.idirty + 1, 'WR RA / RB right after a change of i'
                if port == 0 and self.kmode:
                    se_sig = F.konst(((self.cw >> 10) & 3) == 2 if self.i == 1 else (self.cw >> 10) & 1, self.i)
                else:
                    src = self.swp if port == 0 else 1 - self.swp
                    self.sread(port, src)
                    ph = (self.top + (self.i if src == 1 else 0)) & 7
                    assert not (self.empty >> ph) & 1, 'WR RA / RB: an empty register'
                    se_sig = self.rf[ph]
                if port == 0 and imm & 0o60:
                    se_sig = ((se_sig[0] ^ 0x8000) if imm & 0o20 else (se_sig[0] & 0x7FFF), se_sig[1])
                assert not imm & 0o300, 'WR RA / RB: no exponent imm'
            else:
                raw = X.raw if b == 3 else Y.raw
                if b == 3 and imm & 0o60:   # (FCHS / FABS)
                    raw = raw ^ (1 << 79) if imm & 0o20 else raw & ~(1 << 79)
                if b == 3 and imm & 0o300:  # (the exponent 3FFFh: FXTRACT; 3FFEh: imm[7])
                    raw = (raw & ~(0x7FFF << 64)) | ((0x3FFE if imm & 0o200 else 0x3FFF) << 64)
                se_sig = (raw >> 64, raw & ((1 << 64) - 1))
            if a == 2:
                self.top = (self.top - 1) & 7
            ph = (self.top + (self.i if a == 1 else 0)) & 7
            self.rf[ph] = se_sig
            self.empty &= ~(1 << ph)
            self.dirty = self.cyc
            if imm & 4:
                self.empty |= 1 << self.top
                self.top = (self.top + 1) & 7
            return 0
        if op == 'POP':
            self.dirty = self.cyc
            if would_write(self.pend, self.cw, imm & 1):
                self.empty |= 1 << self.top
                self.top = (self.top + 1) & 7
            return 0
        if op == 'STM':
            if a == 7:                  # INTN: FIST(P)'s fast path, right after RNDF INT (R combinational)
                assert self.istore and self.last_rw == 'RNDF' and self.negp, \
                    'STM INTN not right after RNDF INT'
                n = self.isize
                assert not R.m >> 67 and not R.m & 7
                M = R.m >> 3
                big = bool(R.e & 1) or (M >> n) != 0 or self.ibig
                sb = (M >> (n - 1)) & 1
                lo = M & ((1 << (n - 1)) - 1)
                if big or (sb and (not X.s or lo)):
                    self.pend = F.IE        # (FLG SET semantics: no PE / C1)
                    M = 1 << (n - 1)        # (the integer indefinite)
                elif X.s:
                    M = -M                  # (the adder: 0 - R.m)
                if would_write(self.pend, self.cw, 1):
                    self.S, self.snb = M & ((1 << n) - 1), n // 8
                    self.std = self.S
                    self.outs.append((self.S, self.snb))
                    if imm & 4:
                        self.empty |= 1 << self.top
                        self.top = (self.top + 1) & 7
                return 0
            if would_write(self.pend, self.cw, 1):
                if a == 5:              # KEEP: st_d as it is (the tag word)
                    self.S, self.snb = self.std & 0xFFFF, 2
                elif a == 6:            # BCD: st_d, the sign in bit 79
                    self.std |= X.s << 79
                    self.S, self.snb = self.std, 10
                elif self.istore:       # (integer: R.m[66:3], the low bytes)
                    self.S, self.snb = (R.m >> 3) & ((1 << self.isize) - 1), self.isize // 8
                    self.std = (lambda t: (t[0] << 64) | t[1])(pack80(R))
                elif b == 3:
                    self.S, self.snb = X.raw, 10
                elif b == 1 and a == 3:     # (S80 Y: Y as loaded)
                    self.S, self.snb = Y.raw, 10
                else:
                    self.S, self.snb = pack_mem(self.reg(b), a)
                if a < 5 and not self.istore:
                    self.std = self.S
                self.outs.append((self.S, self.snb))
                if imm & 4:
                    self.empty |= 1 << self.top
                    self.top = (self.top + 1) & 7
            return 0
        if op == 'FLG':
            self.pend = imm if a == 1 else self.pend | imm
            return 0
        if op == 'FLGIF':
            if self.cond(w['cond']):
                self.pend |= imm
            return 0
        if op == 'KON':
            if a == 0:
                self.R = Reg(1, 0x7FFF, 0xC000000000000000 << 3, QNAN)
            elif a == 1:
                R.e, R.m = 0, 0
            elif a == 2:
                R.e, R.m = 0x7FFF, 1 << 66
            elif a == 3:
                R.m = 1 << (self.isize + 2)
            else:                       # (EMAX / EMIN: the exponent only)
                R.e = 0x7FFF if a == 4 else -0x3FFF
            return 0
        if op == 'SGN':
            R.s = [int(((self.cw >> 10) & 3) == 1), X.s ^ Y.s, X.s, Y.s, 0, 1, self.uf[0], X.s ^ 1][a]
            return 0
        if op == 'MOV':
            v = self.reg(b).copy()
            if imm & 1:                 # (FSCALE: R.e = X.e +- the integer at R.m[18:3], b truncated, sign Y.s)
                k = (R.m >> 3) & 0xFFFF
                v.e = X.e + (-k if Y.s else k)
                self.ebig = v.e > 0xDFFE
            if a == 2:
                self.negp = bool(v.m >> 67)     # (a negative integer: NEGR next)
                self.rzf = v.c == ZERO
            if a == 0:
                self.X = v
            elif a == 1:
                self.Y = v
            else:
                self.R = v
                if b == 1:
                    return SH_LAT       # (R.m from Y through the shifter)
            return 0
        if op == 'NEGX':
            X.s ^= 1
            return 0
        if op == 'STK':
            self.dirty = self.cyc
            if a == 0:
                self.top = (self.top + 1) & 7
            elif a == 2:
                self.top = (self.top - 1) & 7
            elif a == 3:                # II: i = imm
                self.i, self.idirty = imm & 7, self.cyc
            else:
                self.empty |= 1 << ((self.top + self.i) & 7)
            return 0
        if op == 'CMP':                 # signed compare of X and Y (not both zero, no NaN)
            assert self.cmpq, 'CMP must follow LD2 / CMPE / QUIET Y (the adder is set to X - Y)'
            if X.s != Y.s:
                self.lt, self.gt = bool(X.s), not X.s
            else:
                ml = (X.e, X.m) < (Y.e, Y.m)
                mg = (X.e, X.m) > (Y.e, Y.m)
                self.lt, self.gt = (mg, ml) if X.s else (ml, mg)
            return 0
        if op == 'CTL':
            if a == 0:
                self.cw, self.sw, self.top, self.empty = 0x037F, 0, 0, 0xFF
                self.dirty = self.cyc
            elif a == 1:
                self.sw &= ~0x80FF
            elif a == 2:
                self.cw = (self.mem & 0xFFFF & ~0xE0C0) | 0x40
                self.sw = self.sw | 0x8080 if self.sw & ~self.cw & 0x3F else self.sw & ~0x8080
            elif a == 5:                # LDSW
                self.sw, self.top, self.dirty = self.mem & 0xFFFF, (self.mem >> 11) & 7, self.cyc
            elif a == 6:                # LDTW
                self.empty = sum(1 << j for j in range(8) if (self.mem >> (2 * j)) & 3 == 3)
                self.dirty = self.cyc
            elif a == 7:                # MASK (FSTENV)
                self.cw |= 0x3F
                self.sw &= ~0x8080
            else:
                self.S, self.snb = (self.cw if a == 3 else (self.sw & ~0x3800) | (self.top << 11)), 2
                self.std = self.S
                self.outs.append((self.S, self.snb))
            return 0
        if op == 'CC':
            if a == 0:
                c3, c2, c0 = (b >> 2) & 1, (b >> 1) & 1, b & 1
            elif a == 1:
                lt, gt = (self.gt, self.lt) if imm & 0o040 else (self.lt, self.gt)
                c3, c2, c0 = int(not lt and not gt), 0, int(lt)
            elif a == 2:
                c3, c2, c0 = {ZERO: (1, 0, 0), DEN: (1, 1, 0), NORM: (0, 1, 0), INF: (0, 1, 1), QNAN: (0, 0, 1),
                              SNAN: (0, 0, 1), UNS: (0, 0, 0)}[X.c] if not self.sf else (1, 0, 1)
                if X.s:
                    self.pend |= F.C1
            elif a == 3:
                c3, c2, c0 = 0, 0, X.s
            else:                       # (FPREM: only when the result is written, else C2 = 0 alone)
                c3, c0 = (self.sw >> 14) & 1, (self.sw >> 8) & 1
                c2 = b & 1 if a == 7 else 0
                if a != 7 and would_write(self.pend, self.cw, 0):
                    if a == 6:
                        c3, c2, c0 = 0, 1, 0
                    else:
                        q = self.qh             # (QUOI: CSUB incremented it)
                        c3, c0 = (q >> 1) & 1, q >> 2
                        if q & 1:
                            self.pend |= F.C1
            self.sw = (self.sw & ~0x4500) | (c3 << 14) | (c2 << 10) | (c0 << 8)
            if imm & 4:
                self.dirty = self.cyc
                if would_write(self.pend, self.cw, 0):
                    self.empty |= 1 << self.top
                    self.top = (self.top + 1) & 7
            return 0
        if op == 'QUIET':
            if a == 1:
                self.cmpq = True
            r = self.reg(a)
            r.m |= 1 << 65
            if r.c == SNAN:
                r.c = QNAN
            return 0
        if op == 'NEGY':
            Y.s ^= 1
            return 0
        if op == 'ALIGN':               # b: 0 X + Y, 1 X - Y, 2 Y - X (+4: keep, no swap)
            # (right after LD2 with X.e >= Y.e: the shift in its own cycle, al_q)
            pre = self.cyc == self.ld2_cyc + 1 and self.ld2_al
            assert not pre or X.e >= Y.e
            self.cmpq = self.sq = False     # (sq: after a MUL, FYL2X's e' + lg)
            if b & 3 == 1:
                Y.s ^= 1
            elif b & 3 == 2:
                X.s ^= 1
            if X.e < Y.e:
                d = Y.e - X.e
                if b & 4:               # (keep: the smaller one is shifted in place)
                    X.m, X.e = jam(X.m, d), Y.e
                else:                   # (the larger exponent's significand and sign into X, the shifted
                    xm, xs = X.m, X.s   #  smaller one into Y; classes and raw words stay)
                    X.m, X.s, X.e = Y.m, Y.s, Y.e
                    Y.m, Y.s = jam(xm, d), xs
            else:
                d = X.e - Y.e
                Y.m, Y.e = jam(Y.m, d), X.e
            return SH_LAT if d and not pre else 0
        if op == 'ADD' and a == 1:
            # HADD: R = X +- R (a Horner step: add when X.s == Y.s), X = the table at kpa, kpa + 1
            assert self.sq and not self.cmpq and not self.negp, 'HADD: the adder not set up by MUL'
            t = X.m + R.m if X.s == Y.s else X.m - R.m
            assert t >= 0, 'HADD: borrow'
            self.R = Reg(X.s, X.e, t & M68, NORM)
            self.rzf, self.borrow = t & M68 == 0, False
            self.X = self.kread(0, False)
            self.kpa = (self.kpa + 1) & 0xFF
            return 0
        if op == 'ADD':
            # X +- Y (one adder): a negative difference is fixed by NEGR
            b = R.m if self.sq else Y.m
            if X.s == Y.s and not self.cmpq:
                t = X.m + b
                self.borrow = False
            else:
                t = X.m - b
                self.borrow = X.s != Y.s and t < 0
            self.negp = self.borrow
            self.R = Reg(X.s, X.e, t & M68, NORM)
            self.rzf, self.sq = t & M68 == 0, False
            return 0
        if op == 'NEGR':
            assert self.negp, 'NEGR without the adder set up (ADD borrow, MOV R of a negative integer, RNDF INT)'
            self.negp = False
            R.m, R.s = (-R.m) & M68, R.s ^ 1
            self.rzf = R.m == 0
            self.borrow = False
            return 0
        if op == 'NORM':
            # (the hardware launches the shifter for X / Y of class DEN; for R by R = 0 (registered
            # at ADD / NEGR / MOV) and the integer / carry bits)
            if a >= 3:                  # RX / RY: R normalized into X / Y (launched unless R = 0)
                assert self.last_rw in ('ADD', 'NEGR', 'MOV', 'RNDF'), 'NORM RX after %s' % self.last_rw
                if self.rzf:            # (the registered flag of ADD / NEGR / MOV)
                    return 0
                m, e = R.m, R.e
                lz = 66 - (m.bit_length() - 1) if m else 67     # (a zero rounded by RNDF: shifted by 67)
                v = Reg(R.s, e - lz, m << lz if lz >= 0 else m, NORM)
                if a == 3:
                    self.X = v
                else:
                    self.Y = v
                assert lz >= 0
                return 0 if self.lzc else SH_LAT
            r = self.reg(a)
            nn = r.m and not r.m >> 66
            if a == 2:
                # (launched by the registered R = 0 flag of ADD / NEGR / MOV: also on a zero rounded by RNDF)
                assert self.last_rw in ('ADD', 'NEGR', 'MOV', 'RNDF', 'REM'), 'NORM R after %s' % self.last_rw
                launch = not self.rzf and not r.m >> 66 and not r.m >> 67
                if launch and not r.m:
                    r.e -= 67
            else:
                launch = r.c in (DEN, UNS)     # (UNS: an integer word read back, FYL2X's exponent)
                assert launch or not nn, 'NORM of an unnormalized non-DEN operand'
                if launch and not r.m:
                    r.e -= 67
            if nn:
                lz = 66 - (r.m.bit_length() - 1)
                r.m <<= lz
                r.e -= lz
            if a == 0 and launch:       # (X: the raw-exponent-0 bit cleared, XRAW = s, e, m)
                r.raw = (((r.s << 15) | (r.e & 0x7FFF)) << 64) | ((r.m >> 3) & ((1 << 64) - 1))
            if not launch:
                return 0
            return NRM_LAT if a < 2 else 0 if self.lzc else SH_LAT
        if op == 'MUL':
            # (MUL / MULR set the adder up for HADD: R as its operand, add / subtract by the signs)
            # (rzf: MUL X * Y, a zero operand (the product is zero); MULR clears it)
            self.sq, self.negp, self.cmpq = True, False, False
            self.rzf = a != 2 and ZERO in (X.c, Y.c)
            if a == 2:                  # MULR: R * Y
                assert not R.m >> 67, 'MULR: R.m[67] set'
                p = R.m * Y.m
                m = ((p >> 66) & M68) | (1 if p & ((1 << 66) - 1) else 0)
                assert not p >> 134, 'MULR: product above 2^134'
                self.R = Reg(R.s ^ Y.s, R.e + Y.e - 16383, m, NORM)
                return MUL_LAT
            p = X.m * Y.m
            m = ((p >> 66) & M68) | (1 if p & ((1 << 66) - 1) else 0)
            self.R = Reg(X.s ^ Y.s, X.e + Y.e - 16383, m, NORM)
            return MUL_LAT - (1 if self.cyc == self.ld2_cyc + 1 else 0)     # (right after LD2: preloaded)
        if op in ('RNDP', 'RNDF'):
            if a == 3:
                self.negp = True        # (an integer store: NEGR may follow)
            return self.rnd(op, self.fmt)
        if op == 'DENR':
            if b == 1:                  # RY: into Y at the fixed scale 0 (Y.e kept)
                assert R.e <= 16383, 'DENR RY: the value above the scale 0'
                Y.m, Y.s = jam(R.m, 16383 - R.e), R.s
                return SH_LAT
            p, bias, emax, regd, adj = rfmt(self.fmt, self.cw)
            assert p is not None, 'DENR R with FIX'
            B = R.e - 16383 + bias
            m = jam(R.m, 1 - B)
            R.m = m
            R.e = 1 - bias + 16383
            self.dmode = True
            return SH_LAT
        if op == 'OVFR':
            self.ovf = self.denc = self.rnf = False
            p, bias, emax, regd, adj = rfmt(self.fmt, self.cw)
            rc = 3 if self.fmt == 7 else (self.cw >> 10) & 3
            self.pend |= F.OE | F.PE
            if rc == 0 or (rc == 2 and not R.s) or (rc == 1 and R.s):
                R.e, R.m = 0x7FFF, 1 << 66
                self.pend |= F.C1
            else:
                R.e = emax - 1 - bias + 16383
                R.m = ((1 << p) - 1) << (67 - p)
            return 0
        if op == 'DIVI':
            # divide: R.e = X.e - Y.e + 16382 (the quotient in the carry position: q0 at R.m[67]);
            # sqrt: R.e = (X.e + 16383) >> 1, R.m = the first root bits and the marker, X.m = 2 w
            # (an even unbiased exponent: X - 1, from root bit 2^-1). The adder is set to X - operand.
            if a == 2:                  # SQP: R = 1.0, the adder X - R
                R.m, self.sq = 1 << 66, True
                return 0
            self.dstk = True
            self.d67 = a == 4
            if a in (0, 4):
                R.e, R.s, R.m = X.e - Y.e + 16382, X.s ^ Y.s, 0
                self.md = 0
            else:
                assert self.sq and self.cmpq, 'DIVI SQRT without SQP / the adder set to subtract'
                self.dstk = X.m != R.m or not X.e & 1   # (the adder: X - 1.0; an even exponent starts at X - 1)
                R.e, R.s = (X.e + 16383) >> 1, X.s
                if X.e & 1:
                    R.m, self.md = (1 << 66) | (1 << 64), 2
                    X.m &= ~(1 << 66)
                else:
                    R.m, self.md = 1 << 65, 1
            Y.s = X.s
            self.sq, self.cmpq, self.rem = a == 1, True, False
            return 0
        if op == 'DIVL':
            # non-restoring, one bit per cycle at position p = 67 - ms_d (the shifter's one-hot): X.m =
            # twice the remainder; divide: X -+ Y, sqrt: X -+ R where R = root, !q at p - 1, 1 at p - 2 (Li /
            # Chu, in place); the last bit at p = 2, R.m[1:0] = 0, sticky (the remainder never 0)
            n = 0
            if self.lm == 1:            # BLD: X = 2 (X - B - e) + bit, per digit B = 0 R R 0, e = 0 0 b b
                while True:
                    ph, fb = self.cnt & 3, (self.mem >> self.cnt) & 1
                    bb = R.m if ph in (1, 2) else Y.m
                    t = (X.m - bb - (self.b0r if ph in (0, 1) else 0)) & M68
                    X.m = ((t << 1) | fb) & M68
                    if ph == 0:
                        R.m, self.b0r = t, fb
                    n += 1
                    if self.cnt == 0:
                        self.rem, self.lm = False, 0
                        return n - 1
                    self.cnt -= 1
            if self.lm == 2:            # BST: X shifted left, its top bit into the double dabble in std[71:0]
                bcd = self.std & ((1 << 72) - 1)
                while True:
                    fb = (X.m >> 66) & 1
                    c = 0
                    for k in range(18):
                        d = (bcd >> (4 * k)) & 15
                        c |= (d + 3 if d >= 5 else d) << (4 * k)
                    if (c >> 71) & 1:
                        self.ovf = True
                    bcd = ((c << 1) | fb) & ((1 << 72) - 1)
                    t = ((X.m - R.m) if self.cmpq else (X.m + R.m)) & M68
                    X.m = (t << 1) & M68
                    n += 1
                    if self.cnt == 0:
                        self.std = (self.std & ~((1 << 72) - 1)) | bcd
                        self.rem, self.lm = False, 0
                        return n - 1
                    self.cnt -= 1
            if self.lm == 3:            # TAG: 9 steps, the tags of the physical registers 0 .. 7 into std[15:0]
                tw = 0
                for j in range(8):
                    c = unpack80(*self.rf[j]).c
                    tw |= (3 if (self.empty >> j) & 1 else 1 if c == ZERO else 0 if c == NORM else 2) << (2 * j)
                self.std = (self.std & ~0xFFFF) | tw
                self.i, self.idirty = (self.i + 9) & 7, self.cyc + self.cnt
                self.rem, self.lm = False, 0
                return self.cnt
            if self.rem:                # (FPREM: cnt + 1 steps, R kept, the quotient's low bits in qh)
                while True:
                    t = ((X.m - Y.m) if self.cmpq else (X.m + Y.m)) & M68
                    q = 0 if t >> 67 else 1
                    X.m, self.cmpq, self.qh = (t << 1) & M68, bool(q), ((self.qh << 1) | q) & 7
                    n += 1
                    if self.cnt == 0:
                        self.rem = False
                        return n - 1
                    self.cnt -= 1
            # (the last bit CW.PC needs; DIV67: m[0], q | sticky)
            pstop = 0 if self.d67 else {24: 42, 53: 13, 64: 2}[rfmt(0, self.cw)[0]]
            while True:
                b = R.m if self.sq else Y.m
                t = ((X.m - b) if self.cmpq else (X.m + b)) & M68
                q = 0 if t >> 67 else 1
                p = 67 - self.md
                last = p == pstop
                m = (R.m & ~(1 << p)) | (q << p)
                # (!q at p - 1, 1 at p - 2 for the divide too: below the bits decided; the last: 0)
                for k, v in ((p - 1, 0 if last else 1 - q), (p - 2, 0 if last else 1)):
                    if k >= 0:
                        m = (m & ~(1 << k)) | (v << k)
                self.dstk = self.dstk and t != 0
                if last:
                    m = (m & ~1) | (int(self.dstk) | (q if p == 0 else 0))
                R.m, X.m, self.cmpq = m, (t << 1) & M68, bool(q)
                self.md += 1
                n += 1
                if last:
                    self.sq = False
                    return n - 1
        if op == 'FMT':
            self.fmt, self.fmt_cyc = a, self.cyc
            return 0
        if op == 'REM':
            d = X.e - Y.e
            m = ((d & 31) | 32) if d >= 64 else d
            if a == 0:                  # INIT
                self.cnt, self.qh, self.rem, self.cmpq, self.sq = m, 0, True, True, False
                Y.s = X.s
                return 0
            if a == 4:                  # BLD: 72 steps from X.m = Y.m = 0 (LD2 M80, M80) and R = 0
                assert R.m == 0 and X.m == 0 and Y.m == 0, 'REM BLD: R, X, Y must be 0'
                # (from the most significant nonzero digit: the leading zero digits only add 0 to 0)
                hd = max([k for k in range(18) if (self.mem >> (4 * k)) & 15] or [0])
                self.cnt, self.rem, self.lm, self.b0r = 4 * hd + 3, True, 1, 0
                self.negp, self.sq, self.cmpq = False, False, True
                return 0
            if a == 5:                  # BST: X.e[5:0] + 2 steps, the adder X - R (R = 0)
                assert R.m == 0, 'REM BST: R must be 0'
                self.cnt, self.rem, self.lm = ((X.e & 63) + 1) & 63, True, 2
                self.negp, self.sq = False, True
                return 0
            if a == 6:                  # TAG: 9 steps, i = -TOP
                self.cnt, self.rem, self.lm = 8, True, 3
                self.i, self.idirty = (-self.top) & 7, self.cyc
                return 0
            if a == 3:                  # EXP
                R.e = X.e - m - 1
                return 0
            X.m = Y.m                   # CADD / CSUB: X = Y (a direct copy), the adder X +- R
            self.sq, self.cmpq = True, a == 2
            if a == 2:                  # (CSUB: the quotient rounded up, + 1)
                X.s ^= 1
                Y.s ^= 1
                self.qh = (self.qh + 1) & 7
            return 0
        if op == 'CMPE':
            self.cmpq = True
            self.lt, self.gt = (X.e & 0x7FFF) < (Y.e & 0x7FFF), (X.e & 0x7FFF) > (Y.e & 0x7FFF)
            return 0
        if op == 'CMPM':
            assert self.cmpq, 'CMPM must follow CMPE or QUIET Y (the adder is set to X - Y)'
            self.cmpq = False
            self.lt, self.gt = X.m < Y.m, X.m > Y.m
            return 0
        if op == 'CMPSE':
            xa, ya = (X.s << 15) | (X.e & 0x7FFF), (Y.s << 15) | (Y.e & 0x7FFF)
            self.lt, self.gt = xa < ya, xa > ya
            return 0
        raise ValueError(op)

    def rnd(self, op, fmt):
        R = self.R
        p, bias, emax, regd, adj = rfmt(fmt, self.cw)
        rc = 3 if fmt == 7 else (self.cw >> 10) & 3
        if p is None:                   # FIX: RNDF renormalizes the carry only
            assert op == 'RNDF', 'RND with a FIX format'
            self.ovf = self.denc = self.uadj = self.oadj = self.rnf = self.dmode = False
            if R.m >> 67:
                R.m, R.e = (R.m >> 1) | (R.m & 1), R.e + 1
            return 0
        L = 67 - p
        mask = (1 << L) - 1
        inc = [1 << (L - 1), mask if R.s else 0, 0 if R.s else mask, 0][rc]
        if op == 'RND':
            # (a special result stays in R unrenormalized: DENR's shift and RNDF are the same)
            self.ovf = self.denc = self.dmode = self.uadj = self.oadj = self.rnf = False
            m0, e0 = R.m, R.e
            if m0 >> 67:
                m0, e0 = (m0 >> 1) | (m0 & 1), e0 + 1
            if m0 == 0:
                return 0
            assert m0 >> 66, 'RND of an unnormalized value'
            carry = (m0 + inc) >> 67
            B = e0 - 16383 + bias
            self.tiny = B < 0 or (B == 0 and not carry)
            if B <= 0:
                if self.tiny and not self.cw & F.UE:
                    self.uadj = True
                else:
                    self.denc = True
                return 0
            if B >= emax - 1:
                if B == emax - 1 and not carry:
                    self.rnf = True
                elif regd and not self.cw & F.OE:
                    self.oadj = True
                else:
                    self.ovf = True
                return 0
            R.m, R.e = m0, e0
            op = 'RNDF'
        # RNDF (renormalizes a carried significand first)
        self.ovf = self.denc = self.uadj = self.oadj = self.rnf = False
        if R.m >> 67:
            R.m, R.e = (R.m >> 1) | (R.m & 1), R.e + 1
        if R.m == 0:
            self.dmode = False
            return 0
        rb = R.m & mask
        m2 = R.m + inc
        if rc == 0 and rb == 1 << (L - 1):
            m2 &= ~(1 << L)
        m2 &= ~mask
        up = m2 > R.m
        if m2 >> 67:                    # (carry into the next binade: rounded up)
            m2, R.e, up = 1 << 66, R.e + 1, True
        if rb:
            self.pend |= F.PE
            if up:
                self.pend |= F.C1
            if self.dmode and self.tiny:
                self.pend |= F.UE
        R.m = m2
        self.dmode = False
        return 0


# ---------------------------------------------------------------- vectors
def parse(line):
    body, _, name = line.partition('#')
    a, _, b = body.partition('|')
    a, b = a.split(), b.split()

    def regs(t):
        return [(int(x.split(':')[0], 16), int(x.split(':')[1], 16)) for x in t]
    insn = bytes.fromhex(a[0])
    st0 = dict(cw=int(a[1], 16), sw=int(a[2], 16), empty=int(a[3], 16), regs=regs(a[4:12]))
    st0['top'] = (st0['sw'] >> 11) & 7
    mem0 = bytes.fromhex(a[12])
    st1 = dict(cw=int(b[0], 16), sw=int(b[1], 16), empty=int(b[2], 16), regs=regs(b[3:11]))
    mem1 = bytes.fromhex(b[11])
    return insn, st0, mem0, st1, mem1, name.strip()


def env_layout(op, modrm, op32):
    """FSTENV / FLDENV / FSAVE / FRSTOR (op 1 / 5, reg 6 / 4): (store?, [(offset, bytes) of CW, SW, TW,
    ST(0) .. ST(7)]) in the memory image (real mode; the integration builds it from the FPU's items), else None"""
    reg = (modrm >> 3) & 7
    if modrm >= 0xC0 or op not in (1, 5) or reg not in (4, 6):
        return None
    w, rb = (4, 28) if op32 else (2, 14)
    f = [(0, 2), (w, 2), (2 * w, 2)] + ([(rb + 10 * n, 10) for n in range(8)] if op == 5 else [])
    return reg == 6, f


def stream_in(lay, mem0):
    """the items the integration gives FLDENV / FRSTOR: SW, CW, ST(0) .. ST(7), TW"""
    v = [int.from_bytes(mem0[o:o + n], 'little') for o, n in lay]
    return [v[1], v[0]] + v[3:] + [v[2]]


def stream_out(lay, mem1, outs):
    """FSTENV / FSAVE items (TW, CW, SW, ST(0) .. ST(7)) placed in the image (the other bytes from the
    expected one, the FPU's fields poisoned first); None when the item count is wrong"""
    m = bytearray(mem1)
    for o, n in lay:
        m[o:o + n] = b'\xa5' * n
    if len(outs) != len(lay):
        return None
    order = [2, 0, 1] + list(range(3, len(lay)))
    for k, (v, nb) in zip(order, outs):
        o, n = lay[k]
        m[o:o + n] = (v & ((1 << (8 * n)) - 1)).to_bytes(n, 'little')
    return bytes(m)


TRANS_NAMES = ('f2xm1', 'fyl2x', 'fptan', 'fpatan', 'fyl2xp1', 'fsincos', 'fsin', 'fcos')


def ulps(a, b):
    """the distance of two 80-bit values in units in the last place (same sign, finite), else a large number"""
    if a == b:
        return 0
    if a[0] >> 15 != b[0] >> 15 or (a[0] & 0x7FFF) == 0x7FFF or (b[0] & 0x7FFF) == 0x7FFF:
        return 1 << 80

    def o(v):
        e = v[0] & 0x7FFF
        return v[1] if e == 0 else (e - 1) * (1 << 63) + v[1]
    return abs(o(a) - o(b))


def check(fpu, line, verbose=False):
    insn, st0, mem0, st1, mem1, name = parse(line)
    op32 = insn[0] == 0x66
    if op32:
        insn = insn[1:]
    op, modrm = insn[0] & 7, insn[1]
    memv = int.from_bytes(mem0[:10], 'little')
    lay = env_layout(op, modrm, op32)
    items = stream_in(lay[1], mem0) if lay and not lay[0] else ()
    if items:
        memv = items[0]
    out, st, cyc = fpu.run(dict(st0), op, modrm, memv, items)
    mem = bytearray(mem0)
    if lay and lay[0]:
        mem = bytearray(stream_out(lay[1], mem1, fpu.outs) or b'')
    elif st:
        mem[:st[1]] = st[0].to_bytes(st[1], 'little')
    errs = []
    # (transcendentals: the results within 1 ulp of 86Box's, C1 (rounded up) not compared)
    tr = name in TRANS_NAMES
    swm = 0xFDFF if tr else 0xFFFF
    fpu.ulp1 = 0
    if out['cw'] != st1['cw']:
        errs.append('cw=%04x/%04x' % (out['cw'], st1['cw']))
    if out['sw'] & swm != st1['sw'] & swm:
        errs.append('sw=%04x/%04x' % (out['sw'], st1['sw']))
    if out['empty'] != st1['empty']:
        errs.append('empty=%02x/%02x' % (out['empty'], st1['empty']))
    for k in range(8):
        if not (st1['empty'] >> k) & 1 and out['regs'][k] != st1['regs'][k]:
            if tr and ulps(out['regs'][k], st1['regs'][k]) <= 1:
                fpu.ulp1 += 1
                continue
            errs.append('R%d=%04x:%016x/%04x:%016x' % (k, *out['regs'][k], *st1['regs'][k]))
    if bytes(mem) != mem1:
        errs.append('mem=%s/%s' % (bytes(mem).hex(), mem1.hex()))
    return name, errs, cyc


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('-')]
    verbose = '-v' in sys.argv
    words, labels = F.assemble()
    fpu = FPU(words, labels)
    n = bad = 0
    byname, cycles, near = {}, {}, {}
    for line in open(args[0]):
        if not line.strip():
            continue
        n += 1
        try:
            name, errs, cyc = check(fpu, line, verbose)
        except Exception as ex:      # noqa: BLE001 (report the vector)
            name, errs, cyc = line.partition('#')[2].strip(), ['exception: %r' % ex], 0
        cycles.setdefault(name, []).append(cyc)
        near[name] = near.get(name, 0) + getattr(fpu, 'ulp1', 0)
        fpu.ulp1 = 0
        if errs:
            bad += 1
            byname[name] = byname.get(name, 0) + 1
            if verbose or bad <= 20:
                print('FAIL %-16s %s\n     %s' % (name, ' '.join(errs), line.rstrip()))
    print('%d vectors, %d failed' % (n, bad))
    if any(near.values()):
        print('  (results 1 ulp from 86Box: %s)' % ', '.join('%s %d' % kv for kv in sorted(near.items()) if kv[1]))
    for k, v in sorted(byname.items(), key=lambda t: -t[1]):
        print('  %-16s %d' % (k, v))
    if '-c' in sys.argv:
        for k, v in sorted(cycles.items()):
            print('  %-16s cycles min %d max %d avg %.1f' % (k, min(v), max(v), sum(v) / len(v)))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())

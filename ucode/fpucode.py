#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
"""TetriumDX x87 FPU microcode: format, assembler and programs.

One microinstruction = one datapath operation plus sequencing:

    op[6]  a[3]  b[3]  imm[8]  seq[3]  cond[6]  addr[11]      (40 bits, ROM 1536 x 40)

Conditions test the state at the start of the microinstruction (results of the ones before it).
Operations that use the multiplier / shifter (ALIGN, NORM, MUL, DENR) hold the sequencer until
their result is written.  The datapath and every operation are specified in fpmodel.py.
"""
import sys

# ---------------------------------------------------------------- operations
OPS = ['NOP', 'LD', 'LD2', 'RND', 'WR', 'POP', 'STM', 'FLG', 'FLGIF', 'KON', 'SGN', 'MOV', 'NEGX', 'QUIET',
       'NEGY', 'ALIGN', 'ADD', 'NEGR', 'NORM', 'MUL', 'BIAS', 'DENR', 'RNDF', 'OVFR',
       'CMPE', 'CMPM', 'CMPSE', 'CMP', 'CC', 'STK', 'CTL', 'DIVI', 'DIVL', 'FMT', 'REM', 'MIN', 'KP', 'UFC', 'RNDW']
OP = {n: i for i, n in enumerate(OPS)}

# operand fields (a / b) by operation
REG = {'X': 0, 'Y': 1, 'R': 2, 'XRAW': 3}            # MOV dst/src, NORM, QUIET; STM src (XRAW: X as loaded)
WRSRC = {'X': 0, 'YRAW': 1, 'R': 2, 'XRAW': 3, 'XINT': 4, 'MEM': 5, 'RA': 6, 'RB': 7}  # WR source: Y / X as loaded (raw bits) or R packed;
#   MEM: the memory operand as registered (m32 / m64 converted: exact for a normal / zero; m80 raw); RA / RB: the
#   register RAM ports as read at the command (port a: ST(0), the constant in K mode; port b: ST(i)), low bits 0,
#   RA with the FCHS / FABS sign bits (single-word FLD / FST ST(i) / FCHS: no LD before)
#   XINT: X.e - 16383 as a raw integer word (sign, exponent 403Eh, |e|: an unnormal; FXTRACT)
LDSRC = {'ST0': 0, 'STI': 1, 'M32': 2, 'M64': 3, 'M80': 4, 'K': 5}
# (K: the constant / temporary table at the K pointer of the port: X kpa, Y kpb; no SF check)
WRDST = {'ST0': 0, 'STI': 1, 'PUSH': 2, 'T0': 4, 'T1': 5, 'T2': 6, 'T3': 7}
# (T0-T3: the temporaries, table entries 8-11; R or Y (YRAW) normalized, 67 bits; stack / TOP untouched)
FMT = {'PC': 0, 'S32': 1, 'S64': 2, 'S80': 3, 'INT': 3, 'P64': 4, 'FIX': 5, 'P64C': 7}
# (FIX: RNDF only renormalizes the carry m[67] (fixed-point results); P64C: 64 bits, rounding toward zero
#  (FYL2XP1))
# (rounding / store format: PC: extended, CW.PC;
#   P64: extended, 64 bits (FPREM, FSCALE, FXTRACT); FMT switches it within an instruction;
#   INT: an integer store, 64-bit precision at the integer position (DENR shifts there); the hardware
#   takes the rounding format from the instruction)
NORMR = {'X': 0, 'Y': 1, 'R': 2, 'RX': 3, 'RY': 4}    # NORM: X / Y / R in place; RX / RY: R normalized into X / Y
# MOV R,X imm 1 (FSCALE): R.e = X.e +- the integer at R.m[18:3] (sign Y.s)
KONST = {'INDEF': 0, 'ZERO': 1, 'INF': 2, 'IIND': 3, 'EMAX': 4, 'EMIN': 5}  # KON: R = constant (ZERO / INF keep
#   R.s; EMAX / EMIN: R.e = 7FFFh / -3FFFh only (FSCALE by a huge value); IIND: the
#   integer indefinite of the store size at R.m[66:3])
SGNM = {'RCDN': 0, 'XOR': 1, 'X': 2, 'Y': 3, 'ZERO': 4, 'ONE': 5, 'F0': 6, 'NX': 7}
# SGN: R.s = (RC == down) / X.s ^ Y.s / X.s / Y.s / 0 / 1 / the microcode flag f0 / !X.s
# CC: condition codes C3 C2 C0 (status word bits 14, 10, 8); b = {C3, C2, C0} (IMM; the assembler takes
# them from imm[8:6] of the source), imm[5] = operands swapped (REL: X is the second operand); imm[2]: pop (as WR)
CCM = {'IMM': 0, 'REL': 1, 'CLASS': 2, 'SIGN': 3, 'QUO': 4, 'QUOI': 5, 'PART': 6, 'C2Z': 7}
# (REL: by CMP's lt / gt; CLASS: FXAM (C1 = X.s); SIGN: X.s ? less : greater; FPREM: QUO C0 C3 C1 = the
#  quotient bits 2 1 0 (QUOI: quotient + 1), PART C2 = 1, both only when the result is written (else C2 = 0
#  alone); C2Z: C2 = b[0] alone)
CC_EQ, CC_UN, CC_SWAP = 0o400, 0o700, 0o040         # (imm values: C3; C3 C2 C0; swap)
STKM = {'INC': 0, 'FREE': 1, 'DEC': 2, 'II': 3}      # STK: TOP + 1 / ST(i) empty / TOP - 1 / i = imm[2:0]
# (LD / LD2 / MIN imm bit 0, IINC: i + 1 after the load; a LD of ST(i) not in the next word)
IINC = 1
KINC = 2                # (LD / LD2 imm bit 1: kpa + 1 after the load)
# LD X imm bit 2 (XR): R = the loaded X as well (MOV R,X merged); bit 3 (PD, with XR; integer format: FIST):
# DENR INT launched from the load (R = X at the integer position in the next cycle; X.e > 403Eh: the
# integer indefinite at STM INTN, as fist_inv)
LDXR, LDPD = 4, 8
# KP: the K pointers (imm: the table address): A kpa (port a, X reads the table), B kpb (port b, Y), AB kpa =
# imm, kpb = imm ^ 1, OFF: both ports back to the register stack.  The RAMs are addressed by the pointers'
# next values: a LD / HADD may read the table in the word after KP or after a KINC.
KPM = {'A': 0, 'B': 1, 'AB': 2, 'OFF': 3, 'AQ': 4, 'BQ': 5}
# (AQ / BQ: kpa / kpb = imm | qh, an 8-aligned table indexed by the quotient bits: FPATAN's atan(c/8) / c/8)
# MUL R (MULR): R = R * Y (R.m[67] must be 0); MUL / MULR set the adder up for HADD (sq, add / subtract by
# X.s == Y.s), R.s ^= Y.s
MULM = {'X': 0, 'R': 2}
# ADD H (HADD): R = X +- R (add when X.s == Y.s; the polynomial's relative coefficient signs), R.e = X.e,
# X = the table at kpa, kpa + 1 (sq kept)
ADDM = {'N': 0, 'H': 1}
# DENR b: the destination (RY: Y = R shifted to the fixed scale 0 (unbiased exponent 0, whatever the format),
# Y.s = R.s; Y.e and R kept)
DENRD = {'R': 0, 'RY': 1}
# UFC: microcode flag f[a] = the source b (imm[0]: f[a] ^= it); in any word, a branch's too
UFCS = {'XS': 0, 'YS': 1, 'Q1': 2, 'QODD': 3, 'F1': 4, 'F2': 5, 'T': 6, 'F0': 7}
# CTL: FINIT, FCLEX, FLDCW (m16; ES / B from the unmasked exceptions), FSTCW / FSTSW (m16 / AX)
CTLM = {'INIT': 0, 'CLEX': 1, 'LDCW': 2, 'STCW': 3, 'STSW': 4, 'LDSW': 5, 'LDTW': 6, 'MASK': 7}
# (LDSW: SW and TOP = the memory word; LDTW: the empty bits from a tag word (11 = empty); MASK (FSTENV): CW
#  exceptions masked, B / ES cleared)
# STM: a = the store format (FMT), or KEEP: st_d as it is (FSTENV / FSAVE: the tag word the TAG loop shifted
# in), BCD: st_d with the sign X.s in bit 79 (FBSTP; the BCD loop wrote bits 71:0)
STMA = dict(FMT, KEEP=5, BCD=6, INTN=7)
# (INTN: the FIST / FISTP fast path's integer store, right after RNDF INT: R.m[66:3], or the adder's 0 - R.m
#  for a negative X (RNDF INT set it up); the range checked in this word (IOV: R.e odd or bits above the
#  size, or the sign bit set (positive) / set with lower bits (negative)): an overflow stores the integer
#  indefinite with IE alone pending (FLG SET semantics: no PE / C1), for the commit, the store and the pop)
# Streams (FSTENV / FSAVE / FLDENV / FRSTOR; the integration builds the memory layout):
#  * a store (STM, CTL STCW / STSW) waits while the last one was not taken (st_v; the integration's st_ack)
#  * MIN waits for an item from the integration (in_v; cmd_mem), latches it as the memory operand (CTL reads
#    it in the next word, LD M80 two words later); never in two consecutive words
#  FSTENV items out: TW, CW, SW; FSAVE: TW, CW, SW, ST(0) .. ST(7); FLDENV items in: SW, CW, TW; FRSTOR: SW,
#  CW, ST(0) .. ST(7) (of the new TOP), TW
# RNDW a: RND PC and WR a R in one word (a: ST0 / STI, imm[2] pop; the fast arithmetic tails after ENDC BZR):
# the stack change at its edge as a WR's, the register RAM written in the next cycle (R rounded; a WR in that
# cycle waits one), the next command's reads of that entry forwarded from R; RND's PE / C1 go straight into
# the commit (not into pend)
# DIVI: start X / Y (divide: R = X / Y) or sqrt(X); DIVL: the loop (one quotient / root bit per cycle, held
# until the last, guard bit at R.m[2], sticky at R.m[0]); see fpmodel.py
# (SQP: before DIVI SQRT, R = 1.0 and the adder set to X - R: an even exponent starts the root at X - 1,
#  its zero check gives the sticky bit; needs the adder set to subtract: LD2)
DIVM = {'DIV': 0, 'SQRT': 1, 'SQP': 2, 'DIV67': 4}
# (DIV67: the divide to R.m[0], q | sticky there: 68 quotient bits)
# REM (FPREM): INIT the loop as a partial remainder (d + 1 or n + 1 steps, n = (d & 31) | 32 for d >= 64, the
# last three quotient bits kept), CADD / CSUB: X = Y (through the shifter), the adder X + R / X - R (CSUB also
# inverts the signs), EXP: R.e = X.e - m - 1 (m = d or n)
REMM = {'INIT': 0, 'CADD': 1, 'CSUB': 2, 'EXP': 3, 'BLD': 4, 'BST': 5, 'TAG': 6}
# Other DIVL loops (REM sets the mode, the step count and the operands):
#  BLD (FBLD, 72 steps, one BCD bit per step from the memory operand, MSB first): X = 2 (X - B - e) + bit,
#    X.m and Y.m cleared; per digit (bits 3..0): B = 0, R, R, 0 and e = 0, 0, b, b (b: the last digit's bit 0),
#    R = the sum of the digit's last step: X = 10 X + digit (R = (X - b) / 2 before each digit). Needs R = 0.
#  BST (FBSTP, X.e[5:0] + 2 steps, X the integer normalized): X shifted left (the adder X - R, R = 0), its top
#    bit into a double-dabble BCD converter in st_d[71:0] (cleared at the command); a carry out of the 18th
#    digit sets OVF
#  TAG (FSTENV / FSAVE, 9 steps): i = -TOP, then i + 1 per step; the tag of ST(i) (read a step before: the
#    register class and empty bit) shifted into st_d[15:0] (the first one shifted out)

# exception / status bits (imm of FLG, FLGIF, END)
# (C1 is bit 7 here; status word bit 9)
IE, DE, ZE, OE, UE, PE, SF, C1 = 1, 2, 4, 8, 16, 32, 64, 0x80
FL = {'IE': IE, 'DE': DE, 'ZE': ZE, 'OE': OE, 'UE': UE, 'PE': PE, 'SF': SF, 'C1': C1}

# BR / CALLC: (conditional) branch / call when the condition holds, the operation runs only when
# it does not (CALLC returns to the next microinstruction); ENDC: if the condition holds, call
# 'addr' with this microinstruction as the return address (it runs again), else run the
# operation and end the instruction
SEQ = ['NEXT', 'JMP', 'BR', 'CALLC', 'CALL', 'RET', 'END', 'ENDC']
SQ = {n: i for i, n in enumerate(SEQ)}

# conditions (state at the start of the microinstruction)
CONDS = ['T', 'SF', 'PUSHF', 'XZ', 'YZ', 'XD', 'YD', 'XI', 'YI', 'XN', 'YN', 'XSN', 'YSN', 'XU',
         'UNS2', 'NAN2', 'XSPC', 'DEN2', 'ZERO2', 'BORROW', 'RZ', 'OVF', 'DENC', 'SGNNE', 'LT',
         'GT', 'IEUM', 'PUSHE', 'SPEC2', 'SPCZ', 'RSPC', 'FLDU', 'SFX', 'PUSHSF', 'BADJ', 'E0', 'EI',
         'RNEG', 'XS', 'IBIG', 'IHI', 'ISGN', 'SQX', 'DLT', 'DM1', 'DBIG', 'QODD', 'XPD', 'YS', 'EBIG',
         'XGE1', 'XGEH', 'XOOR', 'XTNY', 'Q1', 'F0', 'F1', 'F2', 'XLTQ', 'XLTE', 'WRB', 'BZN', 'SFXZ', 'BZR']
# (XGE1 X.e >= 3FFFh, XGEH >= 3FFEh, XOOR >= 403Eh (|x| >= 2^63), XTNY <= 3FBBh, XLTQ <= 3FFCh (|x| < 1/4), XLTE <= 3FFBh (< 1/8); WRB: the pending exceptions block a register write;
#  Q1: quotient bit 1 (qh[1]); F0-F2: the microcode flags; BZN: a borrow or a nonzero R not normalized
#  (after ADD: the sum needs NEGR / NORM before RND; an exact zero sum is rounded by RND: its sign by CW.RC))
# (BZR: BZN, or a nonzero R that RND would leave special (RSPC: the exponent at or below 0 / at or above the
#  largest at CW.PC, before the rounding carry): RNDW cannot end the instruction; R = 0 by the registered
#  flag (ADD / NEGR: the sum, MUL X * Y: a zero operand; checked by fpmodel.py))
# (SPCZ: SF, or an operand neither normal nor zero, or both zero (the ADD / MUL / compare fast paths take
#  one zero operand); SFXZ: SF or X neither normal nor zero (FST); FLDU: a push overflow or a memory operand
#  neither normal nor zero; PUSHE: a push overflow or ST(i) empty (FLD ST(i), no LD))
# (d = X.e - Y.e: DLT d < -1, DM1 d = -1, DBIG d >= 64; QODD: the last quotient bit; XPD: X pseudo-denormal;
#  EBIG: R.e > DFFEh, an overflow even with an unmasked OE's bias; a flag registered from the exponent
#  adder: only in the word after MOV R,X imm 1, checked by fpmodel.py)
# (RNEG: a negative integer (R.m[67], after MOV R); SQX: SF, X not normal or negative; IBIG: X.e > 403Eh (no integer); IHI: the rounded
#  integer magnitude in R has bits above the store size; ISGN: the integer in R (negated for a
#  negative X) has the wrong sign bit)
CC = {n: i for i, n in enumerate(CONDS)}


class U:
    """one microinstruction: U('ADD'), U('LD', 'X', 'ST0'), seq/cond/to as keywords"""
    def __init__(self, op, a=None, b=None, imm=0, seq='NEXT', cond='T', to=None, label=None):
        self.op, self.a, self.b, self.imm = op, a, b, imm
        self.seq, self.cond, self.to, self.label = seq, cond, to, label


def BR(cond, to, op='NOP', a=None, b=None, imm=0):
    return U(op, a, b, imm, 'BR', cond, to)


def CALLC(cond, to, op='NOP', a=None, b=None, imm=0):
    return U(op, a, b, imm, 'CALLC', cond, to)


def ENDC(cond, to, op='NOP', a=None, b=None, imm=0):
    return U(op, a, b, imm, 'ENDC', cond, to)


def JMP(to, op='NOP', a=None, b=None, imm=0):
    return U(op, a, b, imm, 'JMP', 'T', to)


def CALL(to, op='NOP', a=None, b=None, imm=0):
    return U(op, a, b, imm, 'CALL', 'T', to)


def RET(op='NOP', a=None, b=None, imm=0):
    return U(op, a, b, imm, 'RET')


def END(store=0, op='NOP', a=None, b=None, imm=0):
    """imm bit 0: a store instruction (exception commit, POP / WR gate); bit 1: WR gated by an
    unmasked IE only (FLD m32 / m64 load with an unmasked DE); bit 3: no exception commit (the
    status word is kept, C1 too: FNOP); WR XRAW: bit 4 sign inverted, bit 5 sign cleared (FCHS,
    FABS)"""
    return U(op, a, b, store | imm, 'END')


def L(name):
    return ('label', name)


def flags(*n):
    v = 0
    for x in n:
        v |= FL[x]
    return v


# ---------------------------------------------------------------- programs
# Every entry starts with X / Y loaded by the stub; X = softfloat's 'a', Y = 'b'.
# Results go to R; WR / POP / STM are suppressed by the hardware when the pending exceptions
# would stop the write (FPU_exception in 86Box: an unmasked IE, ZE, DE, or OE / UE on a store).
PROG = [
    # ------------------------------------------------ shared routines
    L('inv'),                           # invalid operation: indefinite
    U('FLG', imm=IE),
    RET('KON', 'INDEF'),

    L('nan_ext'),                       # X / Y extended, one of them a NaN (propagateNaNExtF80UI)
    BR('XSN', 'ne_as'),
    BR('YSN', 'ne_bs'),
    JMP('ne_larger'),
    L('ne_as'),
    U('FLG', imm=IE),
    BR('YSN', 'ne_larger'),
    BR('YN', 'ne_b'),
    JMP('ne_a'),
    L('ne_bs'),
    U('FLG', imm=IE),
    BR('XN', 'ne_a'),
    JMP('ne_b'),
    L('ne_larger'),
    U('CMPE'),                          # |exponent|
    BR('LT', 'ne_b'),
    BR('GT', 'ne_a', 'CMPM'),           # significand
    BR('LT', 'ne_b'),
    BR('GT', 'ne_a', 'CMPSE'),          # sign + exponent: the smaller one
    BR('LT', 'ne_a'),
    L('ne_b'),
    U('MOV', 'R', 'Y'),
    RET('QUIET', 'R'),
    L('ne_a'),
    U('MOV', 'R', 'X'),
    RET('QUIET', 'R'),

    L('nan_mem'),                       # Y = ST(0) ('a'), X = 32 / 64-bit memory operand ('b'): FPU_handle_NaN32
    U('FLGIF', imm=IE, cond='XSN'),
    U('FLGIF', imm=IE, cond='YSN'),
    BR('XN', 'nm_bnan'),
    JMP('ne_b'),                        # (a NaN, b not)
    L('nm_bnan'),
    BR('YSN', 'nm_asn'),
    BR('YN', 'nm_aqn'),
    JMP('ne_a'),
    L('nm_asn'),
    BR('XSN', 'nm_larger'),
    JMP('ne_a'),
    L('nm_aqn'),
    BR('XSN', 'ne_b'),
    L('nm_larger'),                     # larger quiet significand, then the smaller sign + exponent
    U('QUIET', 'X'),
    U('QUIET', 'Y'),
    U('CMPM'),
    BR('LT', 'ne_b'),
    BR('GT', 'ne_a', 'CMPSE'),
    BR('GT', 'ne_b'),
    JMP('ne_a'),

    L('nan_memr'),                      # (mirrored: X = ST(0) 'a', Y = memory operand 'b')
    U('FLGIF', imm=IE, cond='XSN'),
    U('FLGIF', imm=IE, cond='YSN'),
    BR('YN', 'nmr_bnan'),
    JMP('ne_a'),
    L('nmr_bnan'),
    BR('XSN', 'nmr_asn'),
    BR('XN', 'nmr_aqn'),
    JMP('ne_b'),
    L('nmr_asn'),
    BR('YSN', 'nmr_larger'),
    JMP('ne_b'),
    L('nmr_aqn'),
    BR('YSN', 'ne_a'),
    L('nmr_larger'),
    U('QUIET', 'X'),
    U('QUIET', 'Y'),
    U('CMPM'),
    BR('LT', 'ne_b'),
    BR('GT', 'ne_a', 'CMPSE'),
    BR('LT', 'ne_a'),
    JMP('ne_b'),

    # addition core: X + Y (Y's sign already the effective one), neither a NaN nor unsupported
    L('add_core'),
    BR('XI', 'a_xinf'),
    BR('YI', 'a_yinf'),
    BR('XZ', 'a_xz'),
    BR('YZ', 'a_yz'),
    BR('DEN2', 'a_den'),
    L('a_go'),
    U('ALIGN'),                         # (also puts the larger exponent in X)
    U('ADD'),
    BR('BORROW', 'a_neg'),
    L('a_sum'),
    BR('RZ', 'a_zero'),
    U('NORM', 'R'),
    L('rnd_ext'),                       # round R to CW.PC in the extended range
    U('RND', 'PC'),
    CALLC('RSPC', 'rnd_pc'),
    RET(),
    L('a_neg'),
    JMP('a_sum', 'NEGR'),
    L('a_den'),                         # denormal operands are normalized before the alignment
    U('FLG', imm=DE),                   # (its sticky bit must stay below the result)
    U('NORM', 'X'),
    JMP('a_go', 'NORM', 'Y'),
    L('a_zero'),                        # exact cancellation: +0, -0 when rounding down
    U('SGN', 'RCDN'),
    RET('KON', 'ZERO'),
    L('a_xinf'),
    U('FLGIF', imm=DE, cond='YD'),
    BR('YI', 'a_ii'),
    RET('MOV', 'R', 'X'),
    L('a_ii'),
    BR('SGNNE', 'inv'),                 # inf - inf
    RET('MOV', 'R', 'X'),
    L('a_yinf'),
    U('FLGIF', imm=DE, cond='XD'),
    RET('MOV', 'R', 'Y'),
    L('a_xz'),
    BR('YZ', 'a_zz'),
    U('FLGIF', imm=DE, cond='YD'),
    U('MOV', 'R', 'Y'),
    JMP('rnd_ext', 'NORM', 'R'),
    L('a_yz'),
    U('FLGIF', imm=DE, cond='XD'),
    U('MOV', 'R', 'X'),
    JMP('rnd_ext', 'NORM', 'R'),
    L('a_zz'),
    BR('SGNNE', 'a_zero'),
    RET('MOV', 'R', 'X'),

    L('fadd'),                          # extended X + Y
    BR('UNS2', 'inv'),
    BR('NAN2', 'nan_ext'),
    JMP('add_core'),
    L('fsub'),                          # extended X - Y
    BR('UNS2', 'inv'),
    BR('NAN2', 'nan_ext'),
    JMP('add_core', 'NEGY'),

    # multiplication core
    L('mul_core'),
    BR('XI', 'm_inf'),
    BR('YI', 'm_inf'),
    BR('ZERO2', 'm_zero'),
    U('FLGIF', imm=DE, cond='DEN2'),
    U('NORM', 'X'),
    U('NORM', 'Y'),
    JMP('rnd_ext', 'MUL'),
    L('m_inf'),
    BR('ZERO2', 'inv'),                 # inf * 0
    U('FLGIF', imm=DE, cond='DEN2'),
    U('SGN', 'XOR'),
    RET('KON', 'INF'),
    L('m_zero'),
    U('FLGIF', imm=DE, cond='DEN2'),
    U('SGN', 'XOR'),
    RET('KON', 'ZERO'),
    L('fmul'),
    BR('UNS2', 'inv'),
    BR('NAN2', 'nan_ext'),
    JMP('mul_core'),

    # division core: X / Y ('a' / 'b' of softfloat extF80_div), neither a NaN nor unsupported
    L('div_core'),
    BR('XI', 'd_xinf'),
    BR('YI', 'd_yinf'),
    BR('YZ', 'd_yz'),
    BR('XZ', 'd_xz'),
    U('FLGIF', imm=DE, cond='DEN2'),
    U('NORM', 'X'),
    U('NORM', 'Y'),
    U('DIVI', 'DIV'),
    JMP('rnd_ext', 'DIVL'),
    L('d_xinf'),                        # inf / inf: invalid, inf / x: inf (DE for a denormal x)
    BR('YI', 'inv'),
    U('FLGIF', imm=DE, cond='YD'),
    U('SGN', 'XOR'),
    RET('KON', 'INF'),
    L('d_yinf'),                        # x / inf: zero
    U('FLGIF', imm=DE, cond='XD'),
    U('SGN', 'XOR'),
    RET('KON', 'ZERO'),
    L('d_yz'),                          # 0 / 0: invalid, x / 0: ZE, inf (no DE for a denormal x)
    BR('XZ', 'inv'),
    U('FLG', imm=ZE),
    U('SGN', 'XOR'),
    RET('KON', 'INF'),
    L('d_xz'),                          # 0 / y: zero (DE for a denormal y)
    U('FLGIF', imm=DE, cond='YD'),
    U('SGN', 'XOR'),
    RET('KON', 'ZERO'),
    L('fdiv'),
    BR('UNS2', 'inv'),
    BR('NAN2', 'nan_ext'),
    JMP('div_core'),
    # square root of X (extF80_sqrt): +-0 kept, negative: invalid (no DE), +inf, a NaN propagated
    L('sq_core'),
    BR('XU', 'inv'),
    BR('XN', 'sq_nan'),
    BR('XZ', 'sq_z'),
    BR('XS', 'inv'),
    BR('XI', 'sq_inf'),
    U('FLG', imm=DE),                   # (a positive denormal)
    U('NORM', 'X'),
    U('DIVI', 'SQP'),
    U('DIVI', 'SQRT'),
    JMP('rnd_ext', 'DIVL'),
    L('sq_nan'), U('FLGIF', imm=IE, cond='XSN'), U('MOV', 'R', 'X'), RET('QUIET', 'R'),
    L('sq_z'), U('SGN', 'X'), RET('KON', 'ZERO'),
    L('sq_inf'), RET('MOV', 'R', 'X'),
    L('fsqrt'), U('LD2', 'ST0', 'M80'), BR('SQX', 'fsqrt_s', 'DIVI', 'SQP'), U('DIVI', 'SQRT'), JMP('fm_st0', 'DIVL'),
    L('fsqrt_s'), BR('SF', 'uf_st0'), CALL('sq_core'), JMP('t_st0'),

    # ------------------------------------------------ tails (result R to its destination)
    L('t_st0'),
    END(0, 'WR', 'ST0', 'R'),
    L('t_sti'),
    END(0, 'WR', 'STI', 'R'),
    L('t_stip'),
    U('WR', 'STI', 'R'),
    END(0, 'POP'),
    # stack underflow (an empty operand): indefinite to the destination if IE is masked
    L('uf_st0'),
    U('FLG', imm=IE | SF),
    JMP('t_st0', 'KON', 'INDEF'),
    L('uf_sti'),
    U('FLG', imm=IE | SF),
    JMP('t_sti', 'KON', 'INDEF'),
    L('uf_stip'),
    U('FLG', imm=IE | SF),
    JMP('t_stip', 'KON', 'INDEF'),
    # stack overflow on a push: indefinite pushed if IE is masked
    L('push_ovf'),
    U('FLG', imm=IE | SF | C1),
    U('KON', 'INDEF'),
    END(0, 'WR', 'PUSH', 'R'),

    # ------------------------------------------------ rounding: denormal / overflow results
    L('h_bz'),                          # after ADD: a negative difference or a cancellation (called
    BR('BORROW', 'hbz_neg', 'NORM', 'R'),   # instead of the RND: returns rounded; an exact zero sum is
    L('hbz_r'), RET('RND', 'PC'),       # rounded by that RND: the sign by CW.RC)
    L('hbz_neg'), U('NEGR'),
    JMP('hbz_r', 'NORM', 'R'),
    # (RSPC: BADJ, OVF, DENC, or a result at the largest exponent that did not overflow: RNDF)
    L('rnd_pc'), BR('BADJ', 'rpc_b'), BR('OVF', 'rpc_o'), BR('DENC', 'rpc_d'), RET('RNDF', 'PC'),
    L('rpc_d'), U('DENR', 'PC'), RET('RNDF', 'PC'),
    L('rpc_o'), RET('OVFR', 'PC'), L('rpc_b'), U('BIAS', 'PC'), RET('RNDF', 'PC'),
    L('rnd_s32'), BR('BADJ', 'rs32_b'), BR('OVF', 'rs32_o'), BR('DENC', 'rs32_d'), RET('RNDF', 'S32'),
    L('rs32_d'), U('DENR', 'S32'), RET('RNDF', 'S32'),
    L('rs32_o'), RET('OVFR', 'S32'), L('rs32_b'), U('BIAS', 'S32'), RET('RNDF', 'S32'),
    L('rnd_s64'), BR('BADJ', 'rs64_b'), BR('OVF', 'rs64_o'), BR('DENC', 'rs64_d'), RET('RNDF', 'S64'),
    L('rs64_d'), U('DENR', 'S64'), RET('RNDF', 'S64'),
    L('rs64_o'), RET('OVFR', 'S64'), L('rs64_b'), U('BIAS', 'S64'), RET('RNDF', 'S64'),

    # ------------------------------------------------ loads
    # (the fast forms in one word: the registered memory operand / RAM port written as it is; ENDC calls the
    #  slow path, which ends by itself)
    L('fld_m32'), ENDC('FLDU', 'fld_m32s', 'WR', 'PUSH', 'MEM', imm=2),
    L('fld_m32s'), JMP('fld_slow', 'LD', 'X', 'M32'),
    L('fld_m64'), ENDC('FLDU', 'fld_m64s', 'WR', 'PUSH', 'MEM', imm=2),
    L('fld_m64s'), JMP('fld_slow', 'LD', 'X', 'M64'),
    L('fld_slow'),                      # push overflow or a special operand
    BR('PUSHF', 'push_ovf'),
    BR('XSN', 'fld_snan'),
    BR('XD', 'fld_den'),
    END(2, 'WR', 'PUSH', 'X'),
    L('fld_snan'),
    U('FLG', imm=IE),
    U('QUIET', 'X'),
    END(2, 'WR', 'PUSH', 'X'),
    L('fld_den'),
    U('FLG', imm=DE),
    U('NORM', 'X'),
    END(2, 'WR', 'PUSH', 'X'),
    L('fld_m80'), ENDC('PUSHF', 'push_ovf', 'WR', 'PUSH', 'MEM'),
    L('fld_sti'), ENDC('PUSHE', 'fld_sti_s', 'WR', 'PUSH', 'RB'),
    L('fld_sti_s'), BR('PUSHF', 'push_ovf'),
    U('FLG', imm=IE | SF),
    U('KON', 'INDEF'),
    END(0, 'WR', 'PUSH', 'R'),

    # ------------------------------------------------ stores
    # FST / FSTP m32 / m64: round to the format; specials as they are (SNaN: IE, quieted)
    L('fst_m32'), U('LD', 'X', 'ST0', imm=LDXR), BR('SFXZ', 'fst_m32_s', 'RND', 'S32'),
    ENDC('RSPC', 'rnd_s32', 'STM', 'S32', 'R', imm=1),
    L('fstp_m32'), U('LD', 'X', 'ST0', imm=LDXR), BR('SFXZ', 'fstp_m32_s', 'RND', 'S32'),
    ENDC('RSPC', 'rnd_s32', 'STM', 'S32', 'R', imm=5),
    L('fst_m64'), U('LD', 'X', 'ST0', imm=LDXR), BR('SFXZ', 'fst_m64_s', 'RND', 'S64'),
    ENDC('RSPC', 'rnd_s64', 'STM', 'S64', 'R', imm=1),
    L('fstp_m64'), U('LD', 'X', 'ST0', imm=LDXR), BR('SFXZ', 'fstp_m64_s', 'RND', 'S64'),
    ENDC('RSPC', 'rnd_s64', 'STM', 'S64', 'R', imm=5),
    L('fst_m32_s'), BR('SF', 'fst_uf32'), CALL('fst_s32'), END(1),
    L('fstp_m32_s'), BR('SF', 'fstp_uf32'), CALL('fst_s32'), END(1, 'POP'),
    L('fst_m64_s'), BR('SF', 'fst_uf64'), CALL('fst_s64'), END(1),
    L('fstp_m64_s'), BR('SF', 'fstp_uf64'), CALL('fst_s64'), END(1, 'POP'),
    L('fst_s32'),                       # (special operands and the slow path)
    BR('XSPC', 'fs32_spec'),
    U('RND', 'S32'),
    CALLC('RSPC', 'rnd_s32'),
    RET('STM', 'S32', 'R'),
    L('fs32_spec'),
    BR('XD', 'fs32_dn'),
    BR('XU', 'fs32_inv'),
    BR('XSN', 'fs32_snan'),
    RET('STM', 'S32', 'R'),
    L('fs32_dn'), U('NORM', 'R'), U('RND', 'S32'), CALLC('RSPC', 'rnd_s32'), RET('STM', 'S32', 'R'),
    L('fs32_inv'), U('FLG', imm=IE), U('KON', 'INDEF'), RET('STM', 'S32', 'R'),
    L('fs32_snan'), U('FLG', imm=IE), U('QUIET', 'R'), RET('STM', 'S32', 'R'),
    L('fst_s64'),
    BR('XSPC', 'fs64_spec'),
    U('RND', 'S64'),
    CALLC('RSPC', 'rnd_s64'),
    RET('STM', 'S64', 'R'),
    L('fs64_spec'),
    BR('XD', 'fs64_dn'),
    BR('XU', 'fs64_inv'),
    BR('XSN', 'fs64_snan'),
    RET('STM', 'S64', 'R'),
    L('fs64_dn'), U('NORM', 'R'), U('RND', 'S64'), CALLC('RSPC', 'rnd_s64'), RET('STM', 'S64', 'R'),
    L('fs64_inv'), U('FLG', imm=IE), U('KON', 'INDEF'), RET('STM', 'S64', 'R'),
    L('fs64_snan'), U('FLG', imm=IE), U('QUIET', 'R'), RET('STM', 'S64', 'R'),
    # stack underflow on a store: indefinite stored if IE is masked
    L('fst_uf32'), U('FLG', imm=IE | SF), U('KON', 'INDEF'), END(1, 'STM', 'S32', 'R'),
    L('fstp_uf32'), U('FLG', imm=IE | SF), U('KON', 'INDEF'), U('STM', 'S32', 'R'), END(1, 'POP'),
    L('fst_uf64'), U('FLG', imm=IE | SF), U('KON', 'INDEF'), END(1, 'STM', 'S64', 'R'),
    L('fstp_uf64'), U('FLG', imm=IE | SF), U('KON', 'INDEF'), U('STM', 'S64', 'R'), END(1, 'POP'),
    L('fstp_m80'), U('LD', 'X', 'ST0'), ENDC('SF', 'fstp_uf80', 'STM', 'S80', 'XRAW', imm=5),
    L('fstp_uf80'), U('FLG', imm=IE | SF), U('KON', 'INDEF'), U('STM', 'S80', 'R'), END(1, 'POP'),
    L('fst_sti'), ENDC('E0', 'uf_sti', 'WR', 'STI', 'RA'),
    L('fstp_sti'), ENDC('E0', 'uf_stip', 'WR', 'STI', 'RA', imm=4),
]


# ---------------------------------------------------------------- block A: register moves, compares, constants
def cc(mode, imm=0, seq='NEXT', to=None):
    return U('CC', mode, None, imm, seq, 'T', to)


PROG_A = [
    # FXCH: both raw words swapped; an empty one becomes the indefinite (IE masked)
    L('fxch'), U('LD2', 'ST0', 'STI'), BR('SF', 'fxch_s', 'WR', 'STI', 'XRAW'), END(0, 'WR', 'ST0', 'YRAW'),
    L('fxch_s'), U('FLG', imm=IE | SF), BR('E0', 'fxch_e0', 'KON', 'INDEF'),
    U('WR', 'STI', 'XRAW'), END(0, 'WR', 'ST0', 'R'),
    L('fxch_e0'), U('KON', 'INDEF'), BR('EI', 'fxch_ee'), U('WR', 'STI', 'R'), END(0, 'WR', 'ST0', 'YRAW'),
    L('fxch_ee'), U('WR', 'STI', 'R'), END(0, 'WR', 'ST0', 'R'),
    # FCHS / FABS: the sign of the raw word
    L('fchs'), ENDC('E0', 'uf_st0', 'WR', 'ST0', 'RA', imm=0o20),
    L('fabs'), ENDC('E0', 'uf_st0', 'WR', 'ST0', 'RA', imm=0o40),
    # constants: ST(i) reads the constant table (dispatch: kmode; the RC-adjusted copies by CW.RC)
    L('fld_k'), ENDC('PUSHF', 'push_ovf', 'WR', 'PUSH', 'RA'),
    L('fnop'), END(8),
    L('fincstp'), END(0, 'STK', 'INC'),
    L('fdecstp'), END(0, 'STK', 'DEC'),
    L('ffree'), END(0, 'STK', 'FREE'),
    L('ffreep'), U('STK', 'FREE'), END(0, 'POP'),
    # block B: control (no exception commit: C1 kept)
    L('finit'), END(8, 'CTL', 'INIT'),
    L('fclex'), END(8, 'CTL', 'CLEX'),
    L('fldcw'), END(8, 'CTL', 'LDCW'),
    L('fstcw'), END(8, 'CTL', 'STCW'),
    L('fstsw'), END(8, 'CTL', 'STSW'),
    # block C: integers.  The memory operand is a DEN-class value: an integer (m16 / m32 sign-extended
    # in the high dword, m64) with its exponent, sign in X.m[67]; negated by NEGR (MOV R sets the
    # adder up for a negative one), normalized by NORM
    L('fild'), BR('PUSHF', 'push_ovf', 'LD', 'X', 'M80', imm=LDXR),
    BR('RNEG', 'fild_n', 'NORM', 'R'), END(0, 'WR', 'PUSH', 'R'),
    L('fild_n'), U('NEGR'), U('NORM', 'R'), END(0, 'WR', 'PUSH', 'R'),
    # FIST: R = ST(0) shifted to the integer position (DENR) and rounded by RC (RNDF, which also sets
    # the adder up for NEGR); range by IHI (magnitude) and ISGN (after the negation)
    # Fast path (X normal or zero): DENR INT from the load (LD PD), the range check and the negation in
    # STM INTN (X.e > 403Eh: the indefinite, IE alone, as fist_inv)
    L('fist'), U('LD', 'X', 'ST0', imm=LDXR | LDPD), BR('SFXZ', 'fist_s', 'RNDF', 'INT'), END(1, 'STM', 'INTN'),
    L('fistp'), U('LD', 'X', 'ST0', imm=LDXR | LDPD), BR('SFXZ', 'fistp_s', 'RNDF', 'INT'), END(5, 'STM', 'INTN'),
    L('fist_s'), BR('SF', 'fist_uf'), CALL('fist_c'), END(1, 'STM', 'S80', 'R'),
    L('fistp_s'), BR('SF', 'fistp_uf'), CALL('fist_c'), END(5, 'STM', 'S80', 'R'),
    # (IHI / ISGN are registered: two words after R is written)
    L('fist_c'), BR('XU', 'fist_inv'), BR('IBIG', 'fist_inv', 'MOV', 'R', 'X'), U('DENR', 'INT'),
    U('RNDF', 'INT'), BR('XS', 'fist_n'), BR('IHI', 'fist_inv'), BR('ISGN', 'fist_inv'), RET(),
    L('fist_n'), BR('IHI', 'fist_inv'), U('NEGR'), U('NOP'), BR('ISGN', 'fist_inv'), RET(),
    L('fist_inv'), U('FLG', 'SET', imm=IE), RET('KON', 'IIND'),     # (softfloat: only IE, no PE / C1)
    L('fist_uf'), U('FLG', imm=IE | SF), U('KON', 'IIND'), END(1, 'STM', 'S80', 'R'),
    L('fistp_uf'), U('FLG', imm=IE | SF), U('KON', 'IIND'), END(5, 'STM', 'S80', 'R'),
    # FTST: ST(0) against +0; unordered (C3 C2 C0) for an empty register or a NaN, IE masked or not
    L('ftst'), U('LD', 'X', 'ST0'), BR('SFX', 'ftst_s'), END(0, 'CC', 'SIGN'),
    L('ftst_s'), BR('SF', 'ftst_uf'), BR('XU', 'ftst_inv'), BR('XN', 'ftst_inv'), BR('XZ', 'ftst_z'),
    U('FLGIF', imm=DE, cond='XD'), END(0, 'CC', 'SIGN'),
    L('ftst_uf'), U('FLG', imm=IE | SF), U('CC', 'IMM', None, CC_UN, 'END'),
    L('ftst_inv'), U('FLG', imm=IE), U('CC', 'IMM', None, CC_UN, 'END'),
    L('ftst_z'), U('CC', 'IMM', None, CC_EQ, 'END'),
    # FXAM: by the class of ST(0) (empty: C3 C0), C1 = its sign
    L('fxam'), U('LD', 'X', 'ST0'), U('CC', 'CLASS'), END(0),         # (C1 by the commit)
    # compares: X = ST(0) ('a'), Y = ST(i) ('b'); the routines set C3 C2 C0 (not for an unmasked IE)
    L('cmps_f'), BR('SF', 'c_uf'), BR('UNS2', 'c_inv'), BR('NAN2', 'c_inv'), JMP('c_ord'),
    L('cmps_u'), BR('SF', 'c_uf'), BR('UNS2', 'c_inv'), BR('NAN2', 'c_unan'),
    L('c_ord'), U('FLGIF', imm=DE, cond='DEN2'), BR('XZ', 'c_xz'),
    L('c_cmp'), U('CMP'), RET('CC', 'REL'),
    L('c_xz'), BR('YZ', 'c_eq'), JMP('c_cmp'),
    L('c_eq'), U('CC', 'IMM', None, CC_EQ, 'RET'),
    L('c_unan'), BR('XSN', 'c_inv'), BR('YSN', 'c_inv'), U('CC', 'IMM', None, CC_UN, 'RET'),
    L('c_uf'), U('FLG', imm=IE | SF), JMP('c_unord'),
    L('c_inv'), U('FLG', imm=IE),
    L('c_unord'), BR('IEUM', 'c_ret'), U('CC', 'IMM', None, CC_UN, 'RET'),
    L('c_ret'), RET(),
    # memory operand: X = m32 / m64 ('b', normalized: its exponent is the format's), Y = ST(0)
    L('cmps_m'), BR('SF', 'c_uf'), BR('UNS2', 'c_inv'), BR('NAN2', 'c_inv'),
    U('FLGIF', imm=DE, cond='DEN2'), U('NORM', 'X'), BR('XZ', 'c_xzm'),
    L('c_cmpm'), U('CMP'), U('CC', 'REL', None, CC_SWAP, 'RET'),
    L('c_xzm'), BR('YZ', 'c_eq'), JMP('c_cmpm'),
]


def prem_stubs():
    """FPREM / FPREM1 (X = ST(0) 'a', Y = ST(1) 'b', format P64): a partial remainder by the divide loop.
    d = the exponent difference; d < -1: a; else m = d (n = (d & 31) | 32 for d >= 64: a partial result,
    C2 = 1) steps, then t = 2 r - b by the adder into R (exact), the result u = t + b (truncating) or b - t
    (FPREM1 rounding the quotient up: t > 0, or t = 0 and the quotient odd) at exponent X.e - m - 1"""
    p = []
    for nm in ('fprem', 'fprem1'):
        go = nm + '_go'
        p += [L(nm), U('LD2', 'ST0', 'STI'), BR('SPEC2', nm + '_s'),
              L(go), BR('DLT', 'fpr_a', 'REM', 'INIT'), BR('DM1', nm + '_t'), U('DIVL'),
              L(nm + '_t'), U('ADD')]
        if nm == 'fprem1':
            p += [BR('DBIG', 'fpr_dn'), BR('RNEG', 'fpr_dn'), BR('RZ', 'fpr1_tie'),
                  L('fpr1_up'), U('REM', 'CSUB'), U('ADD'), U('REM', 'EXP'), U('NORM', 'R'), U('RND', 'P64'),
                  CALLC('RSPC', 'rnd_pc'), U('CC', 'QUOI'), END(0, 'WR', 'ST0', 'R'),
                  L('fpr1_tie'), BR('QODD', 'fpr1_up'), JMP('fpr_dn')]
        else:
            p += [L('fpr_dn'), U('REM', 'CADD'), U('ADD'), U('REM', 'EXP'), U('NORM', 'R'), U('RND', 'P64'),
                  CALLC('RSPC', 'rnd_pc'), BR('DBIG', 'fpr_part'), U('CC', 'QUO'), END(0, 'WR', 'ST0', 'R'),
                  L('fpr_part'), U('CC', 'PART'), END(0, 'WR', 'ST0', 'R'),
                  # (d < -1, b infinite, a zero: a; a pseudo-denormal in the normal form)
                  L('fpr_a'), U('LD', 'X', 'ST0'), BR('XPD', 'fpr_ap'), U('CC', 'QUO'), END(0, 'WR', 'ST0', 'XRAW'),
                  L('fpr_ap'), U('NORM', 'X'), U('CC', 'QUO'), END(0, 'WR', 'ST0', 'XRAW'),
                  L('fpr_uf'), U('CC', 'C2Z'), JMP('uf_st0'),
                  L('fpr_inv'), U('CC', 'C2Z'), JMP('m_inv'),
                  L('fpr_nan'), U('CC', 'C2Z'), CALL('nan_ext'), JMP('t_st0'),
                  L('fpr_yi'), U('FLGIF', imm=DE, cond='XD'), JMP('fpr_a'),
                  L('fpr_xz'), U('FLGIF', imm=DE, cond='YD'), JMP('fpr_a')]
        p += [L(nm + '_s'), BR('SF', 'fpr_uf'), BR('UNS2', 'fpr_inv'), BR('NAN2', 'fpr_nan'), BR('XI', 'fpr_inv'),
              BR('YI', 'fpr_yi'), BR('YZ', 'fpr_inv'), BR('XZ', 'fpr_xz'), U('FLGIF', imm=DE, cond='DEN2'),
              U('NORM', 'X'), JMP(go, 'NORM', 'Y')]
    return p


PROG_E = [
    # FRNDINT (format INT): as FIST, shifted to the integer position (DENR) and rounded by RC (RNDF), then
    # renormalized; |a| >= 2^63, zero, inf: a
    L('frndint'), U('LD', 'X', 'ST0'), BR('SFX', 'frnd_s'), BR('IBIG', 'frnd_a', 'MOV', 'R', 'X'),
    L('frnd_r'), U('DENR', 'INT'), U('RNDF', 'INT'), U('NORM', 'R'), END(0, 'WR', 'ST0', 'R'),
    L('frnd_a'), END(0, 'WR', 'ST0', 'XRAW'),
    L('frnd_s'), BR('SF', 'uf_st0'), BR('XU', 'm_inv'), BR('XN', 'frnd_n'), BR('XZ', 'frnd_a'), BR('XI', 'frnd_a'),
    U('FLG', imm=DE), JMP('frnd_r', 'MOV', 'R', 'X'),
    L('frnd_n'), CALL('sq_nan'), JMP('t_st0'),
    # FXTRACT (format P64): ST(0) = the exponent as a value, push the significand with exponent 3FFFh
    L('fxtract'), U('LD', 'X', 'ST0'), BR('PUSHSF', 'fxt_f'), BR('XSPC', 'fxt_s'),
    # (the significand pushed, the exponent's integer word written to ST(1), read back into Y, normalized)
    L('fxt_go'), U('WR', 'PUSH', 'XRAW', 0o100), U('WR', 'STI', 'XINT'), U('NOP'), U('LD2', 'M80', 'STI'),
    U('MOV', 'R', 'Y'), U('NORM', 'R'), END(0, 'WR', 'STI', 'R'),
    L('fxt_f'), BR('SF', 'fxt_uf'), U('FLG', imm=IE | SF | C1), JMP('fxt_ff', 'KON', 'INDEF'),
    L('fxt_uf'), U('FLG', imm=IE | SF), U('KON', 'INDEF'),
    L('fxt_ff'), U('WR', 'ST0', 'R'), END(0, 'WR', 'PUSH', 'R'),
    L('fxt_s'), BR('XU', 'fxt_inv'), BR('XN', 'fxt_nan'), BR('XZ', 'fxt_z'), BR('XI', 'fxt_i'), U('FLG', imm=DE),
    JMP('fxt_go', 'NORM', 'X'),
    L('fxt_inv'), U('FLG', imm=IE), JMP('fxt_ff', 'KON', 'INDEF'),
    L('fxt_nan'), CALL('sq_nan'), JMP('fxt_ff'),
    L('fxt_z'), U('FLG', imm=ZE), U('SGN', 'ONE'), U('KON', 'INF'), U('WR', 'ST0', 'R'), END(0, 'WR', 'PUSH', 'XRAW'),
    L('fxt_i'), U('SGN', 'ZERO'), U('KON', 'INF'), U('WR', 'ST0', 'R'), END(0, 'WR', 'PUSH', 'XRAW'),
    # FSCALE (format P64; INT for the shift of b): a * 2^trunc(b) (X = a, Y = b): b's integer by DENR (a
    # negative shift: none), the exponent X.e +- it (MOV R,X imm 1), rounded; |b| >= 2^16 (IHI, 16 bits): the
    # exponent 7FFFh / -3FFFh; |b| < 1: by 0 (a, rounded: unchanged, a denormal renormalized)
    L('fscale'), U('LD2', 'ST0', 'STI'), BR('SPEC2', 'fsc_s'),
    L('fsc_n'), U('FMT', 'INT'), U('MOV', 'R', 'Y'), U('DENR', 'INT'), U('FMT', 'P64'), BR('IHI', 'fsc_big'),
    U('MOV', 'R', 'X', 1), BR('EBIG', 'fsc_ovf'),
    L('fsc_rnd'), U('RND', 'P64'), ENDC('RSPC', 'rnd_pc', 'WR', 'ST0', 'R'),
    L('fsc_ovf'), U('OVFR', 'P64'), END(0, 'WR', 'ST0', 'R'),
    L('fsc_a'), END(0, 'WR', 'ST0', 'XRAW'),
    L('fsc_big'), U('MOV', 'R', 'X'), BR('YS', 'fsc_bn'), JMP('fsc_rnd', 'KON', 'EMAX'),
    L('fsc_bn'), JMP('fsc_rnd', 'KON', 'EMIN'),
    L('fsc_s'), BR('SF', 'uf_st0'), BR('UNS2', 'm_inv'), BR('NAN2', 'fsc_nan'), BR('XI', 'fsc_xi'), BR('YI', 'fsc_yi'),
    BR('XZ', 'fsc_xz'), U('FLGIF', imm=DE, cond='YD'), BR('XD', 'fsc_xd'), BR('YZ', 'fsc_a'), JMP('fsc_n'),
    L('fsc_xd'), U('FLG', imm=DE), JMP('fsc_n', 'NORM', 'X'),
    L('fsc_nan'), CALL('nan_ext'), JMP('t_st0'),
    L('fsc_xi'), U('FLGIF', imm=DE, cond='YD'), BR('YI', 'fsc_xii'), JMP('fsc_a'),
    L('fsc_xii'), BR('YS', 'm_inv'), JMP('fsc_a'),       # (inf * 2^-inf: invalid)
    L('fsc_yi'), BR('XZ', 'fsc_yiz'), U('FLGIF', imm=DE, cond='XD'), U('SGN', 'X'), BR('YS', 'fsc_yin'),
    JMP('t_st0', 'KON', 'INF'),
    L('fsc_yin'), JMP('t_st0', 'KON', 'ZERO'),
    L('fsc_yiz'), BR('YS', 'fsc_a'), JMP('m_inv'),        # (0 * 2^inf: invalid)
    L('fsc_xz'), U('FLGIF', imm=DE, cond='YD'), JMP('fsc_a'),
]


# block F: packed BCD, environment, state save / restore
PROG_F = [
    # FBLD: X = the operand as a DEN-class value (exponent 16449: the integer at m[60:0], sign), the BCD
    # loop converts the 18 digits (A-F digits too, as softfloat: a sum of digit * 10^k), R = X, normalized
    L('fbld'), BR('PUSHF', 'push_ovf', 'LD2', 'M80', 'M80'), U('KON', 'ZERO'), U('REM', 'BLD'), U('DIVL'),
    U('ADD'), U('NORM', 'R'), END(0, 'WR', 'PUSH', 'R'),
    # FBSTP: FISTP m64's rounding (magnitude), normalized into X, the double-dabble loop; 18 digits or more
    # (OVF, also -2^63): invalid (IE alone), the BCD indefinite (= the extended real indefinite)
    L('fbstp'), U('LD', 'X', 'ST0'), BR('SF', 'fbst_uf'), BR('XU', 'fbst_inv'),
    BR('IBIG', 'fbst_inv', 'MOV', 'R', 'X'), U('DENR', 'INT'), U('RNDF', 'INT'), U('NORM', 'RX'),
    BR('IHI', 'fbst_inv', 'KON', 'ZERO'), U('REM', 'BST'), U('DIVL'), BR('OVF', 'fbst_inv'), END(5, 'STM', 'BCD'),
    L('fbst_inv'), U('FLG', 'SET', imm=IE), U('KON', 'INDEF'), END(5, 'STM', 'S80', 'R'),
    L('fbst_uf'), U('FLG', imm=IE | SF), U('KON', 'INDEF'), END(5, 'STM', 'S80', 'R'),
    # FNSTENV: TW, CW, SW out; then exceptions masked, B / ES cleared (no commit: C1 kept)
    L('fstenv'), U('REM', 'TAG'), U('DIVL'), U('STM', 'KEEP'), U('CTL', 'STCW'), U('CTL', 'STSW'),
    END(8, 'CTL', 'MASK'),
    # FLDENV: SW, CW (ES / B from the unmasked exceptions, as FLDCW), TW in
    L('fldenv'), U('MIN'), U('CTL', 'LDSW'), U('MIN'), U('CTL', 'LDCW'), U('MIN'), END(8, 'CTL', 'LDTW'),
    # FNSAVE: as FNSTENV, then ST(0) .. ST(7) as they are (empty ones too), then FINIT
    L('fsave'), U('REM', 'TAG'), U('DIVL'), U('STK', 'II', imm=0), U('STM', 'KEEP'), U('CTL', 'STCW'),
    U('CTL', 'STSW'), CALL('sv2'), CALL('sv2'), CALL('sv2'), CALL('sv2'), END(8, 'CTL', 'INIT'),
    L('sv2'), CALL('sv1'),
    L('sv1'), U('LD2', 'M80', 'STI', imm=IINC), RET('STM', 'S80', 'Y'),
    # FRSTOR: SW, CW, ST(0) .. ST(7) of the new TOP (written, then the empty bits from TW)
    L('frstor'), U('MIN'), U('CTL', 'LDSW'), U('MIN'), U('CTL', 'LDCW'), U('STK', 'II', imm=7),
    CALL('rs2'), CALL('rs2'), CALL('rs2'), CALL('rs2'), U('MIN'), END(8, 'CTL', 'LDTW'),
    L('rs2'), CALL('rs1'),
    L('rs1'), U('MIN', imm=IINC), U('NOP'), U('LD', 'X', 'M80'), RET('WR', 'STI', 'XRAW'),
]


def cmp_stubs():
    """FCOM / FCOMP / FCOMPP / FUCOM* (registers), FCOM / FCOMP m32 / m64: a fast path for two
    ordinary operands"""
    p = []
    for lab, src, slow, pops, sw in (('fcom', 'STI', 'cmps_f', 0, 0), ('fcomp', 'STI', 'cmps_f', 1, 0),
                                     ('fcompp', 'STI', 'cmps_f', 2, 0), ('fucom', 'STI', 'cmps_u', 0, 0),
                                     ('fucomp', 'STI', 'cmps_u', 1, 0), ('fucompp', 'STI', 'cmps_u', 2, 0),
                                     ('fcom_m32', 'M32', 'cmps_m', 0, 1), ('fcomp_m32', 'M32', 'cmps_m', 1, 1),
                                     ('fcom_m64', 'M64', 'cmps_m', 0, 1), ('fcomp_m64', 'M64', 'cmps_m', 1, 1)):
        ld = U('LD2', 'ST0', 'STI') if src == 'STI' else U('LD2', src, 'ST0')
        ccimm = CC_SWAP if sw else 0
        p += [L(lab), ld, L(lab + '_x'), BR('SPCZ', lab + '_s', 'CMP')]
        if pops < 2:
            p += [U('CC', 'REL', None, ccimm | (4 if pops else 0), 'END')]
        else:
            p += [U('CC', 'REL', None, ccimm | 4), END(0, 'POP')]
        p += [L(lab + '_s'), CALL(slow)] + [U('POP')] * (pops - 1) + [END(0, 'POP') if pops else END(0)]
    p += [L('ficom'), U('LD2', 'M80', 'ST0'), CALL('int_cv'), JMP('fcom_m32_x'),
          L('ficomp'), U('LD2', 'M80', 'ST0'), CALL('int_cv'), JMP('fcomp_m32_x'),
          # an integer memory operand (X) converted and normalized into X
          L('int_cv'), U('MOV', 'R', 'X'), BR('RNEG', 'int_cv_n'), RET('NORM', 'RX'),
          L('int_cv_n'), U('NEGR'), RET('NORM', 'RX'),
          # (into Y: FIDIV, the integer in X and Y; an integer 0 is already a zero in Y)
          L('int_cvy'), U('MOV', 'R', 'X'), BR('RNEG', 'int_cvy_n'), RET('NORM', 'RY'),
          L('int_cvy_n'), U('NEGR'), RET('NORM', 'RY')]
    return p


def arith_stubs():
    """arithmetic forms: a fast path for two ordinary operands, the routines for the rest"""
    p = []
    # register forms: (label, a, b, kind, dest)
    regf = [('fadd_st0_sti', 'ST0', 'STI', 'ADD', 'ST0'), ('fmul_st0_sti', 'ST0', 'STI', 'MUL', 'ST0'),
            ('fsub_st0_sti', 'ST0', 'STI', 'SUB', 'ST0'), ('fsubr_st0_sti', 'STI', 'ST0', 'SUB', 'ST0'),
            ('fadd_sti_st0', 'STI', 'ST0', 'ADD', 'STI'), ('fmul_sti_st0', 'ST0', 'STI', 'MUL', 'STI'),
            ('fsubr_sti_st0', 'ST0', 'STI', 'SUB', 'STI'), ('fsub_sti_st0', 'STI', 'ST0', 'SUB', 'STI'),
            ('faddp', 'STI', 'ST0', 'ADD', 'STIP'), ('fmulp', 'STI', 'ST0', 'MUL', 'STIP'),
            ('fsubrp', 'ST0', 'STI', 'SUB', 'STIP'), ('fsubp', 'STI', 'ST0', 'SUB', 'STIP'),
            ('fdiv_st0_sti', 'ST0', 'STI', 'DIV', 'ST0'), ('fdivr_st0_sti', 'STI', 'ST0', 'DIV', 'ST0'),
            ('fdivr_sti_st0', 'ST0', 'STI', 'DIV', 'STI'), ('fdiv_sti_st0', 'STI', 'ST0', 'DIV', 'STI'),
            ('fdivrp', 'ST0', 'STI', 'DIV', 'STIP'), ('fdivp', 'STI', 'ST0', 'DIV', 'STIP')]
    tails = {'ST0': ('t_st0', 'uf_st0'), 'STI': ('t_sti', 'uf_sti'), 'STIP': ('t_stip', 'uf_stip')}
    rout = {'ADD': 'fadd', 'SUB': 'fsub', 'MUL': 'fmul', 'DIV': 'fdiv'}

    # shared tails per destination: fa_ (after ADD), fm_ (after DIVL: FDIV to ST(0), FSQRT) round and write in
    # one word (RNDW) unless BZR; the slow tails: fs_ (after ADD: NEGR / NORM, RND), fr_ (RND), fe_ (the write);
    # the fast paths jump there with their last operation (no extra cycle); MUL's RNDW in its own form
    # (FDIV to ST(i): fr_, one cycle of 30-70 not worth the ROM words)
    def rndw(dest, slow):
        return ENDC('BZR', slow, 'RNDW', 'STI' if dest != 'ST0' else 'ST0', imm=4 if dest == 'STIP' else 0)
    for dest in ('ST0', 'STI', 'STIP'):
        d = dest.lower()
        p += [L('fr_' + d), JMP('fe_' + d, 'RND', 'PC'), L('fs_' + d), CALLC('BZN', 'h_bz', 'RND', 'PC'), L('fe_' + d),
              ENDC('RSPC', 'rnd_pc', 'WR', 'STI' if dest != 'ST0' else 'ST0', 'R', imm=4 if dest == 'STIP' else 0),
              L('fa_' + d), rndw(dest, 'fs_' + d)]
    p += [L('fm_st0'), rndw('ST0', 'fr_st0')]

    def fast(slow, kind, mode, dest):
        d = dest.lower()
        if kind == 'MUL':
            return [BR('SPCZ', slow, 'MUL'), rndw(dest, 'fr_' + d)]
        if kind == 'DIV':
            return [BR('SPEC2', slow, 'DIVI', 'DIV'), JMP('fm_st0' if dest == 'ST0' else 'fr_' + d, 'DIVL')]
        return [BR('SPCZ', slow, 'ALIGN', None, mode), JMP('fa_' + d, 'ADD')]
    done = set()
    for lab, a, b, kind, dest in regf:
        slow = 'rs_%s_%s' % (rout[kind], dest.lower())       # (shared by the forms of one routine / destination)
        p += [L(lab), U('LD2', a, b)] + fast(slow, kind, 'SUB' if kind == 'SUB' else 'ADD', dest)
        if slow not in done:
            done.add(slow)
            p += [L(slow), BR('SF', tails[dest][1]), CALL(rout[kind]), JMP(tails[dest][0])]
    # memory forms: X = the operand, Y = ST(0) (Y only reads the register stack); NaNs by the
    # memory rule; FSUB = ST(0) - m = Y - X, FSUBR = m - ST(0) = X - Y
    # FDIV m = ST(0) / m: X = ST(0), Y = the operand (the mirrored NaN rule; FIDIV: converted into Y)
    for sz in (32, 64):
        m = 'M%d' % sz
        for name, kind, mode, core, neg in (('fadd', 'ADD', 'ADD', 'add_core', None),
                                            ('fmul', 'MUL', None, 'mul_core', None),
                                            ('fsub', 'SUB', 'RSUB', 'add_core', 'NEGX'),
                                            ('fsubr', 'SUB', 'SUB', 'add_core', 'NEGY'),
                                            ('fdiv', 'DIV', None, 'div_core', None),
                                            ('fdivr', 'DIV', None, 'div_core', None)):
            lab = '%s_m%d' % (name, sz)
            rev = name == 'fdiv'
            slow = name + '_ms'                 # (m32 and m64 share it)
            p += [L(lab), U('LD2', 'ST0', m) if rev else U('LD2', m, 'ST0'), L(lab + '_x')] + fast(slow, kind, mode, 'ST0')
            if sz == 32:                # (m16 / m32 integer: converted, then as m32)
                p += [L('fi' + name[1:]), U('LD2', 'M80', 'M80' if rev else 'ST0'), CALL('int_cvy' if rev else 'int_cv')]
                p += [JMP(lab + '_x', 'LD', 'X', 'ST0') if rev else JMP(lab + '_x')]
                p += [L(slow), BR('SF', 'uf_st0'), BR('UNS2', 'm_inv'), BR('NAN2', 'm_nanr' if rev else 'm_nan')]
                if neg:
                    p += [U(neg)]
                p += [CALL(core), JMP('t_st0')]
    p += [L('m_inv'), CALL('inv'), JMP('t_st0'),
          L('m_nan'), CALL('nan_mem'), JMP('t_st0'),
          L('m_nanr'), CALL('nan_memr'), JMP('t_st0')]
    return p


# the register RAM (256 x 83: s, e[14:0], m[66:0]): 0-7 the stack, 8-11 the temporaries T0-T3, 16-31 the FLD
# constants, 32- the transcendental constants (KADDR: name -> address; HS: a Horner table's R.s at the end)
def _l2e():
    from decimal import Decimal, getcontext
    getcontext().prec = 60
    v = 1 / Decimal(2).ln()
    return int((v * (1 << 66)).to_integral_value())


def _ktable():
    import fpconst
    ent, addr, hs, hdeg = {}, {}, {}, {}
    a = 32

    def put(name, vals):
        nonlocal a
        addr[name] = a
        for v in vals:
            assert a < 256, 'K table full'
            ent[a] = v
            a += 1
    P66 = (0xC90FDAA22168C234 << 2) | 3             # pi / 2, 66 bits (86Box FLOAT_PI_HI and 2 bits of FLOAT_PI_LO)
    put('LN2', [(0, 0x3FFE, (0xB17217F7D1CF79AB << 3) | 6)])   # (86Box's 66-bit ln 2: F2XM1's tiny argument)
    put('M1', [(1, 0x3FFF, 1 << 66)])
    put('P66', [(0, 0x3FFF, P66 << 1)])
    put('ONE4K', [(0, 0x4000, 1 << 65)])            # (1.0 at exponent 4000h: m + 1 never carries)
    put('SQ2H', [(0, 0x3FFF, 0xB504F333F9DE6484 << 3)])
    put('TWO', [(0, 0x4000, 1 << 66)])
    put('ONE', [(0, 0x3FFF, 1 << 66)])
    put('PI4', [(0, 0x3FFE, P66 << 1)])             # (pi / 4: 86Box's 66-bit pi)
    put('P34', [(0, 0x4000, (0x96CBE3F9990E91A7 << 3) | 5)])   # (3 pi / 4: 86Box's 68-bit, sticky)
    put('L2E', [(0, 0x3FFF, _l2e())])               # (1 / ln 2, 67 bits: FYL2XP1's tiny argument)
    put('H3F', [(0, 0x3FFF, 1 << 65)])             # (0.5 at exponent 3FFFh: FYL2XP1's c = 1/2)
    put('Z1', [(0, 0x4000, 0)])                     # (0 at exponent 4000h: ALIGN moves x to the scale +1; E next)
    for nm, s0, sp, vals in fpconst.TABLES:
        if nm in ('AC', 'C8'):
            a = (a + 7) & ~7                        # (KP AQ / BQ: imm | qh)
        put(nm, vals)
        hs[nm] = s0
        hdeg[nm] = (len(vals) - 1 - sp, sp)
    return ent, addr, hs, hdeg


KTAB, KADDR, HS, HDEG = _ktable()


# ---------------------------------------------------------------- phase 4: transcendentals
# Fixed-point Horner (one chain, unrolled; the caller starts it): KP A table; LD X,K KINC (c_n); MUL (R = c_n z,
# z in Y); LD X,K KINC (c_n-1); CALL hc<n-1> with HADD.  Each step MULR (R = R z) and HADD (R = X +- R, X = the
# next coefficient): 5 cycles.  R.s at the end: HS[table]; R.e: c0's label.
def horner_chain(n=14):
    p = []
    for k in range(n, 0, -1):
        p += [L('hc%d' % k), U('MUL', 'R'), RET('ADD', 'H') if k == 1 else U('ADD', 'H')]
    return p


def hpoly(name):
    """evaluate the Horner table 'name' on z (in Y): R = its value at c0's scale (sign HS[name])"""
    n, sp = HDEG[name]
    return [U('KP', 'A', imm=name), U('LD', 'X', 'K', imm=KINC), U('MUL'), U('LD', 'X', 'K', imm=KINC),
            CALL('hc%d' % (n - 1), 'ADD', 'H')] + ([U('ADD', 'H')] if sp else [])


PROG_T = horner_chain() + [
    # F2XM1 (format P64): 2^x - 1 = x E(x), E of degree 15 at the scale -1, z = x at the scale +1 (ALIGN
    # against 0 at exponent 4000h); |x| >= 1: x (-1: -1/2), tiny x (<= 2^-68, denormals): x ln 2 (86Box's
    # 66-bit ln 2); PE for every nonzero finite x (86Box)
    L('f2xm1'), U('LD', 'X', 'ST0'), BR('SFX', 'f2x_s', 'KP', 'A', imm='Z1'), BR('XGE1', 'f2x_big', 'FLG', imm=PE),
    BR('XTNY', 'f2x_tny', 'LD2', 'K', 'STI', imm=KINC), U('ALIGN'), U('LD', 'X', 'K', imm=KINC), U('MUL'),
    U('LD', 'X', 'K', imm=KINC), CALL('hc%d' % (HDEG['E'][0] - 1), 'ADD', 'H'), U('LD', 'Y', 'STI'), U('MUL', 'R'),
    U('RND', 'P64'),
    ENDC('RSPC', 'rnd_pc', 'WR', 'ST0', 'R'),
    L('f2x_tny'), U('KP', 'B', imm='LN2'), U('LD', 'Y', 'K'), U('MUL'), U('RND', 'P64'),
    ENDC('RSPC', 'rnd_pc', 'WR', 'ST0', 'R'),
    L('f2x_big'), U('FLG', imm=PE), BR('XS', 'f2x_bn'), END(0, 'WR', 'ST0', 'XRAW'),
    L('f2x_bn'), U('KP', 'B', imm='M1'), U('LD', 'Y', 'K'), U('CMPE'), BR('GT', 'frnd_a', 'CMPM'), BR('GT', 'frnd_a'),
    END(0, 'WR', 'ST0', 'XRAW', imm=0o200),              # (-1: -1/2, the exponent 3FFEh)
    L('f2x_s'), BR('SF', 'uf_st0'), BR('XU', 'm_inv'), BR('XN', 'frnd_n'), BR('XZ', 'frnd_a'), BR('XI', 'f2x_inf'),
    U('FLG', imm=DE | PE), U('NORM', 'X'), JMP('f2x_tny'),
    L('f2x_inf'), BR('XS', 'f2x_ninf'), JMP('frnd_a'),
    L('f2x_ninf'), END(0, 'WR', 'ST0', 'XRAW', imm=0o100),   # (-inf: -1, the exponent 3FFFh)

    # Trigonometric functions (format P64; FPTAN FIX for its fixed-point renormalizations): |x| >= 2^63: C2 = 1
    # alone; C2 = 0 otherwise.  trig_red: X = x, Y = pi/2 (P66, 66 bits) -> r = x rem P66 exactly, rounded to
    # nearest (FPREM1's loop), R = r (unnormalized), Y = r normalized, Y.s = zs (x.s, inverted when the
    # quotient was rounded up), qh = n (the quotient's low bits); |x| < 1/2: r = x, n = 0.  Then z = r^2 at the
    # scale 0 (MULR, DENR RY), r kept in T0.  sin = r S(z), cos = C(z) (S, C at the scale -1, c0 = 1 split);
    # signs: f0 = zs, f1 = x.s.  PE always (set by the CALL trig_z word: the 67-bit kernels can come out exact
    # just above the tiny cutoff, e.g. tan(2^-54))
    L('trig_red'), BR('DLT', 'trs_small', 'REM', 'INIT'), BR('DM1', 'trr_t'), U('DIVL'),
    L('trr_t'), U('ADD'), BR('RNEG', 'trr_dn'),
    U('REM', 'CSUB'), U('ADD'), U('REM', 'EXP'), RET('NORM', 'RY'),
    L('trr_dn'), U('REM', 'CADD'), U('ADD'), U('REM', 'EXP'), RET('NORM', 'RY'),
    L('trs_small'), U('MOV', 'R', 'X'), RET('NORM', 'RY'),
    L('trig_z'), U('UFC', 0, 'YS'), U('WR', 'T0', 'YRAW'), U('MUL', 'R'), RET('DENR', None, 'RY'),
    L('ksin')] + hpoly('S') + [U('KP', 'B', imm=8), U('LD', 'Y', 'K'), U('MUL', 'R'), U('SGN', 'F0'),
    RET('RND', 'P64'),
    L('kcos')] + hpoly('C') + [U('SGN', 'F0'), RET('RND', 'P64'),
    L('trg_oor'), END(0, 'CC', 'C2Z', 1),
    # FSIN: n even: sin(r), sign zs ^ n1; odd: cos(r), sign x.s ^ n1
    L('fsin'), U('LD', 'X', 'ST0'), BR('SFX', 'fsin_s', 'CC', 'C2Z', 0), BR('XOOR', 'trg_oor', 'UFC', 1, 'XS'),
    BR('XTNY', 'fsin_t', 'KP', 'B', imm='P66'), CALL('trig_red', 'LD', 'Y', 'K'), CALL('trig_z', 'FLG', imm=PE),
    BR('QODD', 'fsin_o', 'UFC', 0, 'Q1', 1), CALL('ksin'), ENDC('RSPC', 'rnd_pc', 'WR', 'ST0', 'R'),
    L('fsin_o'), U('UFC', 0, 'F1'), U('UFC', 0, 'Q1', 1), CALL('kcos'), ENDC('RSPC', 'rnd_pc', 'WR', 'ST0', 'R'),
    L('fsin_s'), U('CC', 'C2Z', 0), BR('SF', 'uf_st0'), BR('XU', 'm_inv'), BR('XN', 'frnd_n'), BR('XZ', 'frnd_a'),
    BR('XI', 'm_inv'), BR('XPD', 'fsin_pd'), U('FLG', imm=DE | PE | UE), JMP('frnd_a'),
    L('fsin_pd'), U('FLG', imm=DE | PE), U('NORM', 'X'), JMP('frnd_a'),
    L('fsin_t'), U('FLG', imm=PE), JMP('frnd_a'),
    # FCOS: n even: cos(r), sign n1; odd: sin(r), sign zs ^ x.s ^ !n1
    L('fcos'), U('LD', 'X', 'ST0'), BR('SFX', 'fcos_s', 'CC', 'C2Z', 0), BR('XOOR', 'trg_oor', 'UFC', 1, 'XS'),
    BR('XTNY', 'fcos_t', 'KP', 'B', imm='P66'), CALL('trig_red', 'LD', 'Y', 'K'), CALL('trig_z', 'FLG', imm=PE),
    BR('QODD', 'fcos_o', 'UFC', 0, 'Q1'), CALL('kcos'), ENDC('RSPC', 'rnd_pc', 'WR', 'ST0', 'R'),
    L('fcos_o'), U('UFC', 0, 'F1', 1), U('UFC', 0, 'Q1', 1), U('UFC', 0, 'T', 1), CALL('ksin'),
    ENDC('RSPC', 'rnd_pc', 'WR', 'ST0', 'R'),
    L('fcos_s'), U('CC', 'C2Z', 0), BR('SF', 'uf_st0'), BR('XU', 'm_inv'), BR('XN', 'frnd_n'), BR('XZ', 'fcos_1'),
    BR('XI', 'm_inv'), U('FLG', imm=DE | PE),
    L('fcos_1'), U('KP', 'A', imm='ONE'), U('LD', 'X', 'K'), END(0, 'WR', 'ST0', 'XRAW'),
    L('fcos_t'), U('FLG', imm=PE), JMP('fcos_1'),
    # FSINCOS: ST(0) = sin, push cos; the C(z) result first (T2), then r S(z) (z is gone after it)
    L('fsincos'), U('LD', 'X', 'ST0'), BR('PUSHSF', 'trg_f', 'CC', 'C2Z', 0), BR('SFX', 'fscs_s'),
    BR('XOOR', 'trg_oor', 'UFC', 1, 'XS'), BR('XTNY', 'fscs_t', 'KP', 'B', imm='P66'),
    CALL('trig_red', 'LD', 'Y', 'K'), CALL('trig_z', 'FLG', imm=PE), U('UFC', 2, 'F0'),
    BR('QODD', 'fscs_o', 'UFC', 0, 'Q1'), CALL('kcos'), CALLC('RSPC', 'rnd_pc'), U('WR', 'T2', 'R'),
    U('UFC', 0, 'F2'), U('UFC', 0, 'Q1', 1), CALL('ksin'), CALLC('RSPC', 'rnd_pc'), U('WR', 'ST0', 'R'),
    L('fscs_pt2'), U('KP', 'A', imm=10), U('LD', 'X', 'K'), END(0, 'WR', 'PUSH', 'XRAW'),
    L('fscs_o'), U('UFC', 0, 'F1'), U('UFC', 0, 'Q1', 1), CALL('kcos'), CALLC('RSPC', 'rnd_pc'),
    U('WR', 'T2', 'R'), U('UFC', 0, 'F2'), U('UFC', 0, 'F1', 1), U('UFC', 0, 'Q1', 1),
    U('UFC', 0, 'T', 1), CALL('ksin'), CALLC('RSPC', 'rnd_pc'), U('KP', 'A', imm=10), U('LD', 'X', 'K'),
    U('WR', 'ST0', 'XRAW'), END(0, 'WR', 'PUSH', 'R'),
    L('fscs_s'), U('CC', 'C2Z', 0), BR('XU', 'fxt_inv'), BR('XN', 'fxt_nan'), BR('XZ', 'fscs_one'), BR('XI', 'fxt_inv'),
    BR('XPD', 'fscs_pd'), U('FLG', imm=DE | PE | UE),
    L('fscs_one'), U('WR', 'ST0', 'XRAW'), U('KP', 'A', imm='ONE'), U('LD', 'X', 'K'), END(0, 'WR', 'PUSH', 'XRAW'),
    L('fscs_pd'), U('FLG', imm=DE | PE), JMP('fscs_one', 'NORM', 'X'),
    L('fscs_t'), U('FLG', imm=PE), JMP('fscs_one'),
    L('trg_f'), U('CC', 'C2Z', 0), JMP('fxt_f'),
    # FPTAN (FIX until the divide): tan = r P(z) / Q(z) (P, Q: Pade (4, 5) at the scale -1), n odd: cot = Q / (r P);
    # sign zs ^ n0; push 1
    L('fptan'), U('LD', 'X', 'ST0'), BR('PUSHSF', 'trg_f', 'CC', 'C2Z', 0), BR('SFX', 'ftan_s', 'FMT', 'FIX'),
    BR('XOOR', 'trg_oor', 'KP', 'B', imm='P66'), BR('XTNY', 'fscs_t', 'LD', 'Y', 'K'), CALL('trig_red'), CALL('trig_z', 'FLG', imm=PE),
    U('UFC', 0, 'QODD', 1),
    ] + hpoly('Q') + [U('RNDF', 'FIX'), U('WR', 'T1', 'R')] + hpoly('P') + [U('RNDF', 'FIX'), U('KP', 'B', imm=8), U('LD', 'Y', 'K'), U('MUL', 'R'), U('RNDF', 'FIX'),
    U('FMT', 'P64'), BR('QODD', 'ftan_c', 'NORM', 'RX'), U('KP', 'B', imm=9), U('LD', 'Y', 'K'),
    L('ftan_d'), U('DIVI', 'DIV67'), U('DIVL'), U('SGN', 'F0'), U('RND', 'P64'), CALLC('RSPC', 'rnd_pc'),
    U('WR', 'ST0', 'R'), U('KP', 'A', imm='ONE'), U('LD', 'X', 'K'), END(0, 'WR', 'PUSH', 'XRAW'),
    L('ftan_c'), U('NORM', 'RY'), U('KP', 'A', imm=9), JMP('ftan_d', 'LD', 'X', 'K'),
    L('ftan_s'), U('CC', 'C2Z', 0), BR('XU', 'fxt_inv'), BR('XN', 'fxt_nan'), BR('XZ', 'fscs_one'), BR('XI', 'fxt_inv'),
    BR('XPD', 'fscs_pd'), U('FLG', imm=DE | PE | UE), JMP('fscs_one'),

    # FYL2X (format P64; FIX for the fixed-point steps): y log2(x) = y (e' + u W(u^2)), x = m 2^e', m in
    # [sqrt2 / 2, sqrt2), u = (m - 1) / (m + 1) (N, D at the exponent 4000h: exact, no carry), W at the scale
    # +1 (degree 8).  m by WR T0 XRAW (exponent 3FFFh / 3FFEh), e' by WR T1 XINT (an unnormal read back,
    # NORM X); m = x itself (e' = 0, f0 = 0) for x in [sqrt2 / 2, sqrt2).  y read again at the end (ST(1)).
    # f0: e' != 0; f2: FYL2XP1 (the final rounding toward zero).  PE always (86Box) but x = 1 (y 0 exactly).
    L('fyl2x'), U('LD2', 'ST0', 'STI'), BR('SPEC2', 'fyl_s', 'KP', 'B', imm='SQ2H'), BR('XS', 'fyl_inv', 'LD', 'Y', 'K'),
    L('fyl_go'), U('CMPE'), BR('LT', 'fyl_lt'), BR('GT', 'fyl_gt', 'CMPM'), BR('LT', 'fyl_nd0'),
    L('fyl_h'), U('UFC', 0, 'T'), U('WR', 'T0', 'XRAW', imm=0o200), U('WR', 'T1', 'XINT', imm=0o200), JMP('fyl_ld'),
    L('fyl_lt'), U('CMPM'), BR('LT', 'fyl_l'), BR('XGEH', 'fyl_nd0'), JMP('fyl_h'),
    L('fyl_gt'), U('CMPM'), BR('LT', 'fyl_l'), JMP('fyl_h'),
    L('fyl_l'), U('UFC', 0, 'T'), U('WR', 'T0', 'XRAW', imm=0o100), U('WR', 'T1', 'XINT'),
    L('fyl_ld'), U('KP', 'A', imm=8), U('LD', 'X', 'K'),
    L('fyl_nd0'), U('KP', 'B', imm='ONE4K'), U('LD', 'Y', 'K'),
    # (X = m, Y = c: N = m - c (T2), D = m + c, u = N / D)
    # (KSUB: no swap, X and Y stay m and c for D = m + c after NEGY)
    L('fyl_nd'), U('ALIGN', b='KSUB'), U('ADD'), BR('BORROW', 'fyl_nn'),
    L('fyl_nb'), BR('RZ', 'fyl_p2', 'FLG', imm=PE), U('NORM', 'R'), U('WR', 'T2', 'R'), U('NEGY'), U('ADD'),
    U('NORM', 'RY'), U('KP', 'A', imm=10), U('LD', 'X', 'K'),
    L('fyl_div'), U('FMT', 'FIX'), U('DIVI', 'DIV67'), U('DIVL'), U('RNDF', 'FIX'), U('WR', 'T0', 'R'), U('NORM', 'RY'),
    U('MUL', 'R'), U('DENR', None, 'RY')] + hpoly('W') + [U('KP', 'B', imm=8), U('LD', 'Y', 'K'), U('MUL', 'R'),
    U('RNDF', 'FIX'), BR('F0', 'fyl_e'),
    L('fyl_y'), BR('F2', 'fyl_fc', 'FMT', 'P64'),
    L('fyl_yy'), U('KP', 'OFF'), U('LD', 'Y', 'STI'), U('NORM', 'Y'), U('MUL', 'R'), U('RND', 'PC'),
    CALLC('RSPC', 'rnd_pc'), U('WR', 'STI', 'R'),
    L('t_pop'), END(0, 'POP'),      # (RND PC: P64 / P64C)
    L('fyl_fc'), JMP('fyl_yy', 'FMT', 'P64C'),
    L('fyl_e'), U('NORM', 'RY'), U('KP', 'A', imm=9), U('LD', 'X', 'K'), U('NORM', 'X'), U('ALIGN'), U('ADD'),
    BR('BORROW', 'fyl_en'),
    L('fyl_ex'), JMP('fyl_y', 'NORM', 'R'),
    L('fyl_en'), JMP('fyl_ex', 'NEGR'),
    L('fyl_nn'), JMP('fyl_nb', 'NEGR'),
    # N = 0: x a power of two (y e'), x = 1: 0 with the sign of y
    L('fyl_p2'), BR('F0', 'fyl_p2e', 'KP', 'OFF'), U('LD', 'Y', 'STI'), U('SGN', 'Y'), JMP('t_stip', 'KON', 'ZERO'),
    L('fyl_p2e'), U('FLG', imm=PE), U('KP', 'A', imm=9), U('LD', 'X', 'K'), U('NORM', 'X'), JMP('fyl_y', 'MOV', 'R', 'X'),
    # specials (86Box fyl2x order)
    L('fyl_s'), BR('SF', 'uf_stip'), BR('UNS2', 'fyl_inv'), BR('NAN2', 'fyl_nan'), BR('XI', 'fyl_xi'), BR('YI', 'fyl_yi'),
    BR('XZ', 'fyl_xz'), BR('XS', 'fyl_inv'), U('FLGIF', imm=DE, cond='XD'), U('NORM', 'X'), BR('YZ', 'fyl_yz'),
    U('FLGIF', imm=DE, cond='YD'), U('KP', 'B', imm='SQ2H'), JMP('fyl_go', 'LD', 'Y', 'K'),
    L('fyl_yz'), BR('XGE1', 'fyl_yzp', 'NEGY'),           # (y = 0: x < 1: 0 with the sign of -y, else of y)
    L('fyl_yzp'), U('SGN', 'Y'), JMP('t_stip', 'KON', 'ZERO'),
    L('fyl_xi'), BR('XS', 'fyl_inv'), BR('YZ', 'fyl_inv'), U('FLGIF', imm=DE, cond='YD'), JMP('fyl_yis'),
    L('fyl_yi'), BR('XZ', 'fyl_yi1'), BR('XS', 'fyl_inv'), U('FLGIF', imm=DE, cond='XD'), BR('XGE1', 'fyl_yig'),
    L('fyl_yi1'), U('NEGY'),
    L('fyl_yis'), U('SGN', 'Y'), JMP('t_stip', 'KON', 'INF'),
    L('fyl_yig'), U('SGN', 'Y'), U('KON', 'INF'), U('KP', 'B', imm='ONE'), U('LD', 'Y', 'K'), U('CMPE'),
    BR('GT', 't_stip', 'CMPM'), BR('GT', 't_stip'), JMP('fyl_inv'),     # (x = 1: invalid)
    L('fyl_xz'), BR('YZ', 'fyl_inv'), JMP('fyl_yi1', 'FLG', imm=ZE),
    L('fyl_inv'), CALL('inv'), JMP('t_stip'),
    L('fyl_nan'), CALL('nan_ext'), JMP('t_stip'),

    # FYL2XP1 (format P64C): y log2(1 + a).  |a| < 1/4: u = a / (a + 2); 1/4 <= |a| < 1/2: t = 1 + a exact,
    # u = (t - c) / (t + c), c = 2^e' (1/2, 1, 2: t in [sqrt2 / 2, sqrt2) c), e' = +-1 from T1; |a| >= 1/2:
    # t = 1 + a rounded toward zero (86Box), FYL2X's path; a <= -1: a (86Box), PE
    L('fyl2xp1'), U('LD2', 'ST0', 'STI'), BR('SPEC2', 'fyp_s'),
    L('fyp_go'), U('UFC', 2, 'T'), BR('XLTQ', 'fyp_u', 'FLG', imm=PE), U('KP', 'B', imm='ONE'),
    BR('XS', 'fyp_neg', 'LD', 'Y', 'K'), BR('XGEH', 'fyp_big'),
    L('fyp_mid'), U('ALIGN'), U('ADD'), BR('BORROW', 'fyp_mn'),
    L('fyp_mt'), U('NORM', 'RX'), U('KP', 'B', imm='SQ2H'), U('LD', 'Y', 'K'), U('CMPE'), U('CMPM'),
    BR('XGE1', 'fyp_m1'), BR('LT', 'fyp_mh'), JMP('fyl_nd0'),
    L('fyp_m1'), BR('LT', 'fyl_nd0'), U('KP', 'B', imm='ONE'), U('LD', 'Y', 'K'), U('UFC', 0, 'T'), U('WR', 'T1', 'YRAW'),
    U('KP', 'B', imm='TWO'), JMP('fyl_nd', 'LD', 'Y', 'K'),
    L('fyp_mh'), U('KP', 'B', imm='M1'), U('LD', 'Y', 'K'), U('UFC', 0, 'T'), U('WR', 'T1', 'YRAW'),
    U('KP', 'B', imm='H3F'), JMP('fyl_nd', 'LD', 'Y', 'K'),
    L('fyp_mn'), JMP('fyp_mt', 'NEGR'),
    L('fyp_neg'), BR('XGE1', 'fyp_ra', 'LD', 'Y', 'K'), BR('XGEH', 'fyp_big'), JMP('fyp_mid'),
    L('fyp_ra'), END(0, 'WR', 'STI', 'XRAW', imm=4),       # (a <= -1: a, popped)
    L('fyp_big'), U('ALIGN'), U('ADD'), BR('BORROW', 'fyp_bn'),
    L('fyp_bt'), U('NORM', 'R'), U('RND', 'P64C'), U('WR', 'T3', 'R'), U('KP', 'B', imm='SQ2H'), U('LD', 'Y', 'K'),
    U('KP', 'A', imm=11), JMP('fyl_go', 'LD', 'X', 'K'),
    L('fyp_bn'), JMP('fyp_bt', 'NEGR'),
    L('fyp_u'), U('FLG', imm=PE), BR('XTNY', 'fyp_t', 'KP', 'B', imm='TWO'), U('LD', 'Y', 'K'), U('ALIGN'), U('ADD'),
    BR('BORROW', 'fyp_un'),
    L('fyp_ut'), U('NORM', 'RY'), U('LD', 'X', 'ST0'), JMP('fyl_div', 'NORM', 'X'),
    L('fyp_un'), JMP('fyp_ut', 'NEGR'),
    # (|a| <= 2^-68: a / ln 2 y, 1 / ln 2 to 67 bits (86Box: 128 bits))
    L('fyp_t'), U('FMT', 'FIX'), U('KP', 'B', imm='L2E'), U('LD', 'Y', 'K'), U('MUL'), JMP('fyl_y', 'RNDF', 'FIX'),
    L('fyp_s'), BR('SF', 'uf_stip'), BR('UNS2', 'fyl_inv'), BR('NAN2', 'fyl_nan'), BR('XI', 'fyl_xi'), BR('YI', 'fyp_yi'),
    BR('XZ', 'fyp_z'), BR('YZ', 'fyp_z'), U('FLGIF', imm=DE, cond='DEN2'), JMP('fyp_go', 'NORM', 'X'),
    L('fyp_yi'), BR('XZ', 'fyl_inv'), U('FLGIF', imm=DE, cond='XD'), U('SGN', 'XOR'), JMP('t_stip', 'KON', 'INF'),
    L('fyp_z'), U('FLGIF', imm=DE, cond='DEN2'), U('SGN', 'XOR'), JMP('t_stip', 'KON', 'ZERO'),

    # FPATAN (format P64; FIX for the fixed-point steps): atan2(b = ST(1), a = ST(0)) to ST(1), pop.  lo / hi:
    # the smaller / larger of |a|, |b| (no swap: a and b exchanged through the stack, X = lo, Y = hi);
    # q = lo / hi; q <= 2^-68: atan = q; q < 1/8: d = q, c = 0; else c = floor(8 q) and q - c/8 (exact) by the
    # FPREM loop against 1/8 (qh = c), d = (q - c/8) / (1 + q c/8).  Result C[case][c] +- d A(d^2) (A at the
    # scale 0, degree 8), C: atan(c/8), pi/2 - .., pi - .., pi/2 + .. (case: f2 |b| > |a|, f1 a < 0); sign of
    # b (f0).  |a| = |b|: pi/4, 3 pi/4.  PE always (86Box).
    L('fpatan'), U('LD2', 'ST0', 'STI'), BR('SPEC2', 'fpa_s'),
    L('fpa_go'), U('UFC', 0, 'YS'), U('UFC', 1, 'XS'), U('FLG', imm=PE), U('CMPE'), BR('LT', 'fpa_sw'),
    BR('GT', 'fpa_ns', 'CMPM'), BR('LT', 'fpa_sw'), BR('GT', 'fpa_ns'),
    L('fpa_eq'), BR('XS', 'fpa_e3', 'KP', 'A', imm='PI4'), JMP('fpa_kr', 'LD', 'X', 'K'),
    L('fpa_e3'), U('KP', 'A', imm='P34'), JMP('fpa_kr', 'LD', 'X', 'K'),
    L('fpa_ns'), U('WR', 'ST0', 'YRAW'), U('WR', 'STI', 'XRAW'), U('NOP'), JMP('fpa_dv', 'LD2', 'ST0', 'STI'),
    L('fpa_sw'), U('UFC', 2, 'T'),
    L('fpa_dv'), U('NORM', 'X'), U('NORM', 'Y'), U('FMT', 'FIX'), U('DIVI', 'DIV67'), U('DIVL'), U('SGN', 'ZERO'),
    U('RNDF', 'FIX'), U('NORM', 'RX'), BR('XTNY', 'fpa_t'), BR('XLTE', 'fpa_p'),
    # (c >= 1: q to T0, the remainder q - c/8 to T1, D = 1 + q c/8)
    U('WR', 'T0', 'R'), U('KP', 'B', imm=KADDR['C8'] + 1), U('LD', 'Y', 'K'), U('REM', 'INIT'), U('DIVL'), U('ADD'),
    U('REM', 'CADD'), U('ADD'), BR('RZ', 'fpa_z'), U('REM', 'EXP'), U('NORM', 'R'), U('WR', 'T1', 'R'),
    U('KP', 'A', imm=8), U('LD', 'X', 'K'), U('KP', 'BQ', imm='C8'), U('LD', 'Y', 'K'), U('MUL'), U('RNDF', 'FIX'),
    U('NORM', 'RY'), U('KP', 'A', imm='ONE'), U('LD', 'X', 'K'), U('ALIGN'), U('ADD'), U('NORM', 'RY'),
    U('KP', 'A', imm=9), U('LD', 'X', 'K'), U('DIVI', 'DIV67'), U('DIVL'), U('RNDF', 'FIX'),
    # (R = d: d A(d^2))
    L('fpa_p'), U('WR', 'T0', 'R'), U('NORM', 'RY'), U('MUL', 'R'), U('DENR', None, 'RY')] + hpoly('A') + [
    U('SGN', 'ZERO'), U('KP', 'B', imm=8), U('LD', 'Y', 'K'), U('MUL', 'R'), U('RNDF', 'FIX'),
    # (R = d A, |.| < 1/8: + C[case][c])
    L('fpa_fin'), U('FMT', 'P64'), U('NORM', 'RY'),
    L('fpa_fy'), BR('F2', 'fpa_f1'), BR('F1', 'fpa_c2', 'KP', 'AQ', imm='AC'), JMP('fpa_add', 'LD', 'X', 'K'),
    L('fpa_c2'), U('KP', 'AQ', imm=KADDR['AC'] + 16), JMP('fpa_sub', 'LD', 'X', 'K'),
    L('fpa_f1'), BR('F1', 'fpa_c3', 'KP', 'AQ', imm=KADDR['AC'] + 8), JMP('fpa_sub', 'LD', 'X', 'K'),
    L('fpa_c3'), U('KP', 'AQ', imm=KADDR['AC'] + 24), JMP('fpa_add', 'LD', 'X', 'K'),
    L('fpa_sub'), JMP('fpa_r', 'ALIGN', b='SUB'),
    L('fpa_add'), U('ALIGN'),
    L('fpa_r'), U('ADD'), U('NORM', 'R'),
    L('fpa_rs'), U('SGN', 'F0'), U('RND', 'P64'), CALLC('RSPC', 'rnd_pc'), U('WR', 'STI', 'R'),
    END(0, 'POP'),
    # (q <= 2^-68: q itself (case 0: no add, q may be below 2^-16382), else C +- q)
    L('fpa_t'), BR('F2', 'fpa_fin'), BR('F1', 'fpa_fin', 'FMT', 'P64'), JMP('fpa_rs'),
    # (q = c/8 exactly: d = 0)
    L('fpa_z'), U('FMT', 'P64'), U('KP', 'B', imm='AC'), JMP('fpa_fy', 'LD', 'Y', 'K'),
    # specials (86Box fpatan order): pi/2, pi/4, 3 pi/4, pi or 0 by the signs, sign of b
    L('fpa_s'), BR('SF', 'uf_stip'), BR('UNS2', 'fyl_inv'), BR('NAN2', 'fyl_nan'), BR('YI', 'fpa_yi'), BR('XI', 'fpa_xi'),
    BR('YZ', 'fpa_yz'), BR('XZ', 'fpa_xz'), U('FLGIF', imm=DE, cond='DEN2'), BR('WRB', 't_pop'), JMP('fpa_go'),
    L('fpa_yi'), BR('XI', 'fpa_eq'), U('FLGIF', imm=DE, cond='XD'),
    L('fpa_p2'), U('KP', 'A', imm=KADDR['AC'] + 8), JMP('fpa_kr', 'LD', 'X', 'K'),
    L('fpa_xz'), U('FLGIF', imm=DE, cond='YD'), JMP('fpa_p2'),
    L('fpa_xi'), U('FLGIF', imm=DE, cond='YD'),
    L('fpa_pz'), BR('XS', 'fpa_pi'), U('SGN', 'Y'), JMP('t_stip', 'KON', 'ZERO'),
    L('fpa_pi'), U('KP', 'A', imm=KADDR['AC'] + 16), U('LD', 'X', 'K'),
    L('fpa_kr'), U('MOV', 'R', 'X'), U('SGN', 'Y'), U('RND', 'P64'), U('WR', 'STI', 'R'), END(0, 'POP'),
    L('fpa_yz'), U('FLGIF', imm=DE, cond='XD'), JMP('fpa_pz'),
]


# dispatch: (register form, opcode & 7, modrm.reg) -> entry label
DISPATCH = {
    (0, 1, 0): 'fld_m32', (0, 5, 0): 'fld_m64', (0, 3, 5): 'fld_m80', (1, 1, 0): 'fld_sti',
    (0, 1, 2): 'fst_m32', (0, 1, 3): 'fstp_m32', (0, 5, 2): 'fst_m64', (0, 5, 3): 'fstp_m64',
    (0, 3, 7): 'fstp_m80', (1, 5, 2): 'fst_sti', (1, 5, 3): 'fstp_sti',
    (0, 0, 0): 'fadd_m32', (0, 0, 1): 'fmul_m32', (0, 0, 4): 'fsub_m32', (0, 0, 5): 'fsubr_m32',
    (0, 4, 0): 'fadd_m64', (0, 4, 1): 'fmul_m64', (0, 4, 4): 'fsub_m64', (0, 4, 5): 'fsubr_m64',
    (1, 0, 0): 'fadd_st0_sti', (1, 0, 1): 'fmul_st0_sti', (1, 0, 4): 'fsub_st0_sti', (1, 0, 5): 'fsubr_st0_sti',
    (1, 4, 0): 'fadd_sti_st0', (1, 4, 1): 'fmul_sti_st0', (1, 4, 4): 'fsubr_sti_st0', (1, 4, 5): 'fsub_sti_st0',
    (1, 6, 0): 'faddp', (1, 6, 1): 'fmulp', (1, 6, 4): 'fsubrp', (1, 6, 5): 'fsubp',
    # block A
    (1, 1, 1): 'fxch', (1, 5, 1): 'fxch', (1, 7, 1): 'fxch', (1, 1, 3): 'fstp_sti', (1, 7, 2): 'fstp_sti',
    (1, 7, 3): 'fstp_sti', (1, 1, 2, 0): 'fnop', (1, 1, 4, 0): 'fchs', (1, 1, 4, 1): 'fabs',
    (1, 1, 4, 4): 'ftst', (1, 1, 4, 5): 'fxam', (1, 1, 6, 6): 'fdecstp', (1, 1, 6, 7): 'fincstp',
    (1, 5, 0): 'ffree', (1, 7, 0): 'ffreep',
    (1, 0, 2): 'fcom', (1, 0, 3): 'fcomp', (1, 4, 2): 'fcom', (1, 4, 3): 'fcomp', (1, 6, 2): 'fcomp',
    (1, 6, 3, 1): 'fcompp', (1, 5, 4): 'fucom', (1, 5, 5): 'fucomp', (1, 2, 5, 1): 'fucompp',
    (0, 0, 2): 'fcom_m32', (0, 0, 3): 'fcomp_m32', (0, 4, 2): 'fcom_m64', (0, 4, 3): 'fcomp_m64',
}
for _k in range(7):
    DISPATCH[(1, 1, 5, _k)] = 'fld_k'
# block E: FRNDINT, FSCALE, FXTRACT, FPREM, FPREM1
DISPATCH.update({(1, 1, 7, 4): 'frndint', (1, 1, 7, 5): 'fscale', (1, 1, 6, 4): 'fxtract', (1, 1, 7, 0): 'fprem',
                 (1, 1, 6, 5): 'fprem1'})
DISPATCH.update({(1, 3, 4, 3): 'finit', (1, 3, 4, 2): 'fclex', (1, 3, 4, 0): 'fnop', (1, 3, 4, 1): 'fnop',
                 (1, 3, 4, 4): 'fnop', (1, 3, 4, 5): 'fnop', (0, 1, 5): 'fldcw', (0, 1, 7): 'fstcw', (0, 5, 7): 'fstsw',
                 (1, 7, 4, 0): 'fstsw'})
# block C: FILD m16 / m32 / m64, FIST(P) m16 / m32, FISTP m64; FIADD .. FICOMP m16 (DE) / m32 (DA)
DISPATCH.update({(0, 7, 0): 'fild', (0, 3, 0): 'fild', (0, 7, 5): 'fild', (0, 7, 2): 'fist', (0, 7, 3): 'fistp',
                 (0, 3, 2): 'fist', (0, 3, 3): 'fistp', (0, 7, 7): 'fistp'})
for _op in (6, 2):
    for _r, _n in ((0, 'fiadd'), (1, 'fimul'), (2, 'ficom'), (3, 'ficomp'), (4, 'fisub'), (5, 'fisubr'),
                   (6, 'fidiv'), (7, 'fidivr')):
        DISPATCH[(0, _op, _r)] = _n
# block D: FDIV / FDIVR (every form), FSQRT
DISPATCH.update({(0, 0, 6): 'fdiv_m32', (0, 0, 7): 'fdivr_m32', (0, 4, 6): 'fdiv_m64', (0, 4, 7): 'fdivr_m64',
                 (1, 0, 6): 'fdiv_st0_sti', (1, 0, 7): 'fdivr_st0_sti', (1, 4, 6): 'fdivr_sti_st0',
                 (1, 4, 7): 'fdiv_sti_st0', (1, 6, 6): 'fdivrp', (1, 6, 7): 'fdivp', (1, 1, 7, 2): 'fsqrt'})
# block F: FBLD, FBSTP, FNSTENV, FLDENV, FNSAVE, FRSTOR
DISPATCH.update({(0, 7, 4): 'fbld', (0, 7, 6): 'fbstp', (0, 1, 6): 'fstenv', (0, 1, 4): 'fldenv',
                 (0, 5, 6): 'fsave', (0, 5, 4): 'frstor'})
# phase 4: transcendentals
DISPATCH.update({(1, 1, 6, 0): 'f2xm1', (1, 1, 7, 6): 'fsin', (1, 1, 7, 7): 'fcos', (1, 1, 7, 3): 'fsincos',
                 (1, 1, 6, 2): 'fptan', (1, 1, 6, 1): 'fyl2x', (1, 1, 7, 1): 'fyl2xp1',
                 (1, 1, 6, 3): 'fpatan'})

# constant table (register stack RAM, ST(i) copy, entries 16-31): {RC-adjusted, index}; FLD1 FLDL2T
# FLDL2E FLDPI FLDLG2 FLDLN2 FLDZ (86Box FPU_round_const: L2T + 1 when RC = up, the others - 1
# when RC = down or chop)
KONST_TAB = [(0x3fff, 0x8000000000000000), (0x4000, 0xd49a784bcd1b8afe), (0x3fff, 0xb8aa3b295c17f0bc),
             (0x4000, 0xc90fdaa22168c235), (0x3ffd, 0x9a209a84fbcff799), (0x3ffe, 0xb17217f7d1cf79ac),
             (0x0000, 0)]


def konst(adj, i):
    if i >= 7:
        return (0, 0)
    se, sig = KONST_TAB[i]
    if adj and i == 1:
        sig += 1
    elif adj and 2 <= i <= 5:
        sig -= 1
    return se, sig




def kword(a):
    """the register RAM's initial contents (83 bits) at address a"""
    if 16 <= a < 32:
        se, sig = konst((a >> 3) & 1, a & 7)
        return (se << 67) | (sig << 3)
    if a in KTAB:
        s, e, m = KTAB[a]
        return (s << 82) | (e << 67) | m
    return 0


# ---------------------------------------------------------------- assembler
FIELD_ENC = {
    'LD': (REG, LDSRC), 'LD2': (LDSRC, LDSRC), 'RND': (FMT, None), 'ALIGN': (None, {'ADD': 0, 'SUB': 1, 'RSUB': 2, 'KSUB': 5}),
    'WR': (WRDST, WRSRC), 'STM': (STMA, REG), 'CC': (CCM, None), 'STK': (STKM, None), 'CTL': (CTLM, None), 'FLG': ({'OR': 0, 'SET': 1}, None), 'KON': (KONST, None), 'SGN': (SGNM, None),
    'MOV': (REG, REG), 'QUIET': (REG, None), 'NORM': (NORMR, None), 'RNDP': (FMT, None), 'DENR': (FMT, None),
    'RNDF': (FMT, None), 'OVFR': (FMT, None), 'BIAS': (FMT, None), 'DIVI': (DIVM, None), 'FMT': (FMT, None),
    'REM': (REMM, None), 'KP': (KPM, None), 'MUL': (MULM, None), 'ADD': (ADDM, None), 'UFC': (None, UFCS),
    'RNDW': (WRDST, None),
}
FIELD_ENC['DENR'] = (FMT, DENRD)


def assemble(prog=None):
    """-> (words: list of dicts with numeric fields, labels: name -> address)"""
    prog = (PROG + arith_stubs() + PROG_A + cmp_stubs() + PROG_E + prem_stubs() + PROG_F + PROG_T) if prog is None else prog
    labels, words = {}, []
    for it in prog:
        if isinstance(it, tuple):
            assert it[1] not in labels, 'duplicate label ' + it[1]
            labels[it[1]] = len(words)
        else:
            words.append(it)
    out = []
    for adr, u in enumerate(words):
        fa, fb = FIELD_ENC.get(u.op, (None, None))
        a = fa[u.a] if (fa and u.a is not None and not isinstance(u.a, int)) else u.a if isinstance(u.a, int) else 0
        b = fb[u.b] if (fb and u.b is not None and not isinstance(u.b, int)) else u.b if isinstance(u.b, int) else 0
        imm = u.imm
        if isinstance(imm, str):        # (a K table address by name)
            imm = KADDR[imm]
        if u.op == 'CC' and a == 0:     # (IMM: C3 C2 C0 in b)
            b, imm = (imm >> 6) & 7, imm & 0o77
        if u.to is not None and u.to not in labels:
            raise SystemExit('undefined label %s (at %d)' % (u.to, adr))
        out.append(dict(op=OP[u.op], a=a, b=b, imm=imm, seq=SQ[u.seq], cond=CC[u.cond],
                        addr=labels[u.to] if u.to is not None else 0, src=u))
    return out, labels


TRANS = (0xF0, 0xF1, 0xF2, 0xF3, 0xFB, 0xFE, 0xFF)    # (D9: F2XM1 FYL2X FPTAN FPATAN FSINCOS FSIN FCOS)


def dispatch_fmt(op, modrm):
    """the rounding format an instruction starts with (the hardware decodes the same at the command)"""
    mem, reg = modrm < 0xC0, (modrm >> 3) & 7
    if not mem and op == 1 and modrm == 0xF9:              # FYL2XP1: chopped
        return FMT['P64C']
    if not mem and op == 1 and modrm in TRANS:
        return FMT['P64']
    if mem and op == 1:
        return FMT['S32']
    if mem and op == 5:
        return FMT['S64']
    if mem and op in (3, 7) and (reg in (2, 3) or (op == 7 and reg in (6, 7))):     # (DF /6: FBSTP)
        return FMT['INT']
    if not mem and op == 1 and modrm == 0xFC:              # FRNDINT
        return FMT['INT']
    if not mem and op == 1 and modrm in (0xF4, 0xF5, 0xF8, 0xFD):  # FXTRACT FPREM1 FPREM FSCALE
        return FMT['P64']
    return FMT['PC']


II0 = (0xF0, 0xF2, 0xFB, 0xFE, 0xFF)      # (D9: F2XM1 FPTAN FSINCOS FSIN FCOS: ST(i) = ST(0), Y reads it too)


def dispatch_ii(op, modrm):
    """ST(i): ST(1) for the D9 F0-FF group (FPREM, FSCALE, ...; ST(0) for the one-operand transcendentals),
    else modrm.rm"""
    if op == 1 and modrm in II0:
        return 0
    return 1 if (op == 1 and modrm >> 4 == 0xF) else modrm & 7


def dispatch_index(is_reg, op3, reg, rm=0):
    """10-bit dispatch ROM index: {is_reg, op[2:0], reg[2:0], rm[2:0] (register forms only)}"""
    return (is_reg << 9) | (op3 << 6) | (reg << 3) | (rm if is_reg else 0)


def entry_swap(words, adr):
    """the register stack ports of an instruction: X reads one port, Y the other; swapped (1) when
    its loads take X from ST(i) or Y from ST(0) (from the entry's first load; fpmodel.py checks
    every load)"""
    for w in words[adr:adr + 4]:
        u = w['src']
        if u.op == 'LD':
            return int(u.b == 'STI')
        if u.op == 'LD2':
            return int(u.a == 'STI' or u.b == 'ST0')
        if u.seq != 'NEXT':
            break
    return 0


def dispatch_table(labels):
    """1024 entries; register forms that ignore rm fill all 8 rm slots"""
    t = [labels.get('ud', 0)] * 1024
    for k, lab in sorted(DISPATCH.items(), key=lambda e: len(e[0])):     # (one-rm entries last)
        is_reg, op3, reg = k[:3]
        for rm in ((k[3],) if len(k) > 3 else range(8) if is_reg else (0,)):
            t[dispatch_index(is_reg, op3, reg, rm)] = labels[lab]
    return t


ROM_N = 1536


def encode(w):
    for f, n in (('op', 6), ('a', 3), ('b', 3), ('imm', 8), ('seq', 3), ('cond', 6), ('addr', 11)):
        assert 0 <= w[f] < (1 << n), 'field %s out of range: %r' % (f, w)
    v = w['op'] | (w['a'] << 6) | (w['b'] << 9) | (w['imm'] << 12) | (w['seq'] << 20) | (w['cond'] << 23) | (w['addr'] << 29)
    assert v < (1 << 40)
    return v


def emit(outdir):
    """rtl/gen/fpu_rom.hex (1536 x 40), fpu_disp.hex (1024 x 12: port swap, address), fpu_kon.hex (256 x 83:
    the register RAM), fpu_defs.svh"""
    import os
    words, labels = assemble()
    assert len(words) <= ROM_N, 'microcode ROM full'
    with open(os.path.join(outdir, 'fpu_rom.hex'), 'w') as f:
        for i in range(ROM_N):
            f.write('%010x\n' % (encode(words[i]) if i < len(words) else 0))
    with open(os.path.join(outdir, 'fpu_kon.hex'), 'w') as f:
        for a in range(256):
            f.write('%021x\n' % kword(a))
    with open(os.path.join(outdir, 'fpu_disp.hex'), 'w') as f:
        for v in dispatch_table(labels):
            f.write('%03x\n' % (v | (entry_swap(words, v) << 11)))
    with open(os.path.join(outdir, 'fpu_defs.svh'), 'w') as f:
        f.write('// SPDX-License-Identifier: GPL-3.0-or-later\n// Copyright (C) 2026 ZbuntowanyKamulec\n')
        f.write('// generated by ucode/fpucode.py: x87 microcode field codes\n')
        f.write('// word: op[5:0] a[8:6] b[11:9] imm[19:12] seq[22:20] cond[28:23] addr[39:29]\n')
        for n, v in OP.items():
            f.write('localparam logic [5:0] FO_%s = 6\'d%d;\n' % (n, v))
        for n, v in SQ.items():
            f.write('localparam logic [2:0] FS_%s = 3\'d%d;\n' % (n, v))
        for n, v in CC.items():
            f.write('localparam logic [5:0] FC_%s = 6\'d%d;\n' % (n, v))
    return words, labels


if __name__ == '__main__':
    if len(sys.argv) > 2 and sys.argv[1] == '-o':
        emit(sys.argv[2])
    words, labels = assemble()
    print('%d microinstructions, %d labels' % (len(words), len(labels)))
    if len(sys.argv) > 1 and sys.argv[1] == '-l':
        inv = {v: k for k, v in labels.items()}
        for i, w in enumerate(words):
            u = w['src']
            print('%4d %-12s %-5s %-6s %-5s imm=%03x %-4s %-6s %s' % (i, inv.get(i, ''), u.op, u.a or '', u.b or '', u.imm,
                                                                    u.seq, u.cond, u.to or ''))

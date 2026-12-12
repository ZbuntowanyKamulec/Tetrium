# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# x87 integration, first directed test: loads / stores of every format (m16 / m32 / m64
# integers, m32 / m64 / m80 reals, BCD), arithmetic with memory and register operands,
# FNSTSW AX / m16, FNSTCW / FLDCW (precision and rounding control), FXCH, constants,
# comparisons; 16- and 32-bit addressing, results stored to memory each round.
# Real mode .COM, run in lockstep with an FPU build (tests/fpu.sh)
.intel_syntax noprefix
.code16
.org 0x100
start:
    fninit
    mov  bp, 40
    xor  si, si
round:
    # loads of each format, a few operations, stores of each format
    mov  di, si
    add  di, di
    fld  dword ptr [f32 + si]
    fld  qword ptr [f64 + di]
    fmul st, st(1)
    fadd dword ptr [f32 + si + 4]
    fld  tbyte ptr [f80]
    fsubp st(1), st
    fild word ptr [i16 + si]
    fimul dword ptr [i32]
    faddp st(1), st
    fild dword ptr [i32 + 4]
    fdivr st, st(1)
    fild qword ptr [i64]
    fxch st(1)
    fcom st(1)
    fnstsw ax
    mov  [res + 0], ax
    fcompp
    fnstsw word ptr [res + 2]
    fst  dword ptr [res + 4]
    fst  qword ptr [res + 8]
    fld  st(0)
    fstp tbyte ptr [res + 16]
    fist word ptr [res + 26]
    fist dword ptr [res + 28]
    fld  st(0)
    fistp qword ptr [res + 32]
    fld  st(0)
    fabs
    fsqrt
    fbstp tbyte ptr [res + 40]
    fbld tbyte ptr [bcd]
    fdiv qword ptr [f64 + 8]
    fsub qword ptr [f64 + 16]
    fisub word ptr [i16 + 2]
    fidivr word ptr [i16 + 4]
    fistp dword ptr [res + 52]
    # precision / rounding control
    fnstcw word ptr [res + 56]
    mov  ax, bp
    and  ax, 0x0F00
    or   ax, 0x007F
    mov  [cw], ax
    fldcw word ptr [cw]
    fld1
    fldpi
    fdivp st(1), st
    fldl2e
    fmulp st(1), st
    fadd st, st(1)
    fst  qword ptr [res + 64]
    fstp st(0)
    fstp dword ptr [res + 72]
    fldcw word ptr [res + 56]
    # 32-bit addressing, a stack walk
    mov  ebx, offset f64
    fld  qword ptr [ebx + 8]
    fld  qword ptr [ebx + 24]
    fldz
    fldln2
    fldlg2
    fldl2t
    faddp st(4), st
    fmulp st(3), st
    fsubrp st(2), st
    fdivrp st(1), st
    fchs
    frndint
    fstp qword ptr [ebx + res - f64 + 80]
    fstp st(0)
    # results feed the next round
    mov  eax, [res + 4]
    xor  [f32 + 8], eax
    add  word ptr [i16 + 6], 0x1357
    add  si, 4
    and  si, 7
    dec  bp
    jnz  round
    hlt
.align 4
f32: .float 1.5, -2.25, 3.0e7, 1.0e-20
f64: .double 3.141592653589793, -1.0e100, 2.5e-300, 12345.678, 0.1, -7.0
f80: .byte 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0x01, 0x40     # 6.0
     .byte 0, 0
i16: .short 7, -300, 32767, 12
i32: .long 100000, -77, 5
i64: .quad 123456789012345
bcd: .byte 0x89, 0x67, 0x45, 0x23, 0x01, 0, 0, 0, 0, 0x80                # -123456789
     .byte 0, 0
cw:  .short 0
.align 4
res: .space 96

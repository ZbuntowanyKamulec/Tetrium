# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# x87 / integer overlap through the unit's command buffer: a long instruction (FDIV / FSQRT), then
# x87 instructions that complete early (loads, arithmetic, FXCH, compares) offered while it runs,
# integer work behind them, then the results stored; the operand of a buffered load is overwritten
# right after it (the buffer holds the value read). Real mode .COM, lockstep with an FPU build:
#   build/sim/Vtetrium_core -k [-rb] build/tfpu/ovl.com
.intel_syntax noprefix
.code16
.org 0x100
start:
    fninit
    mov  cx, 64
    xor  si, si
loop1:
    # FDIV, then a load into the buffer, integer work overlapping both
    fld  dword ptr [fa + si]
    fdiv dword ptr [fb + si]
    fld  dword ptr [fc + si]
    mov  eax, [fc + si]
    xor  dword ptr [fc + si], 0x00800000       # (the buffered load's operand changes)
    call work
    fmulp st(1), st
    fstp dword ptr [res + si]
    # FSQRT, FXCH behind it (taken from the buffer: the map swap), integer work, a compare
    fld  qword ptr [fd]
    fld  dword ptr [fa + si]
    fsqrt
    fxch st(1)
    call work
    fcomp st(1)
    fnstsw ax
    mov  [res + 16 + si], ax
    fstp qword ptr [fd]
    # two long ones back to back: the second waits in the buffer, a third x87 instruction waits in E
    fld  dword ptr [fb + si]
    fld  st(0)
    fdiv dword ptr [fa + si]
    fsqrt
    fadd st, st(1)
    call work
    faddp st(1), st
    fistp dword ptr [res + 32 + si]
    add  si, 4
    and  si, 12
    dec  cx
    jnz  loop1
    hlt

# integer work (~40 instructions)
work:
    mov  bx, cx
    mov  dx, 7
w1: add  bx, dx
    rol  bx, 3
    xor  bx, si
    adc  bx, dx
    dec  dx
    jnz  w1
    mov  [scratch], bx
    ret

.align 4
fa:  .float 1.5, -2.25, 3.0e7, 7.0
fb:  .float 3.0, 0.125, -1.0e-3, 12.5
fc:  .float 0.5, 1.0e10, -6.0, 2.0
fd:  .double 2.0
scratch: .short 0
.align 4
res: .space 48

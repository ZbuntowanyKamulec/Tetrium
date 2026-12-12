# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# x87 error reporting (step 5): #MF with CR0.NE = 1, FERR# / IGNNE# with CR0.NE = 0.
#  - CR0.NE = 0: an unmasked exception the 486 reports later (basic arithmetic, FIDIV's ZE, FICOM)
#    freezes the next waiting instruction (and WAIT): FERR# -> IRQ 13 (vector 75h, the board in the
#    testbench), whose handler sets IGNNE# (OUT F0h: the instruction then runs with ES set) or
#    clears the error (FNCLEX); the ones it reports at once (stores, FSQRT, the integer arithmetic's
#    IE, FLDCW / FLDENV / FRSTOR loading an unmasked flag) assert FERR# right away; a no-wait form
#    meeting a pending error asserts it and runs (FNSTSW, FNSTCW, FNSTENV, FNSAVE, FNCLEX, FNINIT);
#    FNENI / FNDISI / FNSETPM are FNOPs on the 486 (86Box): waiting, they freeze
#  - CR0.NE = 1: #MF (vector 16) at the waiting instruction (prefixes included), before a fault of
#    its operand (#GP: an operand crossing FFFF); an undefined form takes #UD instead; no FERR#; then
#    NE cleared with the error pending: the freeze again
#  - single-step (TF) onto a frozen instruction: no #DB for it (not executed), IRQ 13 as without TF,
#    the #DB after it runs; #MF with TF: no #DB for the faulting attempt
#  - protected mode with paging, CR0.NE = 1: #MF before the operand's translation (no A bit, no #PF
#    first), loads and a store
# Lockstep with an FPU build (it compares FERR# and the number of assertions):
#   build/sim/Vtetrium_core -k [-rb] build/tfpu/mf.com
.intel_syntax noprefix
.code16
.macro desc base, limit, acc, fl
    .word (\limit) & 0xFFFF
    .word (\base) & 0xFFFF
    .byte ((\base) >> 16) & 0xFF
    .byte \acc
    .byte (((\limit) >> 16) & 0x0F) | ((\fl) << 4)
    .byte ((\base) >> 24) & 0xFF
.endm
.macro gate off, sel, acc
    .word \off
    .word \sel
    .byte 0, \acc
    .word 0
.endm
PT = 0x21000
.org 0x100
.macro vec v, h
    mov  word ptr es:[(\v) * 4], offset \h
    mov  word ptr es:[(\v) * 4 + 2], cs
.endm
.macro mode m                       # the IRQ 13 handler: 1 FNCLEX, 2 OUT F0h (IGNNE#)
    mov  byte ptr [m75], \m
.endm
.macro zerr                         # a pending ZE: FDIVP 1 / 0 with ZE unmasked, reported later
    fninit                              # (with the error unmasked nothing is popped: start empty;
    fldcw [cw_ze]                       #  never with an error pending here)
    fld1
    fldz
    .byte 0xDE, 0xF9
.endm
start:
    cli
    xor  ax, ax
    mov  es, ax
    vec  0x75, h75
    vec  16, h16
    vec  6, h06
    vec  13, h13
    vec  1, h01
    push cs
    pop  es
    fninit
    sti
    # ---- 1. deferred error, waiting FLD: freeze, IRQ 13 sets IGNNE#, the FLD runs (ES still set)
    mode 2
    fldcw [cw_ze]
    zerr
    nop
    nop
    fld  dword ptr [one]                # (frozen here until the handler)
    fstp st(0)
    fadd st, st(0)                      # (IGNNE# still active: runs)
    fnstsw ax
    mov  [res + 0], ax
    fnclex                              # (FERR# down, IGNNE# with it)
    # ---- 2. the handler clears the error: FWAIT and a register form
    mode 1
    zerr
    fwait
    zerr
    .byte 0x66                          # (a prefix: the frame points at it)
    fxch st(1)
    fnstsw ax
    mov  [res + 2], ax
    # ---- 3. reported at once: FSQRT of -1 (IE), FST m32 overflow (OE), FIST m16 (IE), FIMUL inf * 0
    mode 3
    fldcw [cw_ie]
    fld  dword ptr [mone]
    fsqrt
    nop
    nop
    nop
    fninit
    fldcw [cw_oe]
    fld  qword ptr [d300]
    fst  dword ptr [tmp]                # (unchanged: the store is not made)
    nop
    nop
    fninit
    fldcw [cw_ie]
    fld  qword ptr [d300]
    fist word ptr [tmp + 4]
    nop
    nop
    fninit
    fldcw [cw_ie]
    fld  dword ptr [inf]
    fimul word ptr [zero16]
    nop
    nop
    # ---- 4. deferred classes: FIDIV by 0 (ZE), FICOM of an empty ST (IE): FERR# at the next one
    fninit
    fldcw [cw_ze]
    fld1
    fidiv word ptr [zero16]
    mov  cx, 20
1:  loop 1b                             # (nothing yet)
    fld1                                # (now)
    fninit
    fldcw [cw_ie]
    ficom word ptr [zero16]
    mov  cx, 20
1:  loop 1b
    fwait
    # ---- 5. FLDCW unmasking a set flag, FLDENV / FRSTOR images with one
    fninit
    fld1
    fldz
    .byte 0xDE, 0xF9                    # (ZE masked: the flag only)
    fldcw [cw_ze]                       # (ES now: FERR# at once)
    nop
    nop
    fninit
    fldenv [env1]
    nop
    nop
    fninit
    fld1
    fnsave [sav]
    mov  word ptr [sav + 0], 0x037E     # CW: IE unmasked
    or   word ptr [sav + 2], 0x0001     # SW: IE
    frstor [sav]
    nop
    nop
    fninit
    # ---- 6. no-wait forms meeting a deferred error: FERR# and they run
    mode 2
    fldcw [cw_ze]
    cli
    zerr
    fnstsw ax                           # (FERR#; IRQ 13 waits for STI)
    mov  [res + 4], ax
    sti
    nop
    fnclex
    zerr
    fnstcw [res + 6]
    nop
    fnclex
    zerr
    fnstenv [env2]
    nop
    fldcw [cw_ze]                       # (FNSTENV masked all; ES clear: no FERR#)
    fnclex
    zerr
    fnsave [sav]                        # (asserts, then FNINIT: FERR# down)
    nop
    fldcw [cw_ze]
    zerr
    fninit                              # (the same)
    nop
    fldcw [cw_ze]
    zerr
    fnclex                              # (the same)
    nop
    fldcw [cw_ze]
    zerr
    .byte 0xDB, 0xE0                    # FNENI, FNDISI, FNSETPM: waiting (FNOP): the freeze, IGNNE#
    .byte 0xDB, 0xE1
    .byte 0xDB, 0xE4
    mov  ax, [n75]
    mov  [res + 8], ax
    fnclex
    # ---- 7. CR0.NE = 1: #MF
    mov  eax, cr0
    or   eax, 0x20
    mov  cr0, eax
    mov  byte ptr [m16], 1              # (#MF handler: FNCLEX)
    fninit
    fldcw [cw_ze]
    zerr
    fld  dword ptr [one]                # #MF here, then runs
    zerr
    .byte 0x2E, 0x66                    # (prefixes)
    fld  dword ptr cs:[one]
    zerr
    fwait
    fninit
    fldcw [cw_ie]
    fld  dword ptr [mone]
    fsqrt                               # (at once with NE = 0; nothing now)
    nop
    fnstsw ax                           # (no-wait: no FERR#)
    mov  [res + 10], ax
    mov  word ptr [skip], offset 1f
    fld  dword ptr [0xFFFE]             # #MF first, then #GP (crossing FFFF)
1:  fldcw [cw_ze]
    zerr
    mov  word ptr [skip], offset 1f
    .byte 0xD9, 0xD1                    # undefined: #UD, not #MF
1:  mov  word ptr [skip], offset 1f
    .byte 0xD9, 0x0E                    # undefined memory form D9 /1: #UD
    .word tmp
1:  mov  byte ptr [m16], 0              # (#MF handler: nothing; NE cleared below)
    fldcw [cw_ze]
    zerr                                # (pending, nothing reported yet)
    # ---- 8. NE cleared with the error pending: the freeze
    mode 2
    mov  eax, cr0
    and  eax, ~0x20
    mov  cr0, eax
    fld  dword ptr [one]                # (FERR#, IRQ 13: IGNNE#, runs)
    fnstsw ax
    mov  [res + 12], ax
    fnclex
    fninit
    fnstsw ax
    mov  [res + 14], ax
    # ---- 8b. single-stepping onto a frozen instruction (TF): it is not executed, so no #DB for
    #      it (the trap comes after it runs); IRQ 13 at it as without TF; NE = 1: #MF, no #DB
    mode 1
    fldcw [cw_ze]
    zerr
    mov  word ptr [tfend], offset 1f
    call tfon
    fld  dword ptr [one]                # (frozen: IRQ 13 FNCLEX, then runs: #DB)
    fstp st(0)
1:  nop
    mode 2
    fldcw [cw_ze]
    zerr
    mov  word ptr [tfend], offset 1f
    call tfon
    fwait                               # (frozen: IRQ 13 IGNNE#, then runs)
1:  fnclex
    mov  eax, cr0
    or   eax, 0x20
    mov  cr0, eax
    mov  byte ptr [m16], 1
    fldcw [cw_ze]
    zerr
    mov  word ptr [tfend], offset 1f
    call tfon
    fld  dword ptr [one]                # (#MF, no #DB; then runs: #DB)
1:  mov  byte ptr [m16], 0
    mov  eax, cr0
    and  eax, ~0x20
    mov  cr0, eax
    fninit
    # ---- 9. protected mode, paging, CR0.NE = 1: #MF before the operand's translation (no A bit
    #      written for its page, no #PF before it); then the #PF, then it runs
    cli
    lgdt [gdtr]
    lidt [idtr]
    mov  eax, cr0
    or   eax, 0x21
    mov  cr0, eax
    .byte 0x66, 0xEA
    .long pm32
    .word 0x08
.code32
pm32:
    mov  ax, 0x10
    mov  ds, ax
    mov  ss, ax
    mov  esp, 0xF000
    mov  ax, 0x18
    mov  es, ax
    mov  fs, ax
    mov  edi, 0x20000                   # page directory 20000, one table 21000: pages 0-3F
    mov  ecx, 2048
    xor  eax, eax
    cld
    rep  stosd
    mov  dword ptr es:[0x20000], PT + 7
    mov  edi, PT
    mov  eax, 7
    mov  ecx, 0x40
1:  stosd
    add  eax, 0x1000
    loop 1b
    mov  dword ptr es:[PT + 0x37 * 4], 0                 # not present
    mov  eax, 0x20000
    mov  cr3, eax
    mov  eax, cr0
    or   eax, 0x80000000
    mov  cr0, eax
    jmp  1f
1:  fninit
    fldcw [cw_ze]
    zerr
    fld  dword ptr fs:[0x36000]         # #MF (no walk yet: page 36's A bit stays clear), then runs
    zerr
    fld  dword ptr fs:[0x37FFE]         # #MF, then #PF (CR2 37FFE: the handler maps it), then runs
    zerr
    fistp word ptr fs:[0x38000]         # (#MF: a store's walk neither)
    zerr
    fwait
    fnstsw ax
    mov  [res], ax
    hlt

# protected mode: #MF logs EIP and FNCLEX, #PF logs CR2 and maps page 37
hmf:
    push eax
    push ebx
    movzx ebx, word ptr [lp]
    mov  eax, [esp + 8]
    mov  [log + ebx], eax
    add  word ptr [lp], 4
    fnclex
    pop  ebx
    pop  eax
    iretd
hpf:
    push eax
    push ebx
    movzx ebx, word ptr [lp]
    mov  eax, cr2
    mov  [log + ebx], eax
    add  word ptr [lp], 4
    mov  dword ptr es:[PT + 0x37 * 4], 0x37007
    invlpg fs:[eax]
    pop  ebx
    pop  eax
    add  esp, 4
    iretd
.code16

# IRQ 13: log the return IP, then FNCLEX (mode 1) / OUT F0h (mode 2)
h75:
    push ax
    push bx
    mov  bx, sp
    mov  ax, ss:[bx + 4]
    mov  bx, [lp]
    mov  [log + bx], ax
    add  word ptr [lp], 2
    inc  word ptr [n75]
    test byte ptr [m75], 1
    jz   1f
    fnclex
1:  test byte ptr [m75], 2
    jz   1f
    out  0xF0, al
1:  pop  bx
    pop  ax
    iret
# TF on: it takes effect after the RET (the #DB for the RET is the first)
tfon:
    pushf
    push bp
    mov  bp, sp
    or   word ptr [bp + 2], 0x100
    pop  bp
    popf
    ret
# #DB: log the return IP (4000h set), TF off at [tfend]
h01:
    push ax
    push bx
    mov  bx, sp
    mov  ax, ss:[bx + 4]
    cmp  ax, [tfend]
    jne  1f
    and  word ptr ss:[bx + 8], ~0x100
1:  or   ax, 0x4000
    mov  bx, [lp]
    mov  [log + bx], ax
    add  word ptr [lp], 2
    pop  bx
    pop  ax
    iret
# #MF: log, FNCLEX (m16 = 1)
h16:
    push ax
    push bx
    mov  bx, sp
    mov  ax, ss:[bx + 4]
    or   ax, 0x1000
    mov  bx, [lp]
    mov  [log + bx], ax
    add  word ptr [lp], 2
    cmp  byte ptr [m16], 0
    je   1f
    fnclex
1:  pop  bx
    pop  ax
    iret
# #UD / #GP: log, resume at [skip]
h06:
h13:
    push ax
    push bx
    mov  bx, sp
    mov  ax, ss:[bx + 4]
    or   ax, 0x2000
    mov  bx, [lp]
    mov  [log + bx], ax
    add  word ptr [lp], 2
    mov  ax, [skip]
    mov  bx, sp
    mov  ss:[bx + 4], ax
    fnclex
    pop  bx
    pop  ax
    iret

.align 4
one:    .long 0x3F800000
mone:   .long 0xBF800000
inf:    .long 0x7F800000
d300:   .quad 0x7E37E43C8800759C        # 1e300
zero16: .word 0
cw_ze:  .word 0x037B
cw_ie:  .word 0x037E
cw_oe:  .word 0x0377
m75:    .byte 0
m16:    .byte 0
skip:   .word 0
lp:     .word 0
n75:    .word 0
tfend:  .word 0
.align 4
env1:   .word 0x037B, 0x0004, 0xFFFF, 0, 0, 0, 0     # CW: ZE unmasked; SW: ZE
env2:   .fill 14, 1, 0
tmp:    .fill 8, 1, 0
res:    .fill 16, 1, 0
log:    .fill 256, 1, 0
sav:    .fill 94, 1, 0
gdtr:   .word 0x1F
        .long 0x11F00
idtr:   .word 17 * 8 - 1
        .long 0x11D00
.org 0x1D00
idt:
    .fill 14, 8, 0
    gate hpf, 0x08, 0x8E                   # 14 #PF
    .fill 1, 8, 0
    gate hmf, 0x08, 0x8E                   # 16 #MF
.org 0x1F00
gdt:
    .quad 0
    desc 0x10000, 0xFFFF, 0x9A, 4          # 08 code32
    desc 0x10000, 0xFFFFF, 0x92, 0xC       # 10 data32
    desc 0, 0xFFFFF, 0x92, 0xC             # 18 flat data

# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# x87 environment / state: FNSTENV / FLDENV / FNSAVE / FRSTOR in every layout.
#  - real mode: the 16- and 32-bit real-mode layouts (linear FIP / FDP), a16 / a32 addressing,
#    segment overrides; crafted FLDENV / FRSTOR images (TOP, tags with empties, pointers with their
#    high bits, condition codes, masked exception flags, reserved CW bits, specials / unnormals)
#  - protected mode (32-bit code): the 32- and 16-bit (66) protected-mode layouts (FCS / FDS
#    selectors, the opcode), crafted images, a16 in 32-bit code; faults: the layout crossing into a
#    not-present page (first or last byte: CR2), into a read-only page (CR0.WP), beyond a segment limit, an
#    expand-down limit, a read-only segment: nothing written, the FPU unchanged; then restarted
#  - V86: the real-mode layouts
# Every handler logs (vector << 16 | error code, EIP, CR2), see fpm1.s.  Lockstep with an FPU build:
#   build/sim/Vtetrium_core -k [-rb] build/tfpu/env.com
.intel_syntax noprefix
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
.macro try lbl                      # the next instruction faults: resume at lbl
    mov  dword ptr [resume], offset \lbl
.endm
.macro fix pg, val                  # the next access faults on page pg: map it to val
    mov  dword ptr [fixa], PT + (\pg) * 4
    mov  dword ptr [fixv], \val
.endm
.macro unmap pg                     # page pg not present again
    mov  dword ptr es:[PT + (\pg) * 4], 0
    mov  eax, (\pg) * 0x1000
    invlpg fs:[eax]
.endm
.macro wp on                        # CR0.WP
    mov  eax, cr0
    .if \on
    or   eax, 0x10000
    .else
    and  eax, ~0x10000
    .endif
    mov  cr0, eax
.endm
PT = 0x21000
.code16
.org 0x100
start:
    cli
    # ---- real mode (CS = DS = SS = 1000h), buffers in segment 3000h (ES)
    mov  ax, 0x3000
    mov  es, ax
    fninit
    fld1
    fldpi
    fld  tbyte ptr [dnrm]                           # a denormal (tag special)
    fldz
    fld  dword ptr es:[0x0123]                      # FDP linear 30123
    fnstenv es:[0x0000]                             # 16-bit real layout
    .byte 0x66
    fnstenv es:[0x0020]                             # 32-bit real layout (the CW now masks all)
    fsqrt                                           # (x87 instruction pointer: here)
    mov  bx, 0x0100
    fnsave es:[bx]                                  # 16-bit, then FNINIT
    frstor es:[bx]
    mov  ebx, 0x0200
    .byte 0x66
    fnsave es:[ebx]                                 # 32-bit layout, a32
    .byte 0x66
    frstor es:[ebx]
    fadd st, st(2)
    fstp st(1)
    mov  si, 0x0280
    fnsave es:[bx + si + 0x10]                      # (bx + si: 0390)
    # crafted images: FLDENV 16-bit real (TOP 3, tags with empties, pointers with bits 19:16)
    fldenv [img16r]
    fnstenv es:[0x0400]
    fld  st(0)                                      # (an empty ST(0) or not: the tags say)
    fnstenv es:[0x0420]
    .byte 0x66
    fldenv [img32r]                                 # pointers with bits 31:16, CW reserved bits
    .byte 0x66
    fnstenv es:[0x0440]
    .byte 0x66
    frstor [sv32r]                                  # registers: specials, unnormals, TOP 5
    fxch st(3)
    fabs
    .byte 0x66
    fnsave es:[0x0500]
    frstor [sv16r]
    fadd st, st(1)
    fnsave es:[0x0600]
    frstor es:[0x0500]                              # (a 32-bit image read as a 16-bit one)
    fnstenv es:[0x0700]
    fninit
    # ---- protected mode
    lgdt [gdtr]
    lidt [idtr]
    mov  eax, cr0
    or   al, 1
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
    mov  ax, 0x28
    mov  es, ax
    mov  fs, ax
    mov  ax, 0x60
    mov  gs, ax                                     # (data, base 30000)
    mov  ax, 0x38
    ltr  ax
    mov  dword ptr [logp], offset log
    # page directory 20000 (one table, 21000), pages 0-3F identity (user, writable)
    mov  edi, 0x20000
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
    mov  dword ptr es:[PT + 0x37*4], 0               # not present
    mov  dword ptr es:[PT + 0x35*4], 0x35005         # read-only
    mov  eax, 0x20000
    mov  cr3, eax
    mov  eax, cr0
    or   eax, 0x80000000
    mov  cr0, eax
    jmp  1f
1:  fninit
    fld1
    fldl2t
    fld  dword ptr gs:[0x0123]                      # FDS 60, FDP 123
    fnstenv fs:[0x31000]                            # 32-bit PM layout
    .byte 0x66
    fnstenv fs:[0x31020]                            # 16-bit PM layout
    fmul st, st(1)
    fnsave fs:[0x31100]
    frstor fs:[0x31100]
    .byte 0x66
    fnsave gs:[0x1200]
    .byte 0x66
    frstor gs:[0x1200]
    fld  dword ptr [one5]                           # FDS 10 (DS)
    mov  ebp, 0x3000
    fnsave [ebp + 0x100]                            # SS:EBP (base 10000: 13100)
    frstor [ebp + 0x100]
    mov  bx, 0x1300
    fnsave gs:[bx]                                  # a16 in 32-bit code (67)
    frstor gs:[bx]
    fldenv [img32p]                                 # crafted 32-bit PM image (FCS / FDS / opcode)
    fnstenv fs:[0x31400]
    .byte 0x66
    fldenv [img16p]                                 # 16-bit PM image (no opcode)
    fnstenv fs:[0x31420]
    frstor [sv32r]                                  # (a real-mode image read as PM: the fields)
    fnsave fs:[0x31500]
    frstor fs:[0x31500]
    fchs
    fnsave fs:[0x31600]
    frstor fs:[0x31600]

    # ---- faults: nothing written, the FPU as it was
    fninit
    fld1
    fldpi
    fadd st, st(1)
    try  1f
    fnsave fs:[0x36FC0]                             # last byte 3702B on page 37: #PF, CR2 3702B
1:  try  1f
    fnsave fs:[0x37000]                             # first byte: CR2 37000
1:  try  1f
    fnstenv fs:[0x36FF0]                            # 28 bytes: last 3700B
1:  try  1f
    .byte 0x66
    fnstenv fs:[0x36FF4]                            # 14 bytes: last 37001
1:  try  1f
    frstor fs:[0x36FC0]
1:  try  1f
    fldenv fs:[0x36FF0]
1:  fnstenv fs:[0x31700]                            # (unchanged: the same as before the faults)
    wp   1
    try  1f
    fnsave fs:[0x34FC0]                             # into the read-only page 35: #PF(3), CR2 3502B
1:  try  1f
    .byte 0x66
    fnstenv fs:[0x34FF8]                            # CR2 35005
1:  wp   0
    mov  ax, 0x40                                   # data, limit FFF
    mov  gs, ax
    try  1f
    fnsave gs:[0xFA0]                               # FA0 + 107 > FFF: #GP(0)
1:  try  1f
    fnstenv gs:[0xFE8]                              # FE8 + 27 > FFF
1:  try  1f
    frstor gs:[0xFA0]
1:  fnsave gs:[0xF90]                               # (F90 + 107 = FFB: fits)
    frstor gs:[0xF90]
    .byte 0x66
    fnstenv gs:[0xFF2]                              # (FF2 + 13 = FFF: fits)
    mov  ax, 0x58                                   # expand-down (B), limit FFF
    mov  gs, ax
    try  1f
    fnsave gs:[0xFC0]                               # first byte below the limit: #GP(0)
1:  fnsave gs:[0x1000]
    frstor gs:[0x1000]
    mov  ax, 0x48                                   # read-only data
    mov  gs, ax
    try  1f
    fnstenv gs:[0x100]                              # #GP(0)
1:  frstor gs:[0x0]                                 # (a read: fine)
    # restarted after the page is mapped
    fninit
    fldln2
    fldlg2
    fix  0x37, 0x37007
    fnsave fs:[0x36FC0]
    frstor fs:[0x36FC0]
    unmap 0x37
    fix  0x37, 0x37007
    .byte 0x66
    fnstenv fs:[0x36FF4]
    unmap 0x37
    fix  0x37, 0x37007
    fnstenv fs:[0x36FF0]
    unmap 0x37
    fix  0x37, 0x37007
    fldenv fs:[0x36FF0]
    unmap 0x37
    fnsave fs:[0x31800]

    # ---- V86: the real-mode layouts (linear pointers)
    mov  [v86sp], esp
    push 0                                          # GS
    push 0                                          # FS
    push 0x1000                                     # DS
    push 0x3000                                     # ES
    push 0x1000                                     # SS
    push 0xE800                                     # SP
    push 0x00023002                                 # VM, IOPL 3
    push 0x1000                                     # CS
    push offset v86c
    iretd
.code16
v86c:
    fninit
    fld1
    fld  dword ptr es:[0x0456]
    fnstenv es:[0x2000]
    .byte 0x66
    fnstenv es:[0x2020]
    fnsave es:[0x2100]
    frstor es:[0x2100]
    .byte 0x66
    fnsave es:[0x2200]
    fldenv [img16r]
    fnstenv es:[0x2300]
    .byte 0x66
    frstor [sv32r]
    .byte 0x66
    fnsave es:[0x2400]
    int  0x32
.code32
v86r:
    mov  ax, 0x10
    mov  ds, ax
    mov  esp, [v86sp]
    mov  ax, 0x28
    mov  es, ax
    mov  fs, ax
    fnstenv fs:[0x31900]
    int  0x31

hud: push 0
     push 6
     jmp  hcom
hnm: push 0
     push 7
     jmp  hcom
hss: push 12
     jmp  hcom
hgp: push 13
     jmp  hcom
hpf: push 14
hcom:                               # [esp] vector, [esp+4] error code, [esp+8] EIP
    push eax
    push ebx
    mov  ebx, [logp]
    mov  eax, [esp+8]
    shl  eax, 16
    or   eax, [esp+12]
    mov  [ebx], eax
    mov  eax, [esp+16]
    mov  [ebx+4], eax
    mov  eax, cr2
    mov  [ebx+8], eax
    add  dword ptr [logp], 12
    cmp  dword ptr [esp+8], 14
    jne  2f
    mov  eax, [fixa]
    test eax, eax
    jz   2f
    mov  ebx, [fixv]                # #PF with a fix: map the page, restart
    mov  es:[eax], ebx
    mov  dword ptr [fixa], 0
    mov  eax, cr2
    invlpg fs:[eax]
    jmp  3f
2:  mov  eax, [resume]
    mov  [esp+16], eax
3:  pop  ebx
    pop  eax
    add  esp, 8
    iretd
h31:
    mov  eax, [logp]
    hlt

.align 4
one5:   .long 0x3FC00000
dnrm:   .quad 0x0000123456789ABC
        .word 0x0000
resume: .long 0
fixa:   .long 0
fixv:   .long 0
logp:   .long 0
v86sp:  .long 0
# FLDENV 16-bit real: CW 0B7F, SW 1A29 (TOP 3, C3 C0, masked PE / ZE / IE), TW 5BC3 (ST of the
# physical registers: 7 6 5 4 3 2 1 0 -> 01 01 10 11 11 00 00 11), FIP 9ABCD, opcode 5DD, FDP 4F00E
img16r: .word 0x0B7F, 0x1A29, 0x5BC3, 0xBCDE, 0x95DD, 0xF00E, 0x4000
# FLDENV 32-bit real: CW F27F (reserved bits set), SW 4511 (TOP 0, C3 C1, DE / IE), TW 0FF0,
# FIP 0ABC1234 ({0ABC << 12 | 0123}), FDP 76543210
.align 4
img32r: .long 0xFFFFF27F, 0x00004511, 0xFFFF0FF0, 0xFFFF1234, 0x00ABC123, 0x12343210, 0x07654000
# FLDENV 32-bit PM: CW 037F, SW 3800 (TOP 7), TW AAAA, FIP 12345678, FCS 0008 opcode 0765, FDP
# 9ABCDEF0, FDS 0060
img32p: .long 0x037F, 0x3800, 0xAAAA, 0x12345678, 0x07650008, 0x9ABCDEF0, 0xFFFF0060
# FLDENV 16-bit PM: CW 0C7F, SW 0861 (TOP 1), TW 0000, FIP 4321, FCS 0018, FDP 8765, FDS 0028
img16p: .word 0x0C7F, 0x0861, 0x0000, 0x4321, 0x0018, 0x8765, 0x0028
# FRSTOR 32-bit real image: TOP 5, tags 0F3C (physical 6 / 1 empty), registers ST(0) .. ST(7)
.align 4
sv32r:  .long 0x037F, 0x2900, 0x3C0F, 0x5678, 0x01234765, 0xFFFF, 0x0000F000
        .quad 0xC90FDAA22168C235
        .word 0x4000                                # pi
        .quad 0x0000000000000000
        .word 0x8000                                # -0
        .quad 0x8000000000000000
        .word 0x7FFF                                # +inf
        .quad 0xC000000000000001
        .word 0xFFFF                                # a quiet NaN
        .quad 0x4000000000000000
        .word 0x3FFF                                # an unnormal
        .quad 0x0000000000000001
        .word 0x0000                                # a denormal
        .quad 0x8000000000000000
        .word 0x0000                                # a pseudo-denormal
        .quad 0xFEDCBA9876543210
        .word 0xC123                                # an ordinary negative number
# FRSTOR 16-bit real image: TOP 2, tags all valid
sv16r:  .word 0x027F, 0x1000, 0x0000, 0x1111, 0x2222, 0x3333, 0x4444
        .quad 0x8000000000000000
        .word 0x3FFF                                # 1
        .quad 0xA000000000000000
        .word 0x4002                                # 10
        .quad 0xC000000000000000
        .word 0xBFFE                                # -0.75
        .quad 0x8000000000000000
        .word 0x7FFF                                # +inf
        .quad 0x8000000000000000
        .word 0x3FFE                                # 0.5
        .quad 0x8000000000000001
        .word 0x7FFF                                # a signalling NaN
        .quad 0xFFFFFFFFFFFFFFFF
        .word 0x43FE                                # big
        .quad 0x8000000000000000
        .word 0x0001                                # the smallest normal
log:    .fill 64, 4, 0
gdtr:   .word 0x67
        .long 0x11F00
idtr:   .word 0x33 * 8 - 1
        .long 0x11D00
.org 0x1C00
tss:    .long 0, 0xE000, 0x10       # link, ESP0, SS0
        .fill 0x68 - 12, 1, 0
.org 0x1D00
idt:
    .fill 6, 8, 0
    gate hud, 0x08, 0x8E                   # 6 #UD
    gate hnm, 0x08, 0x8E                   # 7 #NM
    .fill 4, 8, 0
    gate hss, 0x08, 0x8E                   # 12 #SS
    gate hgp, 0x08, 0x8E                   # 13 #GP
    gate hpf, 0x08, 0x8E                   # 14 #PF
    .fill 0x31 - 15, 8, 0
    gate h31, 0x08, 0xEE                   # 31
    gate v86r, 0x08, 0xEE                  # 32 (from V86)
.org 0x1F00
gdt:
    .quad 0
    desc 0x10000, 0xFFFF, 0x9A, 4          # 08 code32
    desc 0x10000, 0xFFFFF, 0x92, 0xC       # 10 data32
    desc 0x10000, 0xFFFF, 0xFA, 4          # 18 code32 DPL 3
    desc 0x10000, 0xFFFFF, 0xF2, 0xC       # 20 data32 DPL 3
    desc 0, 0xFFFFF, 0xF2, 0xC             # 28 flat data DPL 3
    desc 0, 0xFFFFF, 0x9A, 0xC             # 30 flat code32
    desc 0x11C00, 0x67, 0x89, 0            # 38 TSS32
    desc 0x3C000, 0x0FFF, 0x92, 4          # 40 data, limit FFF
    desc 0x3C000, 0xFFFF, 0x90, 4          # 48 read-only data
    desc 0x2C000, 0xFFFFF, 0x92, 0xC       # 50 data 4 GB (base 2C000)
    desc 0x3D000, 0x0FFF, 0x96, 4          # 58 expand-down data (B), limit FFF
    desc 0x30000, 0xFFFF, 0x92, 4          # 60 data, base 30000

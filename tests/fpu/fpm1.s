# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 ZbuntowanyKamulec
# x87 integration, protected mode + paging: faults around ESC instructions.
#  - loads of every size crossing into a not-present page: #PF, mapped, restarted
#  - stores of every size crossing into a not-present page and into a read-only page (CR0.WP):
#    #PF, nothing written, the stack not popped; then mapped and restarted
#  - segment limits (expand-up, expand-down), a read-only segment: #GP(0), nothing done
#  - undefined ESC forms (memory and register): #UD, the memory operand (on a not-present page)
#    never touched, the x87 pointers kept
#  - CR0.EM / TS: #NM before the page fault, the handler clears them and the ESC restarts;
#    WAIT with MP + TS
#  - an FP store into the code just ahead (self-modifying code, a jump after it as the 486
#    needs), loads right behind FP stores
#  - 16-bit addressing (67) with a 4 GB segment: an offset that wraps at 64 KB
# Segments 08 / 10 have base 10000 (the program), 28 / 30 are flat.  Every handler logs
# (vector << 16 | error code, pushed EIP, CR2); with [fixa] set the #PF handler writes [fixv]
# to that PTE and restarts, #NM clears CR0.EM / TS and restarts, otherwise execution resumes
# at [resume].  Run with the DX build: build/sim/Vtetrium_core -k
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
.macro udr a, b                     # an undefined register form: #UD
    mov  dword ptr [resume], offset 1f
    .byte \a, \b
1:
.endm
.macro udm a, r                     # an undefined memory form, operand fs:[37000] (not present)
    mov  dword ptr [resume], offset 1f
    .byte 0x64, \a, 0x05 | ((\r) << 3)
    .long 0x37000
1:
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
    mov  ax, 0x38
    ltr  ax
    mov  dword ptr [logp], offset log
    # page directory 20000 (one table, 21000), pages 0-3F identity (writable)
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
    mov  dword ptr es:[PT + 0x38*4], 0x38005         # read-only
    mov  dword ptr es:[PT + 0x39*4], 0               # not present
    mov  dword ptr es:[PT + 0x3B*4], 0               # not present
    # operands around the 36 / 37 boundary (6.0 as an m80 at 36FF8)
    mov  dword ptr es:[0x36FF0], 0x3FC00000          # 1.5
    mov  dword ptr es:[0x36FF4], 0x40490FDB          # pi
    mov  dword ptr es:[0x36FF8], 0x00000000
    mov  dword ptr es:[0x36FFC], 0xC0000000
    mov  dword ptr es:[0x37000], 0x00004001
    mov  dword ptr es:[0x37004], 0x40091EB8
    mov  dword ptr es:[0x37008], 0x12345678
    mov  dword ptr es:[0x38FFC], 0x7F000000          # control word 037F at 38FFF
    mov  dword ptr es:[0x39000], 0x00000003
    mov  dword ptr es:[0x3AFF8], 0x45230100          # BCD -12008967452301 at 3AFF9
    mov  dword ptr es:[0x3AFFC], 0x01896745
    mov  dword ptr es:[0x3B000], 0x00800012
    mov  eax, 0x20000
    mov  cr3, eax
    mov  eax, cr0
    or   eax, 0x80000000
    mov  cr0, eax
    jmp  1f
1:  fninit
    fldpi
    fld1

    # ---- loads crossing into the not-present page 37: #PF(0), mapped, restarted
    fix  0x37, 0x37007
    fld  qword ptr fs:[0x36FFC]
    fstp st(0)
    unmap 0x37
    fix  0x37, 0x37007
    fld  tbyte ptr fs:[0x36FF8]                     # the EA3 part (37000) faults
    fstp st(0)
    unmap 0x37
    fix  0x37, 0x37007
    fld  tbyte ptr fs:[0x36FFA]                     # EA2 (36FFE) crosses
    fstp st(0)
    unmap 0x37
    fix  0x37, 0x37007
    fld  dword ptr fs:[0x36FFE]
    fstp st(0)
    unmap 0x37
    fix  0x37, 0x37007
    fild word ptr fs:[0x36FFF]
    fstp st(0)
    unmap 0x37
    fix  0x37, 0x37007
    fild qword ptr fs:[0x36FFD]
    fstp st(0)
    unmap 0x37
    fix  0x3B, 0x3B007
    fbld tbyte ptr fs:[0x3AFF9]
    fstp st(0)
    fix  0x37, 0x37007
    fadd qword ptr fs:[0x36FFC]                     # arithmetic with a memory operand
    unmap 0x37
    fix  0x37, 0x37007
    ficom dword ptr fs:[0x36FFE]
    fnstsw ax
    unmap 0x37
    fix  0x39, 0x39007
    fldcw word ptr fs:[0x38FFF]                     # (037F)

    # ---- stores crossing into page 37: #PF, nothing written, no pop; then restarted
    try  1f
    fstp qword ptr fs:[0x36FFC]
1:  try  1f
    fstp tbyte ptr fs:[0x36FF8]                     # probe 36FF8 fine, EA3 (37000) faults
1:  try  1f
    fstp tbyte ptr fs:[0x36FFA]                     # EA3 37002, EA2 crossing
1:  try  1f
    fstp tbyte ptr fs:[0x36FFE]                     # the probe crosses
1:  try  1f
    fst  dword ptr fs:[0x36FFE]
1:  try  1f
    fist word ptr fs:[0x36FFF]
1:  try  1f
    fistp qword ptr fs:[0x36FFD]
1:  try  1f
    fbstp tbyte ptr fs:[0x36FF9]
1:  try  1f
    fnstcw word ptr fs:[0x36FFF]
1:  try  1f
    fnstsw word ptr fs:[0x36FFF]
1:  fld  st(0)
    fix  0x37, 0x37007
    fstp tbyte ptr fs:[0x36FFA]
    unmap 0x37
    fld  st(0)
    fix  0x37, 0x37007
    fistp qword ptr fs:[0x36FFD]
    unmap 0x37
    fix  0x37, 0x37007
    fst  dword ptr fs:[0x36FFE]
    unmap 0x37
    fix  0x37, 0x37007
    fnstsw word ptr fs:[0x36FFF]
    mov  eax, fs:[0x36FFC]                          # (page 37 stays mapped)
    mov  eax, fs:[0x37000]

    # ---- stores into the read-only page 38 with CR0.WP set: #PF(3), nothing written
    wp   1
    try  1f
    fst  qword ptr fs:[0x37FFC]                     # EA2 (38000) faults
1:  try  1f
    fstp tbyte ptr fs:[0x37FF8]                     # EA3 (38000) faults
1:  try  1f
    fstp tbyte ptr fs:[0x37FFA]                     # EA3 38002, EA2 crossing
1:  try  1f
    fist dword ptr fs:[0x37FFE]
1:  try  1f
    fbstp tbyte ptr fs:[0x37FF7]
1:  try  1f
    fstp dword ptr fs:[0x38000]
1:  wp   0
    fld  tbyte ptr fs:[0x37FF8]                     # reads are fine
    fstp tbyte ptr fs:[0x37FF8]                     # and so is the store without WP

    # ---- segment limits: 40 limit FFF, 48 read-only, 58 expand-down (FFF)
    mov  ax, 0x40
    mov  gs, ax
    fld  dword ptr gs:[0xFFC]
    fld  tbyte ptr gs:[0xFF6]
    try  1f
    fld  qword ptr gs:[0xFFC]                       # #GP(0)
1:  try  1f
    fld  tbyte ptr gs:[0xFF7]
1:  try  1f
    fstp tbyte ptr gs:[0xFF7]                       # #GP(0), no pop
1:  try  1f
    fst  qword ptr gs:[0xFF9]
1:  try  1f
    fild word ptr gs:[0xFFF]
1:  fstp tbyte ptr gs:[0xFF6]
    fstp qword ptr gs:[0xFF8]
    mov  ax, 0x48
    mov  gs, ax
    fld  qword ptr gs:[0x100]
    try  1f
    fst  dword ptr gs:[0x100]                       # read-only segment
1:  try  1f
    fnstcw word ptr gs:[0x100]
1:  fstp st(0)
    mov  ax, 0x58
    mov  gs, ax
    try  1f
    fld  qword ptr gs:[0xFFC]                       # below the expand-down limit
1:  try  1f
    fld  tbyte ptr gs:[0xFFE]
1:  fld  tbyte ptr gs:[0x1000]
    fstp tbyte ptr gs:[0x2000]
    try  1f
    fstp qword ptr gs:[0xFFF]
1:
    # ---- undefined forms: #UD; memory operand (37000) not present, never touched
    unmap 0x37
    fld  dword ptr fs:[0x36FF0]                     # sets the pointers
    udm  0xD9, 1
    udm  0xDB, 1
    udm  0xDB, 4
    udm  0xDB, 6
    udm  0xDD, 1
    udm  0xDD, 5
    udm  0xDF, 1
    udr  0xD9, 0xD1
    udr  0xD9, 0xD7
    udr  0xD9, 0xE2
    udr  0xD9, 0xE3
    udr  0xD9, 0xE6
    udr  0xD9, 0xE7
    udr  0xD9, 0xEF
    udr  0xDA, 0xC0
    udr  0xDA, 0xD7
    udr  0xDA, 0xDF
    udr  0xDA, 0xE8
    udr  0xDA, 0xEA
    udr  0xDA, 0xFF
    udr  0xDB, 0xC0
    udr  0xDB, 0xDF
    udr  0xDB, 0xE6
    udr  0xDB, 0xE8
    udr  0xDB, 0xF7
    udr  0xDB, 0xFF
    udr  0xDD, 0xF0
    udr  0xDD, 0xFF
    udr  0xDE, 0xD8
    udr  0xDE, 0xDA
    udr  0xDE, 0xDF
    udr  0xDF, 0xE1
    udr  0xDF, 0xE8
    udr  0xDF, 0xF0
    udr  0xDF, 0xFF
    # the defined neighbours
    .byte 0xD9, 0xD0                                # FNOP
    .byte 0xDA, 0xE9                                # FUCOMPP
    fld1
    fld1
    .byte 0xDB, 0xE0, 0xDB, 0xE1, 0xDB, 0xE2, 0xDB, 0xE4   # FNENI FNDISI FNCLEX FNSETPM
    .byte 0xDE, 0xD9                                # FCOMPP
    .byte 0xDF, 0xE0                                # FNSTSW AX
    fld1
    .byte 0xDD, 0xE8                                # FUCOMP
    fld1
    .byte 0xDF, 0xC0                                # FFREEP
    .byte 0xDD, 0xC9                                # FXCH4 alias
    .byte 0xDF, 0xD1                                # FSTP1 alias
    .byte 0xD9, 0xD9                                # FSTP1 alias

    # ---- CR0.EM / TS: #NM (before the #PF of the not-present operand), handler clears, restart
    mov  eax, cr0
    or   eax, 8                                     # TS
    mov  cr0, eax
    try  1f
    fld  dword ptr fs:[0x37000]                     # #NM, restart, #PF, resume
1:  mov  eax, cr0
    or   eax, 4                                     # EM
    mov  cr0, eax
    fldz                                            # #NM, restart
    mov  eax, cr0
    or   eax, 8
    mov  cr0, eax
    fnstsw ax                                       # #NM
    mov  eax, cr0
    or   eax, 8                                     # TS, MP clear: WAIT runs
    mov  cr0, eax
    fwait
    or   eax, 2                                     # TS + MP: WAIT #NM
    mov  cr0, eax
    fwait
    mov  eax, cr0
    or   eax, 4                                     # EM + MP: WAIT runs
    mov  cr0, eax
    fwait
    and  eax, ~6
    mov  cr0, eax
    fstp st(0)

    # ---- an FP store into the next instruction; loads right behind FP stores
    fld  dword ptr [one5]
    fst  dword ptr [smc1 + 1]
    jmp  smc1                                       # (the 486 runs prefetched bytes until a jump)
smc1:
    mov  eax, 0x11111111
    mov  ebx, [logp]
    mov  [ebx], eax
    add  dword ptr [logp], 4
    fst  qword ptr [tmp]
    mov  eax, [tmp + 4]
    fstp tbyte ptr [tmp + 16]
    mov  ax, [tmp + 24]
    fld  tbyte ptr [tmp + 16]
    fistp qword ptr [tmp + 32]
    fild qword ptr [tmp + 32]
    fbstp tbyte ptr [tmp + 48]
    fbld tbyte ptr [tmp + 48]
    fstp st(0)

    # ---- 16-bit addressing (67), 4 GB segment 50 (base 2C000): the offset wraps at 64 KB
    # (an operand crossing offset FFFF is left out: the core wraps its later parts, as for a far
    #  pointer, 86Box does not; left open)
    mov  ax, 0x50
    mov  gs, ax
    mov  dword ptr gs:[0xFFEC], 0x9ABCDEF0
    mov  dword ptr gs:[0xFFF0], 0x3FF12345
    mov  bx, 0xFFF0
    fld  qword ptr gs:[bx + 0xFFFC]                 # (FFF0 + FFFC: offset FFEC)
    fst  qword ptr gs:[bx + 0x0C - 0x20]
    fstp tbyte ptr gs:[bx + 0x02]
    int  0x31

# ---------------------------------------------------------------- handlers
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
    cmp  dword ptr [esp+8], 7
    jne  1f
    mov  eax, cr0                   # #NM: clear EM / TS, restart
    and  eax, ~0xC
    mov  cr0, eax
    jmp  3f
1:  cmp  dword ptr [esp+8], 14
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
resume: .long 0
fixa:   .long 0
fixv:   .long 0
logp:   .long 0
tmp:    .fill 16, 4, 0
log:    .fill 160, 4, 0
gdtr:   .word 0x5F
        .long 0x11F00
idtr:   .word 0x32 * 8 - 1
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

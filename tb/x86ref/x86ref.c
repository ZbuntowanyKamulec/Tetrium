// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
/* x86ref: lockstep reference model built from the 86Box interpreter.
 * See x86ref.h.  Machine-level dependencies are in stubs.c. */
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include "cpu.h"
#include "x86.h"
#include "x86_flags.h"
#include "x86seg_common.h"
#include "x86seg.h"
#include <86box/mem.h>
#include <86box/io.h>
#include <86box/nmi.h>
#include <86box/timer.h>
#include <86box/machine.h>
#include "386_common.h"
#include "x87_sf.h"
#include "x86ref.h"

/* shared with stubs.c */
ref_io_t ref_io;
int      ref_irq_pending = 0, ref_irq_vector = 0;
int      ref_fpu_on = 0;     /* i486DX model (ref_set_fpu) */
int      ref_irq13  = 0;     /* IRQ13 line as the model drives it (stubs.c picint_common) */
uint32_t ref_irq13_n = 0;    /* times it was raised (FERR# assertions) */

extern int fpu_type, fpu_softfloat, machine, cpu, cpu_use_dynarec;
extern uint32_t mem_size;
extern int cpu_debug_regs_486;

/* processor configuration (ref_config): reset EDX, CPUID, debug registers */
static uint32_t ref_sig = 0x420;
static int      ref_cpuid = 0;
static void
ref_apply_cfg(void)
{
    CPUID = ref_cpuid ? ref_sig : 0;
    EDX   = ref_sig;
}
void
ref_config(uint32_t sig, int has_cpuid, int debug_regs)
{
    ref_sig            = sig;
    ref_cpuid          = has_cpuid;
    cpu_debug_regs_486 = debug_regs;
    resetx86();
    ref_apply_cfg();
}

/* the BIOS alias at the top of the address space (FFFE0000-FFFFFFFF = E0000-FFFFF, read
   only), where the i486 starts after reset */
static mem_mapping_t rom_alias_mapping;
static uint8_t
rom_rb(uint32_t addr, void *priv)
{
    (void) priv;
    return ram[0xe0000 + (addr & 0x1ffff)];
}
static uint16_t
rom_rw(uint32_t addr, void *priv)
{
    return rom_rb(addr, priv) | (rom_rb(addr + 1, priv) << 8);
}
static uint32_t
rom_rl(uint32_t addr, void *priv)
{
    return rom_rw(addr, priv) | ((uint32_t) rom_rw(addr + 2, priv) << 16);
}

/* ------------------------------------------------------------ write log */
#define WLOG_MAX (1 << 20)
static ref_wr_t wlog[WLOG_MAX];
static uint8_t  wlog_old[WLOG_MAX];    /* the byte overwritten (undo of a step) */
static uint8_t  wlog_ad[WLOG_MAX];     /* a PDE / PTE accessed / dirty update */
static int      wlog_n;

static inline void
wr8x(uint32_t addr, uint8_t val, int ad)
{
    if (wlog_n < WLOG_MAX) {
        wlog[wlog_n].addr  = addr;
        wlog[wlog_n].val   = val;
        wlog_ad[wlog_n]    = ad;
        wlog_old[wlog_n++] = ram[addr];
    }
    ram[addr] = val;
}
static inline void
wr8(uint32_t addr, uint8_t val)
{
    wr8x(addr, val, 0);
}
/* RAM write handlers that never enter the write lookup cache, so every
   store of the interpreter comes through here */
static void
ref_wb(uint32_t addr, uint8_t val, void *priv)
{
    (void) priv;
    wr8(addr, val);
}
static void
ref_ww(uint32_t addr, uint16_t val, void *priv)
{
    (void) priv;
    wr8(addr, val & 0xff);
    wr8(addr + 1, val >> 8);
}
static void
ref_wl(uint32_t addr, uint32_t val, void *priv)
{
    (void) priv;
    for (int i = 0; i < 4; i++)
        wr8(addr + i, (val >> (8 * i)) & 0xff);
}

/* the model's accessed / dirty bit updates go to the write log too */
extern void (*mmu_ad_hook)(uint32_t addr, uint32_t val);
static void
ref_ad(uint32_t addr, uint32_t val)
{
    for (int i = 0; i < 4; i++)
        wr8x(addr + i, (val >> (8 * i)) & 0xff, 1);
}

const ref_wr_t *
ref_wlog(int *n)
{
    *n = wlog_n;
    return wlog;
}
void
ref_wlog_clear(void)
{
    wlog_n = 0;
}

/* ------------------------------------------------------------ init */
int
ref_init(uint32_t mem_kb, const ref_io_t *io)
{
    if (io)
        ref_io = *io;
    machine         = 0;
    mem_size        = mem_kb;
    fpu_type        = ref_fpu_on ? FPU_INTERNAL : FPU_NONE;
    fpu_softfloat   = ref_fpu_on;
    cpu_use_dynarec = 0;
    cpu             = 0;
    cpu_f           = cpu_get_family(ref_fpu_on ? "i486dx" : "i486sx");
    if (cpu_f == NULL)
        return -1;

    mem_init();
    cpu_set();
    mem_reset();
    /* A0000-FFFFF is plain RAM too (86Box leaves it to the machine's ROM / shadow setup) */
    mem_set_mem_state_both(0xa0000, 0x60000, MEM_READ_INTERNAL | MEM_WRITE_INTERNAL);
    mem_mapping_set_write_handler(&ram_low_mapping, ref_wb, ref_ww, ref_wl);
    mem_mapping_set_write_handler(&ram_mid_mapping, ref_wb, ref_ww, ref_wl);
    mem_mapping_set_write_handler(&ram_high_mapping, ref_wb, ref_ww, ref_wl);
    mmu_ad_hook = ref_ad;
    mem_mapping_add(&rom_alias_mapping, 0xfffe0000, 0x20000, rom_rb, rom_rw, rom_rl,
                    NULL, NULL, NULL, ram + 0xe0000, MEM_MAPPING_EXTERNAL, NULL);
    ref_reset();
    return 0;
}

void
ref_reset(void)
{
    resetx86();
    ref_apply_cfg();
    /* A20 enabled: the full address space */
    mem_a20_key = 2;
    mem_a20_alt = 0;
    mem_a20_recalc();
    flushmmucache();
    wlog_n          = 0;
    ref_irq_pending = 0;
    ref_irq13       = 0;
    ref_irq13_n     = 0;
}

void
ref_set_fpu(int on)
{
    ref_fpu_on = !!on;
}
int
ref_has_fpu(void)
{
    return ref_fpu_on;
}
void
ref_get_fpu(ref_fpu_t *f)
{
    memset(f, 0, sizeof *f);
    if (!ref_fpu_on)
        return;
    f->cwd = fpu_state.cwd;
    f->swd = (fpu_state.swd & ~0x3800) | ((fpu_state.tos & 7) << 11);
    f->tag = fpu_state.tag;
    /* the architectural pointers: cpu_state.fpu_* (fpu_state.fip etc. only stage an FLDENV image) */
    f->fop = cpu_state.fpu_op & 0x7ff;
    f->fip = cpu_state.fpu_pc;
    f->fdp = cpu_state.fpu_ea;
    f->fcs = cpu_state.fpu_CS;
    f->fds = cpu_state.fpu_DS;
    for (int i = 0; i < 8; i++) {
        f->st_sig[i] = fpu_state.st_space[i].signif;
        f->st_se[i]  = fpu_state.st_space[i].signExp;
    }
    f->tos   = fpu_state.tos & 7;
    f->ferr  = !!fpu_ferr;
    f->ignne = !!fpu_ignne;
    f->irq13 = !!ref_irq13;
    f->ferr_n = ref_irq13_n;
}
void
ref_set_fpu_st(int phys, uint16_t se, uint64_t sig)
{
    fpu_state.st_space[phys & 7].signExp = se;
    fpu_state.st_space[phys & 7].signif  = sig;
}
void
ref_put_fpu(const ref_fpu_t *f)
{
    uint16_t tag = 0;
    fpu_state.cwd = f->cwd;
    fpu_state.tos = f->tos & 7;
    fpu_state.swd = (f->swd & ~0x3800) | ((f->tos & 7) << 11);
    for (int i = 0; i < 8; i++) {
        uint16_t e = f->st_se[i] & 0x7fff, t;
        fpu_state.st_space[i].signExp = f->st_se[i];
        fpu_state.st_space[i].signif  = f->st_sig[i];
        if (((f->tag >> (2 * i)) & 3) == 3)
            t = 3;
        else if (!e && !f->st_sig[i])
            t = 1;                                   /* zero */
        else if (e && e != 0x7fff && (f->st_sig[i] >> 63))
            t = 0;                                   /* valid */
        else
            t = 2;                                   /* special */
        tag |= t << (2 * i);
    }
    fpu_state.tag = tag;
    fpu_state.foo = f->fop; fpu_state.fip = f->fip; fpu_state.fdp = f->fdp;
    fpu_state.fcs = f->fcs; fpu_state.fds = f->fds;
    cpu_state.fpu_op = f->fop; cpu_state.fpu_pc = f->fip; cpu_state.fpu_ea = f->fdp;
    cpu_state.fpu_CS = f->fcs; cpu_state.fpu_DS = f->fds;
    cpu_state.fpu_cs = cpu_state.fpu_ds = 0;
}
void
ref_set_fpu_sw(uint16_t mask, uint16_t val)
{
    mask &= ~0x3800;
    fpu_state.swd = (fpu_state.swd & ~mask) | (val & mask);
}

void
ref_set_a20(int on)
{
    mem_a20_key = on ? 2 : 0;
    mem_a20_alt = 0;
    mem_a20_recalc();
    flushmmucache();
}

uint8_t *
ref_ram(void)
{
    return ram;
}
uint32_t
ref_ram_size(void)
{
    return mem_size * 1024u;
}

/* ------------------------------------------------------------ state */
static x86seg *const segp[REF_NSEG] = {
    &cpu_state.seg_es, &cpu_state.seg_cs, &cpu_state.seg_ss,
    &cpu_state.seg_ds, &cpu_state.seg_fs, &cpu_state.seg_gs
};
static void
seg_get(ref_seg_t *d, const x86seg *s)
{
    d->sel   = s->seg;
    d->base  = s->base;
    d->limit = s->limit;
    d->attr  = (uint16_t) (s->access | ((s->ar_high & 0xf0) << 4));
}

void
ref_get_dr(uint32_t d[8])
{
    for (int i = 0; i < 8; i++)
        d[i] = dr[i];
}

void
ref_get(ref_state_t *s)
{
    flags_rebuild();
    for (int i = 0; i < 8; i++)
        s->gpr[i] = cpu_state.regs[i].l;
    s->eip    = cpu_state.pc;
    s->eflags = cpu_state.flags | ((uint32_t) cpu_state.eflags << 16);
    for (int i = 0; i < REF_NSEG; i++)
        seg_get(&s->seg[i], segp[i]);
    seg_get(&s->ldtr, &ldt);
    seg_get(&s->tr, &tr);
    s->gdt_base  = gdt.base;
    s->gdt_limit = gdt.limit;
    s->idt_base  = idt.base;
    s->idt_limit = idt.limit;
    s->creg0     = cr0;
    s->creg2     = cr2;
    s->creg3     = cr3;
}

void
ref_set(const ref_state_t *s, int real)
{
    for (int i = 0; i < 8; i++)
        cpu_state.regs[i].l = s->gpr[i];
    cpu_state.flags  = (uint16_t) (s->eflags | 2);
    cpu_state.eflags = (uint16_t) (s->eflags >> 16);
    flags_extract();
    if (real) {
        /* real-mode segment loads (CR0.PE must be clear) */
        loadcs(s->seg[REF_CS].sel);
        for (int i = 0; i < REF_NSEG; i++)
            if (i != REF_CS)
                loadseg(s->seg[i].sel, segp[i]);
    } else {
        for (int i = 0; i < REF_NSEG; i++) {
            x86seg *d  = segp[i];
            d->seg     = s->seg[i].sel;
            d->base    = s->seg[i].base;
            d->limit   = s->seg[i].limit;
            d->access  = (uint8_t) s->seg[i].attr;
            d->ar_high = (uint8_t) ((s->seg[i].attr >> 4) & 0xf0);
            d->limit_low  = 0;
            d->limit_high = s->seg[i].limit;
            d->checked    = 1;
        }
    }
    cpu_state.pc = s->eip;
    flushmmucache();
}

void
ref_set_csbase(uint32_t base)
{
    cpu_state.seg_cs.base = base;
    flushmmucache();
}

void
ref_set_sys(uint32_t cr0v, uint32_t cr2v, uint32_t cr3v, uint32_t gdtb, uint32_t gdtl, uint32_t idtb, uint32_t idtl)
{
    cr0       = cr0v;
    cr2       = cr2v;
    cr3       = cr3v;
    gdt.base  = gdtb;
    gdt.limit = gdtl;
    idt.base  = idtb;
    idt.limit = idtl;
    flushmmucache();
}

void
ref_set_flags(uint32_t mask, uint32_t val)
{
    uint32_t f;
    flags_rebuild();
    f                = cpu_state.flags | ((uint32_t) cpu_state.eflags << 16);
    f                = (f & ~mask) | (val & mask);
    cpu_state.flags  = (uint16_t) f;
    cpu_state.eflags = (uint16_t) (f >> 16);
    flags_extract();
}

/* ------------------------------------------------------------ execution */
/* one pass of the interpreter loop: the debugger hook in stubs.c makes
   exec386() return after every instruction */
static void
run_one(void)
{
    cycles       = 0;
    timer_target = tsc + 0x40000000ull;
    exec386(1000000);
}

uint64_t
ref_cycles(void)
{
    return tsc;
}

/* physical address of an instruction byte (the prefix / opcode scans below): with
   paging through the model's page tables (no faults, no A/D updates) */
static uint32_t
lin2phys(uint32_t lin)
{
    uint64_t p;
    if (!(cr0 >> 31))
        return lin;
    p = mmutranslate_noabrt(lin, 0);
    return (p == 0xffffffffffffffffULL) ? lin : (uint32_t) p;
}

/* ---- page-end look-ahead (see X86REF_CLIPPED in 386_common.h) */
int x86ref_clip_on = 0;
int x86ref_rep_whole = 1;    /* (x86_ops_rep.h: no yield of a REP string instruction by cycles) */
static uint32_t clip_ins = 0xFFFFFFFFu, clip_pe = 0;
static uint32_t clip_for(uint32_t lin);
/* a code read at linear a: beyond the end of the page of the instruction now running, which
   ends before it */
int
x86ref_clipped(uint32_t a)
{
    uint32_t ins = cs + cpu_state.oldpc;
    if (ins != clip_ins) {
        clip_ins = ins;
        clip_pe  = clip_for(ins);
    }
    return clip_pe && (a >= clip_pe);
}

/* length of the instruction in b[0..n-1] (d32: 32-bit code segment), -1 if it needs a
   byte beyond n; an undefined 0F opcode ends at its opcode byte (#UD from those bytes) */
static int
insn_len(const uint8_t *b, int n, int d32)
{
    int i = 0, os = d32, as = d32, op, m, mod, rm, imm = 0, mr = 0;
#define NEED(k) do { if ((k) >= n) return -1; } while (0)
    for (;; i++) {
        NEED(i);
        op = b[i];
        if (op == 0x66) os ^= 1;
        else if (op == 0x67) as ^= 1;
        else if (op == 0xF0 || op == 0xF2 || op == 0xF3 || op == 0x26 || op == 0x2E || op == 0x36 || op == 0x3E ||
                 op == 0x64 || op == 0x65) ;
        else break;
        if (i >= 14) return -1;
    }
    i++;
    const int z = os ? 4 : 2;
    if (op == 0x0F) {
        NEED(i);
        op = b[i++];
        if (op <= 0x03 || (op >= 0x10 && op <= 0x13) || (op >= 0x20 && op <= 0x23) || op == 0x24 || op == 0x26 || (op >= 0x90 && op <= 0x9F) ||
            op == 0xA3 || op == 0xA5 || op == 0xAB || op == 0xAD || op == 0xAF || (op >= 0xB0 && op <= 0xB7) ||
            (op >= 0xBB && op <= 0xC1)) mr = 1;
        else if (op == 0xA4 || op == 0xAC || op == 0xBA) { mr = 1; imm = 1; }
        else if (op >= 0x80 && op <= 0x8F) imm = z;
        else if (op == 0x06 || op == 0x08 || op == 0x09 || (op >= 0xA0 && op <= 0xA2) || (op >= 0xA8 && op <= 0xAA) ||
                 (op >= 0xC8 && op <= 0xCF)) ;
        else return i;
    } else if (op < 0x40) {
        if ((op & 7) < 4) mr = 1;
        else if ((op & 7) == 4) imm = 1;
        else if ((op & 7) == 5) imm = z;
    } else if (op < 0x62) ;
    else if (op == 0x62 || op == 0x63 || (op >= 0x84 && op <= 0x8F) || op == 0xC4 || op == 0xC5 ||
             (op >= 0xD0 && op <= 0xD3) || (op >= 0xD8 && op <= 0xDF) || op == 0xFE || op == 0xFF) mr = 1;
    else if (op == 0x68 || op == 0xA9 || (op >= 0xB8 && op <= 0xBF) || op == 0xE8 || op == 0xE9) imm = z;
    else if (op == 0x69 || op == 0x81 || op == 0xC7) { mr = 1; imm = z; }
    else if (op == 0x6A || (op >= 0x70 && op <= 0x7F) || op == 0xA8 || (op >= 0xB0 && op <= 0xB7) || op == 0xCD ||
             op == 0xD4 || op == 0xD5 || (op >= 0xE0 && op <= 0xE7) || op == 0xEB) imm = 1;
    else if (op == 0x6B || op == 0x80 || op == 0x82 || op == 0x83 || op == 0xC0 || op == 0xC1 || op == 0xC6) { mr = 1; imm = 1; }
    else if (op == 0x9A || op == 0xEA) imm = z + 2;
    else if (op >= 0xA0 && op <= 0xA3) imm = as ? 4 : 2;
    else if (op == 0xC2 || op == 0xCA) imm = 2;
    else if (op == 0xC8) imm = 3;
    else if (op == 0xF6 || op == 0xF7) mr = 2;
    if (mr) {
        NEED(i);
        m = b[i++];
        mod = m >> 6; rm = m & 7;
        if (mr == 2 && ((m >> 3) & 7) < 2) imm = (op == 0xF6) ? 1 : z;
        if (mod != 3) {
            if (as) {
                if (rm == 4) { NEED(i); if (mod == 0 && (b[i] & 7) == 5) i += 4; i++; }
                else if (mod == 0 && rm == 5) i += 4;
                i += (mod == 1) ? 1 : (mod == 2) ? 4 : 0;
            } else {
                if (mod == 0 && rm == 6) i += 2;
                i += (mod == 1) ? 1 : (mod == 2) ? 2 : 0;
            }
        }
    }
    i += imm;
    NEED(i - 1);
    return i;
#undef NEED
}

/* the instruction at linear address lin ends in its page: clip the code fetch there */
static uint32_t
clip_for(uint32_t lin)
{
    uint8_t  b[16];
    uint32_t pe = (lin | 0xFFF) + 1;
    int      n  = (int) (pe - lin);
    if (!(cr0 >> 31) || n >= 15)
        return 0;
    for (int k = 0; k < n; k++)
        b[k] = ram[lin2phys(lin + k) & rammask & (mem_size * 1024u - 1)];
    return (insn_len(b, n, !!use32) > 0) ? pe : 0;
}

/* an instruction that continues into the next page: a 486 fetches all of it before it runs,
   so the next page is translated first (its accessed bit set, or its #PF taken before any
   fault of the instruction itself: 86Box fetches immediates late, after the operand checks) */
static int
fetch_cross(uint32_t lin)
{
    uint8_t  b[16];
    uint32_t pe = (lin | 0xFFF) + 1;
    int      n  = (int) (pe - lin);
    if (!(cr0 >> 31) || n >= 15)
        return 0;
    for (int k = 0; k < 16; k++)
        b[k] = ram[lin2phys(lin + k) & rammask & (mem_size * 1024u - 1)];
    if (insn_len(b, n, !!use32) > 0 || insn_len(b, 16, !!use32) <= n)
        return 0;
    /* (its own page first: its accessed bit, or its #PF as 86Box would take it) */
    (void) mmutranslatereal(lin, 0);
    if (cpu_state.abrt)
        return 1;
    (void) mmutranslatereal(pe, 0);
    /* (not accessible: the #PF of the fetch, before the instruction runs) */
    return !!cpu_state.abrt;
}

/* is the instruction at CS:pc a string instruction with a REP prefix? (on any other
   one the prefix is ignored: e.g. F2 75 FD, a JNZ to itself, is no REP to run out) */
static int
has_rep(uint32_t lin)
{
    int rp = 0;
    for (int i = 0; i < 14; i++) {
        uint8_t b = ram[(lin + i) & rammask & (mem_size * 1024u - 1)];
        switch (b) {
            case 0xf2:
            case 0xf3:
                rp = 1;
                break;
            case 0x26:
            case 0x2e:
            case 0x36:
            case 0x3e:
            case 0x64:
            case 0x65:
            case 0x66:
            case 0x67:
            case 0xf0:
                break;
            default:
                return rp && (((b >= 0x6c) && (b <= 0x6f)) || ((b >= 0xa4) && (b <= 0xa7)) || ((b >= 0xaa) && (b <= 0xaf)));
        }
    }
    return 0;
}

/* ---- control transfers beyond the code segment limit
   86Box loads such an EIP and faults at the target's fetch.  A 486 raises #GP(0)
   at the transferring instruction, before any of its effects ("IF tempEIP is not
   within code segment limit THEN #GP(0)", SDM Vol. 2 JMP / CALL / RET / Jcc / IRET):
   ref_step() undoes such a step and delivers the #GP at the instruction.  INT n and
   exceptions are checked in pmodeint() (x86seg.c, tb/x86ref/86box-486.patch). */
static int
is_xfer(uint32_t lin)
{
    uint32_t msk = rammask & (mem_size * 1024u - 1);
    for (int i = 0; i < 14; i++) {
        uint8_t b = ram[(lin + i) & msk], m;
        switch (b) {
            case 0x26: case 0x2e: case 0x36: case 0x3e: case 0x64: case 0x65:
            case 0x66: case 0x67: case 0xf0: case 0xf2: case 0xf3:
                continue;
            case 0x0f:
                b = ram[(lin + i + 1) & msk];
                return (b >= 0x80) && (b <= 0x8f);
            case 0xff:
                m = (ram[(lin + i + 1) & msk] >> 3) & 7;
                return (m >= 2) && (m <= 5);
            default:
                return ((b >= 0x70) && (b <= 0x7f)) || ((b >= 0xe0) && (b <= 0xe3)) || (b == 0xe8) ||
                       (b == 0xe9) || (b == 0xea) || (b == 0xeb) || (b == 0x9a) || (b == 0xc2) ||
                       (b == 0xc3) || (b == 0xca) || (b == 0xcb) || (b == 0xcf);
        }
    }
    return 0;
}
/* a conditional transfer (Jcc, LOOPcc, JCXZ) not taken: EIP is the next instruction's, which
   is not checked against the limit here (the 486 faults at that fetch: SDM Jcc "IF condition
   THEN ... IF tempEIP is not within code segment limit"); (a taken one with displacement 0
   and a 32-bit operand size cannot be told apart: taken as not taken) */
static int
cond_fallthru(uint32_t lin, uint32_t pc0, uint32_t pc)
{
    uint32_t msk = rammask & (mem_size * 1024u - 1);
    uint8_t  b[16];
    int      i, len;
    for (i = 0; i < 14; i++) {
        uint8_t c = ram[(lin + i) & msk];
        if (c == 0x26 || c == 0x2e || c == 0x36 || c == 0x3e || c == 0x64 || c == 0x65 ||
            c == 0x66 || c == 0x67 || c == 0xf0 || c == 0xf2 || c == 0xf3)
            continue;
        if (!(((c >= 0x70) && (c <= 0x7f)) || ((c >= 0xe0) && (c <= 0xe3)) ||
              ((c == 0x0f) && (ram[(lin + i + 1) & msk] >= 0x80) && (ram[(lin + i + 1) & msk] <= 0x8f))))
            return 0;
        break;
    }
    for (i = 0; i < 16; i++)
        b[i] = ram[lin2phys(cs + pc0 + i) & msk];
    len = insn_len(b, 16, !!use32);
    return (len > 0) && (pc == pc0 + (uint32_t) len);
}
static struct {
    cpu_state_t st;
    uint32_t    use32;
    int         stack32, oldcpl, optype;
    uint16_t    oldcs, cur_status;
    uint32_t    dr6;
    fpu_state_t fpu;          /* (x87: an instruction undone here changed no FPU state) */
    int         ferr, ignne, irq13;
    uint32_t    irq13_n;
} snap;
int x86ref_xfer_on;      /* (386_dynarec.c: no trap after a transfer beyond the CS limit) */
static uint32_t xf_ph, xf_pc0;    /* (the transfer being run: a step's first instruction, or the one after MOV / POP SS) */
static uint16_t xf_cs;
static int cond_fallthru(uint32_t lin, uint32_t pc0, uint32_t pc);
/* the transfer being run leaves EIP beyond the CS limit and was taken: #GP(0) at it, no trap
   after it (a not-taken Jcc / LOOP completes: its TF trap comes first, then the fetch #GP) */
int
x86ref_xfer_faults(void)
{
    return x86ref_xfer_on && (cpu_state.pc > cpu_state.seg_cs.limit_high) &&
           !((CS == xf_cs) && cond_fallthru(xf_ph, xf_pc0, cpu_state.pc));
}
static int pc_user = -1;   /* (CPL 3 at the last fetch-page check, ref_step) */
/* a far CALL (9A, FF /3): the 486 pushes the old CS and EIP before the branch fault of a
   target beyond the CS limit is resolved (SDM Vol. 3 22.31.3): the pushes stay in memory */
static int
is_fcall(uint32_t lin)
{
    uint32_t msk = rammask & (mem_size * 1024u - 1);
    for (int i = 0; i < 14; i++) {
        uint8_t b = ram[(lin + i) & msk];
        switch (b) {
            case 0x26: case 0x2e: case 0x36: case 0x3e: case 0x64: case 0x65:
            case 0x66: case 0x67: case 0xf0: case 0xf2: case 0xf3:
                continue;
            case 0x9a:
                return 1;
            case 0xff:
                return ((ram[(lin + i + 1) & msk] >> 3) & 7) == 3;
            default:
                return 0;
        }
    }
    return 0;
}
static void
snap_take(void)
{
    flags_rebuild();
    snap.st         = cpu_state;
    snap.dr6        = dr[6];
    snap.use32      = use32;
    snap.stack32    = stack32;
    snap.oldcpl     = oldcpl;
    snap.optype     = optype;
    snap.oldcs      = oldcs;
    snap.cur_status = cpu_cur_status;
    snap.fpu        = fpu_state;
    snap.ferr       = fpu_ferr;
    snap.ignne      = fpu_ignne;
    snap.irq13      = ref_irq13;
    snap.irq13_n    = ref_irq13_n;
}
/* undo the step (registers and the memory written since log entry w0), then
   deliver #GP(0) at the instruction as exec386 does for a faulting one */
static void
xfer_fault(int w0, int keep)
{
    int a, n = w0;
    /* (the accessed / dirty bits stay: the 486 translated the push of a CALL before
       the transfer's #GP, see the core's st_tr; a far CALL's pushes stay too: keep) */
    for (int i = wlog_n - 1; i >= w0; i--)
        if (!wlog_ad[i] && !keep)
            ram[wlog[i].addr] = wlog_old[i];
    for (int i = w0; i < wlog_n; i++)
        if (wlog_ad[i] || keep) {
            wlog[n] = wlog[i]; wlog_old[n] = wlog_old[i]; wlog_ad[n++] = wlog_ad[i];
        }
    wlog_n         = n;
    cpu_state      = snap.st;
    dr[6]          = snap.dr6;      /* (a faulting instruction sets no B bit, takes no trap) */
    trap           = 0;
    dr6_b_pend     = 0;
    use32          = snap.use32;
    stack32        = snap.stack32;
    oldcpl         = snap.oldcpl;
    optype         = snap.optype;
    oldcs          = CS;
    cpu_cur_status = snap.cur_status;
    fpu_state      = snap.fpu;
    fpu_ferr       = snap.ferr;
    fpu_ignne      = snap.ignne;
    ref_irq13      = snap.irq13;
    ref_irq13_n    = snap.irq13_n;
    flushmmucache();
    cpu_state.oldpc = cpu_state.pc;
    x86gpf(NULL, 0);
    a              = cpu_state.abrt & ABRT_MASK;
    cpu_state.abrt = 0;
    x86_doabrt(a);
    if (cpu_state.abrt) {
        int second     = cpu_state.abrt & ABRT_MASK;
        cpu_state.abrt = 0;
        cpu_state.pc   = cpu_state.oldpc;
        x86_fault_in_delivery(a, second);
        if (cpu_state.abrt) {
            cpu_state.abrt = 0;
            softresetx86();
            ref_apply_cfg();
        }
    }
}

/* the instruction's last byte lies beyond the CS limit: a 486 raises #GP(0) before it runs
   (86Box checks the limit on control transfers only) */
static int
cs_past_limit(uint32_t pc0)
{
    uint32_t lim = cpu_state.seg_cs.limit_high;
    uint8_t  b[16];
    int      len;
    if (pc0 > lim)
        return 1;
    if (lim - pc0 >= 15)
        return 0;
    for (int k = 0; k < 16; k++)
        b[k] = ram[lin2phys(cs + pc0 + k) & rammask & (mem_size * 1024u - 1)];
    len = insn_len(b, 16, !!use32);
    if (!((len > 0) && (pc0 + (uint32_t) len - 1 > lim)))
        return 0;
    /* the bytes up to the limit are fetched first: their #PF comes before the #GP (the 486
       and Bochs check the limit when the fetch passes it); 86Box then runs into that #PF */
    if (cr0 >> 31) {
        for (uint32_t o = pc0; o <= lim; o++)
            if (mmutranslate_noabrt(cs + o, 0) == 0xffffffffffffffffULL)
                return 0;
        /* (that fetch translates their pages: the accessed bits, as the 486's walk) */
        for (uint32_t o = pc0; o <= lim; o++)
            if ((o == pc0) || !((cs + o) & 0xfff))
                (void) mmutranslatereal(cs + o, 0);
    }
    return 1;
}

/* the instruction after MOV / POP SS (86Box runs it inside their handler): the same limit
   check as at a step's first instruction (the 486 fetches it as any other) */
static int      ss_x;       /* (that instruction is a transfer: checked as a step's first, ref_step) */
static int      ss_w0;
static uint32_t ss_ph, ss_pc0;
static int
ss_next_bad(void)
{
    if (cs_past_limit(cpu_state.pc))
        return 1;
    /* (a transfer beyond the limit: #GP(0) at it, with the state after MOV / POP SS) */
    ss_ph = lin2phys(cs + cpu_state.pc);
    if (is_xfer(ss_ph)) {
        snap_take();
        ss_x           = 1;
        ss_w0          = wlog_n;
        ss_pc0         = cpu_state.pc;
        x86ref_xfer_on = 1;
        xf_ph = ss_ph; xf_pc0 = ss_pc0; xf_cs = CS;
    }
    return 0;
}
int (*x86ref_ss_next_bad)(void) = ss_next_bad;

/* shutdown held (the testbench's NMI runs): a step that ends in 86Box's reset (a triple
   fault) restores the state from before the instruction instead (RF set), as the core waits
   in shutdown with it (the stores of the delivery attempts stay); an NMI then leaves it */
static int hold_shut = 0;
static struct {
    cpu_state_t st;
    uint32_t    cr2, cr3, cr4, dr[8], use32;
    x86seg      gdt, ldt, idt, tr;
    int         stack32, oldcpl, nmi_enable;
    uint16_t    cur_status;
    fpu_state_t fpu;
    int         ferr, ignne, irq13;
    uint32_t    irq13_n;
} hs;
void
ref_hold_shutdown(int on)
{
    hold_shut = on;
}
static void
hs_take(void)
{
    flags_rebuild();
    hs.st = cpu_state;
    hs.cr2 = cr2; hs.cr3 = cr3; hs.cr4 = cr4;
    memcpy(hs.dr, dr, sizeof hs.dr);
    hs.use32 = use32; hs.stack32 = stack32; hs.oldcpl = oldcpl; hs.nmi_enable = nmi_enable;
    hs.gdt = gdt; hs.ldt = ldt; hs.idt = idt; hs.tr = tr;
    hs.cur_status = cpu_cur_status;
    hs.fpu = fpu_state; hs.ferr = fpu_ferr; hs.ignne = fpu_ignne; hs.irq13 = ref_irq13; hs.irq13_n = ref_irq13_n;
}
static void
hs_restore(void)
{
    cpu_state = hs.st;
    cr2 = hs.cr2; cr3 = hs.cr3; cr4 = hs.cr4;
    memcpy(dr, hs.dr, sizeof hs.dr);
    use32 = hs.use32; stack32 = hs.stack32; oldcpl = hs.oldcpl; nmi_enable = hs.nmi_enable;
    gdt = hs.gdt; ldt = hs.ldt; idt = hs.idt; tr = hs.tr;
    cpu_cur_status = hs.cur_status;
    fpu_state = hs.fpu; fpu_ferr = hs.ferr; fpu_ignne = hs.ignne; ref_irq13 = hs.irq13; ref_irq13_n = hs.irq13_n;
    cpu_halted = 0;
    /* (RF set, as the fault deliveries left it: the saved EIP points at the instruction, as
       in a fault's frame; what a 486 holds in shutdown is not documented) */
    cpu_state.eflags |= RF_FLAG;
    flags_extract();
    flushmmucache();
}

int
ref_step(void)
{
    int      r    = 0;
    uint32_t pc0  = cpu_state.pc;
    uint16_t cs0  = CS;
    int      trp  = !!(cpu_state.flags & T_FLAG);
    /* (the scans read the instruction through the page tables, lin2phys) */
    uint32_t ph0  = lin2phys(cs + pc0);
    int      rep  = has_rep(ph0);
    int      hlt0 = (ram[ph0 & rammask & (mem_size * 1024u - 1)] == 0xf4);

    int      xfer = is_xfer(ph0);
    int      w0   = wlog_n;

    x86_was_reset = 0;
    ss_x          = 0;
    /* a privilege change to or from CPL 3 (IRET, an interrupt, a task switch): the 486
       checks every access's U/S bit against the new CPL; 86Box keeps the pages it has cached
       across the change (getpccache() runs only when the fetch page changes, and a hit in
       readlookup2 / writelookup2 skips the U/S check), so they are all dropped */
    if ((CPL == 3) != pc_user) {
        pc_user = (CPL == 3);
        flushmmucache();
    }
    if (hold_shut)
        hs_take();
    if (cs_past_limit(pc0)) {
        snap_take();
        xfer_fault(w0, 0);          /* (nothing to undo: #GP(0) at the instruction) */
        rep = 0;
    } else {
        if (xfer)
            snap_take();
        clip_ins       = 0xFFFFFFFFu;
        x86ref_clip_on = 1;
        if (!clip_for(cs + pc0) && fetch_cross(cs + pc0)) {
            int a, second;
            oldcs           = CS;
            cpu_state.oldpc = cpu_state.pc;
            a               = cpu_state.abrt & ABRT_MASK;
            cpu_state.abrt  = 0;
            x86_doabrt(a);
            if (cpu_state.abrt) {
                second         = cpu_state.abrt & ABRT_MASK;
                cpu_state.abrt = 0;
                cpu_state.pc   = cpu_state.oldpc;
                x86_fault_in_delivery(a, second);
                if (cpu_state.abrt) {
                    cpu_state.abrt = 0;
                    softresetx86();
                    ref_apply_cfg();
                }
            }
            rep = 0;
        } else {
            x86ref_xfer_on = xfer;
            xf_ph = ph0; xf_pc0 = pc0; xf_cs = cs0;
            run_one();
            x86ref_xfer_on = 0;
            /* a fault in a delivery exec386 makes after the block (#MF: x86_int(16) for new_ne, a
               #DB trap) is left pending for the next call: delivered here, in this step, as the
               DUT does (a second one is #DF, a third resets) */
            if (cpu_state.abrt && !x86_was_reset) {
                int a, second;
                oldcs           = CS;
                cpu_state.oldpc = cpu_state.pc;
                a               = cpu_state.abrt & ABRT_MASK;
                cpu_state.abrt  = 0;
                x86_doabrt(a);
                if (cpu_state.abrt) {
                    second         = cpu_state.abrt & ABRT_MASK;
                    cpu_state.abrt = 0;
                    cpu_state.pc   = cpu_state.oldpc;
                    x86_fault_in_delivery(a, second);
                    if (cpu_state.abrt) {
                        cpu_state.abrt = 0;
                        softresetx86();
                        ref_apply_cfg();
                    }
                }
                trp = 1;
            }
        }
        /* (a delivered fault leaves EIP at its handler, inside the limit) */
        if (xfer && !x86_was_reset && (cpu_state.pc > cpu_state.seg_cs.limit_high) &&
            !((CS == cs0) && cond_fallthru(ph0, pc0, cpu_state.pc)))
            xfer_fault(w0, is_fcall(ph0));
        else if (ss_x && !x86_was_reset && (cpu_state.pc > cpu_state.seg_cs.limit_high) &&
                 !((CS == cs0) && cond_fallthru(ss_ph, ss_pc0, cpu_state.pc)))
            xfer_fault(ss_w0, is_fcall(ss_ph));
        ss_x = 0;
    }
    if (rep && !trp) {
        /* a REP string instruction yields with pc at its start while the
           count is non-zero: run it to completion */
        int guard = 1 << 24;
        while (cpu_state.pc == pc0 && CS == cs0 && !x86_was_reset && --guard)
            run_one();
    }
    x86ref_clip_on = 0;
    if (x86_was_reset)
        r |= REF_STEP_RESET;
    if (x86_was_reset && hold_shut)
        hs_restore();
    if (hlt0 && cpu_state.pc == pc0 && CS == cs0)
        r |= REF_STEP_HALT;
    if (trp)
        r |= REF_STEP_FAULT;
    return r;
}

/* an NMI (nmi) or the testbench's INTR (vector 8) taken where the DUT shut down (the
   delivery failed): delivered here, as ref_step does an instruction (REF_STEP_RESET when it
   ends in a triple fault; with the shutdown held, the state from before it stays) */
int
ref_deliver_step(int nmi)
{
    int r = 0;
    if (hold_shut)
        hs_take();
    x86_was_reset = 0;
    if (nmi)
        ref_nmi();
    else
        ref_interrupt(8);
    /* a fault in the delivery (as run_one: delivered, a second one is #DF, a third resets) */
    if (cpu_state.abrt) {
        int a          = cpu_state.abrt & ABRT_MASK;
        cpu_state.abrt = 0;
        x86_doabrt(a);
        if (cpu_state.abrt) {
            int second     = cpu_state.abrt & ABRT_MASK;
            cpu_state.abrt = 0;
            cpu_state.pc   = cpu_state.oldpc;
            x86_fault_in_delivery(a, second);
            if (cpu_state.abrt) {
                cpu_state.abrt = 0;
                softresetx86();
                ref_apply_cfg();
            }
        }
    }
    if (x86_was_reset)
        r |= REF_STEP_RESET;
    if (x86_was_reset && hold_shut)
        hs_restore();
    return r;
}

int
ref_step_rep_partial(uint32_t remaining)
{
    uint32_t pc0   = cpu_state.pc;
    uint32_t lin   = cs + pc0;
    uint32_t msk   = mem_size * 1024u - 1;
    int      a32   = !!use32;
    uint32_t cnt, done;

    lin = lin2phys(lin);
    if (!has_rep(lin))
        return 0;
    for (int i = 0; i < 14; i++) {      /* address-size prefix among the prefixes */
        uint8_t b = ram[(lin + i) & rammask & msk];
        if (b == 0x67)
            a32 = !a32;
        else if (!(b == 0xf2 || b == 0xf3 || b == 0x26 || b == 0x2e || b == 0x36 || b == 0x3e ||
                   b == 0x64 || b == 0x65 || b == 0x66 || b == 0xf0))
            break;
    }
    cnt = a32 ? ECX : CX;
    if (!a32)
        remaining &= 0xFFFF;            /* (the testbench passes all of ECX) */
    if (remaining >= cnt)
        return 1;                       /* nothing done yet */
    done = cnt - remaining;
    if (a32)
        ECX = done;
    else
        CX = (uint16_t) done;
    ref_step();                         /* runs 'done' iterations, EIP moves past */
    if (a32)
        ECX = remaining;
    else
        CX = (uint16_t) remaining;
    cpu_state.pc = pc0;
    cpu_rep_cont_lin = cs + pc0;
    return 1;
}

/* external interrupt at an instruction boundary: the delivery part of
   exec386_common() */
void
ref_interrupt(int vector)
{
    uint32_t addr;

    /* an external interrupt wakes a HLT: the frame holds the address past it (as exec386) */
    if (cpu_halted)
        cpu_state.pc++;
    cpu_halted = 0;
    flags_rebuild();
    oldcs           = CS;
    cpu_state.oldpc = cpu_state.pc;
    cpu_rep_rf();
    if (msw & 1)
        pmodeint(vector, 0);
    else if ((vector << 2UL) + 3UL > idt.limit) {
        x86_int(0x08);
    } else {
        if (stack32) {
            writememw(ss, ESP - 2, cpu_state.flags);
            writememw(ss, ESP - 4, CS);
            writememw(ss, ESP - 6, cpu_state.pc);
            ESP -= 6;
        } else {
            writememw(ss, (SP - 2) & 0xFFFF, cpu_state.flags);
            writememw(ss, (SP - 4) & 0xFFFF, CS);
            writememw(ss, (SP - 6) & 0xFFFF, cpu_state.pc);
            SP -= 6;
        }
        addr = (vector << 2) + idt.base;
        cpu_state.flags &= ~I_FLAG;
        cpu_state.flags &= ~T_FLAG;
        cpu_state.pc = readmemw(0, addr);
        loadcs(readmemw(0, addr + 2));
    }
    if (cpu_state.abrt) {
        int a          = cpu_state.abrt & ABRT_MASK;
        cpu_state.abrt = 0;
        x86_doabrt(a);
    }
    cpu_debug_trap_after_delivery();
}

int
ref_nmi(void)
{
    /* as exec386's NMI: out of a HLT past it, NMI blocked up to the next IRET; delivered
       as an external interrupt (exec386 uses x86_int, the fault path: RF would be pushed) */
    int ok = nmi_enable;
    if (cpu_halted)
        cpu_state.pc++;
    cpu_halted = 0;
    ref_interrupt(2);
    nmi_enable = 0;
    return ok;
}

/* linear -> physical without side effects (instruction bytes for the testbench) */
extern uint64_t mmutranslate_noabrt(uint32_t addr, int rw);
uint32_t
ref_phys(uint32_t lin)
{
    /* (with the A20 mask, as the model's accesses: rammask) */
    if (!(cr0 >> 31))
        return lin & rammask;
    uint64_t a = mmutranslate_noabrt(lin, 0);
    return ((a > 0xffffffffULL) ? lin : (uint32_t) a) & rammask;
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 ZbuntowanyKamulec
/* x87vec: x87 unit test vectors from the 86Box i486DX model (softfloat x87).
 *
 * Each vector is one x87 instruction run on a random FPU state (real mode, CR0.NE=1, memory
 * operand at 0000:1000).  Output, one line per vector (hex):
 *   insn cw sw empty r0 .. r7 mem | cw' sw' empty' r0' .. r7' mem'
 * empty = bit i set: physical register Ri is empty; rN = signExp:significand (physical
 * register N; ST(i) = R[(TOP + i) & 7], TOP in sw[13:11]); mem = the 10 bytes at 1000h (FSTSW AX:
 * mem' holds AX in its first two bytes).
 *
 * Block F (-g 7): mem is the 14 / 28 / 94 / 108-byte image for FSTENV / FLDENV / FSAVE / FRSTOR (insn
 * with a 66h prefix: the 32-bit layouts).
 *
 * usage: x87vec [-s seed] [-n count] [-o] [-g group] [-f name]   (group 1: phase 1 (default), 2: block A
 * (moves, compares, constants), 3: block B (control), 4: block C (integers), 5: block D (FDIV, FSQRT), 6: block E (FRNDINT, FSCALE, FXTRACT, FPREM), 7: block F (FBLD, FBSTP,
 * FNSTENV, FLDENV, FNSAVE, FRSTOR), 8: transcendentals (F2XM1, FYL2X, FYL2XP1, FPTAN, FPATAN, FSIN, FCOS,
 * FSINCOS); -f: only the instructions whose name starts with it)
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "x86ref.h"

static uint64_t rs = 1;
static int ordinary = 0;   /* -o: normal operands, all exceptions masked, no empty registers */
static int ibound = 0;     /* -b: FIST(P) ST(0) near the integer range limits (+-2^(n-1), +-2^n, fractions) */
static uint64_t
rnd(void)
{
    rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17;
    return rs;
}
static int rn(int n) { return (int) (rnd() % (uint64_t) n); }

/* ---- instructions: bytes (memory forms: modrm reg field, mod 00 rm 110 disp16 1000h) */
typedef struct { const char *name; uint8_t op, modrm; int mem, p66; } insn_t;
#define M(n, o, r) { n, o, (uint8_t) ((r) << 3 | 6), 1, 0 }
#define M32(n, o, r) { n, o, (uint8_t) ((r) << 3 | 6), 1, 1 }   /* with a 66h prefix: the 32-bit layouts */
#define R(n, o, m) { n, o, m, 0, 0 }
#define F(n, o, m) { n, o, m, 2, 0 }       /* register form, fixed modrm */
static const insn_t ins1[] = {
    M("fld m32", 0xD9, 0), M("fld m64", 0xDD, 0), M("fld m80", 0xDB, 5), R("fld st(i)", 0xD9, 0xC0),
    M("fst m32", 0xD9, 2), M("fstp m32", 0xD9, 3), M("fst m64", 0xDD, 2), M("fstp m64", 0xDD, 3),
    M("fstp m80", 0xDB, 7), R("fst st(i)", 0xDD, 0xD0), R("fstp st(i)", 0xDD, 0xD8),
    M("fadd m32", 0xD8, 0), M("fmul m32", 0xD8, 1), M("fsub m32", 0xD8, 4), M("fsubr m32", 0xD8, 5),
    M("fadd m64", 0xDC, 0), M("fmul m64", 0xDC, 1), M("fsub m64", 0xDC, 4), M("fsubr m64", 0xDC, 5),
    R("fadd st,st(i)", 0xD8, 0xC0), R("fmul st,st(i)", 0xD8, 0xC8), R("fsub st,st(i)", 0xD8, 0xE0),
    R("fsubr st,st(i)", 0xD8, 0xE8), R("fadd st(i),st", 0xDC, 0xC0), R("fmul st(i),st", 0xDC, 0xC8),
    R("fsubr st(i),st", 0xDC, 0xE0), R("fsub st(i),st", 0xDC, 0xE8), R("faddp", 0xDE, 0xC0),
    R("fmulp", 0xDE, 0xC8), R("fsubrp", 0xDE, 0xE0), R("fsubp", 0xDE, 0xE8),
};
/* block A: register moves, compares, constants, stack control */
static const insn_t ins2[] = {
    R("fxch", 0xD9, 0xC8), R("fxch dd", 0xDD, 0xC8), R("fxch df", 0xDF, 0xC8), R("fstp d9d8", 0xD9, 0xD8),
    R("fstp dfd0", 0xDF, 0xD0), R("fstp dfd8", 0xDF, 0xD8), F("fnop", 0xD9, 0xD0), F("fchs", 0xD9, 0xE0),
    F("fabs", 0xD9, 0xE1), F("ftst", 0xD9, 0xE4), F("fxam", 0xD9, 0xE5), F("fld1", 0xD9, 0xE8),
    F("fldl2t", 0xD9, 0xE9), F("fldl2e", 0xD9, 0xEA), F("fldpi", 0xD9, 0xEB), F("fldlg2", 0xD9, 0xEC),
    F("fldln2", 0xD9, 0xED), F("fldz", 0xD9, 0xEE), F("fdecstp", 0xD9, 0xF6), F("fincstp", 0xD9, 0xF7),
    R("ffree", 0xDD, 0xC0), R("ffreep", 0xDF, 0xC0),
    R("fcom", 0xD8, 0xD0), R("fcomp", 0xD8, 0xD8), R("fcom dc", 0xDC, 0xD0), R("fcomp dc", 0xDC, 0xD8),
    R("fcomp de", 0xDE, 0xD0), F("fcompp", 0xDE, 0xD9), R("fucom", 0xDD, 0xE0), R("fucomp", 0xDD, 0xE8),
    F("fucompp", 0xDA, 0xE9), M("fcom m32", 0xD8, 2), M("fcomp m32", 0xD8, 3), M("fcom m64", 0xDC, 2),
    M("fcomp m64", 0xDC, 3),
};
/* block B: control */
static const insn_t ins3[] = {
    F("finit", 0xDB, 0xE3), F("fclex", 0xDB, 0xE2), F("feni", 0xDB, 0xE0), F("fdisi", 0xDB, 0xE1),
    F("fsetpm", 0xDB, 0xE4), M("fldcw", 0xD9, 5), M("fstcw", 0xD9, 7), M("fstsw m16", 0xDD, 7),
    F("fstsw ax", 0xDF, 0xE0), F("fnop", 0xD9, 0xD0), F("fincstp", 0xD9, 0xF7),
};
/* block C: integers */
static const insn_t ins4[] = {
    M("fild m16", 0xDF, 0), M("fild m32", 0xDB, 0), M("fild m64", 0xDF, 5), M("fist m16", 0xDF, 2),
    M("fistp m16", 0xDF, 3), M("fist m32", 0xDB, 2), M("fistp m32", 0xDB, 3), M("fistp m64", 0xDF, 7),
    M("fiadd m16", 0xDE, 0), M("fimul m16", 0xDE, 1), M("ficom m16", 0xDE, 2), M("ficomp m16", 0xDE, 3),
    M("fisub m16", 0xDE, 4), M("fisubr m16", 0xDE, 5), M("fiadd m32", 0xDA, 0), M("fimul m32", 0xDA, 1),
    M("ficom m32", 0xDA, 2), M("ficomp m32", 0xDA, 3), M("fisub m32", 0xDA, 4), M("fisubr m32", 0xDA, 5),
};
/* block D: division, square root */
static const insn_t ins5[] = {
    M("fdiv m32", 0xD8, 6), M("fdivr m32", 0xD8, 7), M("fdiv m64", 0xDC, 6), M("fdivr m64", 0xDC, 7),
    R("fdiv st,st(i)", 0xD8, 0xF0), R("fdivr st,st(i)", 0xD8, 0xF8), R("fdivr st(i),st", 0xDC, 0xF0),
    R("fdiv st(i),st", 0xDC, 0xF8), R("fdivrp", 0xDE, 0xF0), R("fdivp", 0xDE, 0xF8),
    M("fidiv m16", 0xDE, 6), M("fidivr m16", 0xDE, 7), M("fidiv m32", 0xDA, 6), M("fidivr m32", 0xDA, 7),
    F("fsqrt", 0xD9, 0xFA), F("fsqrt", 0xD9, 0xFA), F("fsqrt", 0xD9, 0xFA),
};
/* block E: FRNDINT, FSCALE, FXTRACT, FPREM, FPREM1 */
static const insn_t ins6[] = {
    F("frndint", 0xD9, 0xFC), F("fscale", 0xD9, 0xFD), F("fxtract", 0xD9, 0xF4), F("fprem", 0xD9, 0xF8),
    F("fprem1", 0xD9, 0xF5), F("fprem", 0xD9, 0xF8), F("fprem1", 0xD9, 0xF5),
};
/* block F: packed BCD, environment, state save / restore (real mode, 16- and 32-bit layouts) */
static const insn_t ins7[] = {
    M("fbld", 0xDF, 4), M("fbld", 0xDF, 4), M("fbstp", 0xDF, 6), M("fbstp", 0xDF, 6), M("fbstp", 0xDF, 6),
    M("fnstenv", 0xD9, 6), M32("fnstenv 32", 0xD9, 6), M("fldenv", 0xD9, 4), M32("fldenv 32", 0xD9, 4),
    M("fnsave", 0xDD, 6), M32("fnsave 32", 0xDD, 6), M("frstor", 0xDD, 4), M32("frstor 32", 0xDD, 4),
};
/* phase 4: transcendentals */
static const insn_t ins8[] = {
    F("f2xm1", 0xD9, 0xF0), F("fyl2x", 0xD9, 0xF1), F("fptan", 0xD9, 0xF2), F("fpatan", 0xD9, 0xF3),
    F("fyl2xp1", 0xD9, 0xF9), F("fsincos", 0xD9, 0xFB), F("fsin", 0xD9, 0xFE), F("fcos", 0xD9, 0xFF),
};
/* the memory bytes an instruction uses (environment and state images: 14 / 28 / 94 / 108) */
static int
mem_len(const insn_t *in)
{
    const int reg = in->modrm >> 3 & 7;
    if (in->mem == 1 && (in->op == 0xD9 || in->op == 0xDD) && (reg == 4 || reg == 6))
        return (in->op == 0xD9 ? 14 : 94) + (in->p66 ? 14 : 0);
    return 10;
}
/* a packed BCD operand: up to 18 digits (sometimes not decimal), the sign, bits 72-78 random */
static void
rnd_bcd(uint8_t *b)
{
    const int nd = rn(4) ? 1 + rn(18) : 18, bad = rn(8) == 0;
    memset(b, 0, 10);
    for (int i = 0; i < nd; i++) {
        int d = bad && rn(3) == 0 ? 10 + rn(6) : rn(10);
        b[i / 2] |= (uint8_t) (d << (4 * (i & 1)));
    }
    b[9] = (uint8_t) (rn(2) << 7);
    if (rn(4) == 0) b[9] |= (uint8_t) rn(128);
}

/* an integer operand: small, extreme or random */
static uint64_t
rnd_int(int bits)
{
    const uint64_t m = bits == 64 ? ~0ull : (1ull << bits) - 1;
    switch (rn(8)) {
        case 0: return (uint64_t) (rn(41) - 20) & m;
        case 1: return (1ull << (bits - 1)) + (uint64_t) rn(3) - 1;          /* min, max, min + 1 */
        case 2: return (rnd() >> rn(64)) * (rn(2) ? 1 : ~0ull) & m;
        default: return rnd() & m;
    }
}

/* ---- values */
typedef struct { uint16_t se; uint64_t sig; } f80;
static f80
rnd80(int near)
{
    f80 v;
    uint16_t s = (uint16_t) (rn(2) << 15);
    uint64_t m = rnd();
    switch (ordinary ? 40 : rn(40)) {
        case 0: case 1: v.se = s; v.sig = 0; break;                                    /* zero */
        case 2: case 3: v.se = s; v.sig = m >> (1 + rn(63)); if (!v.sig) v.sig = 1; break; /* denormal */
        case 4: v.se = s; v.sig = (m & 7) ? m | (1ull << 63) : 1ull << 63; break;      /* pseudo-denormal (1/8: 2^-16382 alone) */
        case 5: v.se = s | (uint16_t) (1 + rn(0x7ffe)); v.sig = m >> 1; break;         /* unnormal */
        case 6: case 7: v.se = s | 0x7fff; v.sig = 1ull << 63; break;                  /* infinity */
        case 8: case 9: v.se = s | 0x7fff; v.sig = (3ull << 62) | (m >> 2); break;     /* QNaN */
        case 10: case 11: v.se = s | 0x7fff; v.sig = (1ull << 63) | ((m >> 2) | 1); break; /* SNaN */
        case 12: v.se = s | 0x7fff; v.sig = m >> 1; break;                             /* pseudo-NaN / -inf */
        case 13: case 14: v.se = s | (uint16_t) (rn(2) ? 1 + rn(64) : 0x7ffe - rn(64)); v.sig = m | (1ull << 63); break;
        case 15: case 16: v.se = s | (uint16_t) (1 + rn(0x7ffe)); v.sig = m | (1ull << 63); break;
        case 17: v.se = s | (uint16_t) (0x3fff - 64 + rn(128)); v.sig = (1ull << 63) | (m & 0xffffff0000000000ull); break;
        default:  v.se = s | (uint16_t) (near - 70 + rn(140)); v.sig = m | (1ull << 63); break;
    }
    return v;
}
/* a 32 / 64-bit memory operand (bit patterns biased to the special encodings) */
static uint64_t
rnd_mem(int bits)
{
    const int eb = bits == 32 ? 8 : 11, mb = bits - 1 - eb;
    const uint64_t emax = (1ull << eb) - 1, mm = (1ull << mb) - 1;
    uint64_t s = (uint64_t) rn(2) << (bits - 1), e, m = rnd() & mm;
    switch (ordinary ? 16 : rn(16)) {
        case 0: e = 0; m = 0; break;
        case 1: case 2: e = 0; if (!m) m = 1; break;
        case 3: e = emax; m = 0; break;
        case 4: e = emax; m |= 1ull << (mb - 1); break;
        case 5: e = emax; m &= ~(1ull << (mb - 1)); if (!m) m = 1; break;
        case 6: e = rn(2) ? 1 + rn(8) : emax - 1 - rn(8); break;
        default: e = (emax >> 1) - 40 + rn(80); break;
    }
    return s | (e << mb) | m;
}

/* a value for FBSTP: magnitudes around 0 .. 10^19, ties, specials */
static f80
rnd_bcdval(void)
{
    f80 v;
    if (rn(4) == 0) return rnd80(0x3fff);
    v.se = (uint16_t) ((rn(2) << 15) | (0x3fff - 3 + rn(68)));
    v.sig = rnd() | (1ull << 63);
    if (rn(4) == 0) v.sig &= ~0ull << (rn(64));          /* (exact integers, halves) */
    if (rn(16) == 0) { v.se = (uint16_t) ((v.se & 0x8000) | 0x403A); v.sig = 0xDE0B6B3A763FFFF0ull + (uint64_t) rn(32); } /* 10^18 - 1 .. */
    if (rn(32) == 0) { v.se = (uint16_t) ((rn(2) << 15) | 0x403E); v.sig = (1ull << 63) - (uint64_t) rn(2); }  /* -2^63 */
    return v;
}

static void
put80(char *b, f80 v)
{
    sprintf(b, "%04x:%016llx", v.se, (unsigned long long) v.sig);
}

int
main(int argc, char **argv)
{
    long n = 1000;
    int group = 1;
    const char *filt = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-f") && i + 1 < argc) filt = argv[++i];
        else if (!strcmp(argv[i], "-s") && i + 1 < argc) rs = strtoull(argv[++i], NULL, 0) * 0x9E3779B97F4A7C15ull | 1;
        else if (!strcmp(argv[i], "-n") && i + 1 < argc) n = atol(argv[++i]);
        else if (!strcmp(argv[i], "-o")) ordinary = 1;
        else if (!strcmp(argv[i], "-b")) ibound = 1;
        else if (!strcmp(argv[i], "-g") && i + 1 < argc) group = atoi(argv[++i]);
    }
    ref_set_fpu(1);
    if (ref_init(1024, NULL)) { fprintf(stderr, "ref_init failed\n"); return 1; }
    ref_config(0x402, 1, 1);
    const insn_t *tab = group == 8 ? ins8 : group == 7 ? ins7 : group == 6 ? ins6 : group == 5 ? ins5 : group == 4 ? ins4 : group == 3 ? ins3 : group == 2 ? ins2 : ins1;
    const int nins = group == 8 ? (int) (sizeof ins8 / sizeof ins8[0]) :
                     group == 7 ? (int) (sizeof ins7 / sizeof ins7[0]) :
                     group == 6 ? (int) (sizeof ins6 / sizeof ins6[0]) :
                     group == 5 ? (int) (sizeof ins5 / sizeof ins5[0]) :
                     group == 4 ? (int) (sizeof ins4 / sizeof ins4[0]) :
                     group == 3 ? (int) (sizeof ins3 / sizeof ins3[0]) :
                     group == 2 ? (int) (sizeof ins2 / sizeof ins2[0]) : (int) (sizeof ins1 / sizeof ins1[0]);
    uint8_t *ram = ref_ram();
    for (long k = 0; k < n; k++) {
        const insn_t *in = &tab[rn(nins)];
        if (filt && strncmp(in->name, filt, strlen(filt))) { k--; continue; }
        /* (ES set only for the no-wait control instructions: the others raise #MF first) */
        const int nowait = (group == 3 && (in->op == 0xDB || (in->modrm >> 3 & 7) == 7 || in->modrm == 0xE0)) ||
                           (group == 7 && (in->op == 0xD9 || in->op == 0xDD) && (in->modrm >> 3 & 7) == 6);
        const int ml = mem_len(in);
        uint8_t code[8]; int cl = 0;
        if (in->p66) code[cl++] = 0x66;
        code[cl++] = in->op;
        if (in->mem == 1) { code[cl++] = in->modrm; code[cl++] = 0x00; code[cl++] = 0x10; }
        else if (in->mem == 2) code[cl++] = in->modrm;
        else code[cl++] = (uint8_t) (in->modrm | rn(8));
        code[cl++] = 0xF4;                                              /* HLT */
        /* state */
        ref_fpu_t f; memset(&f, 0, sizeof f);
        static const uint16_t pcs[] = { 0x000, 0x200, 0x300, 0x300, 0x300, 0x100 };
        f.cwd = (uint16_t) (0x40 | pcs[rn(6)] | (rn(4) << 10) | (ordinary || rn(10) < 7 ? 0x3f : rn(64)));
        f.tos = (uint8_t) rn(8);
        f.swd = (uint16_t) ((rn(16) & 1 ? 0x100 : 0) | (rn(2) ? 0x200 : 0) | (rn(2) ? 0x400 : 0) |
                            (rn(2) ? 0x4000 : 0) | (rnd() & 0x7f & f.cwd & 0x3f) | (nowait && rn(4) == 0 ? 0x80ff : 0));
        int near = (group == 4 || group == 6) && rn(4) ? 0x3fff + rn(70) : 0x3fff - 200 + rn(400);   /* (FIST: in range) */
        for (int i = 0; i < 8; i++) {
            f80 v = rnd80(near);
            f.st_se[i] = v.se; f.st_sig[i] = v.sig;
            if (!ordinary && rn(10) == 0) f.tag |= 3 << (2 * i);
        }
        if (ordinary && rn(2)) f.tag |= 3 << (2 * ((f.tos + 7) & 7));   /* (room for a push) */
        if (group == 7 && in->op == 0xDF && rn(4)) f.tag |= 3 << (2 * ((f.tos + 7) & 7));   /* (FBLD) */
        if (rn(3) == 0) {   /* ST(1) close to ST(0): cancellation */
            int a = f.tos, b = (f.tos + 1) & 7;
            f.st_se[b] = f.st_se[a] ^ (rn(2) ? 0x8000 : 0); f.st_sig[b] = f.st_sig[a] + (uint64_t) (rn(9) - 4);
        }
        if (group == 7 && in->op == 0xDF && (in->modrm >> 3 & 7) == 6 && !(f.tag >> (2 * f.tos) & 3) && rn(4)) {
            f80 v = rnd_bcdval(); f.st_se[f.tos] = v.se; f.st_sig[f.tos] = v.sig;
        }
        if (group == 6 && rn(2)) {   /* ST(1): FPREM exponent differences -4..70, FSCALE |b| about 2^-4..2^16 */
            int a = f.tos, b = (f.tos + 1) & 7, ea = f.st_se[a] & 0x7fff;
            int eb = in->modrm == 0xFD ? 0x3ffb + rn(22) : ea - (rn(75) - 4);
            if (eb >= 1 && eb <= 0x7ffe && ea != 0 && ea != 0x7fff) {
                f.st_se[b] = (uint16_t) ((rn(2) << 15) | eb); f.st_sig[b] = rnd() | (1ull << 63);
                f.tag &= ~(3 << (2 * b));
            }
        }
        if (group == 8 && rn(4)) {   /* ST(0) / ST(1) in the functions' domains (else the general mix) */
            const int a = f.tos, b = (f.tos + 1) & 7, mo = in->modrm;
            int ea;
            switch (mo) {
                case 0xF0: ea = rn(8) ? 0x3ffe - rn(12) : 0x3fff - 58 - rn(20); break;          /* |x| < 1, tiny */
                case 0xF9: ea = rn(8) ? 0x3ffd - rn(12) : rn(2) ? 0x3ffe : 0x3fff - 60 - rn(20); break;   /* |x| < 1/2 .. */
                case 0xF1: ea = 0x3fff - 30 + rn(60); if (rn(4) == 0) ea = 0x3ffe + rn(2); break;  /* x near 1 too */
                case 0xF3: ea = 0x3fff - 20 + rn(40); break;
                default:   ea = rn(4) ? 0x3fff - 6 + rn(12) : rn(2) ? 0x3fff + rn(63) : 0x3fff - 70 + rn(70); break;  /* trig */
            }
            f.st_se[a] = (uint16_t) ((rn(2) << 15) | ea); f.st_sig[a] = rnd() | (1ull << 63);
            if (mo == 0xF1 && rn(8)) f.st_se[a] &= 0x7fff;                                   /* (log: x > 0) */
            if (mo == 0xF1 && rn(8) == 0) f.st_sig[a] = (1ull << 63) + (uint64_t) rn(5) - 2 + (rn(2) ? 0 : ~0ull >> 1);
            if (rn(8) == 0) f.st_sig[a] &= ~0ull << rn(64);                                      /* (short significands) */
            f.tag &= ~(3 << (2 * a));
            if (mo == 0xF1 || mo == 0xF9 || mo == 0xF3) {
                int eb = 0x3fff - 20 + rn(40);
                if (mo == 0xF3 && rn(4) == 0) eb = (f.st_se[a] & 0x7fff) + rn(9) - 4;
                f.st_se[b] = (uint16_t) ((rn(2) << 15) | eb); f.st_sig[b] = rnd() | (1ull << 63);
                if (rn(2)) f.tag &= ~(3 << (2 * b));
            }
            if (mo == 0xF2 || mo == 0xFB) {                                                      /* (room for the push) */
                if (rn(4)) f.tag |= 3 << (2 * ((f.tos + 7) & 7));
            }
        }
        if (ibound && (in->op == 0xDF || in->op == 0xDB) && ((in->modrm >> 3 & 7) == 2 || (in->modrm >> 3 & 7) == 3 ||
                       (in->op == 0xDF && (in->modrm >> 3 & 7) == 7)) && rn(8)) {
            /* ST(0) = +-(2^k + d + q/4), k = n - 1 or n, d = -3 .. 3 (x86 long double: the 80-bit format) */
            const int nb = in->op == 0xDB ? 32 : (in->modrm >> 3 & 7) == 7 ? 64 : 16;
            long double v = ldexpl(1.0L, nb - 1 + rn(2)) + (long double) (rn(7) - 3) + (long double) rn(4) / 4;
            if (rn(2)) v = -v;
            uint8_t b[16]; memset(b, 0, sizeof b); memcpy(b, &v, 10);
            memcpy(&f.st_sig[f.tos], b, 8); memcpy(&f.st_se[f.tos], b + 8, 2);
            f.tag &= ~(3 << (2 * f.tos));
        }
        ref_put_fpu(&f);
        uint8_t mem[112];
        for (int i = 0; i < ml; i++) mem[i] = (uint8_t) rnd();
        if ((in->op == 0xD9 && (in->modrm >> 3 & 7) == 0) || in->op == 0xD8) {
            uint32_t v = (uint32_t) rnd_mem(32); memcpy(mem, &v, 4);
        } else if (in->op == 0xDD || in->op == 0xDC) {
            uint64_t v = rnd_mem(64); memcpy(mem, &v, 8);
        } else if (in->op == 0xDE || in->op == 0xDA || (in->op == 0xDF && (in->modrm >> 3 & 7) == 0) ||
                   (in->op == 0xDB && (in->modrm >> 3 & 7) == 0) || (in->op == 0xDF && (in->modrm >> 3 & 7) == 5)) {
            const int bits = (in->op == 0xDE || (in->op == 0xDF && (in->modrm >> 3 & 7) == 0)) ? 16 :
                             (in->op == 0xDF) ? 64 : 32;
            uint64_t v = rnd_int(bits); memcpy(mem, &v, (size_t) (bits / 8));
        } else if (in->op == 0xDB) {
            f80 v = rnd80(near); memcpy(mem, &v.sig, 8); memcpy(mem + 8, &v.se, 2);
        } else if (group == 7 && in->op == 0xDF && (in->modrm >> 3 & 7) == 4) {
            rnd_bcd(mem);
        } else if (group == 7 && (in->modrm >> 3 & 7) == 4) {          /* FLDENV / FRSTOR image */
            const int w = in->p66 ? 4 : 2, rb = in->p66 ? 28 : 14;
            uint16_t cw = (uint16_t) (rn(4) ? (0x40 | pcs[rn(6)] | (rn(4) << 10) | (rn(3) ? 0x3f : rn(64))) : rnd());
            uint16_t sw = (uint16_t) (rnd() & (rn(2) ? 0x7fff : 0xffff));
            uint16_t tw = 0;
            for (int i = 0; i < 8; i++) tw |= (uint16_t) ((rn(3) ? rn(4) : (rn(2) ? 3 : 0)) << (2 * i));
            memcpy(mem, &cw, 2); memcpy(mem + w, &sw, 2); memcpy(mem + 2 * w, &tw, 2);
            if (in->op == 0xDD)
                for (int i = 0; i < 8; i++) {
                    f80 v = rnd80(near); memcpy(mem + rb + 10 * i, &v.sig, 8); memcpy(mem + rb + 10 * i + 8, &v.se, 2);
                }
        }
        memcpy(ram + 0x1000, mem, (size_t) ml);
        memcpy(ram + 0x7c00, code, (size_t) cl);
        ref_state_t s; ref_get(&s);
        for (int i = 0; i < REF_NSEG; i++) s.seg[i].sel = 0;
        s.eip = 0x7c00; s.eflags = 2;
        ref_set(&s, 1);
        ref_set_sys(0x30, 0, 0, 0, 0xffff, 0, 0x3ff);
        ref_fpu_t f0; ref_get_fpu(&f0);
        int r = ref_step();
        if (r & REF_STEP_FAULT) { fprintf(stderr, "vector %ld: fault (%s)\n", k, in->name); continue; }
        ref_fpu_t f1; ref_get_fpu(&f1);
        if (in->op == 0xDF && in->modrm == 0xE0) {       /* FSTSW AX: AX into the memory bytes */
            ref_state_t s1; ref_get(&s1);
            ram[0x1000] = (uint8_t) s1.gpr[0]; ram[0x1001] = (uint8_t) (s1.gpr[0] >> 8);
        }
        char b[64];
        for (int i = 0; i < cl - 1; i++) printf("%02x", code[i]);
        int e0 = 0, e1 = 0;
        for (int i = 0; i < 8; i++) { e0 |= (((f0.tag >> 2 * i) & 3) == 3) << i; e1 |= (((f1.tag >> 2 * i) & 3) == 3) << i; }
        printf(" %04x %04x %02x", f0.cwd, f0.swd, e0);
        for (int i = 0; i < 8; i++) { put80(b, (f80) { f0.st_se[i], f0.st_sig[i] }); printf(" %s", b); }
        printf(" ");
        for (int i = 0; i < ml; i++) printf("%02x", mem[i]);
        printf(" | %04x %04x %02x", f1.cwd, f1.swd, e1);
        for (int i = 0; i < 8; i++) { put80(b, (f80) { f1.st_se[i], f1.st_sig[i] }); printf(" %s", b); }
        printf(" ");
        for (int i = 0; i < ml; i++) printf("%02x", ram[0x1000 + i]);
        printf("  # %s\n", in->name);
    }
    return 0;
}

/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ZbuntowanyKamulec
 * x87 math for the FP benchmarks (TetriumDX): 387 instructions inline (no math library, no
 * emulator), and printing a double as fixed point plus its bits. */
int printf(const char *f, ...);

/* the x87 starts at RESET (CW 0040h: every exception unmasked); a C runtime does FNINIT first */
void fpinit(void);
#pragma aux fpinit = "fninit";

double fsqrt(double x);
#pragma aux fsqrt = "fsqrt" parm [8087] value [8087];
double fsin(double x);
#pragma aux fsin = "fsin" parm [8087] value [8087];
double fcos(double x);
#pragma aux fcos = "fcos" parm [8087] value [8087];
double fatan(double x);
#pragma aux fatan = "fld1" "fpatan" parm [8087] value [8087];
double fexp(double x);
#pragma aux fexp = "fldl2e" "fmulp st(1),st" "fld st" "frndint" "fsub st(1),st" "fxch st(1)" \
                   "f2xm1" "fld1" "faddp st(1),st" "fscale" "fstp st(1)" parm [8087] value [8087];
double flog(double x);
#pragma aux flog = "fldln2" "fxch st(1)" "fyl2x" parm [8087] value [8087];

/* name = x (6 decimals, |x| < 2^31 / 1e6 else 0 decimals) [bits] */
static void pd(const char *n, double x)
{
    unsigned long *p = (unsigned long *)&x;
    long i;
    int neg = x < 0;
    double a = neg ? -x : x;
    printf("%s = %s", n, neg ? "-" : "");
    if (a < 2000.0) {
        i = (long)(a * 1e6);
        printf("%ld.%06ld", i / 1000000L, i % 1000000L);
    } else if (a < 2e9) {
        printf("%ld", (long)a);
    } else
        printf("big");
    printf(" [%08lx%08lx]\n", p[1], p[0]);
}

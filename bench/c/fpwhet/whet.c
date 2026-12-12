/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ZbuntowanyKamulec
 * Whetstone-style modules (after Curnow and Wichmann's), reduced loop counts: simple and array
 * arithmetic, procedure calls, trig, sqrt / exp / log. */
#include "fpm.h"

static double t = 0.499975, t1 = 0.50025, t2 = 2.0;
static double e1[4];

static void pa(double *e)
{
    int j;
    for (j = 0; j < 6; j++) {
        e[0] = (e[0] + e[1] + e[2] - e[3]) * t;
        e[1] = (e[0] + e[1] - e[2] + e[3]) * t;
        e[2] = (e[0] - e[1] + e[2] + e[3]) * t;
        e[3] = (-e[0] + e[1] + e[2] + e[3]) / t2;
    }
}

static void p3(double x, double y, double *z)
{
    x = t * (x + y);
    y = t * (x + y);
    *z = (x + y) / t2;
}

int main(void)
{
    double x1, x2, x3, x4, x, y, z;
    int i, k;
    const int n = WHET_N;

    fpinit();
    x1 = 1.0; x2 = x3 = x4 = -1.0;                      /* module 1: simple identifiers */
    for (i = 0; i < 12 * n; i++) {
        x1 = (x1 + x2 + x3 - x4) * t;
        x2 = (x1 + x2 - x3 + x4) * t;
        x3 = (x1 - x2 + x3 + x4) * t;
        x4 = (-x1 + x2 + x3 + x4) * t;
    }
    pd("m1", x1 + x2 + x3 + x4);
    e1[0] = 1.0; e1[1] = e1[2] = e1[3] = -1.0;          /* module 2: array elements */
    for (i = 0; i < 14 * n; i++) {
        e1[0] = (e1[0] + e1[1] + e1[2] - e1[3]) * t;
        e1[1] = (e1[0] + e1[1] - e1[2] + e1[3]) * t;
        e1[2] = (e1[0] - e1[1] + e1[2] + e1[3]) * t;
        e1[3] = (-e1[0] + e1[1] + e1[2] + e1[3]) * t;
    }
    pd("m2", e1[0] + e1[1] + e1[2] + e1[3]);
    for (i = 0; i < 34 * n; i++)                        /* module 3: as a parameter */
        pa(e1);
    pd("m3", e1[0] - e1[3]);
    x = y = 0.5;                                        /* module 7: trig */
    for (i = 0; i < 4 * n; i++) {
        x = t * fatan(t2 * fsin(x) * fcos(x) / (fcos(x + y) + fcos(x - y) - 1.0));
        y = t * fatan(t2 * fsin(y) * fcos(y) / (fcos(x + y) + fcos(x - y) - 1.0));
    }
    pd("m7x", x);
    pd("m7y", y);
    x = y = z = 1.0;                                    /* module 8: procedure calls */
    for (i = 0; i < 30 * n; i++)
        p3(x, y, &z);
    pd("m8", z);
    x = 0.75;                                           /* module 11: standard functions */
    for (i = 0; i < 3 * n; i++)
        x = fsqrt(fexp(flog(x) / t1));
    pd("m11", x);
    z = 0.0;                                            /* float (m32) accumulation, integer conversion */
    {
        float f = 1.0f, g = 0.0f;
        for (i = 0; i < 20 * n; i++) {
            f = f * 1.0009765625f + 0.25f;
            g += f / (float)(i + 1);
            k = (int)f;
            z += k;
        }
        pd("f32", g);
        pd("conv", z);
    }
    return 0;
}

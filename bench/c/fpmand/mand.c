/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ZbuntowanyKamulec
 * Mandelbrot set, 48 x 20 characters, float (m32 operands) and double, compares (FCOM / FSTSW);
 * the iteration counts' checksum. */
#include "fpm.h"

int putchar(int c);

int main(void)
{
    int x, y, k;
    unsigned long sum = 0, sumd = 0;

    fpinit();
    for (y = 0; y < 20; y++) {
        float ci = -1.2f + y * 0.12f;
        for (x = 0; x < 48; x++) {
            float cr = -2.1f + x * 0.0625f, zr = 0.0f, zi = 0.0f;
            for (k = 0; k < 48 && zr * zr + zi * zi < 4.0f; k++) {
                float t = zr * zr - zi * zi + cr;
                zi = 2.0f * zr * zi + ci;
                zr = t;
            }
            sum += k * (unsigned long)(x + 1);
            putchar(" .:-=+*#%@"[k * 9 / 48]);
        }
        putchar('\n');
    }
    for (y = 0; y < 10; y++)                        /* the same in double, a finer grid */
        for (x = 0; x < 30; x++) {
            double cr = -0.75 + x * 0.003, ci = 0.1 + y * 0.003, zr = 0.0, zi = 0.0;
            for (k = 0; k < 100 && zr * zr + zi * zi < 4.0; k++) {
                double t = zr * zr - zi * zi + cr;
                zi = 2.0 * zr * zi + ci;
                zr = t;
            }
            sumd += k;
        }
    printf("sum = %lu, sumd = %lu\n", sum, sumd);
    return 0;
}

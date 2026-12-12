/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ZbuntowanyKamulec
 * LINPACK-style solve: Gaussian elimination with partial pivoting (daxpy inner loop) of a pseudo-random
 * system whose solution is all ones, in double (n = LIN_N) and in float (n = LIN_N / 2). */
#include "fpm.h"

#define N LIN_N
static double a[N][N], b[N], x[N];
static float af[N / 2][N / 2], bf[N / 2];
static unsigned long seed = 1325;

static double rnd(void)
{
    seed = seed * 3125 % 65536;
    return (seed - 32768.0) / 16384.0;
}

static int solve(int n)
{
    int i, j, k, p;
    for (k = 0; k < n - 1; k++) {
        double mx = 0.0, t;
        p = k;
        for (i = k; i < n; i++) {
            t = a[i][k] < 0 ? -a[i][k] : a[i][k];
            if (t > mx) { mx = t; p = i; }
        }
        if (mx == 0.0) return k + 1;
        if (p != k) {
            for (j = 0; j < n; j++) { t = a[k][j]; a[k][j] = a[p][j]; a[p][j] = t; }
            t = b[k]; b[k] = b[p]; b[p] = t;
        }
        t = -1.0 / a[k][k];
        for (i = k + 1; i < n; i++) {
            double m = a[i][k] * t;
            for (j = k + 1; j < n; j++) a[i][j] += m * a[k][j];
            b[i] += m * b[k];
        }
    }
    for (i = n - 1; i >= 0; i--) {
        double s = b[i];
        for (j = i + 1; j < n; j++) s -= a[i][j] * x[j];
        x[i] = s / a[i][i];
    }
    return 0;
}

static int solvef(int n)
{
    int i, j, k;
    for (k = 0; k < n - 1; k++) {
        float t = -1.0f / af[k][k];
        for (i = k + 1; i < n; i++) {
            float m = af[i][k] * t;
            for (j = k + 1; j < n; j++) af[i][j] += m * af[k][j];
            bf[i] += m * bf[k];
        }
    }
    for (i = n - 1; i >= 0; i--) {
        float s = bf[i];
        for (j = i + 1; j < n; j++) s -= af[i][j] * bf[j];
        bf[i] = s / af[i][i];
    }
    return 0;
}

int main(void)
{
    int i, j, r;
    double e = 0.0, s = 0.0;
    float ef = 0.0f;

    fpinit();
    for (i = 0; i < N; i++) {
        b[i] = 0.0;
        for (j = 0; j < N; j++) { a[i][j] = rnd(); b[i] += a[i][j]; }
    }
    r = solve(N);
    for (i = 0; i < N; i++) {
        double d = x[i] - 1.0;
        e += d * d;
        s += x[i];
    }
    printf("singular = %d\n", r);
    pd("sum", s);
    pd("err2", e * 1e20);
    for (i = 0; i < N / 2; i++) {
        bf[i] = 0.0f;
        for (j = 0; j < N / 2; j++) { af[i][j] = (float)rnd() + (i == j ? 8.0f : 0.0f); bf[i] += af[i][j]; }
    }
    solvef(N / 2);
    for (i = 0; i < N / 2; i++) ef += (bf[i] - 1.0f) * (bf[i] - 1.0f);
    pd("ferr2", ef * 1e10);
    return 0;
}

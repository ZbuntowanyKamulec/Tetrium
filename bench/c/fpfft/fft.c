/* SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 ZbuntowanyKamulec
 * Radix-2 FFT of FFT_N points (twiddles from FSIN / FCOS), the inverse, the round-trip error,
 * the spectrum's energy (Parseval) and a few bins. */
#include "fpm.h"

#define N FFT_N
static double re[N], im[N], wr[N / 2], wi[N / 2], x0[N];

static void fft(int inv)
{
    int i, j, k, m, len;
    for (i = 1, j = 0; i < N; i++) {             /* bit reversal */
        int bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            double t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }
    for (len = 2; len <= N; len <<= 1) {
        m = N / len;
        for (i = 0; i < N; i += len)
            for (k = 0; k < len / 2; k++) {
                double c = wr[k * m], s = inv ? -wi[k * m] : wi[k * m];
                double ur = re[i + k], ui = im[i + k];
                double vr = re[i + k + len / 2] * c - im[i + k + len / 2] * s;
                double vi = re[i + k + len / 2] * s + im[i + k + len / 2] * c;
                re[i + k] = ur + vr; im[i + k] = ui + vi;
                re[i + k + len / 2] = ur - vr; im[i + k + len / 2] = ui - vi;
            }
    }
}

int main(void)
{
    int i;
    double e = 0.0, et = 0.0, ef = 0.0;
    const double pi = 3.14159265358979323846;

    fpinit();
    for (i = 0; i < N / 2; i++) {
        wr[i] = fcos(2.0 * pi * i / N);
        wi[i] = -fsin(2.0 * pi * i / N);
    }
    for (i = 0; i < N; i++) {
        x0[i] = re[i] = fsin(2.0 * pi * 5 * i / N) + 0.5 * fcos(2.0 * pi * 17 * i / N) + (i & 7) * 0.125;
        im[i] = 0.0;
        et += x0[i] * x0[i];
    }
    fft(0);
    for (i = 0; i < N; i++) ef += re[i] * re[i] + im[i] * im[i];
    pd("energy", et);
    pd("parseval", ef / N);
    pd("bin0", re[0]);
    pd("bin5i", im[5]);
    pd("bin17r", re[17]);
    fft(1);
    for (i = 0; i < N; i++) {
        double d = re[i] / N - x0[i];
        e += d * d + (im[i] / N) * (im[i] / N);
    }
    pd("rterr", fsqrt(e) * 1e12);
    return 0;
}

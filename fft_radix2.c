/*
 * In-place radix-2 complex FFT for short power-of-two blocks
 *
 * Copyright (c) 2026 CEMAXECUTER LLC
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <math.h>

#include "fft_radix2.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void fft_radix2(float complex *x, int n)
{
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1)
            j ^= bit;
        j ^= bit;
        if (i < j) {
            float complex t = x[i];
            x[i] = x[j];
            x[j] = t;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        float complex w = cexpf(-2.0f * (float)M_PI * I / len);
        for (int i = 0; i < n; i += len) {
            float complex wk = 1.0f;
            for (int k = 0; k < len / 2; k++) {
                float complex u = x[i + k], v = x[i + k + len / 2] * wk;
                x[i + k] = u + v;
                x[i + k + len / 2] = u - v;
                wk *= w;
            }
        }
    }
}

/*
 * In-place radix-2 complex FFT for short power-of-two blocks
 *
 * Copyright (c) 2026 CEMAXECUTER LLC
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef FFT_RADIX2_H
#define FFT_RADIX2_H

#include <complex.h>

void fft_radix2(float complex *x, int n);

#endif

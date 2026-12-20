/*
 * MSK carrier offset estimate for startup frequency calibration
 *
 * Copyright (c) 2026 CEMAXECUTER LLC
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef MSK_CAL_H
#define MSK_CAL_H

#include <complex.h>

typedef struct msk_cal msk_cal_t;

msk_cal_t *msk_cal_create(double sample_rate, double baud);
void msk_cal_destroy(msk_cal_t *c);

/* Feed channel samples. Returns 1 with *offset_hz set once a carrier is
 * found, -1 when the channel shows none, 0 while more samples are needed. */
int msk_cal_feed(msk_cal_t *c, const float complex *x, int n,
                 double *offset_hz);

#endif

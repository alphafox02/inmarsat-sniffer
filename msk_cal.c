/*
 * MSK carrier offset estimate for startup frequency calibration
 *
 * Squared MSK has two tones at 2*fc - baud/2 and 2*fc + baud/2. Power
 * spectra of the squared signal are summed over several blocks; the carrier
 * counts as found only when both tones stand well above the median.
 *
 * Copyright (c) 2026 CEMAXECUTER LLC
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "fft_radix2.h"
#include "msk_cal.h"

#define CAL_N      4096
#define CAL_BLOCKS 8
#define CAL_SNR    10.0f
/* Half the 5 kHz Aero-L channel spacing: further out, a neighbouring
 * carrier could be taken for this one. */
#define CAL_MAX_HZ 2500.0

struct msk_cal {
    double fs, baud;
    int n, blocks;
    float complex buf[CAL_N];
    float pwr[CAL_N];
};

msk_cal_t *msk_cal_create(double sample_rate, double baud)
{
    if (sample_rate <= 0 || baud <= 0)
        return NULL;
    msk_cal_t *c = calloc(1, sizeof(*c));
    if (c) {
        c->fs = sample_rate;
        c->baud = baud;
    }
    return c;
}

void msk_cal_destroy(msk_cal_t *c)
{
    free(c);
}

static float pwr_at(const msk_cal_t *c, int k)
{
    return c->pwr[(k % CAL_N + CAL_N) % CAL_N];
}

static int cmp_float(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* Bin k refined by a parabola through its neighbours. */
static double refine(const msk_cal_t *c, int k)
{
    double a = pwr_at(c, k - 1), b = pwr_at(c, k), d = pwr_at(c, k + 1);
    double den = a - 2 * b + d;
    return den < 0 ? k + 0.5 * (a - d) / den : k;
}

static int estimate(const msk_cal_t *c, double *offset_hz)
{
    double bin_hz = c->fs / CAL_N;
    int span = (int)ceil((2 * CAL_MAX_HZ + c->baud / 2) / bin_hz) + 2;
    if (span > CAL_N / 2 - 2)
        span = CAL_N / 2 - 2;
    int nb = 2 * span + 1;

    float *sorted = malloc(sizeof(float) * nb);
    if (!sorted)
        return 0;
    int peak = 0;
    for (int k = -span; k <= span; k++) {
        sorted[k + span] = pwr_at(c, k);
        if (pwr_at(c, k) > pwr_at(c, peak))
            peak = k;
    }
    qsort(sorted, nb, sizeof(float), cmp_float);
    float floor_pwr = sorted[nb / 2];
    free(sorted);
    if (floor_pwr <= 0 || pwr_at(c, peak) < CAL_SNR * floor_pwr)
        return 0;

    /* The other tone is one baud away, on either side. */
    double sep = c->baud / bin_hz;
    int best = 0;
    float best_pwr = 0;
    for (int side = -1; side <= 1; side += 2) {
        int centre = peak + side * (int)lround(sep);
        for (int k = centre - 2; k <= centre + 2; k++) {
            if (k < -span || k > span)
                continue;
            if (pwr_at(c, k) > best_pwr) {
                best_pwr = pwr_at(c, k);
                best = k;
            }
        }
    }
    if (best_pwr < CAL_SNR * floor_pwr)
        return 0;

    double fc = (refine(c, peak) + refine(c, best)) * bin_hz / 4;
    if (fabs(fc) > CAL_MAX_HZ)
        return 0;
    *offset_hz = fc;
    return 1;
}

int msk_cal_feed(msk_cal_t *c, const float complex *x, int n,
                 double *offset_hz)
{
    if (!c)
        return -1;
    while (n > 0) {
        int take = CAL_N - c->n;
        if (take > n)
            take = n;
        for (int i = 0; i < take; i++)
            c->buf[c->n + i] = x[i] * x[i];
        c->n += take;
        x += take;
        n -= take;
        if (c->n < CAL_N)
            break;

        c->n = 0;
        fft_radix2(c->buf, CAL_N);
        for (int k = 0; k < CAL_N; k++)
            c->pwr[k] += crealf(c->buf[k]) * crealf(c->buf[k]) +
                         cimagf(c->buf[k]) * cimagf(c->buf[k]);
        if (++c->blocks == CAL_BLOCKS)
            return estimate(c, offset_hz) ? 1 : -1;
    }
    return 0;
}

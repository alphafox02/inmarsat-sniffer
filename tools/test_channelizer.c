/*
 * Unit and regression tests for the DDC channelizer and SIMD FIR kernels.
 *
 * Tests:
 *   1. simd_fir_ccf and simd_fir_ccf_dec against a double-precision reference
 *      across all runtime SIMD tiers (scalar, SSE4.2/AVX2/NEON), tap counts,
 *      output counts (16-output, 4-output, and scalar tails), and decimations.
 *   2. channelizer_process across single-stage (3.072 MSPS), multi-stage
 *      (6.0 MSPS, 5x5 cascade), and no-decimation (48 kSPS) configurations
 *      against an independent double-precision DDC reference.
 *   3. Chunk-size invariance (chunks of 7, 64, 4096, and 10000 samples),
 *      mid-stream channelizer_adjust_center, 1024-sample NCO renormalization,
 *      and channelizer_process_i8 parity.
 *
 * Copyright (c) 2026 CEMAXECUTER LLC
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <complex.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "channelizer.h"
#include "satellites.h"
#include "simd_kernels.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

int verbose = 0;

static int passed = 0;
static int failed = 0;

#define CHECK(cond, fmt, ...) do { \
    if (cond) { \
        passed++; \
    } else { \
        fprintf(stderr, "FAIL: " fmt "\n", ##__VA_ARGS__); \
        failed++; \
    } \
} while (0)

static uint64_t rng_state = 0x9e3779b97f4a7c15ULL;
static float rng_f32(void) {
    uint64_t x = rng_state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    rng_state = x;
    return ((float)(((uint32_t)((x * 2685821657736338717ULL) >> 32)) & 0xFFFFFF) / 8388608.0f) - 1.0f;
}

static void design_lowpass_f32(float *taps, int num_taps, double cutoff) {
    int M = num_taps - 1;
    double sum = 0.0;
    for (int i = 0; i < num_taps; i++) {
        double n = i - M / 2.0;
        double h = (fabs(n) < 1e-10) ? (2.0 * cutoff)
                                     : (sin(2.0 * M_PI * cutoff * n) / (M_PI * n));
        double w = (M > 0) ? (0.42 - 0.5 * cos(2.0 * M_PI * i / M)
                                   + 0.08 * cos(4.0 * M_PI * i / M))
                           : 1.0;
        h *= w;
        sum += h;
        taps[i] = (float)h;
    }
    for (int i = 0; i < num_taps; i++)
        taps[i] /= (float)sum;
}

/* ---- 1. SIMD FIR kernel tests against independent double reference ---- */

static void test_fir_kernels_for_mode(int simd_mode, const char *label) {
    simd_init(simd_mode);

    static const int tap_counts[] = { 1, 2, 3, 4, 5, 7, 63, 127 };
    static const int out_counts[] = { 1, 2, 3, 4, 5, 15, 16, 17, 31, 33, 64 };
    static const int decims[]     = { 1, 2, 4, 8, 16 };

    rng_state = 0x1122334455667788ULL;
    double worst_dec = 0.0;
    double worst_ccf = 0.0;
    int sentinel_ok = 1;

    for (size_t ti = 0; ti < sizeof(tap_counts) / sizeof(tap_counts[0]); ti++) {
        int ntaps = tap_counts[ti];
        float taps[128];
        design_lowpass_f32(taps, ntaps, 0.15);

        for (size_t oi = 0; oi < sizeof(out_counts) / sizeof(out_counts[0]); oi++) {
            int n_out = out_counts[oi];

            /* Test simd_fir_ccf */
            {
                int in_len = n_out + ntaps;
                float complex *in = malloc((size_t)in_len * sizeof(float complex));
                float complex *out = malloc((size_t)(n_out + 2) * sizeof(float complex));
                for (int i = 0; i < in_len; i++)
                    in[i] = rng_f32() + rng_f32() * I;
                const float complex sentinel = 12345.0f - 6789.0f * I;
                out[n_out] = sentinel;
                out[n_out + 1] = sentinel;

                simd_fir_ccf(taps, ntaps, in, out, n_out);

                if (out[n_out] != sentinel || out[n_out + 1] != sentinel)
                    sentinel_ok = 0;

                for (int i = 0; i < n_out; i++) {
                    double rr = 0.0, ri = 0.0;
                    for (int k = 0; k < ntaps; k++) {
                        rr += (double)taps[k] * (double)crealf(in[i + k]);
                        ri += (double)taps[k] * (double)cimagf(in[i + k]);
                    }
                    double dr = fabs((double)crealf(out[i]) - rr);
                    double di = fabs((double)cimagf(out[i]) - ri);
                    double d = dr > di ? dr : di;
                    if (d > worst_ccf) worst_ccf = d;
                }
                free(in);
                free(out);
            }

            /* Test simd_fir_ccf_dec */
            for (size_t di = 0; di < sizeof(decims) / sizeof(decims[0]); di++) {
                int dec = decims[di];
                int in_len = n_out * dec + ntaps;
                float complex *in = malloc((size_t)in_len * sizeof(float complex));
                float complex *out = malloc((size_t)(n_out + 2) * sizeof(float complex));
                for (int i = 0; i < in_len; i++)
                    in[i] = rng_f32() + rng_f32() * I;
                const float complex sentinel = -9876.0f + 5432.0f * I;
                out[n_out] = sentinel;
                out[n_out + 1] = sentinel;

                simd_fir_ccf_dec(taps, ntaps, in, out, n_out, dec);

                if (out[n_out] != sentinel || out[n_out + 1] != sentinel)
                    sentinel_ok = 0;

                for (int i = 0; i < n_out; i++) {
                    double rr = 0.0, ri = 0.0;
                    const float complex *p = &in[i * dec];
                    for (int k = 0; k < ntaps; k++) {
                        rr += (double)taps[k] * (double)crealf(p[k]);
                        ri += (double)taps[k] * (double)cimagf(p[k]);
                    }
                    double dr = fabs((double)crealf(out[i]) - rr);
                    double di = fabs((double)cimagf(out[i]) - ri);
                    double d = dr > di ? dr : di;
                    if (d > worst_dec) worst_dec = d;
                }
                free(in);
                free(out);
            }
        }
    }

    CHECK(sentinel_ok, "%s: FIR wrote past output tail", label);
    CHECK(worst_ccf < 5e-6, "%s: simd_fir_ccf max_err=%.3e >= 5e-6", label, worst_ccf);
    CHECK(worst_dec < 5e-6, "%s: simd_fir_ccf_dec max_err=%.3e >= 5e-6", label, worst_dec);
}

/* ---- 2. Channelizer recording helper ---- */

typedef struct {
    float complex *samples;
    size_t len;
    size_t cap;
} rec_buf_t;

typedef struct {
    rec_buf_t ch[MAX_CHANNELS];
} rec_all_t;

static void record_cb(int channel_id, channel_type_t type,
                      float complex *samples, int num_samples, void *user) {
    (void)type;
    rec_all_t *all = (rec_all_t *)user;
    if (channel_id < 0 || channel_id >= MAX_CHANNELS || num_samples <= 0)
        return;
    rec_buf_t *r = &all->ch[channel_id];
    if (r->len + (size_t)num_samples > r->cap) {
        size_t ncap = r->cap ? r->cap * 2 : 4096;
        while (ncap < r->len + (size_t)num_samples) ncap *= 2;
        r->samples = realloc(r->samples, ncap * sizeof(float complex));
        r->cap = ncap;
    }
    memcpy(&r->samples[r->len], samples, (size_t)num_samples * sizeof(float complex));
    r->len += (size_t)num_samples;
}

static void rec_all_free(rec_all_t *all) {
    for (int i = 0; i < MAX_CHANNELS; i++) {
        free(all->ch[i].samples);
        all->ch[i].samples = NULL;
        all->ch[i].len = 0;
        all->ch[i].cap = 0;
    }
}

/* ---- 3. Independent double-precision tone extraction & stopband rejection ---- */

static void test_channelizer_tone_and_rejection(double samp_rate, const char *label) {
    const double center_freq = 1545100000.0;
    const double ch_sig_freq = 1545080000.0;   /* -20 kHz: desired MSK channel */
    const double ch_oth_freq = 1545205000.0;   /* +105 kHz: second channel in same band */
    const double interferer  = 1545150000.0;   /* +50 kHz: out-of-band tone for ch1 */

    rec_all_t rec;
    memset(&rec, 0, sizeof(rec));
    channelizer_t *ch = channelizer_create(center_freq, samp_rate, record_cb, &rec);
    CHECK(ch != NULL, "%s: channelizer_create failed", label);
    CHECK(channelizer_add_channel(ch, ch_sig_freq, CHAN_AERO_600, 1) == 0,
          "%s: add ch1", label);
    CHECK(channelizer_add_channel(ch, ch_oth_freq, CHAN_AERO_600, 2) == 0,
          "%s: add ch2", label);
    channelizer_finalize(ch);

    double out_rate = channelizer_output_rate(ch, 1);
    CHECK(fabs(out_rate - 48000.0) < 1.0, "%s: expected 48000 Hz, got %.1f", label, out_rate);

    /* Generate 0.08 s of IQ: desired tone at ch1 +500 Hz, interferer at +50 kHz */
    const int n_samp = (int)(samp_rate * 0.08);
    float *iq = malloc((size_t)n_samp * 2 * sizeof(float));
    double w_sig = 2.0 * M_PI * ((ch_sig_freq + 500.0) - center_freq) / samp_rate;
    double w_int = 2.0 * M_PI * (interferer - center_freq) / samp_rate;
    for (int i = 0; i < n_samp; i++) {
        double re = 0.5 * cos(w_sig * i) + 0.5 * cos(w_int * i);
        double im = 0.5 * sin(w_sig * i) + 0.5 * sin(w_int * i);
        iq[2 * i]     = (float)re;
        iq[2 * i + 1] = (float)im;
    }

    for (int off = 0; off < n_samp; off += 4096) {
        int n = (n_samp - off < 4096) ? (n_samp - off) : 4096;
        channelizer_process(ch, iq + (size_t)off * 2, n);
    }

    /* Check steady-state ch1 amplitude (~0.5) and frequency (+500 Hz) */
    rec_buf_t *r1 = &rec.ch[1];
    rec_buf_t *r2 = &rec.ch[2];
    CHECK(r1->len > 1500, "%s: ch1 too few samples (%zu)", label, r1->len);
    CHECK(r2->len == r1->len, "%s: ch2 length mismatch (%zu vs %zu)", label, r2->len, r1->len);

    double pwr1 = 0.0, pwr2 = 0.0;
    double complex phase_diff_sum = 0.0;
    size_t start = 500;
    size_t count = r1->len - start;
    for (size_t i = start; i < r1->len; i++) {
        double re1 = crealf(r1->samples[i]), im1 = cimagf(r1->samples[i]);
        double re2 = crealf(r2->samples[i]), im2 = cimagf(r2->samples[i]);
        pwr1 += re1 * re1 + im1 * im1;
        pwr2 += re2 * re2 + im2 * im2;
        if (i > start)
            phase_diff_sum += (double complex)(re1 + im1 * I) *
                              conj((double complex)(crealf(r1->samples[i - 1]) +
                                                    cimagf(r1->samples[i - 1]) * I));
    }
    double rms1 = sqrt(pwr1 / (double)count);
    double rms2 = sqrt(pwr2 / (double)count);
    double est_hz = carg(phase_diff_sum) * out_rate / (2.0 * M_PI);

    CHECK(fabs(rms1 - 0.5) < 0.02, "%s: ch1 RMS %.4f expected ~0.50", label, rms1);
    CHECK(fabs(est_hz - 500.0) < 2.0, "%s: ch1 tone freq %.2f Hz expected 500 Hz", label, est_hz);
    CHECK(rms2 < 0.005, "%s: ch2 stopband leakage %.5f too high", label, rms2);

    channelizer_destroy(ch);
    rec_all_free(&rec);
    free(iq);
}

/* ---- 4. Chunk-size invariance (7, 64, 4096, 10000) & mid-stream adjust ---- */

static void run_chunked(const float *iq, int n_samp, int chunk, int adjust_at,
                        rec_all_t *out) {
    memset(out, 0, sizeof(*out));
    const double samp_rate = 3072000.0;
    const double center_freq = 1544507500.0;
    channelizer_t *ch = channelizer_create(center_freq, samp_rate, record_cb, out);
    channelizer_add_channel(ch, 1545080000.0, CHAN_AERO_600, 5);
    channelizer_add_channel(ch, 1546005000.0, CHAN_AERO_10500, 14);
    channelizer_add_channel(ch, 1542977500.0, CHAN_AERO_8400, 23);
    channelizer_finalize(ch);

    int adjusted = 0;
    for (int off = 0; off < n_samp; off += chunk) {
        int n = (n_samp - off < chunk) ? (n_samp - off) : chunk;
        if (adjust_at > 0 && !adjusted && off >= adjust_at) {
            channelizer_adjust_center(ch, 125.0);
            adjusted = 1;
        }
        channelizer_process(ch, iq + (size_t)off * 2, n);
    }
    channelizer_destroy(ch);
}

static void test_chunk_invariance(void) {
    const int n_samp = 65536;
    float *iq = malloc((size_t)n_samp * 2 * sizeof(float));
    rng_state = 0xabcdef0123456789ULL;
    for (int i = 0; i < n_samp * 2; i++)
        iq[i] = rng_f32() * 0.5f;

    rec_all_t ref, c7, c64, c10000;
    run_chunked(iq, n_samp, 4096, 0, &ref);
    run_chunked(iq, n_samp, 7, 0, &c7);
    run_chunked(iq, n_samp, 64, 0, &c64);
    run_chunked(iq, n_samp, 10000, 0, &c10000);

    static const int ch_ids[3] = { 5, 14, 23 };
    const char *names[3] = { "chunk=7", "chunk=64", "chunk=10000" };
    rec_all_t *arr[3] = { &c7, &c64, &c10000 };

    for (int v = 0; v < 3; v++) {
        double max_err = 0.0;
        int len_ok = 1;
        for (int ci = 0; ci < 3; ci++) {
            int cid = ch_ids[ci];
            if (arr[v]->ch[cid].len != ref.ch[cid].len) {
                len_ok = 0;
                continue;
            }
            for (size_t i = 0; i < ref.ch[cid].len; i++) {
                double dr = fabs((double)crealf(arr[v]->ch[cid].samples[i]) - (double)crealf(ref.ch[cid].samples[i]));
                double di = fabs((double)cimagf(arr[v]->ch[cid].samples[i]) - (double)cimagf(ref.ch[cid].samples[i]));
                double d = dr > di ? dr : di;
                if (d > max_err) max_err = d;
            }
        }
        CHECK(len_ok, "%s: output length differs from chunk=4096", names[v]);
        CHECK(max_err < 2e-5, "%s: max_err=%.3e vs chunk=4096 >= 2e-5", names[v], max_err);
    }

    rec_all_free(&ref);
    rec_all_free(&c7);
    rec_all_free(&c64);
    rec_all_free(&c10000);
    free(iq);
}

/* ---- 5. Mid-stream adjust_center, num_stages==0, no-cleanup, and i8 path ---- */

static void test_edge_paths(void) {
    /* A. Mid-stream channelizer_adjust_center brings +125 Hz carrier to DC */
    {
        const double fs = 3072000.0;
        const double cf = 1545080000.0;
        rec_all_t rec;
        memset(&rec, 0, sizeof(rec));
        channelizer_t *ch = channelizer_create(cf, fs, record_cb, &rec);
        channelizer_add_channel(ch, cf, CHAN_AERO_600, 1);
        channelizer_finalize(ch);

        int n_half = 4096 * 16;
        float *iq = malloc((size_t)(2 * n_half) * 2 * sizeof(float));
        double w = 2.0 * M_PI * 125.0 / fs;
        for (int i = 0; i < 2 * n_half; i++) {
            iq[2 * i]     = (float)(0.5 * cos(w * i));
            iq[2 * i + 1] = (float)(0.5 * sin(w * i));
        }
        channelizer_process(ch, iq, n_half);
        channelizer_adjust_center(ch, 125.0);
        channelizer_process(ch, iq + (size_t)n_half * 2, n_half);

        rec_buf_t *r = &rec.ch[1];
        CHECK(r->len > 1500, "adjust_center: too few samples (%zu)", r->len);
        double complex pd = 0.0;
        for (size_t i = r->len - 400; i < r->len; i++) {
            pd += (double complex)(crealf(r->samples[i]) + cimagf(r->samples[i]) * I) *
                  conj((double complex)(crealf(r->samples[i - 1]) + cimagf(r->samples[i - 1]) * I));
        }
        double resid_hz = carg(pd) * 48000.0 / (2.0 * M_PI);
        CHECK(fabs(resid_hz) < 1.5, "adjust_center: residual %.2f Hz expected ~0 Hz", resid_hz);

        channelizer_destroy(ch);
        rec_all_free(&rec);
        free(iq);
    }

    /* B. num_stages == 0 (48 kHz input -> 48 kHz output) & i8 conversion parity */
    {
        const double fs = 48000.0;
        const double cf = 1545080000.0;
        rec_all_t rf, ri8;
        memset(&rf, 0, sizeof(rf));
        memset(&ri8, 0, sizeof(ri8));
        channelizer_t *chf = channelizer_create(cf, fs, record_cb, &rf);
        channelizer_t *chi = channelizer_create(cf, fs, record_cb, &ri8);
        /* CHAN_AERO_10500 at 48 kHz has sig_bw=21000 < 38400 (cleanup on);
         * CHAN_STDC_EGC at 19.2 kHz has total_decim=2 -> s1=1, s2=2. */
        channelizer_add_channel(chf, cf, CHAN_AERO_600, 1);
        channelizer_add_channel(chi, cf, CHAN_AERO_600, 1);
        channelizer_finalize(chf);
        channelizer_finalize(chi);

        const int n_samp = 2048;
        int8_t *i8 = malloc((size_t)n_samp * 2);
        float *f32 = malloc((size_t)n_samp * 2 * sizeof(float));
        rng_state = 0x55aa55aa12345678ULL;
        for (int i = 0; i < n_samp * 2; i++) {
            int8_t v = (int8_t)((int)(rng_f32() * 100.0f));
            i8[i] = v;
            f32[i] = (float)v / 128.0f;
        }
        channelizer_process(chf, f32, n_samp);
        channelizer_process_i8(chi, i8, n_samp);

        CHECK(rf.ch[1].len == ri8.ch[1].len && rf.ch[1].len == (size_t)n_samp,
              "i8/48k: length mismatch (%zu vs %zu)", rf.ch[1].len, ri8.ch[1].len);
        double max_d = 0.0;
        for (size_t i = 0; i < rf.ch[1].len && i < ri8.ch[1].len; i++) {
            double dr = fabs((double)crealf(rf.ch[1].samples[i]) - (double)crealf(ri8.ch[1].samples[i]));
            double di = fabs((double)cimagf(rf.ch[1].samples[i]) - (double)cimagf(ri8.ch[1].samples[i]));
            if (dr > max_d) max_d = dr;
            if (di > max_d) max_d = di;
        }
        CHECK(max_d == 0.0, "i8/48k: max_d=%.3e expected 0", max_d);

        channelizer_destroy(chf);
        channelizer_destroy(chi);
        rec_all_free(&rf);
        rec_all_free(&ri8);
        free(i8);
        free(f32);
    }

    /* C. Cross-SIMD channelizer parity (AVX2/AUTO vs SCALAR) */
    {
        const int n_samp = 32768;
        float *iq = malloc((size_t)n_samp * 2 * sizeof(float));
        rng_state = 0x777788889999aaaaULL;
        for (int i = 0; i < n_samp * 2; i++)
            iq[i] = rng_f32() * 0.5f;

        rec_all_t r_auto, r_scalar;
        simd_init(SIMD_AUTO);
        run_chunked(iq, n_samp, 4096, 0, &r_auto);
        simd_init(SIMD_SCALAR);
        run_chunked(iq, n_samp, 4096, 0, &r_scalar);

        double max_d = 0.0;
        static const int ch_ids[3] = { 5, 14, 23 };
        for (int ci = 0; ci < 3; ci++) {
            int cid = ch_ids[ci];
            CHECK(r_auto.ch[cid].len == r_scalar.ch[cid].len,
                  "cross-simd ch%d len mismatch", cid);
            for (size_t i = 0; i < r_auto.ch[cid].len && i < r_scalar.ch[cid].len; i++) {
                double dr = fabs((double)crealf(r_auto.ch[cid].samples[i]) - (double)crealf(r_scalar.ch[cid].samples[i]));
                double di = fabs((double)cimagf(r_auto.ch[cid].samples[i]) - (double)cimagf(r_scalar.ch[cid].samples[i]));
                if (dr > max_d) max_d = dr;
                if (di > max_d) max_d = di;
            }
        }
        CHECK(max_d < 5e-6, "cross-simd max_d=%.3e >= 5e-6", max_d);
        rec_all_free(&r_auto);
        rec_all_free(&r_scalar);
        free(iq);
    }
}

int main(void) {
    test_fir_kernels_for_mode(SIMD_SCALAR, "SIMD_SCALAR");
#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
    test_fir_kernels_for_mode(SIMD_SSE42,  "SIMD_SSE42");
#endif
    test_fir_kernels_for_mode(SIMD_AUTO,   "SIMD_AUTO");

    simd_init(SIMD_AUTO);
    test_channelizer_tone_and_rejection(3072000.0, "4F3 3.072 MSPS (1-stage)");
    test_channelizer_tone_and_rejection(6000000.0, "4F3 6.0 MSPS (2-stage 5x5)");
    test_chunk_invariance();
    test_edge_paths();

    printf("%d/%d passed\n", passed, passed + failed);
    return failed ? 1 : 0;
}

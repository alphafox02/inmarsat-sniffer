/*
 * AVX2 + FMA SIMD kernel implementations
 *
 * This file is compiled with -mavx2 -mfma flags.
 * All functions match the signatures in simd_kernels.h.
 *
 * Complex float layout: interleaved [re0, im0, re1, im1, ...]
 * AVX2 __m256 holds 8 floats = 4 complex values.
 *
 * Copyright (c) 2026 CEMAXECUTER LLC
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <immintrin.h>
#include <complex.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "simd_kernels.h"

/* ---- Complex FIR filter (real taps * complex input) ----
 *
 * Strategy: Process 16 complex outputs at a time across 4 independent __m256
 * accumulators sharing each broadcast tap to hide FMA latency (0 ULP identical
 * to the 4-output loop), then 4-output and scalar tails.
 */
void avx2_fir_ccf(const float *taps, int ntaps,
                   const float complex *in, float complex *out, int n) {
    const float *inp = (const float *)in;
    float *outp = (float *)out;

    int i = 0;
    /* Process 16 complex outputs (4 x __m256) per iteration */
    for (; i + 15 < n; i += 16) {
        __m256 acc0 = _mm256_setzero_ps();
        __m256 acc1 = _mm256_setzero_ps();
        __m256 acc2 = _mm256_setzero_ps();
        __m256 acc3 = _mm256_setzero_ps();
        for (int k = 0; k < ntaps; k++) {
            __m256 coeff = _mm256_set1_ps(taps[k]);
            const float *p = &inp[(i + k) * 2];
            acc0 = _mm256_fmadd_ps(coeff, _mm256_loadu_ps(p),      acc0);
            acc1 = _mm256_fmadd_ps(coeff, _mm256_loadu_ps(p + 8),  acc1);
            acc2 = _mm256_fmadd_ps(coeff, _mm256_loadu_ps(p + 16), acc2);
            acc3 = _mm256_fmadd_ps(coeff, _mm256_loadu_ps(p + 24), acc3);
        }
        _mm256_storeu_ps(&outp[i * 2],      acc0);
        _mm256_storeu_ps(&outp[i * 2 + 8],  acc1);
        _mm256_storeu_ps(&outp[i * 2 + 16], acc2);
        _mm256_storeu_ps(&outp[i * 2 + 24], acc3);
    }

    /* Process 4 complex outputs per iteration */
    for (; i + 3 < n; i += 4) {
        __m256 acc = _mm256_setzero_ps();
        for (int k = 0; k < ntaps; k++) {
            __m256 coeff = _mm256_set1_ps(taps[k]);
            __m256 data = _mm256_loadu_ps(&inp[(i + k) * 2]);
            acc = _mm256_fmadd_ps(coeff, data, acc);
        }
        _mm256_storeu_ps(&outp[i * 2], acc);
    }

    /* Scalar tail */
    for (; i < n; i++) {
        float acc_re = 0, acc_im = 0;
        for (int k = 0; k < ntaps; k++) {
            acc_re += taps[k] * inp[(i + k) * 2];
            acc_im += taps[k] * inp[(i + k) * 2 + 1];
        }
        outp[i * 2] = acc_re;
        outp[i * 2 + 1] = acc_im;
    }
}

/* ---- Decimating complex FIR ----
 *
 * Vectorize inner tap loop 4 taps (4 complex values = 8 floats) at a time.
 * Main loop processes 4 output samples simultaneously, unpacking each 4-tap
 * coefficient vector once across 4 independent __m256 FMA accumulators to hide
 * FMA latency while preserving the exact per-output accumulation order.
 */
static inline void avx2_hsum_complex(__m256 acc, float *out_re, float *out_im) {
    /* acc = [re0,im0,re1,im1 | re2,im2,re3,im3] */
    __m128 lo = _mm256_castps256_ps128(acc);
    __m128 hi = _mm256_extractf128_ps(acc, 1);
    __m128 sum = _mm_add_ps(lo, hi);  /* [re0+re2, im0+im2, re1+re3, im1+im3] */
    __m128 pair_hi = _mm_shuffle_ps(sum, sum, _MM_SHUFFLE(3, 2, 3, 2));
    __m128 result = _mm_add_ps(sum, pair_hi);
    *out_re = _mm_cvtss_f32(result);
    *out_im = _mm_cvtss_f32(_mm_shuffle_ps(result, result, 1));
}

void avx2_fir_ccf_dec(const float *taps, int ntaps,
                       const float complex *in, float complex *out,
                       int n_out, int decimation) {
    const float *inp = (const float *)in;
    float *outp = (float *)out;
    const size_t stride = (size_t)decimation * 2;
    int i = 0;

    for (; i + 3 < n_out; i += 4) {
        const float *p0 = &inp[(size_t)i * stride];
        const float *p1 = p0 + stride;
        const float *p2 = p1 + stride;
        const float *p3 = p2 + stride;

        __m256 acc0 = _mm256_setzero_ps();
        __m256 acc1 = _mm256_setzero_ps();
        __m256 acc2 = _mm256_setzero_ps();
        __m256 acc3 = _mm256_setzero_ps();
        int k = 0;

        for (; k + 3 < ntaps; k += 4) {
            __m128 t4 = _mm_loadu_ps(&taps[k]);
            __m128 lo_pair = _mm_unpacklo_ps(t4, t4);
            __m128 hi_pair = _mm_unpackhi_ps(t4, t4);
            __m256 coeff = _mm256_set_m128(hi_pair, lo_pair);

            acc0 = _mm256_fmadd_ps(coeff, _mm256_loadu_ps(&p0[k * 2]), acc0);
            acc1 = _mm256_fmadd_ps(coeff, _mm256_loadu_ps(&p1[k * 2]), acc1);
            acc2 = _mm256_fmadd_ps(coeff, _mm256_loadu_ps(&p2[k * 2]), acc2);
            acc3 = _mm256_fmadd_ps(coeff, _mm256_loadu_ps(&p3[k * 2]), acc3);
        }

        float r0, im0, r1, im1, r2, im2, r3, im3;
        avx2_hsum_complex(acc0, &r0, &im0);
        avx2_hsum_complex(acc1, &r1, &im1);
        avx2_hsum_complex(acc2, &r2, &im2);
        avx2_hsum_complex(acc3, &r3, &im3);

        for (; k < ntaps; k++) {
            float tk = taps[k];
            r0  += tk * p0[k * 2];
            im0 += tk * p0[k * 2 + 1];
            r1  += tk * p1[k * 2];
            im1 += tk * p1[k * 2 + 1];
            r2  += tk * p2[k * 2];
            im2 += tk * p2[k * 2 + 1];
            r3  += tk * p3[k * 2];
            im3 += tk * p3[k * 2 + 1];
        }

        outp[(i + 0) * 2]     = r0;
        outp[(i + 0) * 2 + 1] = im0;
        outp[(i + 1) * 2]     = r1;
        outp[(i + 1) * 2 + 1] = im1;
        outp[(i + 2) * 2]     = r2;
        outp[(i + 2) * 2 + 1] = im2;
        outp[(i + 3) * 2]     = r3;
        outp[(i + 3) * 2 + 1] = im3;
    }

    for (; i < n_out; i++) {
        const float *p = &inp[(size_t)i * stride];
        __m256 acc = _mm256_setzero_ps();
        int k = 0;

        for (; k + 3 < ntaps; k += 4) {
            __m256 data = _mm256_loadu_ps(&p[k * 2]);
            __m128 t4 = _mm_loadu_ps(&taps[k]);
            __m128 lo_pair = _mm_unpacklo_ps(t4, t4);
            __m128 hi_pair = _mm_unpackhi_ps(t4, t4);
            __m256 coeff = _mm256_set_m128(hi_pair, lo_pair);
            acc = _mm256_fmadd_ps(coeff, data, acc);
        }

        float acc_re, acc_im;
        avx2_hsum_complex(acc, &acc_re, &acc_im);

        for (; k < ntaps; k++) {
            acc_re += taps[k] * p[k * 2];
            acc_im += taps[k] * p[k * 2 + 1];
        }

        outp[i * 2] = acc_re;
        outp[i * 2 + 1] = acc_im;
    }
}

/* ---- Real FIR filter ----
 *
 * Process 8 outputs at a time. For each tap, broadcast coefficient,
 * load 8 input values, FMA into 8 accumulators.
 */
void avx2_fir_fff(const float *taps, int ntaps,
                   const float *in, float *out, int n) {
    int i = 0;
    /* Process 8 outputs per iteration */
    for (; i + 7 < n; i += 8) {
        __m256 acc = _mm256_setzero_ps();
        for (int k = 0; k < ntaps; k++) {
            __m256 coeff = _mm256_set1_ps(taps[k]);
            __m256 data = _mm256_loadu_ps(&in[i + k]);
            acc = _mm256_fmadd_ps(coeff, data, acc);
        }
        _mm256_storeu_ps(&out[i], acc);
    }

    /* Scalar tail */
    for (; i < n; i++) {
        float acc = 0;
        for (int k = 0; k < ntaps; k++)
            acc += taps[k] * in[i + k];
        out[i] = acc;
    }
}

/* ---- Window multiply: complex * real ----
 *
 * Load 4 complex (8 floats), duplicate 4 window values to 8 lanes
 * [w0,w0,w1,w1,w2,w2,w3,w3], multiply.
 */
void avx2_window_cf(const float complex *samples, const float *window,
                     float complex *out, int n) {
    const float *sp = (const float *)samples;
    float *op = (float *)out;
    int i = 0;

    for (; i + 3 < n; i += 4) {
        __m256 data = _mm256_loadu_ps(&sp[i * 2]);
        /* Load 4 window values and interleave: [w0,w0,w1,w1,w2,w2,w3,w3] */
        __m128 w4 = _mm_loadu_ps(&window[i]);
        __m128 lo = _mm_unpacklo_ps(w4, w4);
        __m128 hi = _mm_unpackhi_ps(w4, w4);
        __m256 coeff = _mm256_set_m128(hi, lo);
        __m256 result = _mm256_mul_ps(data, coeff);
        _mm256_storeu_ps(&op[i * 2], result);
    }

    /* Scalar tail */
    for (; i < n; i++)
        out[i] = samples[i] * window[i];
}

/* ---- fftshift + magnitude-squared ----
 *
 * Input:  fft_out[0..fft_size-1] (complex)
 * Output: mag_shifted[0..fft_size-1] (float)
 *
 * mag_shifted[i] = |fft_out[half+i]|^2  for i < half
 * mag_shifted[half+i] = |fft_out[i]|^2  for i < half
 *
 * Process 4 complex -> 4 magnitudes per iteration.
 */
void avx2_fftshift_mag(const float complex *fft_out,
                        float *mag_shifted, int fft_size) {
    int half = fft_size / 2;
    const float *fp = (const float *)fft_out;
    int i = 0;

    for (; i + 3 < half; i += 4) {
        /* Positive freqs: fft_out[half+i..half+i+3] -> mag_shifted[i..i+3] */
        __m256 pos = _mm256_loadu_ps(&fp[(half + i) * 2]);
        /* Deinterleave: [re0,im0,re1,im1,re2,im2,re3,im3] ->
         * [re0,re1,re2,re3 | im0,im1,im2,im3] */
        __m256i idx_re = _mm256_setr_epi32(0, 2, 4, 6, 1, 3, 5, 7);
        __m256 deint = _mm256_permutevar8x32_ps(pos, idx_re);
        /* deint = [re0,re1,re2,re3 | im0,im1,im2,im3] */
        __m128 re_lo = _mm256_castps256_ps128(deint);
        __m128 im_lo = _mm256_extractf128_ps(deint, 1);
        __m128 mag_pos = _mm_fmadd_ps(re_lo, re_lo,
                                       _mm_mul_ps(im_lo, im_lo));
        _mm_storeu_ps(&mag_shifted[i], mag_pos);

        /* Negative freqs: fft_out[i..i+3] -> mag_shifted[half+i..half+i+3] */
        __m256 neg = _mm256_loadu_ps(&fp[i * 2]);
        __m256 deint_n = _mm256_permutevar8x32_ps(neg, idx_re);
        __m128 re_n = _mm256_castps256_ps128(deint_n);
        __m128 im_n = _mm256_extractf128_ps(deint_n, 1);
        __m128 mag_neg = _mm_fmadd_ps(re_n, re_n,
                                       _mm_mul_ps(im_n, im_n));
        _mm_storeu_ps(&mag_shifted[half + i], mag_neg);
    }

    /* Scalar tail */
    for (; i < half; i++) {
        float re, im;
        re = crealf(fft_out[half + i]);
        im = cimagf(fft_out[half + i]);
        mag_shifted[i] = re * re + im * im;

        re = crealf(fft_out[i]);
        im = cimagf(fft_out[i]);
        mag_shifted[half + i] = re * re + im * im;
    }
}

/* ---- Baseline update: sum[i] = sum[i] - old[i] + new[i] ---- */
void avx2_baseline_update(float *sum, const float *old_hist,
                           const float *new_mag, int n) {
    int i = 0;
    for (; i + 7 < n; i += 8) {
        __m256 s = _mm256_loadu_ps(&sum[i]);
        __m256 o = _mm256_loadu_ps(&old_hist[i]);
        __m256 m = _mm256_loadu_ps(&new_mag[i]);
        s = _mm256_sub_ps(s, o);
        s = _mm256_add_ps(s, m);
        _mm256_storeu_ps(&sum[i], s);
    }
    for (; i < n; i++) {
        sum[i] -= old_hist[i];
        sum[i] += new_mag[i];
    }
}

/* ---- Relative magnitude with zero check ---- */
void avx2_relative_mag(const float *mag, const float *baseline,
                        float *out, int n) {
    __m256 zero = _mm256_setzero_ps();
    int i = 0;
    for (; i + 7 < n; i += 8) {
        __m256 m = _mm256_loadu_ps(&mag[i]);
        __m256 b = _mm256_loadu_ps(&baseline[i]);
        __m256 mask = _mm256_cmp_ps(b, zero, _CMP_GT_OQ);
        __m256 div = _mm256_div_ps(m, b);
        __m256 result = _mm256_and_ps(div, mask);
        _mm256_storeu_ps(&out[i], result);
    }
    for (; i < n; i++) {
        if (baseline[i] > 0)
            out[i] = mag[i] / baseline[i];
        else
            out[i] = 0;
    }
}

/* ---- int8 IQ -> float complex ----
 *
 * Load 16 int8 values (8 IQ pairs), sign-extend to int32,
 * convert to float, multiply by 1/128.
 */
void avx2_convert_i8_cf(const int8_t *iq, float complex *out, size_t n) {
    float *outp = (float *)out;
    __m256 scale = _mm256_set1_ps(1.0f / 128.0f);
    size_t i = 0;

    /* Process 8 complex samples (16 int8 values) per iteration */
    for (; i + 7 < n; i += 8) {
        /* Load 16 bytes (8 IQ pairs) */
        __m128i bytes = _mm_loadu_si128((const __m128i *)&iq[i * 2]);

        /* Sign-extend lower 8 bytes to 32-bit ints */
        __m128i lo8 = bytes;
        __m256i lo32 = _mm256_cvtepi8_epi32(lo8);
        __m256 lo_f = _mm256_cvtepi32_ps(lo32);
        __m256 lo_scaled = _mm256_mul_ps(lo_f, scale);
        _mm256_storeu_ps(&outp[i * 2], lo_scaled);

        /* Sign-extend upper 8 bytes */
        __m128i hi8 = _mm_srli_si128(bytes, 8);
        __m256i hi32 = _mm256_cvtepi8_epi32(hi8);
        __m256 hi_f = _mm256_cvtepi32_ps(hi32);
        __m256 hi_scaled = _mm256_mul_ps(hi_f, scale);
        _mm256_storeu_ps(&outp[(i + 4) * 2], hi_scaled);
    }

    /* Scalar tail */
    for (; i < n; i++) {
        outp[i * 2] = iq[2 * i] / 128.0f;
        outp[i * 2 + 1] = iq[2 * i + 1] / 128.0f;
    }
}

/* ---- Magnitude-squared of complex array ---- */
void avx2_mag_squared(const float complex *in, float *out, int n) {
    const float *inp = (const float *)in;
    __m256i idx_re = _mm256_setr_epi32(0, 2, 4, 6, 1, 3, 5, 7);
    int i = 0;

    for (; i + 3 < n; i += 4) {
        __m256 data = _mm256_loadu_ps(&inp[i * 2]);
        __m256 deint = _mm256_permutevar8x32_ps(data, idx_re);
        __m128 re = _mm256_castps256_ps128(deint);
        __m128 im = _mm256_extractf128_ps(deint, 1);
        __m128 mag = _mm_fmadd_ps(re, re, _mm_mul_ps(im, im));
        _mm_storeu_ps(&out[i], mag);
    }

    for (; i < n; i++) {
        float re = inp[i * 2];
        float im = inp[i * 2 + 1];
        out[i] = re * re + im * im;
    }
}

/* ---- Find max float ---- */
float avx2_max_float(const float *in, int n) {
    __m256 vmax = _mm256_set1_ps(-1e30f);
    int i = 0;
    for (; i + 7 < n; i += 8) {
        __m256 v = _mm256_loadu_ps(&in[i]);
        vmax = _mm256_max_ps(vmax, v);
    }
    /* Horizontal max */
    __m128 lo = _mm256_castps256_ps128(vmax);
    __m128 hi = _mm256_extractf128_ps(vmax, 1);
    __m128 mx = _mm_max_ps(lo, hi);
    mx = _mm_max_ps(mx, _mm_shuffle_ps(mx, mx, _MM_SHUFFLE(1, 0, 3, 2)));
    mx = _mm_max_ps(mx, _mm_shuffle_ps(mx, mx, _MM_SHUFFLE(0, 1, 0, 1)));
    float max_val = _mm_cvtss_f32(mx);
    /* Scalar tail */
    for (; i < n; i++) {
        if (in[i] > max_val) max_val = in[i];
    }
    return max_val;
}

/* ---- Complex square with window: out[i] = in[i]^2 * window[i] ----
 *
 * (a+bi)^2 = (a^2 - b^2) + (2ab)i
 * Then multiply by real window value.
 */
void avx2_csquare_window(const float complex *in, const float *window,
                          float complex *out, int n) {
    const float *inp = (const float *)in;
    float *outp = (float *)out;
    int i = 0;

    for (; i + 3 < n; i += 4) {
        __m256 data = _mm256_loadu_ps(&inp[i * 2]);
        /* data = [re0,im0,re1,im1,re2,im2,re3,im3] */

        /* Separate re and im */
        __m256i idx = _mm256_setr_epi32(0, 2, 4, 6, 1, 3, 5, 7);
        __m256 deint = _mm256_permutevar8x32_ps(data, idx);
        __m128 re = _mm256_castps256_ps128(deint);     /* [re0,re1,re2,re3] */
        __m128 im = _mm256_extractf128_ps(deint, 1);   /* [im0,im1,im2,im3] */

        /* sq_re = re*re - im*im */
        __m128 re2 = _mm_mul_ps(re, re);
        __m128 im2 = _mm_mul_ps(im, im);
        __m128 sq_re = _mm_sub_ps(re2, im2);

        /* sq_im = 2*re*im */
        __m128 two = _mm_set1_ps(2.0f);
        __m128 sq_im = _mm_mul_ps(two, _mm_mul_ps(re, im));

        /* Multiply by window */
        __m128 w = _mm_loadu_ps(&window[i]);
        sq_re = _mm_mul_ps(sq_re, w);
        sq_im = _mm_mul_ps(sq_im, w);

        /* Interleave back: [sq_re0, sq_im0, sq_re1, sq_im1, ...] */
        __m128 lo = _mm_unpacklo_ps(sq_re, sq_im);
        __m128 hi = _mm_unpackhi_ps(sq_re, sq_im);
        _mm_storeu_ps(&outp[i * 2], lo);
        _mm_storeu_ps(&outp[i * 2 + 4], hi);
    }

    for (; i < n; i++) {
        float a = inp[i * 2];
        float b = inp[i * 2 + 1];
        outp[i * 2] = (a * a - b * b) * window[i];
        outp[i * 2 + 1] = (2.0f * a * b) * window[i];
    }
}

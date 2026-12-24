// SPDX-License-Identifier: AGPL-3.0-or-later
#include "fft.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static unsigned bit_reverse(unsigned x)
{
    unsigned r = 0;
    for (int i = 0; i < SDR_FFT_LOG2_N; i++) {
        r = (r << 1) | (x & 1u);
        x >>= 1;
    }
    return r;
}

void sdr_fft_init(sdr_fft_t *f)
{
    double wsum = 0.0;
    for (int i = 0; i < SDR_FFT_N; i++) {
        double w = 0.5 * (1.0 - cos((2.0 * M_PI * i) / (double)SDR_FFT_N));
        f->win[i] = (float)w;
        wsum += w;
    }
    for (int i = 0; i < SDR_FFT_N / 2; i++) {
        double ang = (-2.0 * M_PI * i) / (double)SDR_FFT_N;
        f->cos_lut[i] = (float)cos(ang);
        f->sin_lut[i] = (float)sin(ang);
    }
    /* Full-scale int8 amplitude is 127.0; divide FFT magnitude^2 by (127 * wsum)^2. */
    double denom = 127.0 * wsum;
    f->win_norm = (float)(1.0 / (denom * denom));
}

void sdr_fft_compute(const sdr_fft_t *f, const int8_t *iq, float out_pwr[SDR_FFT_N])
{
    /* Subtract segment DC mean before windowing to suppress zero-IF LO/DC spikes. */
    float mean_i = 0.0f, mean_q = 0.0f;
    for (unsigned i = 0; i < SDR_FFT_N; i++) {
        mean_i += (float)iq[2u * i];
        mean_q += (float)iq[2u * i + 1u];
    }
    mean_i /= (float)SDR_FFT_N;
    mean_q /= (float)SDR_FFT_N;

    float re[SDR_FFT_N], im[SDR_FFT_N];
    for (unsigned i = 0; i < SDR_FFT_N; i++) {
        unsigned j = bit_reverse(i);
        float w = f->win[i];
        re[j] = ((float)iq[2u * i] - mean_i) * w;
        im[j] = ((float)iq[2u * i + 1u] - mean_q) * w;
    }

    for (unsigned len = 2; len <= SDR_FFT_N; len <<= 1) {
        unsigned half = len >> 1;
        unsigned step = SDR_FFT_N / len;
        for (unsigned base = 0; base < SDR_FFT_N; base += len) {
            for (unsigned k = 0; k < half; k++) {
                float wr = f->cos_lut[k * step];
                float wi = f->sin_lut[k * step];
                unsigned a = base + k;
                unsigned b = a + half;
                float tr = wr * re[b] - wi * im[b];
                float ti = wr * im[b] + wi * re[b];
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
    }

    /* FFT-shift: [N/2..N-1] -> [0..N/2-1], [0..N/2-1] -> [N/2..N-1] */
    const float norm = f->win_norm;
    for (unsigned i = 0; i < SDR_FFT_N; i++) {
        unsigned dst = (i + SDR_FFT_N / 2u) & (SDR_FFT_N - 1u);
        out_pwr[dst] = (re[i] * re[i] + im[i] * im[i]) * norm;
    }
}

int sdr_fft_welch_iq8(const sdr_fft_t *f,
                      const int8_t *iq,
                      size_t n_samples,
                      float out_dbm[SDR_FFT_N],
                      int gain_db,
                      int up_bits)
{
    if (!f || !iq || !out_dbm || n_samples < SDR_FFT_N) return 0;

    float acc[SDR_FFT_N];
    float tmp[SDR_FFT_N];
    memset(acc, 0, sizeof acc);

    const size_t hop = SDR_FFT_N / 2u; /* 50% overlap */
    int segs = 0;
    for (size_t off = 0; off + SDR_FFT_N <= n_samples; off += hop) {
        sdr_fft_compute(f, iq + off * 2u, tmp);
        for (int i = 0; i < SDR_FFT_N; i++) acc[i] += tmp[i];
        segs++;
    }
    if (segs == 0) return 0;

    const float inv_segs = 1.0f / (float)segs;
    const float cal_db = -(float)gain_db - 6.0205999f * (float)up_bits - SDR_DBM_REF_OFFSET;
    for (int i = 0; i < SDR_FFT_N; i++) {
        float p = acc[i] * inv_segs;
        float dbm = (p > 1e-12f) ? (10.0f * log10f(p) + cal_db) : SDR_DBM_FLOOR;
        if (dbm < SDR_DBM_FLOOR) dbm = SDR_DBM_FLOOR;
        out_dbm[i] = dbm;
    }
    /* Interpolate center DC bin +/-1 (Hann window skirt) from neighbors to eliminate LO leakage. */
    const int dc = SDR_FFT_N / 2;
    const float lo = out_dbm[dc - 2], hi = out_dbm[dc + 2];
    out_dbm[dc - 1] = lo + 0.25f * (hi - lo);
    out_dbm[dc]     = lo + 0.50f * (hi - lo);
    out_dbm[dc + 1] = lo + 0.75f * (hi - lo);
    return segs;
}

void sdr_fft_bin_slices(const float bins_dbm[SDR_FFT_N],
                        float *out_slices,
                        int n_slices,
                        float span_mhz)
{
    if (!bins_dbm || !out_slices || n_slices <= 0 || span_mhz <= 0.0f) return;

    const float fs_mhz = (float)SDR_SAMPLE_RATE_HZ / 1e6f; /* 15.36 MHz */
    if (span_mhz > fs_mhz) span_mhz = fs_mhz;

    const float f_start = -0.5f * span_mhz;
    const float df_slice = span_mhz / (float)n_slices;
    const float bin_mhz = (float)SDR_FFT_BIN_HZ / 1e6f; /* 0.06 MHz */

    for (int s = 0; s < n_slices; s++) {
        float lo_mhz = f_start + (float)s * df_slice;
        float hi_mhz = lo_mhz + df_slice;
        int b0 = (int)floorf((lo_mhz / bin_mhz) + (float)(SDR_FFT_N / 2));
        int b1 = (int)ceilf((hi_mhz / bin_mhz) + (float)(SDR_FFT_N / 2));
        if (b0 < 0) b0 = 0;
        if (b1 > SDR_FFT_N) b1 = SDR_FFT_N;
        if (b1 <= b0) b1 = b0 + 1;

        double psum = 0.0;
        int cnt = 0;
        for (int b = b0; b < b1 && b < SDR_FFT_N; b++) {
            psum += pow(10.0, (double)bins_dbm[b] / 10.0);
            cnt++;
        }
        float dbm = (cnt > 0 && psum > 1e-15)
                  ? (float)(10.0 * log10(psum / (double)cnt))
                  : SDR_DBM_FLOOR;
        if (dbm < SDR_DBM_FLOOR) dbm = SDR_DBM_FLOOR;
        out_slices[s] = dbm;
    }
}

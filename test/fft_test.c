// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host unit tests for src/fft.c: 1024-pt Hann FFT, Welch averaging, gain/up_bits scaling, and slicing. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "fft.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int g_fails;
#define CHECK(c) do { if (!(c)) { g_fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void gen_tone(int8_t *iq, size_t n, double freq_hz, double amp)
{
    for (size_t i = 0; i < n; i++) {
        double ph = 2.0 * M_PI * freq_hz * (double)i / (double)SDR_SAMPLE_RATE_HZ;
        iq[2 * i]     = (int8_t)lrint(amp * cos(ph));
        iq[2 * i + 1] = (int8_t)lrint(amp * sin(ph));
    }
}

static int argmax(const float *v, int n)
{
    int best = 0;
    for (int i = 1; i < n; i++) if (v[i] > v[best]) best = i;
    return best;
}

int main(void)
{
    sdr_fft_t fft;
    sdr_fft_init(&fft);

    const size_t N = 3966; /* exact Sparrow2 IQ8X4 frame sample count */
    int8_t iq[2 * 3966];
    float dbm[SDR_FFT_N];

    /* 1. Positive baseband tone at +2.40 MHz -> exact bin 512 + 160 = 672 */
    gen_tone(iq, N, +2400000.0, 100.0);
    int segs = sdr_fft_welch_iq8(&fft, iq, N, dbm, 10, 0);
    CHECK(segs == 6);
    int pk = argmax(dbm, SDR_FFT_N);
    CHECK(pk == 672);
    CHECK(dbm[pk] - dbm[512] > 30.0f); /* strong suppression away from tone */

    /* 2. Negative baseband tone at -3.00 MHz -> exact bin 512 - 200 = 312 */
    gen_tone(iq, N, -3000000.0, 100.0);
    CHECK(sdr_fft_welch_iq8(&fft, iq, N, dbm, 10, 0) == 6);
    CHECK(argmax(dbm, SDR_FFT_N) == 312);

    /* 3. Gain & up_bits calibration: +30 dB higher gain -> -30 dB lower estimated RF dBm */
    float dbm_lo[SDR_FFT_N], dbm_hi[SDR_FFT_N], dbm_up[SDR_FFT_N];
    CHECK(sdr_fft_welch_iq8(&fft, iq, N, dbm_lo, -20, 0) == 6);
    CHECK(sdr_fft_welch_iq8(&fft, iq, N, dbm_hi, +10, 0) == 6);
    CHECK(sdr_fft_welch_iq8(&fft, iq, N, dbm_up, +10, 2) == 6);
    CHECK(fabsf((dbm_lo[312] - dbm_hi[312]) - 30.0f) < 0.05f);
    CHECK(fabsf((dbm_hi[312] - dbm_up[312]) - 12.04f) < 0.05f);

    /* 4. Slice aggregation: +2.25 MHz tone in 8.0 MHz / 16 slices (0.5 MHz each) -> slice 12 */
    gen_tone(iq, N, +2250000.0, 100.0);
    CHECK(sdr_fft_welch_iq8(&fft, iq, N, dbm, 10, 0) == 6);
    float slices[16];
    sdr_fft_bin_slices(dbm, slices, 16, 8.0f);
    int spk = argmax(slices, 16);
    CHECK(spk == 12);
    CHECK(slices[spk] - slices[0] > 20.0f);

    if (g_fails) printf("%d failure(s)\n", g_fails);
    return g_fails != 0;
}

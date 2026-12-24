// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * fft.h — 1024-point windowed (Hann) radix-2 complex FFT and Welch power-spectrum
 * estimator for 15.36 MSPS 8-bit complex I/Q streams (IQP_FMT_IQ8_MRC4 / IQ8X4).
 */
#ifndef SDR_FFT_H
#define SDR_FFT_H

#include <stddef.h>
#include <stdint.h>

#define SDR_FFT_N          1024
#define SDR_FFT_LOG2_N     10
#define SDR_SAMPLE_RATE_HZ 15360000u
#define SDR_FFT_BIN_HZ     (SDR_SAMPLE_RATE_HZ / SDR_FFT_N) /* 15,000 Hz per bin */
#define SDR_DBM_FLOOR      (-120.0f)
#define SDR_DBM_REF_OFFSET 30.0f /* matches analog's level_to_dbm() full-scale reference */

typedef struct {
    float win[SDR_FFT_N];
    float cos_lut[SDR_FFT_N / 2];
    float sin_lut[SDR_FFT_N / 2];
    float win_norm; /* coherent power normalization factor */
} sdr_fft_t;

/* Precompute Hann window and radix-2 twiddle tables. */
void sdr_fft_init(sdr_fft_t *f);

/* Compute one FFT-shifted linear power spectrum from SDR_FFT_N interleaved [I, Q] int8 samples.
 * Output bin 0 = -7.68 MHz, bin 512 = DC (0 Hz), bin 1023 = +7.665 MHz.
 * Full-scale complex sinusoid (amplitude 127) yields ~1.0 at its peak bin. */
void sdr_fft_compute(const sdr_fft_t *f, const int8_t *iq, float out_pwr[SDR_FFT_N]);

/* Run 50%-overlapped Welch averaging over `n_samples` interleaved [I, Q] int8 samples
 * and convert to calibrated dBm using `gain_db` and `up_bits` (IQP_IQ8_MRC4_UP, 0..3).
 * Returns number of FFT segments averaged (0 if n_samples < SDR_FFT_N). */
int sdr_fft_welch_iq8(const sdr_fft_t *f,
                      const int8_t *iq,
                      size_t n_samples,
                      float out_dbm[SDR_FFT_N],
                      int gain_db,
                      int up_bits);

/* Aggregate central `span_mhz` (e.g. 8.0 MHz around DC) of an FFT-shifted dBm spectrum
 * into `n_slices` equal-width frequency slices using linear-power averaging. */
void sdr_fft_bin_slices(const float bins_dbm[SDR_FFT_N],
                        float *out_slices,
                        int n_slices,
                        float span_mhz);

#endif /* SDR_FFT_H */

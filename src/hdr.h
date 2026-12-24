// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * hdr.h — Selectable gain modes (Low / High / Auto / HDR), dual-gain
 * spectrum bracketing, and closed-loop logarithmic Auto-AGC with true-dBm
 * normalization across Sparrow2 RXDFE0..3 hardware power meters.
 */
#ifndef SDR_HDR_H
#define SDR_HDR_H

#include <stdint.h>
#include "fft.h"

#define SDR_GAIN_LOW_DB       (-20)
#define SDR_GAIN_HIGH_DB      10
#define SDR_CLIP_PEAK         1600u   /* above FG_TOP (1536); matches RFIC limiting onset */
#define SDR_HDR_BLEND_LO_DBM  (-52.0f)
#define SDR_HDR_BLEND_HI_DBM  (-46.0f)

typedef enum {
    SDR_GAIN_LOW  = 0,
    SDR_GAIN_HIGH = 1,
    SDR_GAIN_AUTO = 2,
    SDR_GAIN_HDR  = 3,
} sdr_gain_mode_t;

typedef struct {
    int    min_gain_db;
    int    max_gain_db;
    int    max_step_db;
    double win_lo;
    double win_target;
    double win_hi;
    double clip_thresh;
    double floor_thresh;
    double dbm_cal_offset;
} sdr_agc_cfg_t;

typedef int    (*sdr_set_gain_fn)(void *ctx, int gain_db);
typedef double (*sdr_read_max_pwr_fn)(void *ctx);
typedef void   (*sdr_sleep_ms_fn)(void *ctx, int ms);

/* Default Sparrow2 G3 RXDFE0..3 24-bit meter Auto-AGC configuration. */
sdr_agc_cfg_t sdr_agc_default_cfg(void);

/* True-dBm normalization across front-end gain states:
 *   clamp(round(10 * log10(max_pwr) - active_gain_db - cal_offset), -95, -10). */
int sdr_power_to_true_dbm(double max_pwr, int active_gain_db, double cal_offset);

/* 4-step closed-loop logarithmic Auto-AGC keeping max(RXDFE0..3) inside
 * [win_lo .. win_hi] with fast clip backoff (-14 dB) and floor lift (+16 dB).
 * Returns 0 if locked inside linear sweet spot, 1 if converged at gain rail. */
int sdr_auto_gain_converge(void *ctx,
                           const sdr_agc_cfg_t *cfg,
                           int *io_gain_db,
                           sdr_set_gain_fn set_gain,
                           sdr_read_max_pwr_fn read_pwr,
                           sdr_sleep_ms_fn sleep_ms,
                           int *out_dbm);

/* Callback that captures one window at `gain_db`, fills `bins_dbm` (256 bins)
 * and sets `*peak_out` to the max raw ADC peak seen. Returns 0 on success, <0 on error. */
typedef int (*sdr_capture_fn_t)(void *ctx,
                                int gain_db,
                                float bins_dbm[SDR_FFT_N],
                                uint16_t *peak_out);

/* Stitch a High-gain (+10 dB) and Low-gain (-20 dB) FFT window into a single
 * high-dynamic-range spectrum. Sets `*out_clipped = 1` if Low-gain itself saturated. */
void sdr_hdr_stitch(const float hi_dbm[SDR_FFT_N],
                    uint16_t hi_peak,
                    const float lo_dbm[SDR_FFT_N],
                    uint16_t lo_peak,
                    float out_dbm[SDR_FFT_N],
                    int *out_clipped);

/* Execute a window capture according to `mode` (Low, High, Auto, or HDR).
 * Returns 0 on success, -1 on capture failure. */
int sdr_hdr_capture_window(sdr_gain_mode_t mode,
                           sdr_capture_fn_t capture,
                           void *ctx,
                           float out_dbm[SDR_FFT_N],
                           int *out_clipped,
                           int *out_used_gain_db);

#endif /* SDR_HDR_H */

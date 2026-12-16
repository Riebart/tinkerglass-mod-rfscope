// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * hdr.h — Selectable gain modes (Low / High / Auto / HDR) and dual-gain
 * spectrum bracketing for 8-bit complex I/Q windows.
 */
#ifndef SDR_HDR_H
#define SDR_HDR_H

#include <stdint.h>
#include "fft.h"

#define SDR_GAIN_LOW_DB       (-20)
#define SDR_GAIN_HIGH_DB      10
#define SDR_CLIP_PEAK         1200u   /* matches Sparrow2 strong-signal clip threshold */
#define SDR_HDR_BLEND_LO_DBM  (-52.0f)
#define SDR_HDR_BLEND_HI_DBM  (-46.0f)

typedef enum {
    SDR_GAIN_LOW  = 0,
    SDR_GAIN_HIGH = 1,
    SDR_GAIN_AUTO = 2,
    SDR_GAIN_HDR  = 3,
} sdr_gain_mode_t;

/* Callback that captures one 8 MHz window at `gain_db`, fills `bins_dbm` (256 bins)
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

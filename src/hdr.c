// SPDX-License-Identifier: AGPL-3.0-or-later
#include "hdr.h"

#include <string.h>

void sdr_hdr_stitch(const float hi_dbm[SDR_FFT_N],
                    uint16_t hi_peak,
                    const float lo_dbm[SDR_FFT_N],
                    uint16_t lo_peak,
                    float out_dbm[SDR_FFT_N],
                    int *out_clipped)
{
    if (!hi_dbm || !lo_dbm || !out_dbm) return;

    const int hi_clip = hi_peak > SDR_CLIP_PEAK;
    const int lo_clip = lo_peak > SDR_CLIP_PEAK;
    if (out_clipped) *out_clipped = lo_clip ? 1 : 0;

    const float span = SDR_HDR_BLEND_HI_DBM - SDR_HDR_BLEND_LO_DBM;
    for (int i = 0; i < SDR_FFT_N; i++) {
        const float hi = hi_dbm[i];
        const float lo = lo_dbm[i];

        if (lo >= SDR_HDR_BLEND_HI_DBM) {
            /* Strong signal: Low-gain is authoritative (High-gain is near/past saturation). */
            out_dbm[i] = lo;
        } else if (lo <= SDR_HDR_BLEND_LO_DBM) {
            /* Weak signal: High-gain gives the lowest noise floor. */
            out_dbm[i] = (hi_clip && lo > hi) ? lo : hi;
        } else {
            /* Smooth linear blend across [BLEND_LO, BLEND_HI] to prevent seam steps. */
            float alpha = (lo - SDR_HDR_BLEND_LO_DBM) / span;
            out_dbm[i] = hi * (1.0f - alpha) + lo * alpha;
        }
    }
}

int sdr_hdr_capture_window(sdr_gain_mode_t mode,
                           sdr_capture_fn_t capture,
                           void *ctx,
                           float out_dbm[SDR_FFT_N],
                           int *out_clipped,
                           int *out_used_gain_db)
{
    if (!capture || !out_dbm) return -1;

    uint16_t pk_hi = 0, pk_lo = 0;
    float buf_hi[SDR_FFT_N], buf_lo[SDR_FFT_N];

    if (mode == SDR_GAIN_LOW) {
        if (capture(ctx, SDR_GAIN_LOW_DB, out_dbm, &pk_lo) < 0) return -1;
        if (out_clipped) *out_clipped = pk_lo > SDR_CLIP_PEAK ? 1 : 0;
        if (out_used_gain_db) *out_used_gain_db = SDR_GAIN_LOW_DB;
        return 0;
    }

    if (mode == SDR_GAIN_HIGH) {
        if (capture(ctx, SDR_GAIN_HIGH_DB, out_dbm, &pk_hi) < 0) return -1;
        if (out_clipped) *out_clipped = pk_hi > SDR_CLIP_PEAK ? 1 : 0;
        if (out_used_gain_db) *out_used_gain_db = SDR_GAIN_HIGH_DB;
        return 0;
    }

    if (mode == SDR_GAIN_AUTO) {
        if (capture(ctx, SDR_GAIN_HIGH_DB, buf_hi, &pk_hi) < 0) return -1;
        if (pk_hi <= SDR_CLIP_PEAK) {
            memcpy(out_dbm, buf_hi, sizeof buf_hi);
            if (out_clipped) *out_clipped = 0;
            if (out_used_gain_db) *out_used_gain_db = SDR_GAIN_HIGH_DB;
            return 0;
        }
        if (capture(ctx, SDR_GAIN_LOW_DB, out_dbm, &pk_lo) < 0) return -1;
        if (out_clipped) *out_clipped = pk_lo > SDR_CLIP_PEAK ? 1 : 0;
        if (out_used_gain_db) *out_used_gain_db = SDR_GAIN_LOW_DB;
        return 0;
    }

    /* SDR_GAIN_HDR: always bracket High + Low and stitch. */
    if (capture(ctx, SDR_GAIN_HIGH_DB, buf_hi, &pk_hi) < 0) return -1;
    if (capture(ctx, SDR_GAIN_LOW_DB, buf_lo, &pk_lo) < 0) return -1;
    sdr_hdr_stitch(buf_hi, pk_hi, buf_lo, pk_lo, out_dbm, out_clipped);
    if (out_used_gain_db) *out_used_gain_db = SDR_GAIN_LOW_DB;
    return 0;
}

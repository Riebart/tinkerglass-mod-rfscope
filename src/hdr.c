// SPDX-License-Identifier: AGPL-3.0-or-later
#include "hdr.h"

#include <math.h>
#include <string.h>

sdr_agc_cfg_t sdr_agc_default_cfg(void)
{
    sdr_agc_cfg_t cfg = {
        .min_gain_db    = -40,
        .max_gain_db    = 40,
        .max_step_db    = 18,
        .win_lo         = (double)0x050000u,
        .win_target     = (double)0x180000u,
        .win_hi         = (double)0x300000u,
        .clip_thresh    = (double)0x680000u,
        .floor_thresh   = (double)0x001000u,
        .dbm_cal_offset = 98.0,
    };
    return cfg;
}

int sdr_power_to_true_dbm(double max_pwr, int active_gain_db, double cal_offset)
{
    if (max_pwr <= 0.0) return -95;
    int dbm = (int)llround(10.0 * log10(max_pwr) - (double)active_gain_db - cal_offset);
    if (dbm > -10) dbm = -10;
    if (dbm < -95) dbm = -95;
    return dbm;
}

int sdr_auto_gain_converge(void *ctx,
                           const sdr_agc_cfg_t *cfg,
                           int *io_gain_db,
                           sdr_set_gain_fn set_gain,
                           sdr_read_max_pwr_fn read_pwr,
                           sdr_sleep_ms_fn sleep_ms,
                           int *out_dbm)
{
    if (!cfg || !io_gain_db || !set_gain || !read_pwr) return -1;

    int cur_g = (*io_gain_db >= cfg->min_gain_db && *io_gain_db <= cfg->max_gain_db)
                ? *io_gain_db : 12;
    int applied = (*io_gain_db >= cfg->min_gain_db && *io_gain_db <= cfg->max_gain_db);

    for (int iter = 0; iter < 4; iter++) {
        if (!applied) {
            if (set_gain(ctx, cur_g) != 0) return -1;
            *io_gain_db = cur_g;
            applied = 1;
            if (sleep_ms) sleep_ms(ctx, 35);
        }
        double max_p = read_pwr(ctx);
        if (max_p < 0.0) return -1;
        if (out_dbm) *out_dbm = sdr_power_to_true_dbm(max_p, cur_g, cfg->dbm_cal_offset);
        if (max_p >= cfg->win_lo && max_p <= cfg->win_hi) return 0;

        double step_db;
        if (max_p >= cfg->clip_thresh) {
            step_db = -14.0;
        } else if (max_p < cfg->floor_thresh || max_p <= 1.0) {
            step_db = +16.0;
        } else {
            step_db = 10.0 * log10(cfg->win_target / max_p);
        }

        if (step_db >  (double)cfg->max_step_db) step_db =  (double)cfg->max_step_db;
        if (step_db < -(double)cfg->max_step_db) step_db = -(double)cfg->max_step_db;

        int next_g = cur_g + (int)llround(step_db);
        if (next_g < cfg->min_gain_db) next_g = cfg->min_gain_db;
        if (next_g > cfg->max_gain_db) next_g = cfg->max_gain_db;
        if (next_g == cur_g) return 1;
        cur_g = next_g;
        applied = 0;
    }
    return 1;
}

void sdr_hdr_stitch(const float hi_dbm[SDR_FFT_N],
                    uint16_t hi_peak,
                    const float lo_dbm[SDR_FFT_N],
                    uint16_t lo_peak,
                    float out_dbm[SDR_FFT_N],
                    int *out_clipped)
{
    if (!hi_dbm || !lo_dbm || !out_dbm) return;
    (void)hi_peak;

    const int lo_clip = lo_peak > SDR_CLIP_PEAK;
    if (out_clipped) *out_clipped = lo_clip ? 1 : 0;

    const float span = SDR_HDR_BLEND_HI_DBM - SDR_HDR_BLEND_LO_DBM;
    for (int i = 0; i < SDR_FFT_N; i++) {
        const float hi = hi_dbm[i];
        const float lo = lo_dbm[i];

        if (lo >= SDR_HDR_BLEND_HI_DBM) {
            out_dbm[i] = lo;
        } else if (lo <= SDR_HDR_BLEND_LO_DBM) {
            out_dbm[i] = hi;
        } else {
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

    if (capture(ctx, SDR_GAIN_HIGH_DB, buf_hi, &pk_hi) < 0) return -1;
    if (capture(ctx, SDR_GAIN_LOW_DB, buf_lo, &pk_lo) < 0) return -1;
    sdr_hdr_stitch(buf_hi, pk_hi, buf_lo, pk_lo, out_dbm, out_clipped);
    if (out_used_gain_db) *out_used_gain_db = SDR_GAIN_LOW_DB;
    return 0;
}

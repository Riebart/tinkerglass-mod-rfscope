// SPDX-License-Identifier: AGPL-3.0-or-later
#include "bench.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static const sdr_channel_t CH_ANALOG[] = {
    { "R1", 5658.0f, 20.0f }, { "R2", 5695.0f, 20.0f },
    { "R3", 5732.0f, 20.0f }, { "R4", 5769.0f, 20.0f },
    { "R5", 5806.0f, 20.0f }, { "R6", 5843.0f, 20.0f },
    { "R7", 5880.0f, 20.0f }, { "R8", 5917.0f, 20.0f },
    { "F1", 5740.0f, 20.0f }, { "F2", 5760.0f, 20.0f },
    { "F3", 5780.0f, 20.0f }, { "F4", 5800.0f, 20.0f },
    { "F5", 5820.0f, 20.0f }, { "F6", 5840.0f, 20.0f },
    { "F7", 5860.0f, 20.0f }, { "F8", 5880.0f, 20.0f },
};

static const sdr_channel_t CH_O4[] = {
    { "O1", 5768.5f, 20.0f }, { "O2", 5789.5f, 20.0f },
    { "O3", 5814.5f, 20.0f }, { "O4", 5839.5f, 20.0f },
    { "O5", 5864.5f, 20.0f }, { "O6", 5889.5f, 20.0f },
    { "O7", 5914.5f, 20.0f },
};

static const sdr_channel_t CH_WIFI[] = {
    { "W100", 5500.0f, 20.0f }, { "W116", 5580.0f, 20.0f },
    { "W132", 5660.0f, 20.0f }, { "W149", 5745.0f, 20.0f },
    { "W153", 5765.0f, 20.0f }, { "W157", 5785.0f, 20.0f },
    { "W161", 5805.0f, 20.0f }, { "W165", 5825.0f, 20.0f },
};

const sdr_channel_t *sdr_overlay_table(sdr_overlay_t ovl, int *out_n)
{
    if (out_n) *out_n = 0;
    if (ovl == SDR_OVL_ANALOG) {
        if (out_n) *out_n = (int)(sizeof CH_ANALOG / sizeof CH_ANALOG[0]);
        return CH_ANALOG;
    }
    if (ovl == SDR_OVL_O4) {
        if (out_n) *out_n = (int)(sizeof CH_O4 / sizeof CH_O4[0]);
        return CH_O4;
    }
    if (ovl == SDR_OVL_WIFI) {
        if (out_n) *out_n = (int)(sizeof CH_WIFI / sizeof CH_WIFI[0]);
        return CH_WIFI;
    }
    return NULL;
}

int sdr_overlay_nearest(sdr_overlay_t ovl, float freq_mhz, sdr_channel_t *out)
{
    int n = 0;
    const sdr_channel_t *tbl = sdr_overlay_table(ovl, &n);
    if (!tbl || n <= 0) return -1;

    int best = 0;
    float best_d = fabsf(freq_mhz - tbl[0].center_mhz);
    for (int i = 1; i < n; i++) {
        float d = fabsf(freq_mhz - tbl[i].center_mhz);
        if (d < best_d) { best_d = d; best = i; }
    }
    if (out) *out = tbl[best];
    return 0;
}

int sdr_bench_measure(const float *bins_dbm,
                      const float *ref_dbm,
                      int n_bins,
                      float win_lo_mhz,
                      float win_hi_mhz,
                      sdr_overlay_t ovl,
                      int clipped,
                      sdr_bench_result_t *out)
{
    if (!bins_dbm || n_bins <= 1 || win_hi_mhz <= win_lo_mhz || !out) return -1;
    memset(out, 0, sizeof *out);

    int pk = 0;
    float pk_v = bins_dbm[0];
    for (int i = 1; i < n_bins; i++) {
        if (bins_dbm[i] > pk_v) { pk_v = bins_dbm[i]; pk = i; }
    }

    float bin_mhz = (win_hi_mhz - win_lo_mhz) / (float)(n_bins - 1);
    float sub = 0.0f;
    if (pk > 0 && pk < n_bins - 1) {
        float ym = bins_dbm[pk - 1];
        float y0 = bins_dbm[pk];
        float yp = bins_dbm[pk + 1];
        float denom = ym - 2.0f * y0 + yp;
        if (fabsf(denom) > 1e-6f) {
            sub = 0.5f * (ym - yp) / denom;
            if (sub < -0.5f) sub = -0.5f;
            if (sub >  0.5f) sub =  0.5f;
        }
    }

    out->peak_mhz = win_lo_mhz + ((float)pk + sub) * bin_mhz;
    out->peak_dbm = pk_v;
    out->overload = clipped ? 1 : 0;

    /* -3 dB occupied bandwidth around peak */
    float thr = pk_v - 3.0f;
    int lo = pk, hi = pk;
    while (lo > 0 && bins_dbm[lo - 1] >= thr) lo--;
    while (hi < n_bins - 1 && bins_dbm[hi + 1] >= thr) hi++;
    out->bw_3db_mhz = (float)(hi - lo + 1) * bin_mhz;

    sdr_channel_t ch;
    if (sdr_overlay_nearest(ovl, out->peak_mhz, &ch) == 0) {
        out->ch_name = ch.name;
        out->ch_center_mhz = ch.center_mhz;
        out->offset_mhz = out->peak_mhz - ch.center_mhz;
    } else {
        out->ch_name = "";
    }

    if (ref_dbm) {
        out->has_ref = 1;
        out->ref_delta_db = pk_v - ref_dbm[pk];
    }
    return 0;
}

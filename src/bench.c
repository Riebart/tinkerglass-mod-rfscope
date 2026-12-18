// SPDX-License-Identifier: AGPL-3.0-or-later
#include "bench.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

static const sdr_channel_t CH_ANALOG[] = {
    /* Raceband (R1..R8) */
    { "R1", 5658.0f, 20.0f }, { "R2", 5695.0f, 20.0f },
    { "R3", 5732.0f, 20.0f }, { "R4", 5769.0f, 20.0f },
    { "R5", 5806.0f, 20.0f }, { "R6", 5843.0f, 20.0f },
    { "R7", 5880.0f, 20.0f }, { "R8", 5917.0f, 20.0f },
    /* Fatshark / ImmersionRC (F1..F8) */
    { "F1", 5740.0f, 20.0f }, { "F2", 5760.0f, 20.0f },
    { "F3", 5780.0f, 20.0f }, { "F4", 5800.0f, 20.0f },
    { "F5", 5820.0f, 20.0f }, { "F6", 5840.0f, 20.0f },
    { "F7", 5860.0f, 20.0f }, { "F8", 5880.0f, 20.0f },
    /* Boscam A (A1..A8) */
    { "A1", 5865.0f, 20.0f }, { "A2", 5845.0f, 20.0f },
    { "A3", 5825.0f, 20.0f }, { "A4", 5805.0f, 20.0f },
    { "A5", 5785.0f, 20.0f }, { "A6", 5765.0f, 20.0f },
    { "A7", 5745.0f, 20.0f }, { "A8", 5725.0f, 20.0f },
    /* Boscam B (B1..B8) */
    { "B1", 5733.0f, 20.0f }, { "B2", 5752.0f, 20.0f },
    { "B3", 5771.0f, 20.0f }, { "B4", 5790.0f, 20.0f },
    { "B5", 5809.0f, 20.0f }, { "B6", 5828.0f, 20.0f },
    { "B7", 5847.0f, 20.0f }, { "B8", 5866.0f, 20.0f },
    /* Boscam E (E1..E8) */
    { "E1", 5705.0f, 20.0f }, { "E2", 5685.0f, 20.0f },
    { "E3", 5665.0f, 20.0f }, { "E4", 5645.0f, 20.0f },
    { "E5", 5885.0f, 20.0f }, { "E6", 5905.0f, 20.0f },
    { "E7", 5925.0f, 20.0f }, { "E8", 5945.0f, 20.0f },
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

static int cmp_double_asc(const void *a, const void *b)
{
    double da = *(const double *)a, db = *(const double *)b;
    return (da > db) - (da < db);
}

static int cmp_float_asc(const void *a, const void *b)
{
    float fa = *(const float *)a, fb = *(const float *)b;
    return (fa > fb) - (fa < fb);
}

static int cmp_chan_cleanest(const void *a, const void *b)
{
    const sdr_chan_scan_t *ca = (const sdr_chan_scan_t *)a;
    const sdr_chan_scan_t *cb = (const sdr_chan_scan_t *)b;
    if (ca->dirtiness < cb->dirtiness) return -1;
    if (ca->dirtiness > cb->dirtiness) return  1;
    return (ca->true_dbm > cb->true_dbm) - (ca->true_dbm < cb->true_dbm);
}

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

double sdr_rank_clean_channels(sdr_chan_scan_t *ch, int n)
{
    if (!ch || n <= 0) return -95.0;
    if (n > 64) n = 64;

    double tmp_dbm[64], tmp_rms[64];
    for (int i = 0; i < n; i++) {
        tmp_dbm[i] = (double)ch[i].true_dbm;
        tmp_rms[i] = ch[i].rms;
    }
    qsort(tmp_dbm, (size_t)n, sizeof(double), cmp_double_asc);
    qsort(tmp_rms, (size_t)n, sizeof(double), cmp_double_asc);
    double floor_dbm = tmp_dbm[n / 2];
    double med_rms   = tmp_rms[n / 2];
    double occ_rms   = med_rms * 2.0 + 4.0;

    for (int i = 0; i < n; i++) {
        double excess = (double)ch[i].true_dbm - floor_dbm;
        if (excess < 0.0) excess = 0.0;

        double crest = (ch[i].rms > 1.0) ? (ch[i].peak / ch[i].rms) : 1.0;
        double burst_pen = (crest > 4.5) ? (crest - 4.5) * 3.0 : 0.0;

        double adj_pen = 0.0;
        for (int j = 0; j < n; j++) {
            if (i == j) continue;
            int df = abs((int)ch[i].freq_mhz - (int)ch[j].freq_mhz);
            double j_ex = (double)ch[j].true_dbm - floor_dbm;
            if (j_ex <= 3.0) continue;
            if      (df <= 10) adj_pen += 0.90 * j_ex;
            else if (df <= 20) adj_pen += 0.45 * j_ex;
            else if (df <= 35) adj_pen += 0.18 * j_ex;
        }

        double occ_pen = (ch[i].has_sync_or_mod || ch[i].rms >= occ_rms) ? 50.0 : 0.0;
        ch[i].dirtiness = excess + 1.5 * burst_pen + 0.7 * adj_pen + occ_pen;
    }

    qsort(ch, (size_t)n, sizeof(ch[0]), cmp_chan_cleanest);
    return floor_dbm;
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

    float sorted[512];
    int m = n_bins < 512 ? n_bins : 512;
    for (int i = 0; i < m; i++) sorted[i] = bins_dbm[i];
    qsort(sorted, (size_t)m, sizeof(float), cmp_float_asc);
    out->noise_floor_dbm = sorted[m / 2];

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

    out->clean_ch_name = "";
    int tbl_n = 0;
    const sdr_channel_t *tbl = sdr_overlay_table(ovl, &tbl_n);
    if (tbl && tbl_n > 0) {
        sdr_chan_scan_t scans[64];
        int sc_n = 0;
        const float win_span = win_hi_mhz - win_lo_mhz;
        for (int i = 0; i < tbl_n && sc_n < 64; i++) {
            float fc = tbl[i].center_mhz;
            float half = tbl[i].bw_mhz * 0.5f;
            if (win_span >= tbl[i].bw_mhz) {
                if (fc - half < win_lo_mhz || fc + half > win_hi_mhz) continue;
            } else {
                if (fc < win_lo_mhz || fc > win_hi_mhz) continue;
            }
            int b0 = (int)(((fc - half - win_lo_mhz) / win_span) * (float)(n_bins - 1));
            int b1 = (int)(((fc + half - win_lo_mhz) / win_span) * (float)(n_bins - 1));
            if (b0 < 0) b0 = 0;
            if (b1 >= n_bins) b1 = n_bins - 1;
            if (b1 < b0) continue;

            double sum_lin = 0.0, max_db = -999.0;
            for (int b = b0; b <= b1; b++) {
                double v = (double)bins_dbm[b];
                if (v > max_db) max_db = v;
                sum_lin += pow(10.0, v / 10.0);
            }
            double avg_db = 10.0 * log10(sum_lin / (double)(b1 - b0 + 1));
            double rms_lin  = pow(10.0, (avg_db + 95.0) / 20.0);
            double peak_lin = pow(10.0, (max_db + 95.0) / 20.0);

            scans[sc_n].name            = tbl[i].name;
            scans[sc_n].freq_mhz        = (uint16_t)(fc + 0.5f);
            scans[sc_n].rms             = rms_lin;
            scans[sc_n].peak            = peak_lin;
            scans[sc_n].true_dbm        = (int)llround(avg_db);
            scans[sc_n].has_sync_or_mod = (max_db > (double)out->noise_floor_dbm + 15.0) ? 1 : 0;
            scans[sc_n].dirtiness       = 0.0;
            sc_n++;
        }
        if (sc_n > 0) {
            sdr_rank_clean_channels(scans, sc_n);
            out->clean_ch_name   = scans[0].name;
            out->clean_ch_mhz    = (float)scans[0].freq_mhz;
            for (int i = 0; i < tbl_n; i++) {
                if (strcmp(tbl[i].name, scans[0].name) == 0) {
                    out->clean_ch_mhz = tbl[i].center_mhz;
                    break;
                }
            }
            out->clean_dirtiness = (float)scans[0].dirtiness;
            if (sc_n == 1 && (float)scans[0].true_dbm > out->noise_floor_dbm) {
                out->clean_dirtiness += (float)scans[0].true_dbm - out->noise_floor_dbm;
            }
        }
    }

    return 0;
}

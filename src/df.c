// SPDX-License-Identifier: AGPL-3.0-or-later
#include "df.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float wrap360(float deg)
{
    while (deg < 0.0f) deg += 360.0f;
    while (deg >= 360.0f) deg -= 360.0f;
    return deg;
}

void sdr_df_init(sdr_df_t *df)
{
    if (!df) return;
    memset(df, 0, sizeof *df);
    for (int i = 0; i < 4; i++) df->ant_dbm[i] = -95.0f;
    sdr_df_reset_polar(df);
}

void sdr_df_reset_polar(sdr_df_t *df)
{
    if (!df) return;
    for (int i = 0; i < SDR_DF_BINS; i++) {
        df->polar_dbm[i] = -95.0f;
        df->polar_seen[i] = 0;
    }
    df->best_deg = 0.0f;
    df->best_dbm = -95.0f;
    df->has_best = 0;
}

float sdr_quat_to_yaw_deg(float w, float x, float y, float z)
{
    float siny_cosp = 2.0f * (w * z + x * y);
    float cosy_cosp = 1.0f - 2.0f * (y * y + z * z);
    float rad = atan2f(siny_cosp, cosy_cosp);
    return wrap360(rad * (float)(180.0 / M_PI));
}

void sdr_df_zero_heading(sdr_df_t *df, float raw_yaw_deg)
{
    if (!df) return;
    df->yaw_zero_deg = wrap360(raw_yaw_deg);
    df->heading_deg = 0.0f;
}

float sdr_df_heading_deg(const sdr_df_t *df, float raw_yaw_deg)
{
    if (!df) return wrap360(raw_yaw_deg);
    return wrap360(raw_yaw_deg - df->yaw_zero_deg);
}

void sdr_df_update_ants(sdr_df_t *df, const float ant_dbm[4])
{
    if (!df || !ant_dbm) return;
    int best = 0;
    float mx = ant_dbm[0], mn = ant_dbm[0];
    for (int i = 0; i < 4; i++) {
        df->ant_dbm[i] = ant_dbm[i];
        if (ant_dbm[i] > mx) { mx = ant_dbm[i]; best = i; }
        if (ant_dbm[i] < mn) { mn = ant_dbm[i]; }
    }
    df->strongest_ant = best;
    df->ant_spread_db = mx - mn;
}

uint32_t sdr_df_pick_bank(const uint32_t raw_pwr[4],
                          uint32_t cur_pair,
                          uint32_t ticks_since_switch)
{
    if (!raw_pwr) return 0x0cu;
    uint32_t sc[4];
    for (int c = 0; c < 4; c++) {
        uint32_t p = raw_pwr[c] & 0x00ffffffu;
        if (p >= 0x00300000u) p >>= 4; /* Penalize saturated / clipping chain */
        sc[c] = p;
    }
    uint32_t sum01 = sc[0] + sc[1];
    uint32_t sum23 = sc[2] + sc[3];
    uint32_t best_mask = (sum01 > sum23) ? 0x03u : 0x0cu;
    uint32_t best_sum  = (sum01 > sum23) ? sum01 : sum23;
    if (cur_pair != 0x03u && cur_pair != 0x0cu) return best_mask;
    if (ticks_since_switch < 20u) return cur_pair;

    uint32_t cur_sum = (cur_pair == 0x03u) ? sum01 : sum23;
    if (best_mask != cur_pair && best_sum > (cur_sum + (cur_sum >> 2) + (cur_sum >> 3))) {
        return best_mask;
    }
    return cur_pair;
}

void sdr_df_update_hw_pwr(sdr_df_t *df, const uint32_t raw_pwr[4], int active_gain_db)
{
    if (!df || !raw_pwr) return;
    float dbm[4];
    uint32_t best_sc = 0;
    int best = 0;
    float mx = -95.0f, mn = -10.0f;

    for (int c = 0; c < 4; c++) {
        uint32_t p = raw_pwr[c] & 0x00ffffffu;
        float v = (p > 0u) ? (float)(10.0 * log10((double)p) - (double)active_gain_db - 98.0) : -95.0f;
        if (v < -95.0f) v = -95.0f;
        if (v > -10.0f) v = -10.0f;
        dbm[c] = v;
        df->ant_dbm[c] = v;
        if (v > mx) mx = v;
        if (v < mn) mn = v;

        uint32_t sc = (p >= 0x00300000u) ? (p >> 4) : p;
        if (c == 0 || sc > best_sc) { best_sc = sc; best = c; }
    }
    df->strongest_ant = best;
    df->ant_spread_db = mx - mn;
}

void sdr_df_update_polar(sdr_df_t *df, float heading_deg, float rssi_dbm)
{
    if (!df) return;
    float h = wrap360(heading_deg);
    df->heading_deg = h;
    int bin = (int)(h / (360.0f / (float)SDR_DF_BINS));
    if (bin < 0) bin = 0;
    if (bin >= SDR_DF_BINS) bin = SDR_DF_BINS - 1;

    if (!df->polar_seen[bin]) {
        df->polar_dbm[bin] = rssi_dbm;
        df->polar_seen[bin] = 1;
    } else {
        df->polar_dbm[bin] = 0.7f * df->polar_dbm[bin] + 0.3f * rssi_dbm;
    }

    int best_i = -1;
    float best_v = -999.0f;
    for (int i = 0; i < SDR_DF_BINS; i++) {
        if (df->polar_seen[i] && df->polar_dbm[i] > best_v) {
            best_v = df->polar_dbm[i];
            best_i = i;
        }
    }
    if (best_i >= 0) {
        df->has_best = 1;
        df->best_deg = ((float)best_i + 0.5f) * (360.0f / (float)SDR_DF_BINS);
        df->best_dbm = best_v;
    }
}

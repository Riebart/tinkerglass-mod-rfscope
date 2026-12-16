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

    /* Recompute strongest sector across all seen bins */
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

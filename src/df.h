// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * df.h — IMU-assisted Direction Finding: core.hub quaternion yaw extraction,
 * Zero Heading offset, 4-antenna comparison, and 360-degree polar RSSI rose.
 */
#ifndef SDR_DF_H
#define SDR_DF_H

#include <stdint.h>

#define SDR_DF_BINS 72 /* 5 degrees per sector */

typedef struct {
    float   yaw_zero_deg;
    float   heading_deg;
    float   ant_dbm[4];
    int     strongest_ant;
    float   ant_spread_db;
    float   polar_dbm[SDR_DF_BINS];
    uint8_t polar_seen[SDR_DF_BINS];
    float   best_deg;
    float   best_dbm;
    int     has_best;
} sdr_df_t;

/* Initialize DF state and clear polar rose. */
void sdr_df_init(sdr_df_t *df);

/* Clear accumulated 360-degree polar RSSI history. */
void sdr_df_reset_polar(sdr_df_t *df);

/* Convert core.hub quaternion (w, x, y, z) to yaw in [0, 360) degrees. */
float sdr_quat_to_yaw_deg(float w, float x, float y, float z);

/* Set current raw yaw as 0 degrees (Forward/Zero Heading). */
void sdr_df_zero_heading(sdr_df_t *df, float raw_yaw_deg);

/* Compute relative heading in [0, 360) degrees from raw yaw. */
float sdr_df_heading_deg(const sdr_df_t *df, float raw_yaw_deg);

/* Update 4-antenna power bars, strongest antenna index, and max-min spread. */
void sdr_df_update_ants(sdr_df_t *df, const float ant_dbm[4]);

/* Feed one (heading_deg, rssi_dbm) sample into the 72-sector polar rose. */
void sdr_df_update_polar(sdr_df_t *df, float heading_deg, float rssi_dbm);

#endif /* SDR_DF_H */

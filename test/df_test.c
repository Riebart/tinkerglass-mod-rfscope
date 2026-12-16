// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host unit tests for src/df.c: quaternion yaw, Zero Heading, 4-ant bars, and polar rose. */
#include <math.h>
#include <stdio.h>

#include "df.h"

static int g_fails;
#define CHECK(c) do { if (!(c)) { g_fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void)
{
    /* 1. Quaternion yaw extraction */
    CHECK(fabsf(sdr_quat_to_yaw_deg(1.0f, 0.0f, 0.0f, 0.0f) - 0.0f) < 0.01f);
    float s45 = sinf(0.78539816f); /* 45 deg -> 90 deg yaw */
    float c45 = cosf(0.78539816f);
    CHECK(fabsf(sdr_quat_to_yaw_deg(c45, 0.0f, 0.0f, s45) - 90.0f) < 0.1f);
    CHECK(fabsf(sdr_quat_to_yaw_deg(0.0f, 0.0f, 0.0f, 1.0f) - 180.0f) < 0.1f);

    /* 2. Zero Heading wrap-around */
    sdr_df_t df;
    sdr_df_init(&df);
    sdr_df_zero_heading(&df, 135.0f);
    CHECK(fabsf(sdr_df_heading_deg(&df, 180.0f) - 45.0f) < 0.01f);
    CHECK(fabsf(sdr_df_heading_deg(&df, 90.0f) - 315.0f) < 0.01f);

    /* 3. 4-antenna comparison */
    const float ants[4] = { -60.0f, -42.0f, -55.0f, -58.0f };
    sdr_df_update_ants(&df, ants);
    CHECK(df.strongest_ant == 1);
    CHECK(fabsf(df.ant_spread_db - 18.0f) < 0.01f);

    /* 4. 360-degree polar RSSI rose peak bearing */
    for (int d = 0; d < 360; d += 10) {
        float rssi = (d == 120) ? -35.0f : -80.0f;
        sdr_df_update_polar(&df, (float)d, rssi);
    }
    CHECK(df.has_best == 1);
    CHECK(fabsf(df.best_deg - 122.5f) < 3.0f);
    CHECK(fabsf(df.best_dbm - (-35.0f)) < 0.01f);

    if (g_fails) printf("%d failure(s)\n", g_fails);
    return g_fails != 0;
}

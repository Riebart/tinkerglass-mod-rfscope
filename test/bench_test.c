// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host unit tests for src/bench.c: channel overlays, sub-bin carrier offset, and ref delta. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bench.h"

static int g_fails;
#define CHECK(c) do { if (!(c)) { g_fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void)
{
    /* 1. Synthetic Race8 VTX carrier at 5917.40 MHz (-22 dBm) in 5877..5957 MHz */
    enum { N = 401 }; /* 0.2 MHz per bin */
    float live[N], ref[N];
    for (int i = 0; i < N; i++) {
        float f = 5877.0f + (float)i * 0.2f;
        float df = f - 5917.40f;
        live[i] = -22.0f - 12.0f * df * df;
        if (live[i] < -85.0f) live[i] = -85.0f;
        ref[i] = live[i] - 4.5f;
    }

    sdr_bench_result_t r;
    CHECK(sdr_bench_measure(live, ref, N, 5877.0f, 5957.0f, SDR_OVL_ANALOG, 0, &r) == 0);
    CHECK(fabsf(r.peak_mhz - 5917.40f) < 0.05f);
    CHECK(strcmp(r.ch_name, "R8") == 0);
    CHECK(fabsf(r.offset_mhz - 0.40f) < 0.05f);
    CHECK(r.has_ref == 1 && fabsf(r.ref_delta_db - 4.5f) < 0.1f);
    CHECK(r.overload == 0);

    /* 2. Overload flag propagation */
    CHECK(sdr_bench_measure(live, NULL, N, 5877.0f, 5957.0f, SDR_OVL_ANALOG, 1, &r) == 0);
    CHECK(r.overload == 1 && r.has_ref == 0);

    /* 3. Wi-Fi & O4 overlay lookups */
    sdr_channel_t ch;
    CHECK(sdr_overlay_nearest(SDR_OVL_WIFI, 5745.0f, &ch) == 0 && strcmp(ch.name, "W149") == 0);
    CHECK(sdr_overlay_nearest(SDR_OVL_O4,   5839.5f, &ch) == 0 && strcmp(ch.name, "O4") == 0);
    CHECK(sdr_overlay_nearest(SDR_OVL_OFF,  5800.0f, &ch) == -1);

    if (g_fails) printf("%d failure(s)\n", g_fails);
    return g_fails != 0;
}

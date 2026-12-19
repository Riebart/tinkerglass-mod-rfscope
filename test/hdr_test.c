// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host unit tests for src/hdr.c: Low/High/Auto gain modes and HDR dual-gain bracketing. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hdr.h"

static int g_fails;
#define CHECK(c) do { if (!(c)) { g_fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

typedef struct {
    int calls;
    int last_gain;
    uint16_t hi_peak;
    uint16_t lo_peak;
    float hi_bins[SDR_FFT_N];
    float lo_bins[SDR_FFT_N];
} mock_ctx_t;

static int mock_capture(void *vctx, int gain_db, float bins_dbm[SDR_FFT_N], uint16_t *peak_out)
{
    mock_ctx_t *m = (mock_ctx_t *)vctx;
    m->calls++;
    m->last_gain = gain_db;
    if (gain_db == SDR_GAIN_HIGH_DB) {
        memcpy(bins_dbm, m->hi_bins, sizeof m->hi_bins);
        *peak_out = m->hi_peak;
    } else {
        memcpy(bins_dbm, m->lo_bins, sizeof m->lo_bins);
        *peak_out = m->lo_peak;
    }
    return 0;
}

int main(void)
{
    mock_ctx_t m;
    memset(&m, 0, sizeof m);
    for (int i = 0; i < SDR_FFT_N; i++) {
        m.hi_bins[i] = -95.0f; /* High-gain noise floor */
        m.lo_bins[i] = -68.0f; /* Low-gain quantization floor */
    }
    /* Strong -20 dBm carrier at bin 168 (clips High-gain to -40 dBm, clean at -20 dBm in Low-gain) */
    m.hi_bins[168] = -40.0f;
    m.lo_bins[168] = -20.0f;
    /* Weak -85 dBm spur at bin 80 (visible in High-gain, buried in Low-gain noise floor) */
    m.hi_bins[80]  = -85.0f;
    m.lo_bins[80]  = -68.0f;
    /* Mid-level -49 dBm signal at bin 120 (midpoint of [-52, -46] blend zone) */
    m.hi_bins[120] = -49.0f;
    m.lo_bins[120] = -49.0f;

    float out[SDR_FFT_N];
    int clipped = 0, used = 0;

    /* 1. Manual HIGH clips when hi_peak > 1200 */
    m.calls = 0; m.hi_peak = 2047; m.lo_peak = 200;
    CHECK(sdr_hdr_capture_window(SDR_GAIN_HIGH, mock_capture, &m, out, &clipped, &used) == 0);
    CHECK(m.calls == 1 && used == SDR_GAIN_HIGH_DB && clipped == 1);

    /* 2. Manual LOW does not clip when lo_peak <= 1200 */
    m.calls = 0;
    CHECK(sdr_hdr_capture_window(SDR_GAIN_LOW, mock_capture, &m, out, &clipped, &used) == 0);
    CHECK(m.calls == 1 && used == SDR_GAIN_LOW_DB && clipped == 0);

    /* 3. AUTO stays on HIGH when quiet, drops to LOW when hot */
    m.calls = 0; m.hi_peak = 80;
    CHECK(sdr_hdr_capture_window(SDR_GAIN_AUTO, mock_capture, &m, out, &clipped, &used) == 0);
    CHECK(m.calls == 1 && used == SDR_GAIN_HIGH_DB && clipped == 0);

    m.calls = 0; m.hi_peak = 1800; m.lo_peak = 210;
    CHECK(sdr_hdr_capture_window(SDR_GAIN_AUTO, mock_capture, &m, out, &clipped, &used) == 0);
    CHECK(m.calls == 2 && used == SDR_GAIN_LOW_DB && clipped == 0);

    /* 4. HDR recovers BOTH -20 dBm carrier and -85 dBm spur without clipping */
    m.calls = 0; m.hi_peak = 2047; m.lo_peak = 210;
    CHECK(sdr_hdr_capture_window(SDR_GAIN_HDR, mock_capture, &m, out, &clipped, &used) == 0);
    CHECK(m.calls == 2 && clipped == 0);
    CHECK(fabsf(out[168] - (-20.0f)) < 0.01f); /* strong carrier from Low-gain */
    CHECK(fabsf(out[80]  - (-85.0f)) < 0.01f); /* weak spur from High-gain */
    CHECK(fabsf(out[120] - (-49.0f)) < 0.01f); /* smooth blend midpoint */
    CHECK(fabsf(out[10]  - (-95.0f)) < 0.01f); /* quiet floor from High-gain */

    /* 5. HDR reports overload only if Low-gain itself clips */
    m.lo_peak = 1900;
    CHECK(sdr_hdr_capture_window(SDR_GAIN_HDR, mock_capture, &m, out, &clipped, &used) == 0);
    CHECK(clipped == 1);

    if (g_fails) printf("%d failure(s)\n", g_fails);
    return g_fails != 0;
}

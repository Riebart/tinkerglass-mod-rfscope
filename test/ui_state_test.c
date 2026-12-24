// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host unit tests for src/ui_state.c: 5-way joystick nav, span clamping, and quick-bar. */
#include <math.h>
#include <stdio.h>

#include "ui_state.h"

static int g_fails;
#define CHECK(c) do { if (!(c)) { g_fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void)
{
    sdr_ui_state_t s;
    sdr_ui_state_init(&s);
    CHECK(s.mode == SDR_MODE_WATERFALL && s.span == SDR_SPAN_FULL && s.gain == SDR_GAIN_AUTO);
    CHECK(fabsf(s.win_lo_mhz - 5472.0f) < 0.01f && fabsf(s.win_hi_mhz - 5967.0f) < 0.01f);

    /* 1. Zoom in UP: Full -> Common -> Sandbox (+/-40 around R8 5917) -> Live (+/-4) */
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_UP) == 0 && s.span == SDR_SPAN_COMMON);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_UP) == 0 && s.span == SDR_SPAN_SANDBOX);
    CHECK(fabsf(s.win_lo_mhz - 5877.0f) < 0.01f && fabsf(s.win_hi_mhz - 5957.0f) < 0.01f);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_UP) == 0 && s.span == SDR_SPAN_LIVE);
    CHECK(fabsf(s.win_lo_mhz - 5913.0f) < 0.01f && fabsf(s.win_hi_mhz - 5921.0f) < 0.01f);

    /* 2. Cursor movement in Live mode (0.25 MHz steps) */
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_RIGHT) == 0);
    CHECK(fabsf(s.cursor_mhz - 5917.25f) < 0.01f);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_LEFT) == 0);
    CHECK(fabsf(s.cursor_mhz - 5917.0f) < 0.01f);

    /* 3. Quick-bar open, cycle gain Auto -> HDR, Freeze Ref, Zero Heading, BACK closes bar */
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_OK) == 0 && s.qb_open == 1);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_RIGHT) == 0 && s.qb_sel == SDR_QB_GAIN);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_OK) == 0 && s.gain == SDR_GAIN_HDR);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_RIGHT) == 0 && s.qb_sel == SDR_QB_OVERLAY);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_RIGHT) == 0 && s.qb_sel == SDR_QB_REF);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_OK) == 0 && s.ref_frozen == 1 && s.ref_capture_req == 1);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_RIGHT) == 0 && s.qb_sel == SDR_QB_ZERO_HDG);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_OK) == 0 && s.zero_hdg_req == 1);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_BACK) == 0 && s.qb_open == 0);

    /* 4. BACK when zoomed resets to Full; second BACK exits */
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_BACK) == 0 && s.span == SDR_SPAN_FULL);
    CHECK(sdr_ui_handle_key(&s, SDR_KEY_BACK) == 1);

    if (g_fails) printf("%d failure(s)\n", g_fails);
    return g_fails != 0;
}

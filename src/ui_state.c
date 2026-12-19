// SPDX-License-Identifier: AGPL-3.0-or-later
#include "ui_state.h"

#include <string.h>

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void sdr_ui_update_window(sdr_ui_state_t *s)
{
    if (!s) return;
    const float lo_lim = (float)ANALOG_SCAN_MIN; /* 5472 */
    const float hi_lim = (float)ANALOG_SCAN_MAX; /* 5967 */

    if (s->span == SDR_SPAN_FULL) {
        s->win_lo_mhz = lo_lim;
        s->win_hi_mhz = hi_lim;
        s->center_mhz = 0.5f * (lo_lim + hi_lim);
    } else if (s->span == SDR_SPAN_COMMON) {
        s->win_lo_mhz = 5645.0f;
        s->win_hi_mhz = 5945.0f;
        s->center_mhz = 5795.0f;
    } else {
        float half = (s->span == SDR_SPAN_SANDBOX) ? 40.0f : 4.0f;
        float c = clampf(s->center_mhz, lo_lim + half, hi_lim - half);
        s->center_mhz = c;
        s->win_lo_mhz = c - half;
        s->win_hi_mhz = c + half;
    }
    s->cursor_mhz = clampf(s->cursor_mhz, s->win_lo_mhz, s->win_hi_mhz);
}

void sdr_ui_state_init(sdr_ui_state_t *s)
{
    if (!s) return;
    memset(s, 0, sizeof *s);
    s->mode = SDR_MODE_WATERFALL;
    s->span = SDR_SPAN_FULL;
    s->gain = SDR_GAIN_AUTO;
    s->overlay = SDR_OVL_ANALOG;
    s->ant_mode = 0;
    s->center_mhz = 5917.0f; /* Race8 default focus */
    s->cursor_mhz = 5917.0f;
    sdr_ui_update_window(s);
}

static void activate_qb_item(sdr_ui_state_t *s, int dir)
{
    switch (s->qb_sel) {
    case SDR_QB_MODE:
        s->mode = (sdr_mode_t)((s->mode + SDR_MODE_COUNT + dir) % SDR_MODE_COUNT);
        break;
    case SDR_QB_GAIN:
        s->gain = (sdr_gain_mode_t)((s->gain + 4 + dir) % 4);
        break;
    case SDR_QB_OVERLAY:
        s->overlay = (sdr_overlay_t)((s->overlay + SDR_OVL_COUNT + dir) % SDR_OVL_COUNT);
        break;
    case SDR_QB_REF:
        if (!s->ref_frozen) {
            s->ref_frozen = 1;
            s->ref_capture_req = 1;
        } else {
            s->ref_frozen = 0;
        }
        break;
    case SDR_QB_ZERO_HDG:
        s->zero_hdg_req = 1;
        break;
    case SDR_QB_ANT:
        s->ant_mode = (s->ant_mode + 5 + dir) % 5;
        break;
    default:
        break;
    }
}

int sdr_ui_handle_key(sdr_ui_state_t *s, sdr_key_t k)
{
    if (!s || k == SDR_KEY_NONE) return 0;
    if (k == SDR_KEY_EXIT) return 1;

    if (s->qb_open) {
        if (k == SDR_KEY_BACK) {
            s->qb_open = 0;
            return 0;
        }
        if (k == SDR_KEY_LEFT) {
            s->qb_sel = (s->qb_sel + SDR_QB_COUNT - 1) % SDR_QB_COUNT;
        } else if (k == SDR_KEY_RIGHT) {
            s->qb_sel = (s->qb_sel + 1) % SDR_QB_COUNT;
        } else if (k == SDR_KEY_UP || k == SDR_KEY_OK) {
            activate_qb_item(s, +1);
        } else if (k == SDR_KEY_DOWN) {
            activate_qb_item(s, -1);
        }
        return 0;
    }

    if (k == SDR_KEY_OK) {
        s->qb_open = 1;
        return 0;
    }

    if (k == SDR_KEY_BACK) {
        if (s->span != SDR_SPAN_FULL) {
            s->span = SDR_SPAN_FULL;
            s->peak_reset_req = 1;
            s->ref_frozen = 0;
            s->ref_capture_req = 0;
            sdr_ui_update_window(s);
            return 0;
        }
        return 1; /* exit cleanly and restore stock O4 */
    }

    if (k == SDR_KEY_UP) {
        if (s->span + 1 < SDR_SPAN_COUNT) {
            s->span = (sdr_span_t)(s->span + 1);
            s->center_mhz = s->cursor_mhz;
            s->peak_reset_req = 1;
            s->ref_frozen = 0;
            s->ref_capture_req = 0;
            sdr_ui_update_window(s);
        }
        return 0;
    }

    if (k == SDR_KEY_DOWN) {
        if (s->span > SDR_SPAN_FULL) {
            s->span = (sdr_span_t)(s->span - 1);
            s->peak_reset_req = 1;
            s->ref_frozen = 0;
            s->ref_capture_req = 0;
            sdr_ui_update_window(s);
        }
        return 0;
    }

    if (k == SDR_KEY_LEFT || k == SDR_KEY_RIGHT) {
        const float dir = (k == SDR_KEY_RIGHT) ? 1.0f : -1.0f;
        const float step = (s->span == SDR_SPAN_LIVE)    ? 0.25f :
                           (s->span == SDR_SPAN_SANDBOX) ? 1.0f  : 5.0f;
        s->cursor_mhz += dir * step;
        if (s->span == SDR_SPAN_SANDBOX || s->span == SDR_SPAN_LIVE) {
            if (s->cursor_mhz < s->win_lo_mhz || s->cursor_mhz > s->win_hi_mhz) {
                s->center_mhz += dir * step;
            }
        }
        sdr_ui_update_window(s);
    }
    return 0;
}

const char *sdr_mode_label(sdr_mode_t m)
{
    static const char *const L[SDR_MODE_COUNT] = { "Waterfall", "Bench", "DF" };
    return (m >= 0 && m < SDR_MODE_COUNT) ? L[m] : "?";
}

const char *sdr_span_label(sdr_span_t sp)
{
    static const char *const L[SDR_SPAN_COUNT] = { "Full (495M)", "Common (300M)", "Focus (+/-40M)", "Live (+/-4M)" };
    return (sp >= 0 && sp < SDR_SPAN_COUNT) ? L[sp] : "?";
}

const char *sdr_gain_label(sdr_gain_mode_t g)
{
    static const char *const L[4] = { "Low (-20dB)", "High (+10dB)", "Auto", "HDR" };
    return (g >= 0 && g < 4) ? L[g] : "?";
}

const char *sdr_overlay_label(sdr_overlay_t o)
{
    static const char *const L[SDR_OVL_COUNT] = { "Off", "Analog", "O4", "Wi-Fi" };
    return (o >= 0 && o < SDR_OVL_COUNT) ? L[o] : "?";
}

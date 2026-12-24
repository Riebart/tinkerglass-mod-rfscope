// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * ui_state.h — Pure 5-way joystick state machine, span/zoom window math, and
 * bottom quick-bar controller for tinkerglass-mod-sdr.
 */
#ifndef SDR_UI_STATE_H
#define SDR_UI_STATE_H

#include "bands.h"
#include "hdr.h"

typedef enum {
    SDR_KEY_NONE  = 0,
    SDR_KEY_UP    = 1,
    SDR_KEY_DOWN  = 2,
    SDR_KEY_LEFT  = 3,
    SDR_KEY_RIGHT = 4,
    SDR_KEY_OK    = 5,
    SDR_KEY_BACK  = 6,
    SDR_KEY_EXIT  = 7,
} sdr_key_t;

typedef enum {
    SDR_MODE_WATERFALL = 0,
    SDR_MODE_BENCH     = 1,
    SDR_MODE_DF        = 2,
    SDR_MODE_COUNT     = 3,
} sdr_mode_t;

typedef enum {
    SDR_SPAN_FULL    = 0, /* 5472..5967 MHz (495 MHz) */
    SDR_SPAN_COMMON  = 1, /* 5645..5945 MHz (300 MHz) */
    SDR_SPAN_SANDBOX = 2, /* center +/- 40 MHz (80 MHz) */
    SDR_SPAN_LIVE    = 3, /* center +/- 4 MHz (8 MHz, zero-retune) */
    SDR_SPAN_COUNT   = 4,
} sdr_span_t;

typedef enum {
    SDR_OVL_OFF    = 0,
    SDR_OVL_ANALOG = 1,
    SDR_OVL_O4     = 2,
    SDR_OVL_WIFI   = 3,
    SDR_OVL_COUNT  = 4,
} sdr_overlay_t;

typedef enum {
    SDR_QB_MODE     = 0,
    SDR_QB_GAIN     = 1,
    SDR_QB_OVERLAY  = 2,
    SDR_QB_REF      = 3,
    SDR_QB_ZERO_HDG = 4,
    SDR_QB_ANT      = 5,
    SDR_QB_COUNT    = 6,
} sdr_qb_item_t;

typedef struct {
    sdr_mode_t      mode;
    sdr_span_t      span;
    sdr_gain_mode_t gain;
    sdr_overlay_t   overlay;
    int             ant_mode;        /* 0 = All 4, 1..4 = Ant 0..3 */
    float           center_mhz;      /* active center frequency */
    float           cursor_mhz;      /* active cursor frequency */
    float           win_lo_mhz;      /* computed clamped window low edge */
    float           win_hi_mhz;      /* computed clamped window high edge */
    int             qb_open;         /* 1 while bottom quick-bar is visible */
    int             qb_sel;          /* selected item in quick-bar [0..SDR_QB_COUNT-1] */
    int             ref_frozen;      /* 1 when Bench reference trace is frozen */
    int             ref_capture_req; /* 1-shot request to snapshot live -> ref */
    int             zero_hdg_req;    /* 1-shot request to zero IMU yaw heading */
    int             peak_reset_req;  /* 1-shot request to clear peak-hold */
} sdr_ui_state_t;

/* Initialize default UI state (Waterfall, Full span, Auto gain, Analog overlay, R8 cursor). */
void sdr_ui_state_init(sdr_ui_state_t *s);

/* Recompute win_lo_mhz / win_hi_mhz clamped to [ANALOG_SCAN_MIN, ANALOG_SCAN_MAX]. */
void sdr_ui_update_window(sdr_ui_state_t *s);

/* Handle one joystick key event. Returns 1 if the app should exit, 0 otherwise. */
int sdr_ui_handle_key(sdr_ui_state_t *s, sdr_key_t k);

/* Human-readable labels for HUD rendering. */
const char *sdr_mode_label(sdr_mode_t m);
const char *sdr_span_label(sdr_span_t sp);
const char *sdr_gain_label(sdr_gain_mode_t g);
const char *sdr_overlay_label(sdr_overlay_t o);

#endif /* SDR_UI_STATE_H */

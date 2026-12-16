// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * waterfall.h — Pure 32-bit ARGB/BGRA spectrum trace, peak-hold, and scrolling
 * waterfall ring-buffer renderer targeting tg_ui_pixels() (1920x1080).
 * Keeps rendering decoupled from tg_ui so it is 100% host-testable.
 */
#ifndef SDR_WATERFALL_H
#define SDR_WATERFALL_H

#include <stdint.h>

#define SDR_WF_MAX_W   1920
#define SDR_WF_MAX_H   512
#define SDR_DB_MIN_DEF (-95.0f)
#define SDR_DB_MAX_DEF (-15.0f)

typedef struct {
    int w, h;
    int head;      /* index of the most recently pushed row */
    int filled;    /* number of valid rows pushed so far [0..h] */
    float db_min;
    float db_max;
    uint32_t lut[256];
    uint32_t *rows; /* h * w pixels */
} sdr_wf_t;

/* Allocate and initialize a waterfall ring buffer of size (w x h). Returns 0 on success. */
int sdr_wf_init(sdr_wf_t *wf, int w, int h, float db_min, float db_max);

/* Free internal row buffer. */
void sdr_wf_free(sdr_wf_t *wf);

/* Clear waterfall history to background color. */
void sdr_wf_clear(sdr_wf_t *wf);

/* Map a single dBm value to an 0xAARRGGBB Viridis-style color. */
uint32_t sdr_wf_color(const sdr_wf_t *wf, float dbm);

/* Push one new spectrum sweep (n_bins) into the top of the waterfall. */
void sdr_wf_push_row(sdr_wf_t *wf, const float *bins_dbm, int n_bins);

/* Blit the waterfall ring buffer (newest row at top) into framebuffer `fb` at (dst_x, dst_y). */
void sdr_wf_blit(const sdr_wf_t *wf, uint32_t *fb, int fb_w, int fb_h, int dst_x, int dst_y);

/* Draw live spectrum trace, optional peak-hold trace, and optional frozen reference trace
 * into framebuffer `fb` inside rectangle (x, y, w, h). */
void sdr_spec_draw(uint32_t *fb, int fb_w, int fb_h,
                   int x, int y, int w, int h,
                   const float *live_dbm,
                   const float *peak_dbm,
                   const float *ref_dbm,
                   int n_bins,
                   float db_min, float db_max);

#endif /* SDR_WATERFALL_H */

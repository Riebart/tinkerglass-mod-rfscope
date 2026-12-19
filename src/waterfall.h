// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * waterfall.h — Scrolling Viridis waterfall and spectrum trace renderer.
 *
 * Draws directly into a 32-bit ARGB (0xAARRGGBB) pixel buffer so the same code
 * runs on the Goggles 3 (tg_ui framebuffer, 1920x1080) and in headless host tests.
 */
#ifndef SDR_WATERFALL_H
#define SDR_WATERFALL_H

#include <stdint.h>

#define SDR_WF_MAX_W   1920
#define SDR_WF_MAX_H   1080
#define SDR_DB_MIN_DEF (-115.0f)
#define SDR_DB_MAX_DEF (-35.0f)

typedef struct {
    int       w;
    int       h;
    int       head;     /* newest row index in ring [0, h-1] */
    int       filled;   /* rows written so far, capped at h */
    float     db_min;
    float     db_max;
    uint32_t  lut[256]; /* Viridis ARGB colormap */
    uint32_t *rows;     /* w * h ring buffer of ARGB pixels */
} sdr_wf_t;

int  sdr_wf_init(sdr_wf_t *wf, int w, int h, float db_min, float db_max);
void sdr_wf_free(sdr_wf_t *wf);
void sdr_wf_clear(sdr_wf_t *wf);

/* Maps a single dBm value to an ARGB Viridis pixel using wf's dynamic range. */
uint32_t sdr_wf_color(const sdr_wf_t *wf, float dbm);

/* Pushes one new sweep row into the top of the waterfall (newest at top, scrolls down). */
void sdr_wf_push_row(sdr_wf_t *wf, const float *bins_dbm, int n_bins);

/* Blits the waterfall ring buffer into fb (fb_w x fb_h) at (dst_x, dst_y). */
void sdr_wf_blit(const sdr_wf_t *wf, uint32_t *fb, int fb_w, int fb_h, int dst_x, int dst_y);

/*
 * Draws the spectrum plot area [x, y, w, h] into fb:
 *   - dark background + horizontal dB grid lines
 *   - live trace (bright green) with subtle fill
 *   - optional peak-hold trace (amber, pass NULL to omit)
 *   - optional frozen reference trace (cyan/blue, pass NULL to omit)
 */
void sdr_spec_draw(uint32_t *fb, int fb_w, int fb_h,
                   int x, int y, int w, int h,
                   const float *live_dbm,
                   const float *peak_dbm,
                   const float *ref_dbm,
                   int n_bins,
                   float db_min, float db_max);

#endif /* SDR_WATERFALL_H */

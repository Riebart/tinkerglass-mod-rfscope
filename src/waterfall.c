// SPDX-License-Identifier: AGPL-3.0-or-later
#include "waterfall.h"

#include <stdlib.h>
#include <string.h>

#define C_BG       0xff0b1116u
#define C_GRID     0xff1c2933u
#define C_LIVE_LN  0xff34f5a4u
#define C_LIVE_FL  0xff11382eu
#define C_PEAK_LN  0xffffb020u
#define C_REF_LN   0xff3b8cf6u

static void build_viridis_lut(uint32_t lut[256])
{
    static const uint8_t STOPS[5][3] = {
        { 0x10, 0x08, 0x26 }, /* -95 dBm: deep indigo */
        { 0x28, 0x4b, 0x8c }, /* -75 dBm: blue */
        { 0x1f, 0x96, 0x8b }, /* -55 dBm: teal */
        { 0x7a, 0xd1, 0x51 }, /* -35 dBm: lime */
        { 0xfd, 0xe7, 0x25 }, /* -15 dBm: bright yellow */
    };
    for (int i = 0; i < 256; i++) {
        float t = (float)i / 255.0f * 4.0f;
        int idx = (int)t;
        if (idx >= 4) idx = 3;
        float frac = t - (float)idx;
        uint8_t r = (uint8_t)(STOPS[idx][0] + (STOPS[idx + 1][0] - STOPS[idx][0]) * frac);
        uint8_t g = (uint8_t)(STOPS[idx][1] + (STOPS[idx + 1][1] - STOPS[idx][1]) * frac);
        uint8_t b = (uint8_t)(STOPS[idx][2] + (STOPS[idx + 1][2] - STOPS[idx][2]) * frac);
        lut[i] = 0xff000000u | ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
    }
}

int sdr_wf_init(sdr_wf_t *wf, int w, int h, float db_min, float db_max)
{
    if (!wf || w <= 0 || h <= 0 || w > SDR_WF_MAX_W || h > SDR_WF_MAX_H || db_max <= db_min)
        return -1;
    memset(wf, 0, sizeof *wf);
    wf->rows = malloc((size_t)w * (size_t)h * sizeof(uint32_t));
    if (!wf->rows) return -1;
    wf->w = w;
    wf->h = h;
    wf->db_min = db_min;
    wf->db_max = db_max;
    build_viridis_lut(wf->lut);
    sdr_wf_clear(wf);
    return 0;
}

void sdr_wf_free(sdr_wf_t *wf)
{
    if (!wf) return;
    free(wf->rows);
    wf->rows = NULL;
    wf->w = wf->h = wf->head = wf->filled = 0;
}

void sdr_wf_clear(sdr_wf_t *wf)
{
    if (!wf || !wf->rows) return;
    size_t n = (size_t)wf->w * (size_t)wf->h;
    for (size_t i = 0; i < n; i++) wf->rows[i] = C_BG;
    wf->head = 0;
    wf->filled = 0;
}

uint32_t sdr_wf_color(const sdr_wf_t *wf, float dbm)
{
    if (!wf) return C_BG;
    float norm = (dbm - wf->db_min) / (wf->db_max - wf->db_min);
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    int idx = (int)(norm * 255.0f + 0.5f);
    if (idx < 0) idx = 0;
    if (idx > 255) idx = 255;
    return wf->lut[idx];
}

void sdr_wf_push_row(sdr_wf_t *wf, const float *bins_dbm, int n_bins)
{
    if (!wf || !wf->rows || !bins_dbm || n_bins <= 0) return;

    wf->head = (wf->head + wf->h - 1) % wf->h;
    if (wf->filled < wf->h) wf->filled++;
    uint32_t *dst = wf->rows + (size_t)wf->head * (size_t)wf->w;

    for (int px = 0; px < wf->w; px++) {
        /* Max-hold across any bins mapped to this pixel so narrow spurs are never dropped. */
        int b0 = (px * n_bins) / wf->w;
        int b1 = ((px + 1) * n_bins) / wf->w;
        if (b1 <= b0) b1 = b0 + 1;
        if (b1 > n_bins) b1 = n_bins;
        float mx = bins_dbm[b0];
        for (int b = b0 + 1; b < b1; b++) {
            if (bins_dbm[b] > mx) mx = bins_dbm[b];
        }
        dst[px] = sdr_wf_color(wf, mx);
    }
}

void sdr_wf_blit(const sdr_wf_t *wf, uint32_t *fb, int fb_w, int fb_h, int dst_x, int dst_y)
{
    if (!wf || !wf->rows || !fb || fb_w <= 0 || fb_h <= 0) return;

    int copy_w = wf->w;
    int src_x0 = 0;
    if (dst_x < 0) { src_x0 = -dst_x; copy_w += dst_x; dst_x = 0; }
    if (dst_x + copy_w > fb_w) copy_w = fb_w - dst_x;
    if (copy_w <= 0) return;

    for (int r = 0; r < wf->h; r++) {
        int y = dst_y + r;
        if (y < 0 || y >= fb_h) continue;
        int ring_row = (wf->head + r) % wf->h;
        const uint32_t *src = wf->rows + (size_t)ring_row * (size_t)wf->w + src_x0;
        uint32_t *dst = fb + (size_t)y * (size_t)fb_w + dst_x;
        memcpy(dst, src, (size_t)copy_w * sizeof(uint32_t));
    }
}

static int db_to_y(float dbm, float db_min, float db_max, int y0, int h)
{
    float norm = (dbm - db_min) / (db_max - db_min);
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;
    int py = y0 + h - 1 - (int)(norm * (float)(h - 1) + 0.5f);
    if (py < y0) py = y0;
    if (py >= y0 + h) py = y0 + h - 1;
    return py;
}

static void draw_trace(uint32_t *fb, int fb_w, int fb_h,
                       int x, int y, int w, int h,
                       const float *bins, int n_bins,
                       float db_min, float db_max,
                       uint32_t col, int fill_under, uint32_t fill_col)
{
    int prev_y = -1;
    for (int px = 0; px < w; px++) {
        int gx = x + px;
        if (gx < 0 || gx >= fb_w) continue;
        int b0 = (px * n_bins) / w;
        int b1 = ((px + 1) * n_bins) / w;
        if (b1 <= b0) b1 = b0 + 1;
        if (b1 > n_bins) b1 = n_bins;
        float mx = bins[b0];
        for (int b = b0 + 1; b < b1; b++) if (bins[b] > mx) mx = bins[b];
        int py = db_to_y(mx, db_min, db_max, y, h);

        if (fill_under) {
            for (int fy = py + 1; fy < y + h && fy < fb_h; fy++) {
                if (fy >= 0) fb[(size_t)fy * (size_t)fb_w + gx] = fill_col;
            }
        }
        int y_lo = (prev_y >= 0 && prev_y < py) ? prev_y : py;
        int y_hi = (prev_y >= 0 && prev_y > py) ? prev_y : py;
        for (int ly = y_lo; ly <= y_hi; ly++) {
            if (ly >= 0 && ly < fb_h) fb[(size_t)ly * (size_t)fb_w + gx] = col;
        }
        prev_y = py;
    }
}

void sdr_spec_draw(uint32_t *fb, int fb_w, int fb_h,
                   int x, int y, int w, int h,
                   const float *live_dbm,
                   const float *peak_dbm,
                   const float *ref_dbm,
                   int n_bins,
                   float db_min, float db_max)
{
    if (!fb || fb_w <= 0 || fb_h <= 0 || w <= 0 || h <= 0 || db_max <= db_min) return;

    /* Clear plot background */
    for (int py = y; py < y + h; py++) {
        if (py < 0 || py >= fb_h) continue;
        uint32_t *row = fb + (size_t)py * (size_t)fb_w;
        for (int px = x; px < x + w; px++) {
            if (px >= 0 && px < fb_w) row[px] = C_BG;
        }
    }

    /* Horizontal dB grid lines (-30, -50, -70, -90 dBm) */
    static const float GRIDS[] = { -30.0f, -50.0f, -70.0f, -90.0f };
    for (unsigned g = 0; g < sizeof GRIDS / sizeof GRIDS[0]; g++) {
        if (GRIDS[g] <= db_min || GRIDS[g] >= db_max) continue;
        int gy = db_to_y(GRIDS[g], db_min, db_max, y, h);
        if (gy < 0 || gy >= fb_h) continue;
        uint32_t *row = fb + (size_t)gy * (size_t)fb_w;
        for (int px = x; px < x + w; px++) {
            if (px >= 0 && px < fb_w) row[px] = C_GRID;
        }
    }

    if (n_bins <= 0) return;
    if (live_dbm)
        draw_trace(fb, fb_w, fb_h, x, y, w, h, live_dbm, n_bins, db_min, db_max, C_LIVE_LN, 1, C_LIVE_FL);
    if (ref_dbm)
        draw_trace(fb, fb_w, fb_h, x, y, w, h, ref_dbm, n_bins, db_min, db_max, C_REF_LN, 0, 0);
    if (peak_dbm)
        draw_trace(fb, fb_w, fb_h, x, y, w, h, peak_dbm, n_bins, db_min, db_max, C_PEAK_LN, 0, 0);
}

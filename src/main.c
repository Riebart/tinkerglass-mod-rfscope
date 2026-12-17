// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * main.c — On-device entry point for tinkerglass-mod-sdr (riebart_sdr).
 *   - Calls radio_park() BEFORE radio_open() so radio_park()'s close(R.fd) does not clobber R.fd.
 *   - Streams RADIO_ALL with IQP_F_FOUR (IQP_FMT_IQ8X4) and deinterleaves Ant 0..3 in software
 *     while computing live 4-antenna RMS power for DF mode.
 *   - Maps FFT bins using exact SDR_SAMPLE_RATE_HZ (15.36 MHz) within the clean +/-4.2 MHz passband.
 *   - Runs a dedicated pthread key-pump calling tg_ui_key(g_ui, 50) so joystick/OK/BACK events are
 *     never missed during blocking USB tune/stop calls, with immediate HUD redraw on input.
 */
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#ifndef TG_HOST
#include "tg_hub.h"
#include "tg_ui.h"
#endif

#include "bench.h"
#include "df.h"
#include "fft.h"
#include "gfsk.h"
#include "hdr.h"
#include "load.h"
#include "lock.h"
#include "radio.h"
#include "ui_state.h"
#include "waterfall.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define SDR_DISP_BINS     512
#define SDR_IQ_FLAGS      (RADIO_FLAGS | IQP_F_FOUR)
#define SDR_SETTLE_FRAMES 1
#define SDR_FRAME_TMO_MS  120

typedef struct {
    int       ant_idx; /* 0..3 selected antenna for IQ8X4 deinterleave */
    sdr_fft_t fft;
    float     last_ant_dbm[4];
    uint32_t  frames_ok;
    uint32_t  frames_tmo;
    uint8_t   last_fmt;
    int       last_key;
} capture_ctx_t;

static int find_hook(char *out, size_t n)
{
    char exe[512];
    ssize_t r = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (r <= 0 || (size_t)r >= sizeof exe) return -1;
    exe[r] = '\0';
    char *slash = strrchr(exe, '/');
    if (!slash) return -1;
    *slash = '\0';
    slash = strrchr(exe, '/');
    if (!slash) return -1;
    *slash = '\0';
    int k = snprintf(out, n, "%s/assets/radio_hook.bin", exe);
    return (k > 0 && (size_t)k < n) ? 0 : -1;
}

static int sparrow_capture_cb(void *vctx, int gain_db, float out_dbm[SDR_FFT_N], uint16_t *out_peak)
{
    capture_ctx_t *ctx = (capture_ctx_t *)vctx;
    radio_gain_again(gain_db);

    radio_frame_t *f = NULL;
    int settled = 0;
    for (int tries = 0; tries < SDR_SETTLE_FRAMES + 3; tries++) {
        f = radio_next(SDR_FRAME_TMO_MS);
        if (!f) { ctx->frames_tmo++; return -1; }
        if (f->u.h.n >= SDR_FFT_N) {
            if (++settled >= SDR_SETTLE_FRAMES) break;
        }
        radio_done();
        f = NULL;
    }
    if (!f) { ctx->frames_tmo++; return -1; }

    ctx->frames_ok++;
    if (out_peak) *out_peak = f->u.h.peak;

    const uint8_t *payload = f->u.bytes + sizeof f->u.h;
    const uint8_t fmt = f->u.h.fmt & IQP_FMT_MASK;
    ctx->last_fmt = fmt;

    if (fmt == IQP_FMT_IQ8X4) {
        static int8_t iq_buf[SDR_FFT_N * 2 * 4];
        size_t n_samp = f->u.h.n;
        if (n_samp > SDR_FFT_N * 4u) n_samp = SDR_FFT_N * 4u;
        int ant = ctx->ant_idx & 3;
        const int8_t *src = (const int8_t *)payload;
        double sum_p[4] = { 0.0, 0.0, 0.0, 0.0 };
        for (size_t i = 0; i < n_samp; i++) {
            for (int a = 0; a < 4; a++) {
                int ii = src[8 * i + 2 * a];
                int qq = src[8 * i + 2 * a + 1];
                sum_p[a] += (double)(ii * ii + qq * qq);
            }
            iq_buf[2 * i]     = src[8 * i + 2 * ant];
            iq_buf[2 * i + 1] = src[8 * i + 2 * ant + 1];
        }
        for (int a = 0; a < 4; a++) {
            double avg = sum_p[a] / (double)n_samp;
            float db = (avg > 1e-6) ? (10.0f * log10f((float)(avg / (127.0 * 127.0))) - (float)gain_db - 30.0f) : SDR_DB_MIN_DEF;
            ctx->last_ant_dbm[a] = db < SDR_DB_MIN_DEF ? SDR_DB_MIN_DEF : db;
        }
        sdr_fft_welch_iq8(&ctx->fft, iq_buf, n_samp, out_dbm, gain_db, 0);
    } else if (fmt == IQP_FMT_IQ8_MRC4) {
        uint32_t pre[4];
        memcpy(pre, payload, sizeof pre);
        int up_bits = (int)IQP_IQ8_MRC4_UP(pre[0]);
        for (int a = 0; a < 4; a++) {
            uint32_t p = IQP_IQ8_MRC4_POWER(pre[a]);
            ctx->last_ant_dbm[a] = (p > 0u) ? (10.0f * log10f((float)p) - 90.0f - (float)gain_db) : SDR_DB_MIN_DEF;
        }
        const int8_t *iq = (const int8_t *)(payload + IQP_IQ8_MRC4_PRELUDE);
        size_t n_samp = (size_t)f->u.h.n;
        if (n_samp > 2048u) n_samp = 2048u;
        sdr_fft_welch_iq8(&ctx->fft, iq, n_samp, out_dbm, gain_db, up_bits);
    } else {
        float pk = f->u.h.peak > 0 ? (float)f->u.h.peak : 1.0f;
        float dbm = 20.0f * log10f(pk / 2047.0f) - (float)gain_db - 30.0f;
        if (dbm < SDR_DB_MIN_DEF) dbm = SDR_DB_MIN_DEF;
        for (int i = 0; i < SDR_FFT_N; i++) out_dbm[i] = dbm;
    }

    radio_done();
    return 0;
}

static void reset_trace(float *buf, int n, float val)
{
    for (int i = 0; i < n; i++) buf[i] = val;
}

static void map_window_to_disp(float center_f, const float win_dbm[SDR_FFT_N],
                               float win_lo, float win_hi, float span_mhz,
                               float live_dbm[SDR_DISP_BINS])
{
    const float bin_mhz = ((float)SDR_SAMPLE_RATE_HZ / 1e6f) / (float)SDR_FFT_N; /* 0.06 MHz */
    for (int b = 0; b < SDR_FFT_N; b++) {
        float offset_mhz = ((float)b - (float)(SDR_FFT_N / 2)) * bin_mhz;
        if (fabsf(offset_mhz) > 4.2f) continue; /* keep clean central 8.4 MHz passband */
        float bin_f = center_f + offset_mhz;
        if (bin_f < win_lo || bin_f > win_hi) continue;
        int idx = (int)(((bin_f - win_lo) / span_mhz) * (float)(SDR_DISP_BINS - 1) + 0.5f);
        if (idx < 0) idx = 0;
        if (idx >= SDR_DISP_BINS) idx = SDR_DISP_BINS - 1;
        if (win_dbm[b] > live_dbm[idx]) live_dbm[idx] = win_dbm[b];
    }
}

#ifndef TG_HOST
typedef struct {
    tg_ui          *g_ui;
    int             stop;
    pthread_mutex_t mu;
    int             q[32];
    unsigned        wr, rd;
    int             last_key;
} key_pump_t;

static void *key_pump_thread(void *arg)
{
    key_pump_t *kp = (key_pump_t *)arg;
    while (!__atomic_load_n(&kp->stop, __ATOMIC_ACQUIRE)) {
        int tk = tg_ui_key(kp->g_ui, 50);
        if (tk <= 0) continue;
        pthread_mutex_lock(&kp->mu);
        kp->last_key = tk;
        if (kp->wr - kp->rd < 32u) kp->q[kp->wr++ & 31u] = tk;
        pthread_mutex_unlock(&kp->mu);
    }
    return NULL;
}

static sdr_key_t map_tg_key(int k)
{
    switch (k) {
    case TG_UI_UP:    return SDR_KEY_UP;
    case TG_UI_DOWN:  return SDR_KEY_DOWN;
    case TG_UI_LEFT:  return SDR_KEY_LEFT;
    case TG_UI_RIGHT: return SDR_KEY_RIGHT;
    case TG_UI_OK:    return SDR_KEY_OK;
    case TG_UI_BACK:  return SDR_KEY_BACK;
    case TG_UI_EXIT:  return SDR_KEY_EXIT;
    default:          return SDR_KEY_NONE;
    }
}

static int drain_keys(key_pump_t *kp, sdr_ui_state_t *ui, capture_ctx_t *cap, int *got_any)
{
    int quit = 0;
    if (got_any) *got_any = 0;
    for (;;) {
        int tk = 0;
        pthread_mutex_lock(&kp->mu);
        if (kp->rd != kp->wr) tk = kp->q[kp->rd++ & 31u];
        cap->last_key = kp->last_key;
        pthread_mutex_unlock(&kp->mu);
        if (tk == 0) break;
        if (got_any) *got_any = 1;
        if (sdr_ui_handle_key(ui, map_tg_key(tk))) { quit = 1; break; }
    }
    return quit;
}

static void draw_char(uint32_t *px, int x0, int y0, char c, int scale, uint32_t col)
{
    static const uint8_t G[44][7] = {
        {0x0e,0x11,0x13,0x15,0x19,0x11,0x0e},{0x04,0x0c,0x04,0x04,0x04,0x04,0x0e},
        {0x0e,0x11,0x01,0x02,0x04,0x08,0x1f},{0x1f,0x02,0x04,0x02,0x01,0x11,0x0e},
        {0x02,0x06,0x0a,0x12,0x1f,0x02,0x02},{0x1f,0x10,0x1e,0x01,0x01,0x11,0x0e},
        {0x06,0x08,0x10,0x1e,0x11,0x11,0x0e},{0x1f,0x01,0x02,0x04,0x08,0x08,0x08},
        {0x0e,0x11,0x11,0x0e,0x11,0x11,0x0e},{0x0e,0x11,0x11,0x0f,0x01,0x02,0x0c},
        {0x0e,0x11,0x11,0x1f,0x11,0x11,0x11},{0x1e,0x11,0x11,0x1e,0x11,0x11,0x1e},
        {0x0e,0x11,0x10,0x10,0x10,0x11,0x0e},{0x1c,0x12,0x11,0x11,0x11,0x12,0x1c},
        {0x1f,0x10,0x10,0x1e,0x10,0x10,0x1f},{0x1f,0x10,0x10,0x1e,0x10,0x10,0x10},
        {0x0e,0x11,0x10,0x17,0x11,0x11,0x0f},{0x11,0x11,0x11,0x1f,0x11,0x11,0x11},
        {0x0e,0x04,0x04,0x04,0x04,0x04,0x0e},{0x07,0x02,0x02,0x02,0x02,0x12,0x0c},
        {0x11,0x12,0x14,0x18,0x14,0x12,0x11},{0x10,0x10,0x10,0x10,0x10,0x10,0x1f},
        {0x11,0x1b,0x15,0x15,0x11,0x11,0x11},{0x11,0x19,0x15,0x13,0x11,0x11,0x11},
        {0x0e,0x11,0x11,0x11,0x11,0x11,0x0e},{0x1e,0x11,0x11,0x1e,0x10,0x10,0x10},
        {0x0e,0x11,0x11,0x11,0x15,0x12,0x0d},{0x1e,0x11,0x11,0x1e,0x14,0x12,0x11},
        {0x0f,0x10,0x10,0x0e,0x01,0x01,0x1e},{0x1f,0x04,0x04,0x04,0x04,0x04,0x04},
        {0x11,0x11,0x11,0x11,0x11,0x11,0x0e},{0x11,0x11,0x11,0x11,0x11,0x0a,0x04},
        {0x11,0x11,0x11,0x15,0x15,0x1b,0x11},{0x11,0x11,0x0a,0x04,0x0a,0x11,0x11},
        {0x11,0x11,0x0a,0x04,0x04,0x04,0x04},{0x1f,0x01,0x02,0x04,0x08,0x10,0x1f},
        {0x00,0x00,0x00,0x00,0x00,0x0c,0x0c},{0x00,0x00,0x00,0x1f,0x00,0x00,0x00},
        {0x00,0x04,0x04,0x1f,0x04,0x04,0x00},{0x00,0x0c,0x0c,0x00,0x0c,0x0c,0x00},
        {0x01,0x02,0x02,0x04,0x08,0x08,0x10},{0x02,0x04,0x08,0x08,0x08,0x04,0x02},
        {0x08,0x04,0x02,0x02,0x02,0x04,0x08},{0x04,0x04,0x04,0x04,0x04,0x04,0x04},
    };
    int idx = -1;
    if (c >= '0' && c <= '9') idx = c - '0';
    else if (c >= 'A' && c <= 'Z') idx = 10 + (c - 'A');
    else if (c >= 'a' && c <= 'z') idx = 10 + (c - 'a');
    else if (c == '.') idx = 36; else if (c == '-') idx = 37;
    else if (c == '+') idx = 38; else if (c == ':') idx = 39;
    else if (c == '/') idx = 40; else if (c == '(') idx = 41;
    else if (c == ')') idx = 42; else if (c == '|') idx = 43;
    if (idx < 0) return;

    for (int r = 0; r < 7; r++) {
        uint8_t bits = G[idx][r];
        for (int b = 0; b < 5; b++) {
            if (!(bits & (0x10 >> b))) continue;
            for (int dy = 0; dy < scale; dy++) {
                int y = y0 + r * scale + dy;
                if (y < 0 || y >= TG_UI_H) continue;
                for (int dx = 0; dx < scale; dx++) {
                    int x = x0 + b * scale + dx;
                    if (x >= 0 && x < TG_UI_W) px[(size_t)y * TG_UI_W + x] = col;
                }
            }
        }
    }
}

static void draw_text(uint32_t *px, int x, int y, const char *s, int scale, uint32_t col)
{
    for (; *s; s++, x += 6 * scale) draw_char(px, x, y, *s, scale, col);
}

static void fill_rect(uint32_t *px, int x0, int y0, int w, int h, uint32_t col)
{
    for (int y = y0; y < y0 + h; y++) {
        if (y < 0 || y >= TG_UI_H) continue;
        uint32_t *row = px + (size_t)y * TG_UI_W;
        for (int x = x0; x < x0 + w; x++) {
            if (x >= 0 && x < TG_UI_W) row[x] = col;
        }
    }
}

static void draw_channel_overlay(uint32_t *px, const sdr_ui_state_t *ui)
{
    int n = 0;
    const sdr_channel_t *tbl = sdr_overlay_table(ui->overlay, &n);
    float span = ui->win_hi_mhz - ui->win_lo_mhz;
    if (!tbl || n <= 0 || span <= 0.0f) return;

    for (int i = 0; i < n; i++) {
        if (tbl[i].center_mhz < ui->win_lo_mhz || tbl[i].center_mhz > ui->win_hi_mhz) continue;
        int x = (int)(((tbl[i].center_mhz - ui->win_lo_mhz) / span) * (float)(TG_UI_W - 1));
        if (x < 0 || x >= TG_UI_W) continue;
        for (int y = 80; y < 520; y += 4) px[(size_t)y * TG_UI_W + x] = 0xff304860u;
        draw_text(px, x + 4, 88, tbl[i].name, 2, 0xff80b8e0u);
    }
}

static void draw_df_panel(uint32_t *px, const sdr_df_t *df)
{
    fill_rect(px, 1460, 540, 440, 460, 0xff0d151du);

    for (int a = 0; a < 4; a++) {
        float norm = (df->ant_dbm[a] - SDR_DB_MIN_DEF) / (SDR_DB_MAX_DEF - SDR_DB_MIN_DEF);
        if (norm < 0.0f) norm = 0.0f;
        if (norm > 1.0f) norm = 1.0f;
        int bh = (int)(norm * 140.0f);
        int bx = 1485 + a * 48;
        uint32_t col = (a == df->strongest_ant) ? 0xff34f5a4u : 0xff3b8cf6u;
        fill_rect(px, bx, 700 - bh, 32, bh, col);
        char lbl[4] = { 'A', (char)('0' + a), 0, 0 };
        draw_text(px, bx + 4, 710, lbl, 2, 0xffffffffu);
    }

    const int cx = 1775, cy = 770, rmax = 110;
    for (int i = 0; i < SDR_DF_BINS; i++) {
        if (!df->polar_seen[i]) continue;
        float ang = (((float)i + 0.5f) * (360.0f / (float)SDR_DF_BINS) - 90.0f) * (float)(M_PI / 180.0);
        float norm = (df->polar_dbm[i] - SDR_DB_MIN_DEF) / (SDR_DB_MAX_DEF - SDR_DB_MIN_DEF);
        if (norm < 0.05f) norm = 0.05f;
        if (norm > 1.0f) norm = 1.0f;
        int r = (int)(norm * (float)rmax);
        for (int k = 0; k <= r; k += 2) {
            int x = cx + (int)(cosf(ang) * (float)k);
            int y = cy + (int)(sinf(ang) * (float)k);
            if (x >= 0 && x < TG_UI_W && y >= 0 && y < TG_UI_H) px[(size_t)y * TG_UI_W + x] = 0xffffb020u;
        }
    }
    float hang = (df->heading_deg - 90.0f) * (float)(M_PI / 180.0);
    for (int k = 0; k <= rmax; k++) {
        int x = cx + (int)(cosf(hang) * (float)k);
        int y = cy + (int)(sinf(hang) * (float)k);
        if (x >= 0 && x < TG_UI_W && y >= 0 && y < TG_UI_H) px[(size_t)y * TG_UI_W + x] = 0xffffffffu;
    }

    char info[64];
    snprintf(info, sizeof info, "HDG %.0f | BEST %.0f", df->heading_deg, df->best_deg);
    draw_text(px, 1480, 955, info, 2, 0xffd0e8ffu);
}

static void draw_hud(uint32_t *px, const sdr_ui_state_t *ui, const sdr_bench_result_t *bench,
                     const capture_ctx_t *cap, const sdr_df_t *df, float sweep_frac)
{
    draw_channel_overlay(px, ui);
    if (ui->mode == SDR_MODE_DF) draw_df_panel(px, df);

    uint32_t top_col = bench->overload ? 0xffc02020u : 0xff101a24u;
    fill_rect(px, 0, 0, TG_UI_W, 80, top_col);

    if (sweep_frac > 0.0f && sweep_frac < 1.0f) {
        int pw = (int)(sweep_frac * (float)TG_UI_W);
        fill_rect(px, 0, 74, pw, 6, 0xff34f5a4u);
    }

    char top[160];
    snprintf(top, sizeof top, "SDR %s | %s | %s | PK %.1f MHZ %.0f DBM (%s %+.1f) | F:%u/%u",
             sdr_mode_label(ui->mode), sdr_span_label(ui->span), sdr_gain_label(ui->gain),
             bench->peak_mhz, bench->peak_dbm,
             bench->ch_name[0] ? bench->ch_name : "--", bench->offset_mhz,
             cap->frames_ok, cap->frames_tmo);
    draw_text(px, 24, 24, top, 3, 0xffffffffu);

    uint32_t bot_col = ui->qb_open ? 0xff1b3348u : 0xff101a24u;
    fill_rect(px, 0, 1020, TG_UI_W, 60, bot_col);

    char bot[160];
    if (ui->qb_open) {
        snprintf(bot, sizeof bot, "QUICKBAR: MODE:%s | GAIN:%s | OVL:%s | REF:%s | ANT:%d  (BACK CLOSES)",
                 sdr_mode_label(ui->mode), sdr_gain_label(ui->gain),
                 sdr_overlay_label(ui->overlay), ui->ref_frozen ? "ON" : "OFF", ui->ant_mode);
    } else {
        snprintf(bot, sizeof bot, "CUR %.2f MHZ | %.0f - %.0f MHZ | UP/DN ZOOM | OK MENU | BACK EXIT | K:%d",
                 ui->cursor_mhz, ui->win_lo_mhz, ui->win_hi_mhz, cap->last_key);
    }
    draw_text(px, 24, 1038, bot, 3, 0xffd0e8ffu);

    float span = ui->win_hi_mhz - ui->win_lo_mhz;
    if (span > 0.0f) {
        int cx = (int)(((ui->cursor_mhz - ui->win_lo_mhz) / span) * (float)(TG_UI_W - 1));
        if (cx >= 0 && cx < TG_UI_W) {
            for (int y = 80; y < 1020; y++) px[(size_t)y * TG_UI_W + cx] = 0xffffffffu;
        }
    }
}
#endif

static int sdr_worker(const volatile int *stop, void *ctx)
{
    (void)ctx;

#ifndef TG_HOST
    tg_ui *g_ui = tg_ui_open("riebart_sdr");
    if (!g_ui) {
        fprintf(stderr, "sdr: tg_ui_open failed\n");
        return 1;
    }
    key_pump_t kp;
    memset(&kp, 0, sizeof kp);
    kp.g_ui = g_ui;
    pthread_mutex_init(&kp.mu, NULL);
    pthread_t key_th;
    int key_th_ok = (pthread_create(&key_th, NULL, key_pump_thread, &kp) == 0);

    int g_hub = -1;
    {
        int st = 0;
        tg_hub_welcome w;
        g_hub = tg_hub_open("riebart_sdr", &w, &st);
        if (g_hub >= 0 && tg_hub_subscribe(g_hub, TG_HUB_TOPIC_IMU) != TG_HUB_OK) {
            tg_hub_close(g_hub);
            g_hub = -1;
        }
    }
#endif

    /* radio_park() opens & closes R.fd internally, so it MUST run before radio_open()! */
    radio_park(2000, stop);
    if (radio_open() != 0) {
        fprintf(stderr, "sdr: radio_open failed\n");
#ifndef TG_HOST
        if (g_hub >= 0) tg_hub_close(g_hub);
        if (key_th_ok) { __atomic_store_n(&kp.stop, 1, __ATOMIC_RELEASE); pthread_join(key_th, NULL); }
        pthread_mutex_destroy(&kp.mu);
        tg_ui_close(g_ui);
#endif
        return 1;
    }

    sdr_ui_state_t ui;
    sdr_ui_state_init(&ui);

    sdr_wf_t wf;
    if (sdr_wf_init(&wf, 1920, 480, SDR_DB_MIN_DEF, SDR_DB_MAX_DEF) != 0) {
        radio_close();
#ifndef TG_HOST
        if (g_hub >= 0) tg_hub_close(g_hub);
        if (key_th_ok) { __atomic_store_n(&kp.stop, 1, __ATOMIC_RELEASE); pthread_join(key_th, NULL); }
        pthread_mutex_destroy(&kp.mu);
        tg_ui_close(g_ui);
#endif
        return 1;
    }

    sdr_df_t df;
    sdr_df_init(&df);
    float raw_yaw_deg = 0.0f;

    float live_dbm[SDR_DISP_BINS];
    float peak_dbm[SDR_DISP_BINS];
    float ref_dbm[SDR_DISP_BINS];
    float win_dbm[SDR_FFT_N];
    reset_trace(live_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);
    reset_trace(peak_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);
    reset_trace(ref_dbm,  SDR_DISP_BINS, SDR_DB_MIN_DEF);

    capture_ctx_t cap;
    memset(&cap, 0, sizeof cap);
    sdr_fft_init(&cap.fft);

    int streaming_live = 0;
    int live_mhz = 0;
    int quit = 0;

    while (!*stop && !quit) {
#ifndef TG_HOST
        if (g_hub >= 0) {
            tg_hub_msg m;
            while (tg_hub_recv(g_hub, &m, 0) > 0) {
                if (m.hdr.type == TG_HUB_SAMPLE && m.hdr.topic == TG_HUB_TOPIC_IMU) {
                    float yaw, pitch, roll;
                    tg_hub_imu_ypr(&m.u.imu, &yaw, &pitch, &roll);
                    raw_yaw_deg = yaw;
                }
            }
        }
        if (drain_keys(&kp, &ui, &cap, NULL)) { quit = 1; break; }
#endif
        if (ui.zero_hdg_req) {
            sdr_df_zero_heading(&df, raw_yaw_deg);
            sdr_df_reset_polar(&df);
            ui.zero_hdg_req = 0;
        }
        if (ui.peak_reset_req) {
            reset_trace(peak_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);
            ui.peak_reset_req = 0;
        }

        cap.ant_idx = (ui.ant_mode >= 1 && ui.ant_mode <= 4) ? (ui.ant_mode - 1) : 0;
        int any_clip = 0;
        float span_mhz = ui.win_hi_mhz - ui.win_lo_mhz;
        if (span_mhz < 8.0f) span_mhz = 8.0f;

        reset_trace(live_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);

        if (ui.span == SDR_SPAN_LIVE) {
            int target_mhz = (int)(ui.center_mhz + 0.5f);
            if (!streaming_live || live_mhz != target_mhz) {
                if (streaming_live) { radio_stop(); streaming_live = 0; }
                if (radio_tune(target_mhz) == 0 && radio_start(RADIO_ALL, SDR_IQ_FLAGS) == 0) {
                    streaming_live = 1;
                    live_mhz = target_mhz;
                }
            }
            if (streaming_live) {
                int clipped = 0, used_gain = 0;
                if (sdr_hdr_capture_window(ui.gain, sparrow_capture_cb, &cap,
                                           win_dbm, &clipped, &used_gain) == 0) {
                    if (clipped) any_clip = 1;
                    map_window_to_disp((float)live_mhz, win_dbm,
                                       ui.win_lo_mhz, ui.win_hi_mhz, span_mhz, live_dbm);
                }
            }
        } else {
            if (streaming_live) { radio_stop(); streaming_live = 0; }
#ifndef TG_HOST
            sdr_span_t start_span = ui.span;
            int step_i = 0;
#endif
            for (float f = ui.win_lo_mhz + 4.0f; f <= ui.win_hi_mhz - 3.9f && !*stop && !quit; f += 8.0f) {
#ifndef TG_HOST
                int got_key = 0;
                if (drain_keys(&kp, &ui, &cap, &got_key)) { quit = 1; break; }
                if (ui.span != start_span) break;
#endif
                if (radio_tune((int)(f + 0.5f)) != 0) continue;
                if (radio_start(RADIO_ALL, SDR_IQ_FLAGS) != 0) continue;

                int clipped = 0, used_gain = 0;
                if (sdr_hdr_capture_window(ui.gain, sparrow_capture_cb, &cap,
                                           win_dbm, &clipped, &used_gain) == 0) {
                    if (clipped) any_clip = 1;
                    map_window_to_disp(f, win_dbm,
                                       ui.win_lo_mhz, ui.win_hi_mhz, span_mhz, live_dbm);
                }
                radio_stop();

#ifndef TG_HOST
                if (got_key || ((++step_i & 3) == 0)) {
                    float frac = (f - ui.win_lo_mhz) / span_mhz;
                    sdr_bench_result_t pb;
                    sdr_bench_measure(live_dbm, ui.ref_frozen ? ref_dbm : NULL, SDR_DISP_BINS,
                                      ui.win_lo_mhz, ui.win_hi_mhz, ui.overlay, any_clip, &pb);
                    uint32_t *px = tg_ui_pixels(g_ui);
                    sdr_spec_draw(px, TG_UI_W, TG_UI_H, 0, 80, TG_UI_W, 440,
                                  live_dbm, peak_dbm, ui.ref_frozen ? ref_dbm : NULL,
                                  SDR_DISP_BINS, SDR_DB_MIN_DEF, SDR_DB_MAX_DEF);
                    sdr_wf_blit(&wf, px, TG_UI_W, TG_UI_H, 0, 540);
                    draw_hud(px, &ui, &pb, &cap, &df, frac);
                    tg_ui_present(g_ui);
                }
#endif
            }
        }

        if (quit || *stop) break;

        for (int i = 0; i < SDR_DISP_BINS; i++) {
            if (live_dbm[i] > peak_dbm[i]) peak_dbm[i] = live_dbm[i];
        }
        if (ui.ref_capture_req) {
            memcpy(ref_dbm, live_dbm, sizeof ref_dbm);
            ui.ref_capture_req = 0;
        }

        sdr_wf_push_row(&wf, live_dbm, SDR_DISP_BINS);

        sdr_bench_result_t bench;
        sdr_bench_measure(live_dbm, ui.ref_frozen ? ref_dbm : NULL, SDR_DISP_BINS,
                          ui.win_lo_mhz, ui.win_hi_mhz, ui.overlay, any_clip, &bench);

        sdr_df_update_ants(&df, cap.last_ant_dbm);
        if (ui.mode == SDR_MODE_DF) {
            float hdg = sdr_df_heading_deg(&df, raw_yaw_deg);
            sdr_df_update_polar(&df, hdg, bench.peak_dbm);
        }

#ifndef TG_HOST
        uint32_t *px = tg_ui_pixels(g_ui);
        sdr_spec_draw(px, TG_UI_W, TG_UI_H, 0, 80, TG_UI_W, 440,
                      live_dbm, peak_dbm, ui.ref_frozen ? ref_dbm : NULL,
                      SDR_DISP_BINS, SDR_DB_MIN_DEF, SDR_DB_MAX_DEF);
        sdr_wf_blit(&wf, px, TG_UI_W, TG_UI_H, 0, 540);
        draw_hud(px, &ui, &bench, &cap, &df, 1.0f);
        tg_ui_present(g_ui);
#endif
    }

    if (streaming_live) radio_stop();
    sdr_wf_free(&wf);
    radio_close();
#ifndef TG_HOST
    if (g_hub >= 0) tg_hub_close(g_hub);
    if (key_th_ok) { __atomic_store_n(&kp.stop, 1, __ATOMIC_RELEASE); pthread_join(key_th, NULL); }
    pthread_mutex_destroy(&kp.mu);
    tg_ui_close(g_ui);
#endif
    return 0;
}

int main(void)
{
    char hook[512];
    if (find_hook(hook, sizeof hook) != 0) {
        fprintf(stderr, "sdr: could not locate radio_hook.bin\n");
        return 1;
    }

    const sdr_radio_ops_t ops = {
        .load = radio_load,
        .stock = radio_stock,
        .gfsk_quiet = gfsk_quiet,
        .gfsk_back = gfsk_back,
    };

    int rc = sdr_supervisor_run(hook, &ops, sdr_worker, NULL);
    if (rc == SDR_LOCK_BUSY) {
        fprintf(stderr, "sdr: Sparrow2 radio is in use by another mod\n");
        return 2;
    }
    if (rc == SDR_LOCK_ARMED) {
        fprintf(stderr, "sdr: refused because O4 aircraft is armed\n");
        return 3;
    }
    return rc == 0 ? 0 : 1;
}

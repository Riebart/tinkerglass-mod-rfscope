// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * main.c — On-device entry point for tinkerglass-mod-sdr (riebart_sdr).
 * Wires sparrow2.lock + armed-flight gate + O4 supervisor with the Sparrow2
 * IQ sweep loop, FFT, HDR gain bracketing, waterfall, Bench analyzer, and DF.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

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

#define SDR_DISP_BINS 512

typedef struct {
    int       ant_mask;
    sdr_fft_t fft;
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
    radio_gain(gain_db);

    radio_frame_t *f = NULL;
    for (int tries = 0; tries < 4; tries++) {
        f = radio_next(80);
        if (!f) return -1;
        if (f->gain == gain_db || tries == 3) break;
        radio_done();
        f = NULL;
    }
    if (!f) return -1;

    const int8_t *iq = (const int8_t *)(f->u.bytes + sizeof f->u.h);
    uint16_t pk = 0;
    for (int i = 0; i < SDR_FFT_N * 2; i++) {
        int v = iq[i] < 0 ? -iq[i] : iq[i];
        uint16_t scaled = (uint16_t)(v * 256);
        if (scaled > pk) pk = scaled;
    }
    if (out_peak) *out_peak = pk;

    sdr_fft_welch_iq8(&ctx->fft, iq, SDR_FFT_N, out_dbm, gain_db, 0);
    radio_done();
    return 0;
}

static void reset_trace(float *buf, int n, float val)
{
    for (int i = 0; i < n; i++) buf[i] = val;
}

static int sdr_worker(const volatile int *stop, void *ctx)
{
    (void)ctx;

    if (radio_open() != 0) {
        fprintf(stderr, "sdr: radio_open failed\n");
        return 1;
    }
    radio_park(2000, stop);

    sdr_ui_state_t ui;
    sdr_ui_state_init(&ui);

    sdr_wf_t wf;
    if (sdr_wf_init(&wf, 1920, 480, SDR_DB_MIN_DEF, SDR_DB_MAX_DEF) != 0) {
        radio_close();
        return 1;
    }

    sdr_df_t df;
    sdr_df_init(&df);

    float live_dbm[SDR_DISP_BINS];
    float peak_dbm[SDR_DISP_BINS];
    float ref_dbm[SDR_DISP_BINS];
    float win_dbm[SDR_FFT_N];
    reset_trace(live_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);
    reset_trace(peak_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);
    reset_trace(ref_dbm,  SDR_DISP_BINS, SDR_DB_MIN_DEF);

    capture_ctx_t cap;
    cap.ant_mask = RADIO_ALL;
    sdr_fft_init(&cap.fft);

    while (!*stop) {
        if (ui.peak_reset_req) {
            reset_trace(peak_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);
            ui.peak_reset_req = 0;
        }

        cap.ant_mask = (ui.ant_mode == 0) ? RADIO_ALL : (1 << (ui.ant_mode - 1));
        int any_clip = 0;
        float span_mhz = ui.win_hi_mhz - ui.win_lo_mhz;
        if (span_mhz < 8.0f) span_mhz = 8.0f;

        reset_trace(live_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);

        for (float f = ui.win_lo_mhz + 4.0f; f <= ui.win_hi_mhz - 3.9f && !*stop; f += 8.0f) {
            if (radio_tune((int)(f + 0.5f)) != 0) continue;
            if (radio_start(cap.ant_mask, RADIO_FLAGS) != 0) continue;

            int clipped = 0, used_gain = 0;
            if (sdr_hdr_capture_window(ui.gain, sparrow_capture_cb, &cap,
                                       win_dbm, &clipped, &used_gain) == 0) {
                if (clipped) any_clip = 1;
                /* Map usable inner 8 MHz of 10 MHz window into display bins */
                for (int b = 0; b < SDR_FFT_N; b++) {
                    float bin_f = f - 5.0f + ((float)b / (float)(SDR_FFT_N - 1)) * 10.0f;
                    if (bin_f < ui.win_lo_mhz || bin_f > ui.win_hi_mhz) continue;
                    int idx = (int)(((bin_f - ui.win_lo_mhz) / span_mhz) * (float)(SDR_DISP_BINS - 1));
                    if (idx < 0) idx = 0;
                    if (idx >= SDR_DISP_BINS) idx = SDR_DISP_BINS - 1;
                    if (win_dbm[b] > live_dbm[idx]) live_dbm[idx] = win_dbm[b];
                }
            }
            radio_stop();
            if (ui.span == SDR_SPAN_LIVE) break;
        }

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

        if (ui.mode == SDR_MODE_DF) {
            sdr_df_update_polar(&df, df.heading_deg, bench.peak_dbm);
        }
    }

    sdr_wf_free(&wf);
    radio_close();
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

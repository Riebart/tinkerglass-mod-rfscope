// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * e2e_test.c — End-to-end simulation of the Sparrow2 RF -> IQ8X4 -> FFT -> HDR ->
 * display bin mapping -> bench measurement -> DF antenna bars -> 1920x1080 framebuffer chain.
 */
#include "bench.h"
#include "df.h"
#include "fft.h"
#include "hdr.h"
#include "waterfall.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define DISP_BINS 512
#define FB_W      1920
#define FB_H      1080
#define N_SAMP    1024

typedef struct {
    sdr_fft_t fft;
    float     center_mhz;
    float     tone_mhz;
    float     ant_amp[4];
    int       ant_idx;
    float     last_ant_dbm[4];
} sim_rf_t;

/* Synthesizes an exact IQP_FMT_IQ8X4 payload (4 interleaved antennas, 8 bytes/sample)
 * with a +/-5.5 MHz Sparrow2 IF anti-aliasing filter, then runs the same deinterleave +
 * 4-antenna power + Welch FFT path as main.c. */
static int sim_capture_cb(void *vctx, int gain_db, float out_dbm[SDR_FFT_N], uint16_t *out_peak)
{
    sim_rf_t *s = (sim_rf_t *)vctx;
    static int8_t payload[N_SAMP * 8];
    static int8_t iq_buf[N_SAMP * 2];

    const float fs_mhz = (float)SDR_SAMPLE_RATE_HZ / 1e6f;
    const float df_mhz = s->tone_mhz - s->center_mhz;
    const int in_band  = fabsf(df_mhz) <= 5.5f;
    const float gain_lin = powf(10.0f, (float)gain_db / 20.0f);

    uint16_t pk = 0;
    for (size_t i = 0; i < N_SAMP; i++) {
        double ph = 2.0 * M_PI * (double)df_mhz * (double)i / (double)fs_mhz;
        double ci = cos(ph), sq = sin(ph);
        for (int a = 0; a < 4; a++) {
            float amp = in_band ? (s->ant_amp[a] * gain_lin) : 0.0f;
            if (amp > 127.0f) amp = 127.0f;
            int ii = (int)llround(amp * ci);
            int qq = (int)llround(amp * sq);
            if (ii > 127) ii = 127; else if (ii < -127) ii = -127;
            if (qq > 127) qq = 127; else if (qq < -127) qq = -127;
            payload[8 * i + 2 * a]     = (int8_t)ii;
            payload[8 * i + 2 * a + 1] = (int8_t)qq;
            uint16_t mag = (uint16_t)(abs(ii) * 16);
            if (mag > pk) pk = mag;
        }
    }
    if (out_peak) *out_peak = pk;

    /* Deinterleave selected antenna + compute 4-antenna RMS power (exact main.c logic) */
    int ant = s->ant_idx & 3;
    double sum_p[4] = { 0.0, 0.0, 0.0, 0.0 };
    for (size_t i = 0; i < N_SAMP; i++) {
        for (int a = 0; a < 4; a++) {
            int ii = payload[8 * i + 2 * a];
            int qq = payload[8 * i + 2 * a + 1];
            sum_p[a] += (double)(ii * ii + qq * qq);
        }
        iq_buf[2 * i]     = payload[8 * i + 2 * ant];
        iq_buf[2 * i + 1] = payload[8 * i + 2 * ant + 1];
    }
    for (int a = 0; a < 4; a++) {
        double avg = sum_p[a] / (double)N_SAMP;
        float db = (avg > 1e-6) ? (10.0f * log10f((float)(avg / (127.0 * 127.0))) - (float)gain_db - 30.0f) : SDR_DB_MIN_DEF;
        s->last_ant_dbm[a] = db < SDR_DB_MIN_DEF ? SDR_DB_MIN_DEF : db;
    }

    int segs = sdr_fft_welch_iq8(&s->fft, iq_buf, N_SAMP, out_dbm, gain_db, 0);
    return segs > 0 ? 0 : -1;
}

static void map_window_to_disp(float center_f, const float win_dbm[SDR_FFT_N],
                               float win_lo, float win_hi, float span_mhz,
                               float live_dbm[DISP_BINS])
{
    const float bin_mhz = ((float)SDR_SAMPLE_RATE_HZ / 1e6f) / (float)SDR_FFT_N;
    for (int b = 0; b < SDR_FFT_N; b++) {
        float offset_mhz = ((float)b - (float)(SDR_FFT_N / 2)) * bin_mhz;
        if (fabsf(offset_mhz) > 4.2f) continue;
        float bin_f = center_f + offset_mhz;
        if (bin_f < win_lo || bin_f > win_hi) continue;
        int idx = (int)(((bin_f - win_lo) / span_mhz) * (float)(DISP_BINS - 1) + 0.5f);
        if (idx < 0) idx = 0;
        if (idx >= DISP_BINS) idx = DISP_BINS - 1;
        if (win_dbm[b] > live_dbm[idx]) live_dbm[idx] = win_dbm[b];
    }
}

int main(void)
{
    /* Inject a strong R4 VTX tone at 5769.0 MHz on a 5700..5850 MHz sweep,
     * with Antenna 2 strongest for DF verification. */
    sim_rf_t sim;
    memset(&sim, 0, sizeof sim);
    sdr_fft_init(&sim.fft);
    sim.tone_mhz   = 5769.0f;
    sim.ant_amp[0] = 6.0f;
    sim.ant_amp[1] = 8.0f;
    sim.ant_amp[2] = 32.0f; /* Ant 2 strongest */
    sim.ant_amp[3] = 5.0f;
    sim.ant_idx    = 2;

    const float win_lo = 5700.0f, win_hi = 5850.0f, span = win_hi - win_lo;
    float live_dbm[DISP_BINS], peak_dbm[DISP_BINS], win_dbm[SDR_FFT_N];
    for (int i = 0; i < DISP_BINS; i++) {
        live_dbm[i] = SDR_DB_MIN_DEF;
        peak_dbm[i] = SDR_DB_MIN_DEF;
    }

    int steps = 0;
    float df_ant_dbm[4] = { SDR_DB_MIN_DEF, SDR_DB_MIN_DEF, SDR_DB_MIN_DEF, SDR_DB_MIN_DEF };
    for (float f = win_lo + 4.0f; f <= win_hi - 3.9f; f += 8.0f) {
        sim.center_mhz = f;
        int clipped = 0, used_gain = 0;
        assert(sdr_hdr_capture_window(SDR_GAIN_AUTO, sim_capture_cb, &sim,
                                      win_dbm, &clipped, &used_gain) == 0);
        map_window_to_disp(f, win_dbm, win_lo, win_hi, span, live_dbm);
        if (fabsf(sim.tone_mhz - f) <= 4.2f) {
            memcpy(df_ant_dbm, sim.last_ant_dbm, sizeof df_ant_dbm);
        }
        steps++;
    }
    assert(steps >= 18);

    for (int i = 0; i < DISP_BINS; i++) peak_dbm[i] = live_dbm[i];

    /* 1. Bench measurement must detect R4 (5769 MHz) within +/-1 MHz and well above noise floor. */
    sdr_bench_result_t bench;
    sdr_bench_measure(live_dbm, NULL, DISP_BINS, win_lo, win_hi, SDR_OVL_ANALOG, 0, &bench);
    assert(fabsf(bench.peak_mhz - 5769.0f) < 1.0f);
    assert(bench.peak_dbm > -60.0f);
    assert(strcmp(bench.ch_name, "R4") == 0);

    /* 2. DF must identify Antenna 2 as strongest when tuned to R4. */
    sdr_df_t df;
    sdr_df_init(&df);
    sdr_df_update_ants(&df, df_ant_dbm);
    assert(df.strongest_ant == 2);

    /* 3. Render spectrum + waterfall into a 1920x1080 framebuffer and verify non-background pixels at R4. */
    uint32_t *fb = calloc((size_t)FB_W * (size_t)FB_H, sizeof(uint32_t));
    assert(fb != NULL);

    sdr_wf_t wf;
    assert(sdr_wf_init(&wf, FB_W, 480, SDR_DB_MIN_DEF, SDR_DB_MAX_DEF) == 0);
    sdr_wf_push_row(&wf, live_dbm, DISP_BINS);
    sdr_spec_draw(fb, FB_W, FB_H, 0, 80, FB_W, 440,
                  live_dbm, peak_dbm, NULL, DISP_BINS, SDR_DB_MIN_DEF, SDR_DB_MAX_DEF);
    sdr_wf_blit(&wf, fb, FB_W, FB_H, 0, 540);

    int peak_x = (int)(((5769.0f - win_lo) / span) * (float)(FB_W - 1));
    uint32_t wf_peak_px  = fb[(size_t)540 * FB_W + (size_t)peak_x];
    uint32_t wf_floor_px = fb[(size_t)540 * FB_W + 10u];
    assert(wf_peak_px != wf_floor_px);

    /* Spectrum column at peak_x must contain the live/peak trace well above the bottom of the plot. */
    int found_trace = 0;
    for (int y = 80; y < 380; y++) {
        uint32_t px = fb[(size_t)y * FB_W + (size_t)peak_x];
        if (px == 0xff34f5a4u || px == 0xffffb020u) { found_trace = 1; break; }
    }
    assert(found_trace);

    sdr_wf_free(&wf);
    free(fb);
    printf("e2e_test: PASS (R4 peak=%.2f MHz, %.1f dBm, ant=%d, wf_px=0x%08x)\n",
           bench.peak_mhz, bench.peak_dbm, df.strongest_ant, wf_peak_px);
    return 0;
}

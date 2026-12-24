// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * main.c — On-device entry point for tinkerglass-mod-rfscope (riebart_rfscope).
 *   - Decoupled 2-thread architecture:
 *       * UI + Input thread (main): runs at ~60 Hz on tg_ui_key(16), handles joystick/OK/BACK,
 *         IMU yaw, spectrum/waterfall rendering, and pushes UI config changes via sdr_shared_t.
 *       * RF + FFT thread (rf_thread): owns Sparrow2 radio_park/open/tune/start_chunk/stop/close,
 *         runs hardware RXDFE0..3 Auto-AGC in Live mode, streams RADIO_ALL (IQ8X4), drops frame 0
 *         as settle guard, averages 3 frames (18 Welch 1024-pt FFT segments, 11,898 samples) with
 *         full-frame DC removal, and publishes live_dbm + hw_pwr + sweep progress to UI thread.
 *   - Sweep passband: 8 MHz step with ±4.5 MHz flat passband (1 MHz overlap inside bw=4 LPF)
 *     to eliminate inter-window stopband gaps.
 *   - Compile with -DSDR_DEBUG_PERF (enabled in CI builds only) to display on-screen timing debug.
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

#define SDR_DISP_BINS      1920
#define SDR_IQ_FLAGS       (RADIO_FLAGS_20 | IQP_F_FOUR)
#define GAIN_FAST_START    20              /* dB: keeps external LNAs enabled for RF-bus gain control */
#define SDR_LED_AFTER_N    (RADIO_RATE / 2u)   /* 0.5 s before falling back from hook fastgain */
#define SDR_LED_AGAIN_N    (RADIO_RATE / 20u)  /* 50 ms once hook fastgain was active */
#define SDR_SETTLE_FRAMES      6
#define SDR_AUTO_SETTLE_FRAMES 24          /* ~6 ms: drains PK_RING_LEN (~15) + fastgain convergence */
#define SDR_GAIN_DRAIN_MAX     256
#define SDR_AVG_FRAMES         9           /* 25th-percentile across 9 frames rejects short Wi-Fi bursts */
#define SDR_FIRST_TMO_MS       800         /* first frame after start (WIN_PREPARED can take ~600 ms) */
#define SDR_FRAME_TMO_MS       300
#define SDR_SWEEP_STEP_MHZ     6.0f        /* offset-LO upper sideband [+1.0 .. +7.0 MHz] at 20 MHz BW */
#define SDR_SWEEP_HALF_MHZ     4.5f        /* Live (+/-4M) centered half-bandwidth */
#define SDR_SWEEP_USB_LO_MHZ   1.0f        /* excludes +/-1 MHz zero-IF DC / 1/f flicker hump */
#define SDR_SWEEP_USB_HI_MHZ   7.0f        /* inside 7.68 MHz Nyquist at 15.36 MSPS */
#define SDR_SWEEP_CHUNK        16u
#define SDR_HDR_CHUNK          8u          /* small chunk so CMD_SET_RF_GAIN runs within ~2 ms */
#define SDR_LO_OFFSET_MHZ      0.5f

static uint32_t sdr_stream_flags(sdr_gain_mode_t gain)
{
    if (gain == SDR_GAIN_AUTO) return SDR_IQ_FLAGS | IQP_F_FAST_GAIN;
    if (gain == SDR_GAIN_HDR)  return SDR_IQ_FLAGS | IQP_F_RF_GAIN;
    return SDR_IQ_FLAGS;
}

static int sdr_init_gain(sdr_gain_mode_t gain)
{
    if (gain == SDR_GAIN_LOW)  return SDR_GAIN_LOW_DB;
    if (gain == SDR_GAIN_HIGH) return SDR_GAIN_HIGH_DB;
    return GAIN_FAST_START;
}

typedef struct {
    int       ant_idx;
    int       tuned_gain_db;
    uint32_t  last_gain_epoch;
    uint32_t  led_wait;
    int       fast_fallback;
    int       first_frame;
    int       settled;
    sdr_fft_t fft;
    float     last_ant_dbm[4];
    uint32_t  frames_ok;
    uint32_t  frames_tmo;
    float     last_cap_ms;
    float     last_fft_ms;
} capture_ctx_t;

typedef struct {
    int      tune_mhz;
    uint32_t last_pwr[4];
    int      valid;
} hw_agc_ctx_t;

typedef struct {
    pthread_mutex_t mu;
    const volatile int *ext_stop;
    int             stop;
    int             rf_failed;

    /* UI -> RF config */
    sdr_mode_t      mode;
    sdr_span_t      span;
    sdr_gain_mode_t gain;
    float           win_lo_mhz;
    float           win_hi_mhz;
    float           center_mhz;
    int             ant_mode;
    uint32_t        cfg_gen;

    /* RF -> UI live snapshot */
    float           live_dbm[SDR_DISP_BINS];
    float           snap_lo_mhz;
    float           snap_hi_mhz;
    float           ant_dbm[4];
    uint32_t        hw_pwr[4];
    int             hw_pwr_valid;
    int             hw_gain_db;
    int             any_clip;
    float           sweep_frac;
    uint32_t        sweep_seq;
    uint32_t        frames_ok;
    uint32_t        frames_tmo;

    /* Perf timings (ms) */
    float           ms_tune;
    float           ms_cap;
    float           ms_fft;
    float           ms_stop;
    float           ms_sweep;
} sdr_shared_t;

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

static void process_frame(capture_ctx_t *ctx, const radio_frame_t *f, int gain_db,
                          float out_dbm[SDR_FFT_N], uint16_t *out_peak)
{
    if (out_peak) *out_peak = f->u.h.peak;
    const uint8_t *payload = f->u.bytes + sizeof f->u.h;
    const uint8_t fmt = f->u.h.fmt & IQP_FMT_MASK;

    if (fmt == IQP_FMT_IQ8X4) {
        static int8_t iq_buf[4096 * 2];
        size_t n_samp = f->u.h.n;
        if (n_samp == 0u) return;
        if (n_samp > 4096u) n_samp = 4096u;
        const int8_t *src = (const int8_t *)payload;
        double sum_p[4] = { 0.0, 0.0, 0.0, 0.0 };
        for (size_t i = 0; i < n_samp; i++) {
            for (int a = 0; a < 4; a++) {
                int ii = src[8 * i + 2 * a];
                int qq = src[8 * i + 2 * a + 1];
                sum_p[a] += (double)(ii * ii + qq * qq);
            }
        }
        int ant = (ctx->ant_idx >= 0 && ctx->ant_idx < 4) ? ctx->ant_idx : 0;
        if (ctx->ant_idx < 0) {
            for (int a = 1; a < 4; a++) {
                if (sum_p[a] > sum_p[ant]) ant = a;
            }
        }
        for (size_t i = 0; i < n_samp; i++) {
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
        if (n_samp > 4096u) n_samp = 4096u;
        sdr_fft_welch_iq8(&ctx->fft, iq, n_samp, out_dbm, gain_db, up_bits);
    } else {
        float pk = f->u.h.peak > 0 ? (float)f->u.h.peak : 1.0f;
        float dbm = 20.0f * log10f(pk / 2047.0f) - (float)gain_db - 30.0f;
        if (dbm < SDR_DB_MIN_DEF) dbm = SDR_DB_MIN_DEF;
        for (int i = 0; i < SDR_FFT_N; i++) out_dbm[i] = dbm;
    }
}

static radio_frame_t *sdr_radio_next(capture_ctx_t *ctx)
{
    int tmo = ctx->first_frame ? SDR_FIRST_TMO_MS : SDR_FRAME_TMO_MS;
    radio_frame_t *f = radio_next(tmo);
    if (f) ctx->first_frame = 0;
    return f;
}

static int sparrow_capture_cb(void *vctx, int gain_db, float out_dbm[SDR_FFT_N], uint16_t *out_peak)
{
    capture_ctx_t *ctx = (capture_ctx_t *)vctx;
    uint64_t t0 = now_us();

    if (abs(gain_db - ctx->tuned_gain_db) > 1) {
        uint32_t prev_epoch = ctx->last_gain_epoch;
        radio_gain_again(gain_db);
        int settled = 0;
        for (int s = 0; s < SDR_GAIN_DRAIN_MAX; s++) {
            radio_frame_t *f = sdr_radio_next(ctx);
            if (!f) { ctx->frames_tmo++; return -1; }
            int match = (f->gain_epoch != prev_epoch && (abs(f->gain - gain_db) <= 2 || f->gain == RADIO_GAIN_NONE));
            if (match) {
                ctx->last_gain_epoch = f->gain_epoch;
                ctx->tuned_gain_db = (f->gain != RADIO_GAIN_NONE) ? f->gain : gain_db;
                settled = 1;
            }
            radio_done();
            if (settled) break;
        }
        if (!settled) return -1;
        ctx->settled = 1;
    } else if (!ctx->settled) {
        /* Discard SDR_SETTLE_FRAMES initial frame(s) once per stream start. */
        for (int s = 0; s < SDR_SETTLE_FRAMES; s++) {
            radio_frame_t *f = sdr_radio_next(ctx);
            if (!f) { ctx->frames_tmo++; return -1; }
            ctx->last_gain_epoch = f->gain_epoch;
            radio_done();
        }
        ctx->settled = 1;
    }

    /* Collect SDR_AVG_FRAMES (3) frames and take per-bin median so a single
     * unsettled/transient frame cannot blow up an entire 8 MHz sweep window. */
    float frames_dbm[SDR_AVG_FRAMES][SDR_FFT_N];
    uint16_t frame_pks[SDR_AVG_FRAMES];
    int got = 0;
    uint64_t fft_us = 0;

    for (int k = 0; k < SDR_AVG_FRAMES; k++) {
        radio_frame_t *f = sdr_radio_next(ctx);
        if (!f) {
            if (got == 0) { ctx->frames_tmo++; return -1; }
            break;
        }
        ctx->last_gain_epoch = f->gain_epoch;
        if (f->led) {
            ctx->led_wait = SDR_LED_AFTER_N - SDR_LED_AGAIN_N;
            ctx->fast_fallback = 0;
            ctx->tuned_gain_db = f->gain;
        } else if (!ctx->fast_fallback) {
            ctx->led_wait += f->u.h.n;
            if (ctx->led_wait > SDR_LED_AFTER_N) {
                ctx->fast_fallback = 1;
                fprintf(stderr, "sdr: fastgain unavailable, falling back to host gain\n");
            }
        }
        if (f->u.h.n >= SDR_FFT_N) {
            uint64_t tf0 = now_us();
            uint16_t pk = 0;
            int eff_gain = (f->gain != RADIO_GAIN_NONE) ? f->gain : gain_db;
            process_frame(ctx, f, eff_gain, frames_dbm[got], &pk);
            fft_us += now_us() - tf0;
            frame_pks[got] = pk;
            got++;
            ctx->frames_ok++;
        }
        radio_done();
    }

    if (got == 0) { ctx->frames_tmo++; return -1; }

    for (int i = 0; i < SDR_FFT_N; i++) {
        float tmp[SDR_AVG_FRAMES];
        for (int k = 0; k < got; k++) tmp[k] = frames_dbm[k][i];
        for (int k = 1; k < got; k++) {
            float v = tmp[k];
            int j = k - 1;
            while (j >= 0 && tmp[j] > v) { tmp[j + 1] = tmp[j]; j--; }
            tmp[j + 1] = v;
        }
        float db = tmp[got / 4];
        out_dbm[i] = (db < SDR_DBM_FLOOR) ? SDR_DBM_FLOOR : db;
    }
    if (out_peak) {
        for (int k = 1; k < got; k++) {
            uint16_t v = frame_pks[k];
            int j = k - 1;
            while (j >= 0 && frame_pks[j] > v) { frame_pks[j + 1] = frame_pks[j]; j--; }
            frame_pks[j + 1] = v;
        }
        *out_peak = frame_pks[got / 2];
    }

    uint64_t total_us = now_us() - t0;
    ctx->last_fft_ms = (float)fft_us * 1e-3f;
    ctx->last_cap_ms = (total_us > fft_us) ? (float)(total_us - fft_us) * 1e-3f : 0.0f;
    return 0;
}

static void reset_trace(float *buf, int n, float val)
{
    for (int i = 0; i < n; i++) buf[i] = val;
}

static void map_window_to_disp(float center_f, const float win_dbm[SDR_FFT_N],
                               float win_lo, float win_hi, float span_mhz,
                               float off_lo_mhz, float off_hi_mhz,
                               float live_dbm[SDR_DISP_BINS])
{
    float slice_max[SDR_DISP_BINS];
    for (int i = 0; i < SDR_DISP_BINS; i++) slice_max[i] = -999.0f;

    const float bin_mhz = ((float)SDR_SAMPLE_RATE_HZ / 1e6f) / (float)SDR_FFT_N;
    const float half_bin = 0.5f * bin_mhz;
    for (int b = 0; b < SDR_FFT_N; b++) {
        float offset_mhz = ((float)b - (float)(SDR_FFT_N / 2)) * bin_mhz;
        if (offset_mhz < off_lo_mhz || offset_mhz > off_hi_mhz) continue;
        float f_lo = center_f + offset_mhz - half_bin;
        float f_hi = center_f + offset_mhz + half_bin;
        if (f_hi < win_lo || f_lo > win_hi) continue;
        int i0 = (int)floorf(((f_lo - win_lo) / span_mhz) * (float)(SDR_DISP_BINS - 1));
        int i1 = (int)ceilf(((f_hi - win_lo) / span_mhz) * (float)(SDR_DISP_BINS - 1));
        if (i0 < 0) i0 = 0;
        if (i1 >= SDR_DISP_BINS) i1 = SDR_DISP_BINS - 1;
        for (int idx = i0; idx <= i1; idx++) {
            if (win_dbm[b] > slice_max[idx]) slice_max[idx] = win_dbm[b];
        }
    }

    for (int i = 0; i < SDR_DISP_BINS; i++) {
        if (slice_max[i] > -998.0f) live_dbm[i] = slice_max[i];
    }
}

static int rf_should_stop(const sdr_shared_t *sh)
{
    return __atomic_load_n(&sh->stop, __ATOMIC_ACQUIRE) || (sh->ext_stop && *sh->ext_stop);
}

static void *rf_thread_fn(void *arg)
{
    sdr_shared_t *sh = (sdr_shared_t *)arg;

    radio_park(2000, sh->ext_stop);
    if (rf_should_stop(sh)) return NULL;
    if (radio_open() != 0) {
        fprintf(stderr, "sdr: radio_open failed in rf_thread\n");
        __atomic_store_n(&sh->rf_failed, 1, __ATOMIC_RELEASE);
        return NULL;
    }

    capture_ctx_t cap;
    memset(&cap, 0, sizeof cap);
    cap.tuned_gain_db = RADIO_GAIN_NONE;
    sdr_fft_init(&cap.fft);

    float local_live[SDR_DISP_BINS];
    float win_dbm[SDR_FFT_N];
    reset_trace(local_live, SDR_DISP_BINS, SDR_DB_MIN_DEF);
    uint32_t last_gen = 0xffffffffu;
    int streaming_live = 0;
    int live_mhz = 0;
    sdr_gain_mode_t live_gain_mode = SDR_GAIN_AUTO;

    while (!rf_should_stop(sh)) {
        pthread_mutex_lock(&sh->mu);
        sdr_mode_t      mode    = sh->mode;
        sdr_span_t      span    = sh->span;
        sdr_gain_mode_t gain    = sh->gain;
        float           win_lo  = sh->win_lo_mhz;
        float           win_hi  = sh->win_hi_mhz;
        float           center  = sh->center_mhz;
        int             ant_mod = sh->ant_mode;
        uint32_t        gen     = sh->cfg_gen;
        pthread_mutex_unlock(&sh->mu);

        if (gen != last_gen) {
            reset_trace(local_live, SDR_DISP_BINS, SDR_DB_MIN_DEF);
            last_gen = gen;
        }

        cap.ant_idx = (ant_mod >= 1 && ant_mod <= 4) ? (ant_mod - 1) : -1;
        float span_mhz = win_hi - win_lo;
        if (span_mhz < 8.0f) span_mhz = 8.0f;

        int any_clip = 0;
        uint64_t t_swp0 = now_us();

        if (span == SDR_SPAN_LIVE) {
            int target_mhz = (int)(center + 0.5f);
            float ms_tune = 0.0f;
            hw_agc_ctx_t actx = { .tune_mhz = target_mhz, .last_pwr = {0, 0, 0, 0}, .valid = 0 };

            if (!streaming_live || live_mhz != target_mhz || live_gain_mode != gain) {
                if (streaming_live) { radio_stop(); streaming_live = 0; }
                uint64_t tt = now_us();
                int init_g = sdr_init_gain(gain);
                radio_gain(init_g);
                if (radio_tune(target_mhz) == 0) {
                    if (mode == SDR_MODE_DF && radio_read_pwr(actx.last_pwr) == 0) {
                        actx.valid = 1;
                    }
                    uint32_t lflags = sdr_stream_flags(gain);
                    int lrc = (gain == SDR_GAIN_HDR)
                        ? radio_start_chunk(RADIO_ALL, lflags, SDR_HDR_CHUNK)
                        : radio_start(RADIO_ALL, lflags);
                    if (lrc == 0) {
                        streaming_live = 1;
                        live_mhz = target_mhz;
                        live_gain_mode = gain;
                        cap.tuned_gain_db = init_g;
                        cap.led_wait = 0;
                        cap.fast_fallback = 0;
                        cap.first_frame = 1;
                cap.settled = 0;
                        cap.settled = 0;
                    }
                }
                ms_tune = (float)(now_us() - tt) * 1e-3f;
            }
            if (streaming_live) {
                int clipped = 0, used_gain = cap.tuned_gain_db;
                int cap_rc = -1;
                if (gain == SDR_GAIN_AUTO && !cap.fast_fallback) {
                    uint16_t pk = 0;
                    cap_rc = sparrow_capture_cb(&cap, cap.tuned_gain_db, win_dbm, &pk);
                    if (cap_rc == 0) {
                        if (pk > SDR_CLIP_PEAK) any_clip = 1;
                        map_window_to_disp((float)live_mhz + SDR_LO_OFFSET_MHZ, win_dbm, win_lo, win_hi,
                                           span_mhz, -SDR_SWEEP_HALF_MHZ, SDR_SWEEP_HALF_MHZ, local_live);
                    }
                } else {
                    cap_rc = sdr_hdr_capture_window(gain, sparrow_capture_cb, &cap,
                                                    win_dbm, &clipped, &used_gain);
                    if (cap_rc == 0) {
                        if (clipped) any_clip = 1;
                        map_window_to_disp((float)live_mhz + SDR_LO_OFFSET_MHZ, win_dbm, win_lo, win_hi,
                                           span_mhz, -SDR_SWEEP_HALF_MHZ, SDR_SWEEP_HALF_MHZ, local_live);
                    }
                }
                if (cap_rc != 0) {
                    radio_stats_t rst;
                    radio_stats(&rst);
                    if (rst.failed) {
                        radio_stop();
                        streaming_live = 0;
                        usleep(250000);
                    }
                }
            }
            float ms_swp = (float)(now_us() - t_swp0) * 1e-3f;
            pthread_mutex_lock(&sh->mu);
            memcpy(sh->live_dbm, local_live, sizeof local_live);
            sh->snap_lo_mhz = win_lo;
            sh->snap_hi_mhz = win_hi;
            memcpy(sh->ant_dbm, cap.last_ant_dbm, sizeof sh->ant_dbm);
            if (actx.valid) {
                memcpy(sh->hw_pwr, actx.last_pwr, sizeof sh->hw_pwr);
                sh->hw_pwr_valid = 1;
            }
            sh->hw_gain_db = cap.tuned_gain_db;
            sh->any_clip   = any_clip;
            sh->sweep_frac = 1.0f;
            sh->sweep_seq++;
            sh->frames_ok  = cap.frames_ok;
            sh->frames_tmo = cap.frames_tmo;
            sh->ms_tune    = ms_tune;
            sh->ms_cap     = cap.last_cap_ms;
            sh->ms_fft     = cap.last_fft_ms;
            sh->ms_stop    = 0.0f;
            sh->ms_sweep   = ms_swp;
            pthread_mutex_unlock(&sh->mu);
        } else {
            if (streaming_live) { radio_stop(); streaming_live = 0; }
            int init_g = sdr_init_gain(gain);
            int aborted = 0;
            int last_tune_mhz = -1;

            for (float seg_lo = win_lo;
                 seg_lo < win_hi - 0.5f;
                 seg_lo += SDR_SWEEP_STEP_MHZ) {
                float tune_f = seg_lo - SDR_SWEEP_USB_LO_MHZ - SDR_LO_OFFSET_MHZ;
                if (tune_f > 5968.0f) tune_f = 5968.0f;
                if (tune_f < 5470.0f) tune_f = 5470.0f;

                int tune_mhz = (int)(tune_f + 0.5f);
                if (tune_mhz == last_tune_mhz) break;
                last_tune_mhz = tune_mhz;

                if (rf_should_stop(sh)) { aborted = 1; break; }
                pthread_mutex_lock(&sh->mu);
                int changed = (sh->cfg_gen != gen);
                pthread_mutex_unlock(&sh->mu);
                if (changed) { aborted = 1; break; }

                uint64_t tt = now_us();
                radio_gain(init_g);
                if (radio_tune(tune_mhz) != 0) continue;
                uint32_t step_pwr[4] = {0, 0, 0, 0};
                int pwr_ok = (mode == SDR_MODE_DF && radio_read_pwr(step_pwr) == 0);
                uint32_t sflags = sdr_stream_flags(gain);
                int rc_start = (gain == SDR_GAIN_HDR)
                    ? radio_start_chunk(RADIO_ALL, sflags, SDR_HDR_CHUNK)
                    : (gain == SDR_GAIN_AUTO)
                        ? radio_start(RADIO_ALL, sflags)
                        : radio_start_chunk(RADIO_ALL, sflags, SDR_SWEEP_CHUNK);
                if (rc_start != 0) continue;
                float ms_tune = (float)(now_us() - tt) * 1e-3f;
                cap.tuned_gain_db = init_g;
                cap.led_wait = 0;
                cap.fast_fallback = 0;
                cap.first_frame = 1;

                int clipped = 0, used_gain = init_g;
                int swp_rc = -1;
                if (gain == SDR_GAIN_AUTO && !cap.fast_fallback) {
                    /* Drain PK_RING_LEN (~15 frames) + fastgain convergence before measuring */
                    for (int s = 0; s < SDR_AUTO_SETTLE_FRAMES; s++) {
                        radio_frame_t *sf = sdr_radio_next(&cap);
                        if (!sf) break;
                        cap.last_gain_epoch = sf->gain_epoch;
                        if (sf->led) cap.tuned_gain_db = sf->gain;
                        radio_done();
                    }
                    uint16_t pk = 0;
                    swp_rc = sparrow_capture_cb(&cap, cap.tuned_gain_db, win_dbm, &pk);
                    if (swp_rc == 0) {
                        clipped = pk > SDR_CLIP_PEAK ? 1 : 0;
                        used_gain = cap.tuned_gain_db;
                    }
                } else {
                    swp_rc = sdr_hdr_capture_window(gain, sparrow_capture_cb, &cap,
                                                    win_dbm, &clipped, &used_gain);
                }
                if (swp_rc == 0) {
                    if (clipped) any_clip = 1;
                    map_window_to_disp((float)tune_mhz + SDR_LO_OFFSET_MHZ, win_dbm, win_lo, win_hi,
                                       span_mhz, SDR_SWEEP_USB_LO_MHZ, SDR_SWEEP_USB_HI_MHZ, local_live);
                }
                uint64_t ts0 = now_us();
                radio_stop();
                float ms_stop = (float)(now_us() - ts0) * 1e-3f;

                float frac = (seg_lo + SDR_SWEEP_STEP_MHZ - win_lo) / span_mhz;
                if (frac > 1.0f) frac = 1.0f;
                pthread_mutex_lock(&sh->mu);
                if (sh->cfg_gen == gen) {
                    memcpy(sh->live_dbm, local_live, sizeof local_live);
                    sh->snap_lo_mhz = win_lo;
                    sh->snap_hi_mhz = win_hi;
                    memcpy(sh->ant_dbm, cap.last_ant_dbm, sizeof sh->ant_dbm);
                    if (pwr_ok) {
                        memcpy(sh->hw_pwr, step_pwr, sizeof sh->hw_pwr);
                        sh->hw_pwr_valid = 1;
                        sh->hw_gain_db   = used_gain;
                    }
                    sh->any_clip   = any_clip;
                    sh->sweep_frac = frac;
                    sh->frames_ok  = cap.frames_ok;
                    sh->frames_tmo = cap.frames_tmo;
                    sh->ms_tune    = ms_tune;
                    sh->ms_cap     = cap.last_cap_ms;
                    sh->ms_fft     = cap.last_fft_ms;
                    sh->ms_stop    = ms_stop;
                }
                pthread_mutex_unlock(&sh->mu);
            }
            if (!aborted) {
                float ms_swp = (float)(now_us() - t_swp0) * 1e-3f;
                pthread_mutex_lock(&sh->mu);
                if (sh->cfg_gen == gen) {
                    sh->sweep_frac = 1.0f;
                    sh->sweep_seq++;
                    sh->ms_sweep = ms_swp;
                }
                pthread_mutex_unlock(&sh->mu);
            }
        }
    }

    if (streaming_live) radio_stop();
    radio_close();
    return NULL;
}

#ifndef TG_HOST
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

static void draw_quickbar(uint32_t *px, const sdr_ui_state_t *ui)
{
    char items[SDR_QB_COUNT][32];
    snprintf(items[SDR_QB_MODE],     sizeof items[0], "MODE:%s", sdr_mode_label(ui->mode));
    snprintf(items[SDR_QB_GAIN],     sizeof items[0], "GAIN:%s", sdr_gain_label(ui->gain));
    snprintf(items[SDR_QB_OVERLAY],  sizeof items[0], "OVL:%s",  sdr_overlay_label(ui->overlay));
    snprintf(items[SDR_QB_REF],      sizeof items[0], "REF:%s",  ui->ref_frozen ? "ON" : "OFF");
    snprintf(items[SDR_QB_ZERO_HDG], sizeof items[0], "ZERO HDG");
    if (ui->ant_mode == 0) snprintf(items[SDR_QB_ANT], sizeof items[0], "ANT:ALL");
    else snprintf(items[SDR_QB_ANT], sizeof items[0], "ANT:%d", ui->ant_mode);

    const int scale = 2;
    const int char_w = 6 * scale;
    const int pad_x = 14;
    int x = 18;
    for (int i = 0; i < SDR_QB_COUNT; i++) {
        int len = (int)strlen(items[i]);
        int pill_w = len * char_w + pad_x * 2;
        int sel = (i == ui->qb_sel);
        uint32_t bg = sel ? 0xff34f5a4u : 0xff142536u;
        uint32_t fg = sel ? 0xff080d12u : 0xffd0e8ffu;
        fill_rect(px, x, 1028, pill_w, 44, bg);
        draw_text(px, x + pad_x, 1043, items[i], scale, fg);
        x += pill_w + 12;
    }
    draw_text(px, x + 6, 1043, "UP/DN:CHG  BACK:EXIT", 2, 0xff80a0c0u);
}

static void draw_hud(uint32_t *px, const sdr_ui_state_t *ui, const sdr_bench_result_t *bench,
                     const sdr_df_t *df, uint32_t f_ok, uint32_t f_tmo, float sweep_frac,
                     float ms_tune, float ms_cap, float ms_fft, float ms_stop, float ms_draw,
                     float ms_sweep, int last_key)
{
    /* Clear the 20-px divider gap between spectrum (y=80..520) and waterfall (y=540..1020)
     * so moving the cursor does not leave stale vertical ticks. */
    fill_rect(px, 0, 520, TG_UI_W, 20, 0xff080d12u);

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
             f_ok, f_tmo);
    draw_text(px, 24, 24, top, 3, 0xffffffffu);

#ifdef SDR_DEBUG_PERF
    fill_rect(px, 0, 984, TG_UI_W, 36, 0xff0a1016u);
    char dbg[160];
    snprintf(dbg, sizeof dbg,
             "PERF TUNE:%.1fMS CAP:%.1fMS FFT:%.2fMS STOP:%.1fMS DRAW:%.1fMS SWP:%.0fMS | K:%d",
             ms_tune, ms_cap, ms_fft, ms_stop, ms_draw, ms_sweep, last_key);
    draw_text(px, 24, 994, dbg, 2, 0xff7ad151u);
#else
    (void)ms_tune; (void)ms_cap; (void)ms_fft; (void)ms_stop;
    (void)ms_draw; (void)ms_sweep; (void)last_key;
#endif

    uint32_t bot_col = ui->qb_open ? 0xff0c1926u : 0xff101a24u;
    fill_rect(px, 0, 1020, TG_UI_W, 60, bot_col);

    if (ui->qb_open) {
        draw_quickbar(px, ui);
    } else {
        char bot[160];
        snprintf(bot, sizeof bot, "CUR %.1f | CLN %s | FLR %.0f | %.0f-%.0f | UP/DN ZOOM | OK MENU",
                 ui->cursor_mhz,
                 (bench->clean_ch_name && bench->clean_ch_name[0]) ? bench->clean_ch_name : "--",
                 bench->noise_floor_dbm,
                 ui->win_lo_mhz, ui->win_hi_mhz);
        draw_text(px, 24, 1038, bot, 3, 0xffd0e8ffu);
    }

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
    tg_ui *g_ui = tg_ui_open("riebart_rfscope");
    if (!g_ui) {
        fprintf(stderr, "sdr: tg_ui_open failed\n");
        return 1;
    }
    int g_hub = -1;
    {
        int st = 0;
        tg_hub_welcome w;
        g_hub = tg_hub_open("riebart_rfscope", &w, &st);
        if (g_hub >= 0 && tg_hub_subscribe(g_hub, TG_HUB_TOPIC_IMU) != TG_HUB_OK) {
            tg_hub_close(g_hub);
            g_hub = -1;
        }
    }
#endif

    sdr_ui_state_t ui;
    sdr_ui_state_init(&ui);

    sdr_wf_t wf;
    if (sdr_wf_init(&wf, 1920, 480, SDR_DB_MIN_DEF, SDR_DB_MAX_DEF) != 0) {
#ifndef TG_HOST
        if (g_hub >= 0) tg_hub_close(g_hub);
        tg_ui_close(g_ui);
#endif
        return 1;
    }

    sdr_shared_t sh;
    memset(&sh, 0, sizeof sh);
    pthread_mutex_init(&sh.mu, NULL);
    sh.ext_stop    = stop;
    sh.mode        = ui.mode;
    sh.span        = ui.span;
    sh.gain        = ui.gain;
    sh.win_lo_mhz  = ui.win_lo_mhz;
    sh.win_hi_mhz  = ui.win_hi_mhz;
    sh.snap_lo_mhz = ui.win_lo_mhz;
    sh.snap_hi_mhz = ui.win_hi_mhz;
    sh.center_mhz  = ui.center_mhz;
    sh.ant_mode    = ui.ant_mode;
    reset_trace(sh.live_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);

    pthread_t rf_th;
    if (pthread_create(&rf_th, NULL, rf_thread_fn, &sh) != 0) {
        fprintf(stderr, "sdr: failed to create rf_thread\n");
        pthread_mutex_destroy(&sh.mu);
        sdr_wf_free(&wf);
#ifndef TG_HOST
        if (g_hub >= 0) tg_hub_close(g_hub);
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
    reset_trace(live_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);
    reset_trace(peak_dbm, SDR_DISP_BINS, SDR_DB_MIN_DEF);
    reset_trace(ref_dbm,  SDR_DISP_BINS, SDR_DB_MIN_DEF);

    uint32_t last_seq = 0;
#ifndef TG_HOST
    float last_draw_ms = 0.0f;
    int last_key = 0;
#endif
    int quit = 0;
    int rc = 0;

    while (!*stop && !quit) {
        if (__atomic_load_n(&sh.rf_failed, __ATOMIC_ACQUIRE)) {
            rc = 1;
            break;
        }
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
        int tk = tg_ui_key(g_ui, 16);
        while (tk > 0) {
            last_key = tk;
            if (sdr_ui_handle_key(&ui, map_tg_key(tk))) { quit = 1; break; }
            tk = tg_ui_key(g_ui, 0);
        }
        if (quit) break;
#else
        usleep(16000);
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

        float ant_dbm[4];
        uint32_t hw_pwr[4];
        int hw_pwr_valid = 0, hw_gain_db = 0;
        int any_clip = 0;
        uint32_t seq = 0;
        float snap_lo = ui.win_lo_mhz, snap_hi = ui.win_hi_mhz;
#ifndef TG_HOST
        float sweep_frac = 0.0f, ms_tune = 0.0f, ms_cap = 0.0f, ms_fft = 0.0f, ms_stop = 0.0f, ms_sweep = 0.0f;
        uint32_t f_ok = 0, f_tmo = 0;
#endif

        pthread_mutex_lock(&sh.mu);
        if (sh.mode != ui.mode || sh.span != ui.span || sh.gain != ui.gain ||
            sh.ant_mode != ui.ant_mode || sh.win_lo_mhz != ui.win_lo_mhz ||
            sh.win_hi_mhz != ui.win_hi_mhz || sh.center_mhz != ui.center_mhz) {
            sh.mode       = ui.mode;
            sh.span       = ui.span;
            sh.gain       = ui.gain;
            sh.ant_mode   = ui.ant_mode;
            sh.win_lo_mhz = ui.win_lo_mhz;
            sh.win_hi_mhz = ui.win_hi_mhz;
            sh.center_mhz = ui.center_mhz;
            sh.cfg_gen++;
        }
        memcpy(live_dbm, sh.live_dbm, sizeof live_dbm);
        snap_lo = sh.snap_lo_mhz;
        snap_hi = sh.snap_hi_mhz;
        memcpy(ant_dbm, sh.ant_dbm, sizeof ant_dbm);
        memcpy(hw_pwr, sh.hw_pwr, sizeof hw_pwr);
        hw_pwr_valid = sh.hw_pwr_valid;
        hw_gain_db   = sh.hw_gain_db;
        any_clip     = sh.any_clip;
        seq          = sh.sweep_seq;
#ifndef TG_HOST
        sweep_frac = sh.sweep_frac;
        f_ok       = sh.frames_ok;
        f_tmo      = sh.frames_tmo;
        ms_tune    = sh.ms_tune;
        ms_cap     = sh.ms_cap;
        ms_fft     = sh.ms_fft;
        ms_stop    = sh.ms_stop;
        ms_sweep   = sh.ms_sweep;
#endif
        pthread_mutex_unlock(&sh.mu);

        int new_sweep = (seq != last_seq);
        if (new_sweep) {
            last_seq = seq;
            for (int i = 0; i < SDR_DISP_BINS; i++) {
                if (live_dbm[i] > peak_dbm[i]) peak_dbm[i] = live_dbm[i];
            }
            if (ui.ref_capture_req) {
                memcpy(ref_dbm, live_dbm, sizeof ref_dbm);
                ui.ref_capture_req = 0;
            }
        }

        sdr_bench_result_t bench;
        sdr_bench_measure(live_dbm, ui.ref_frozen ? ref_dbm : NULL, SDR_DISP_BINS,
                          snap_lo, snap_hi, ui.overlay, any_clip, &bench);

        if (new_sweep) {
            float tgt_min = bench.noise_floor_dbm - 6.0f;
            float tgt_max = bench.noise_floor_dbm + 54.0f;
            if (tgt_min < SDR_DB_MIN_DEF) tgt_min = SDR_DB_MIN_DEF;
            if (tgt_max > SDR_DB_MAX_DEF) tgt_max = SDR_DB_MAX_DEF;
            if (tgt_max - tgt_min < 45.0f) tgt_max = tgt_min + 45.0f;
            wf.db_min += 0.15f * (tgt_min - wf.db_min);
            wf.db_max += 0.15f * (tgt_max - wf.db_max);
            sdr_wf_push_row(&wf, live_dbm, SDR_DISP_BINS);
        }

        if (hw_pwr_valid) {
            sdr_df_update_hw_pwr(&df, hw_pwr, hw_gain_db);
        } else {
            sdr_df_update_ants(&df, ant_dbm);
        }
        if (ui.mode == SDR_MODE_DF) {
            float hdg = sdr_df_heading_deg(&df, raw_yaw_deg);
            if (new_sweep) sdr_df_update_polar(&df, hdg, bench.peak_dbm);
            else df.heading_deg = hdg;
        }

#ifndef TG_HOST
        uint64_t td0 = now_us();
        uint32_t *px = tg_ui_pixels(g_ui);
        sdr_spec_draw(px, TG_UI_W, TG_UI_H, 0, 80, TG_UI_W, 440,
                      live_dbm, peak_dbm, ui.ref_frozen ? ref_dbm : NULL,
                      SDR_DISP_BINS, SDR_DB_MIN_DEF, SDR_DB_MAX_DEF);
        sdr_wf_blit(&wf, px, TG_UI_W, TG_UI_H, 0, 540);
        draw_hud(px, &ui, &bench, &df, f_ok, f_tmo, sweep_frac,
                 ms_tune, ms_cap, ms_fft, ms_stop, last_draw_ms, ms_sweep, last_key);
        tg_ui_present(g_ui);
        last_draw_ms = (float)(now_us() - td0) * 1e-3f;
#endif
    }

    __atomic_store_n(&sh.stop, 1, __ATOMIC_RELEASE);
    pthread_join(rf_th, NULL);
    pthread_mutex_destroy(&sh.mu);
    sdr_wf_free(&wf);
#ifndef TG_HOST
    if (g_hub >= 0) tg_hub_close(g_hub);
    tg_ui_close(g_ui);
#endif
    return rc;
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

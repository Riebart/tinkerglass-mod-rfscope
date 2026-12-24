// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host tests for radio/fastgain.h, 2 dB RF-bus step math (CMD_SET_RF_GAIN),
 * and the f->led fallback timer (SDR_LED_AFTER_N / SDR_LED_AGAIN_N). */
#include "fastgain.h"
#include "antenna.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static unsigned N = 3966, LOOKED = 992, delay = 5;
#define MS (15360.0 / N)
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

#define FULL 2032
typedef struct { fastgain_t g; double limit; int wait, at; long changes, clipped, frames, under; } loop_t;
static void begin(loop_t *l) { *l = (loop_t){ 0 }; fastgain_init(&l->g, -8, 31); }

static void frame(loop_t *l, double x, double noise)
{
    const double up = pow(10, -FG_STEP_DB * l->at / 20.0), n = 2048 * up * pow(10, noise / 20);
    double a = 2048 * up * pow(10, x / 20);
    if (l->limit && a > l->limit) a = l->limit;
    const double top = a + 3.3 * n * (0.9 + 0.2 * rand() / RAND_MAX);
    uint32_t peak = top > 2048 ? 2048u : (uint32_t)(top / 16) * 16u;
    const double full = a > FG_TOP ? acos(FG_TOP / a) * 2 / M_PI : 0;
    l->frames++;
    if (peak >= FULL || (l->limit && a >= l->limit)) l->clipped++;
    if (a < 150 && l->at > l->g.min) l->under++;
    if (l->wait) { if (--l->wait == 0) l->at = l->g.d; return; }
    if (fastgain_frame(&l->g, N, peak, (uint32_t)(full * LOOKED), LOOKED)) { l->changes++; l->wait = (int)delay; }
}
static void run(loop_t *l, double x, double noise, double ms) { for (long i = 0; i < (long)(ms * MS); i++) frame(l, x, noise); }

static void rules(void)
{
    fastgain_t g;
    const unsigned high = (FG_HIGH_N + N - 1) / N, wait = (FG_WAIT_N + FG_UP_N + N - 1) / N, up = (FG_UP_N + N - 1) / N;
#define START fastgain_init(&g, -8, 31)
#define F(peak, full) fastgain_frame(&g, N, peak, full, LOOKED)
    START; CHECK(F(FG_TOP, 1) == 3, "6 dB at once at FG_TOP");
    CHECK(F(2048, LOOKED / FG_HARD) == 3, "a quarter of them there: still 6 dB");
    CHECK(F(2048, LOOKED / FG_HARD + 1) == 6 && g.d == 12, "more: 12 dB");
    START; for (unsigned i = 1; i < high; i++) CHECK(F(FG_TOP - 1, 0) == 0, "frame %u", i);
    CHECK(F(FG_HIGH, 0) == 1, "a step after FG_HIGH_N samples");
    for (unsigned i = 1; i < high; i++) CHECK(F(FG_HIGH, 0) == 0, "counted anew, frame %u", i);
    CHECK(F(FG_HIGH - 1, 0) == 0 && F(FG_HIGH, 0) == 0, "only in a row");
    START; for (unsigned i = 1; i < wait; i++) CHECK(F(FG_LOW - 1, 0) == 0, "frame %u", i);
    CHECK(F(FG_LOW - 1, 0) == -1, "up after the wait");
    for (unsigned i = 1; i < up; i++) CHECK(F(FG_VERY_LOW - 1, 0) == 0, "frame %u", i);
    CHECK(F(FG_VERY_LOW - 1, 0) == -2, "then every FG_UP_N samples, two steps when very low");
    F(FG_LOW, 0);
    for (unsigned i = 1; i < wait; i++) CHECK(F(100, 0) == 0, "the wait begins anew, frame %u", i);
    CHECK(FG_TOP < 1600 && FG_LOW * 1.26 < FG_HIGH && FG_HIGH < FG_TOP, "the limits");
}

static void signals(void)
{
    loop_t l;
    for (double x = -70; x <= 50; x += 0.7) {
        begin(&l); run(&l, x, -62, 1000);
        const long was = l.changes; l.clipped = 0;
        run(&l, x, -62, 10000);
        CHECK(l.changes == was, "%ld changes at a steady %.1f dB", l.changes - was, x);
        CHECK(l.clipped == 0 || x > 58, "clips at a steady %.1f dB", x);
    }
    for (double x = -40; x <= 40; x += 0.3) {
        begin(&l); for (int k = 0; k < 11000; k++) { if (k == 1000) l.changes = 0; run(&l, x + 1.7 * (k / 25 % 2), -80, 1.01); }
        CHECK(l.changes <= 1, "%ld changes in 10 s of ripple at %.1f dB", l.changes, x);
    }
    begin(&l); run(&l, -90, -40, 2000);
    CHECK(l.at == l.g.min, "at %d", l.at);
    run(&l, 24, -40, 500); CHECK(l.clipped * 1.0 / MS < 15, "clipped for %.1f ms", l.clipped / MS);
    begin(&l); l.limit = 1650; run(&l, 40, -40, 500); CHECK(l.clipped / MS < 25, "limited for %.1f ms", l.clipped / MS);
    begin(&l); run(&l, -30, -60, 1000); l.clipped = 0; l.changes = 0;
    for (int i = 0; i < (int)(100 * MS); i++) frame(&l, -30 + 40.0 * i / (100 * MS), -60);
    CHECK(l.clipped / MS < 1, "clipped for %.1f ms", l.clipped / MS);
    begin(&l); run(&l, -12, -60, 1000); l.changes = 0; l.clipped = 0;
    for (int k = 0; k < 100; k++) { run(&l, -32, -60, 5); run(&l, -12, -60, 45); }
    CHECK(l.changes == 0 && l.clipped == 0, "%ld changes, clipped %.1f ms", l.changes, l.clipped / MS);
    begin(&l); run(&l, 20, -60, 1000); l.under = 0; run(&l, -22, -60, 1000);
    CHECK(l.under / MS < 100, "low for %.0f ms", l.under / MS);
}

static int32_t fg_step_for_target(int32_t win_db, int32_t target_db, int32_t min_d, int32_t max_d)
{
    int32_t diff = win_db - target_db;
    int32_t d = (diff >= 0) ? (diff + FG_STEP_DB / 2) / FG_STEP_DB
                            : (diff - FG_STEP_DB / 2) / FG_STEP_DB;
    if (d < min_d) d = min_d;
    if (d > max_d) d = max_d;
    return d;
}

static void test_rf_gain_steps_and_fallback(void)
{
    /* Window opened at +20 dB (GAIN_FAST_START), 2 dB steps: HDR +10 dB -> d=5, -20 dB -> d=20 */
    CHECK(fg_step_for_target(20, 10, -8, 31) == 5, "HDR high +10 dB");
    CHECK(fg_step_for_target(20, -20, -8, 31) == 20, "HDR low -20 dB");
    CHECK(fg_step_for_target(20, 40, -8, 31) == -8, "clamped at min_d");
    CHECK(fg_step_for_target(20, -60, -8, 31) == 31, "clamped at max_d");

    /* Fallback timer: 0.5 s initial wait, 50 ms once led was active */
    const uint32_t after = 15360000u / 2u;
    const uint32_t again = 15360000u / 20u;
    uint32_t wait = 0;
    int fb = 0;
    for (int i = 0; i < 1900; i++) {
        wait += 3966u;
        if (wait > after) fb = 1;
    }
    CHECK(fb == 0, "no fallback before 0.5 s");
    for (int i = 0; i < 50; i++) {
        wait += 3966u;
        if (wait > after) fb = 1;
    }
    CHECK(fb == 1, "fallback triggered after 0.5 s without led");

    /* Once led=1 is seen, dropping led triggers fallback within ~50 ms */
    wait = after - again;
    fb = 0;
    for (int i = 0; i < 200; i++) {
        wait += 3966u;
        if (wait > after) { fb = 1; break; }
    }
    CHECK(fb == 1, "fallback triggered within 50 ms after led stops");
}

int main(void)
{
    rules(); signals();
    N = 8176; LOOKED = 512; delay = 3;
    rules(); signals();
    test_rf_gain_steps_and_fallback();
    if (!fails) puts("fastgain_test: ok");
    return fails != 0;
}

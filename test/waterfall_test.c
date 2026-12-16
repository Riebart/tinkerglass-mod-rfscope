// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host unit tests for src/waterfall.c: Viridis LUT, ring-buffer scrolling, and spectrum drawing. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "waterfall.h"

static int g_fails;
#define CHECK(c) do { if (!(c)) { g_fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void)
{
    /* 1. LUT clamping and distinct colors */
    sdr_wf_t wf;
    CHECK(sdr_wf_init(&wf, 16, 4, -95.0f, -15.0f) == 0);
    uint32_t c_lo = sdr_wf_color(&wf, -120.0f);
    uint32_t c_min = sdr_wf_color(&wf, -95.0f);
    uint32_t c_mid = sdr_wf_color(&wf, -55.0f);
    uint32_t c_max = sdr_wf_color(&wf, -15.0f);
    uint32_t c_hi = sdr_wf_color(&wf, 0.0f);
    CHECK(c_lo == c_min && c_hi == c_max);
    CHECK(c_min != c_mid && c_mid != c_max);

    /* 2. Ring-buffer scrolling newest-at-top and wrap-around */
    float r1[16], r2[16], r3[16];
    for (int i = 0; i < 16; i++) { r1[i] = -95.0f; r2[i] = -55.0f; r3[i] = -15.0f; }
    sdr_wf_push_row(&wf, r1, 16);
    sdr_wf_push_row(&wf, r2, 16);
    sdr_wf_push_row(&wf, r3, 16);

    uint32_t fb[32 * 16];
    for (int i = 0; i < 32 * 16; i++) fb[i] = 0xdeadbeefu;
    sdr_wf_blit(&wf, fb, 32, 16, 4, 2);
    CHECK(fb[2 * 32 + 4] == c_max); /* newest row (r3) at top (y=2) */
    CHECK(fb[3 * 32 + 4] == c_mid); /* previous (r2) at y=3 */
    CHECK(fb[4 * 32 + 4] == c_min); /* oldest (r1) at y=4 */
    CHECK(fb[1 * 32 + 4] == 0xdeadbeefu); /* guard pixel above untouched */
    CHECK(fb[6 * 32 + 4] == 0xdeadbeefu); /* guard pixel below untouched */

    /* Force wrap-around by pushing 10 more rows */
    for (int k = 0; k < 10; k++) sdr_wf_push_row(&wf, (k % 2) ? r2 : r1, 16);
    sdr_wf_push_row(&wf, r3, 16);
    sdr_wf_blit(&wf, fb, 32, 16, 4, 2);
    CHECK(fb[2 * 32 + 4] == c_max);
    sdr_wf_free(&wf);

    /* 3. Spectrum + peak-hold + reference trace rendering with bounds safety */
    uint32_t sfb[160 * 80];
    for (int i = 0; i < 160 * 80; i++) sfb[i] = 0x12345678u;
    float live[32], peak[32], ref[32];
    for (int i = 0; i < 32; i++) {
        live[i] = (i == 16) ? -25.0f : -85.0f;
        peak[i] = (i == 16) ? -20.0f : -75.0f;
        ref[i]  = -60.0f;
    }
    sdr_spec_draw(sfb, 160, 80, 10, 10, 128, 60, live, peak, ref, 32, -95.0f, -15.0f);
    CHECK(sfb[9 * 160 + 10]  == 0x12345678u); /* guard above untouched */
    CHECK(sfb[70 * 160 + 10] == 0x12345678u); /* guard below untouched */

    int saw_live = 0, saw_peak = 0, saw_ref = 0;
    for (int y = 10; y < 70; y++) {
        for (int x = 10; x < 138; x++) {
            uint32_t p = sfb[y * 160 + x];
            if (p == 0xff34f5a4u) saw_live++;
            if (p == 0xffffb020u) saw_peak++;
            if (p == 0xff3b8cf6u) saw_ref++;
        }
    }
    CHECK(saw_live > 50 && saw_peak > 50 && saw_ref > 50);

    if (g_fails) printf("%d failure(s)\n", g_fails);
    return g_fails != 0;
}

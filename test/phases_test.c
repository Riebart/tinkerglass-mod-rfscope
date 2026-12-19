// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * phases_test.c — Host unit tests for Phase 2 (hardware Auto-AGC, true-dBm
 * normalization, saturation-aware DF bank selector) and Phase 3 (40-channel
 * FPV table, adaptive median noise floor, Wi-Fi burst crest-factor rejection,
 * cleanest-to-dirtiest channel ranker).
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bench.h"
#include "df.h"
#include "hdr.h"

typedef struct {
    double base_pwr_at_0db;
    int    gain_db;
} sim_rf_t;

static int sim_set_gain(void *ctx, int gain_db)
{
    sim_rf_t *s = (sim_rf_t *)ctx;
    s->gain_db = gain_db;
    return 0;
}

static double sim_read_pwr(void *ctx)
{
    sim_rf_t *s = (sim_rf_t *)ctx;
    double p = s->base_pwr_at_0db * pow(10.0, (double)s->gain_db / 10.0);
    if (p > (double)0x7fe002u) p = (double)0x7fe002u; /* 24-bit RXDFE clip rail */
    return p;
}

static void test_true_dbm_and_agc(void)
{
    sdr_agc_cfg_t cfg = sdr_agc_default_cfg();

    /* True-dBm must stay flat across gain steps on a constant RF source. */
    int d0 = sdr_power_to_true_dbm(1000000.0, 0, 98.0);
    int d1 = sdr_power_to_true_dbm(100000.0, -10, 98.0);
    int d2 = sdr_power_to_true_dbm(10000000.0, 10, 98.0);
    assert(d0 == d1 && d1 == d2);

    /* Converge from hard-clipping strong VTX (0x7fe002 at +10 dB). */
    sim_rf_t strong = { .base_pwr_at_0db = 1.5e7, .gain_db = 10 };
    int g = 10, dbm = 0;
    int rc = sdr_auto_gain_converge(&strong, &cfg, &g, sim_set_gain, sim_read_pwr, NULL, &dbm);
    assert(rc == 0);
    assert(g < 0);
    double p_final = sim_read_pwr(&strong);
    assert(p_final >= cfg.win_lo && p_final <= cfg.win_hi);

    /* Converge from weak cross-pol signal near noise floor. */
    sim_rf_t weak = { .base_pwr_at_0db = 2000.0, .gain_db = 0 };
    g = 0;
    rc = sdr_auto_gain_converge(&weak, &cfg, &g, sim_set_gain, sim_read_pwr, NULL, &dbm);
    assert(rc == 0);
    assert(g > 20);
    p_final = sim_read_pwr(&weak);
    assert(p_final >= cfg.win_lo && p_final <= cfg.win_hi);
}

static void test_df_saturation_and_hysteresis(void)
{
    /* Bank 01 is hard-clipped (>= 0x00300000), Bank 23 is clean linear -> pick 0x0c. */
    uint32_t clipped[4] = { 0x007fe002u, 0x007fe002u, 0x00180000u, 0x00180000u };
    assert(sdr_df_pick_bank(clipped, 0x00u, 100u) == 0x0cu);

    /* Hysteresis: < 20 ticks dwell must hold current bank even if other is stronger. */
    uint32_t stronger01[4] = { 0x00200000u, 0x00200000u, 0x00080000u, 0x00080000u };
    assert(sdr_df_pick_bank(stronger01, 0x0cu, 10u) == 0x0cu);
    assert(sdr_df_pick_bank(stronger01, 0x0cu, 25u) == 0x03u);

    /* Hardware meter DF update should pick non-clipped chain as strongest_ant. */
    sdr_df_t df;
    sdr_df_init(&df);
    sdr_df_update_hw_pwr(&df, clipped, 0);
    assert(df.strongest_ant == 2 || df.strongest_ant == 3);
}

static void test_clean_channel_ranker_and_40ch(void)
{
    int n_analog = 0;
    const sdr_channel_t *tbl = sdr_overlay_table(SDR_OVL_ANALOG, &n_analog);
    assert(tbl != NULL && n_analog == 40);

    sdr_chan_scan_t ch[5] = {
        { "VTX",   5769, 50.0,  70.0, -45, 1, 0.0 }, /* occupied VTX */
        { "ADJ",   5780,  3.0,   5.0, -88, 0, 0.0 }, /* 11 MHz from VTX -> splatter */
        { "WIFI",  5825,  4.0,  40.0, -85, 0, 0.0 }, /* crest 10.0 > 4.5 -> bursty Wi-Fi */
        { "CLEAN", 5917,  2.5,   4.0, -92, 0, 0.0 }, /* clean, far from VTX */
        { "NOISY", 5658,  3.5,   6.0, -84, 0, 0.0 }, /* mild excess */
    };
    double flr = sdr_rank_clean_channels(ch, 5);
    assert(flr <= -84.0 && flr >= -92.0);
    assert(strcmp(ch[0].name, "CLEAN") == 0);
    assert(strcmp(ch[4].name, "VTX") == 0);
}

int main(void)
{
    test_true_dbm_and_agc();
    test_df_saturation_and_hysteresis();
    test_clean_channel_ranker_and_40ch();
    printf("phases_test: all assertions passed.\n");
    return 0;
}

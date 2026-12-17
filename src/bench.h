// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * bench.h — Channel overlays (Analog Raceband/Fatshark, DJI O4, Wi-Fi 5 GHz),
 * Bench / RF Alignment carrier offset, reference delta, overload analysis,
 * adaptive median noise floor, and cleanest-to-dirtiest open-channel ranker.
 */
#ifndef SDR_BENCH_H
#define SDR_BENCH_H

#include <stdint.h>
#include "ui_state.h"

typedef struct {
    const char *name;
    float       center_mhz;
    float       bw_mhz;
} sdr_channel_t;

typedef struct {
    const char *name;
    uint16_t    freq_mhz;
    double      rms;             /* DC-removed AC RMS (or linear amplitude) */
    double      peak;            /* Peak envelope in dwell window */
    int         true_dbm;        /* Gain-normalized channel power */
    int         has_sync_or_mod; /* 1 if carrier/sync detected */
    double      dirtiness;       /* Lower == cleaner open channel */
} sdr_chan_scan_t;

typedef struct {
    float       peak_mhz;        /* sub-bin interpolated peak carrier frequency */
    float       peak_dbm;        /* peak power in dBm */
    float       noise_floor_dbm; /* adaptive median noise floor across window */
    const char *ch_name;         /* nearest channel name in active overlay (or "") */
    float       ch_center_mhz;   /* nearest channel center frequency */
    float       offset_mhz;      /* peak_mhz - ch_center_mhz */
    float       bw_3db_mhz;      /* estimated -3 dB occupied bandwidth */
    int         has_ref;         /* 1 if ref_dbm was provided */
    float       ref_delta_db;    /* peak_dbm - ref_dbm[peak_bin] */
    int         overload;        /* 1 if ADC clipped */
    const char *clean_ch_name;   /* recommended cleanest open channel (or "") */
    float       clean_ch_mhz;    /* center MHz of recommended cleanest channel */
    float       clean_dirtiness; /* composite dirtiness score (lower = cleaner) */
} sdr_bench_result_t;

/* Return pointer to static channel table for `ovl` and write its count to `*out_n`. */
const sdr_channel_t *sdr_overlay_table(sdr_overlay_t ovl, int *out_n);

/* Find the nearest channel in `ovl` to `freq_mhz`. Returns 0 on match, -1 if overlay is Off. */
int sdr_overlay_nearest(sdr_overlay_t ovl, float freq_mhz, sdr_channel_t *out);

/* Rank channels cleanest-first using adaptive median noise floor, Wi-Fi burst
 * crest-factor rejection, and ±35 MHz adjacent-channel splatter weights.
 * Sorts `ch[0..n-1]` in place and returns the median noise floor in dBm. */
double sdr_rank_clean_channels(sdr_chan_scan_t *ch, int n);

/* Measure peak carrier, sub-bin frequency, median noise floor, nearest channel
 * offset, -3 dB BW, ref delta, and cleanest open channel in active overlay. */
int sdr_bench_measure(const float *bins_dbm,
                      const float *ref_dbm,
                      int n_bins,
                      float win_lo_mhz,
                      float win_hi_mhz,
                      sdr_overlay_t ovl,
                      int clipped,
                      sdr_bench_result_t *out);

#endif /* SDR_BENCH_H */

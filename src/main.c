// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * main.c — Entry point for tinkerglass-mod-sdr (riebart_sdr).
 * Phase 1: acquires sparrow2.lock, verifies O4 armed gate, loads Sparrow2 hook
 * under supervision, and guarantees clean stock O4 restore on exit or crash.
 */
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "lock.h"
#include "gfsk.h"
#include "load.h"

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

static int sdr_worker(const volatile int *stop, void *ctx)
{
    (void)stop;
    (void)ctx;
    /* Phase 2+ will open tg_ui, run the FFT/HDR sweep loop, and render the waterfall. */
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

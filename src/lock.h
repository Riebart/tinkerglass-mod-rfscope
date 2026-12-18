// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * lock.h — Shared Sparrow2 radio mutex (<run>/radio/sparrow2.lock), O4 armed-flight
 * safety gate, and supervisor wrapper guaranteeing stock O4 radio restore on exit or crash.
 */
#ifndef SDR_LOCK_H
#define SDR_LOCK_H

#include <stddef.h>

#define SDR_LOCK_OK     0
#define SDR_LOCK_BUSY   (-1)
#define SDR_LOCK_ARMED  (-2)
#define SDR_LOCK_ERR    (-3)

/* Loader rejected startup before attempting any radio or service change. */
#define SDR_LOAD_REJECTED (-4)

typedef struct {
    int fd;
    char path[300];
} sdr_lock_t;

typedef struct {
    int  (*load)(const char *hook, const volatile int *stop);
    int  (*stock)(int wait);
    int  (*gfsk_quiet)(void);
    void (*gfsk_back)(void);
} sdr_radio_ops_t;

/* Resolve <run>/radio/sparrow2.lock (honoring TG_RUN_ROOT). Returns 0 on success. */
int sdr_lock_path(char *out, size_t n);

/* Returns 1 if an O4 aircraft is currently armed/flying, 0 otherwise. */
int sdr_o4_armed(void);

/* Acquire exclusive non-blocking flock() on sparrow2.lock.
 * Returns SDR_LOCK_OK, SDR_LOCK_BUSY, SDR_LOCK_ARMED, or SDR_LOCK_ERR. */
int sdr_lock_acquire(sdr_lock_t *l, const char *owner);

/* Release lock and close fd. Safe to call on an unacquired lock. */
void sdr_lock_release(sdr_lock_t *l);

/* Acquire sparrow2.lock, load the Sparrow2 RAM hook, run `worker` in a supervised child
 * process, and unconditionally restore stock O4 firmware + GFSK on normal exit, signal,
 * or worker crash. Returns 0 on clean worker exit, or a negative SDR_LOCK_* / error code. */
int sdr_supervisor_run(const char *hook_path,
                       const sdr_radio_ops_t *ops,
                       int (*worker)(const volatile int *stop, void *ctx),
                       void *ctx);

#endif /* SDR_LOCK_H */

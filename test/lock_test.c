// SPDX-License-Identifier: AGPL-3.0-or-later
/* Host unit tests for src/lock.c: sparrow2.lock mutex, O4 armed gate, and crash restore. */
#define _GNU_SOURCE
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "lock.h"

static int g_fails;
#define CHECK(c) do { if (!(c)) { g_fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static int g_loads, g_stocks, g_quiets, g_backs;
static int mock_load(const char *h, const volatile int *s) { (void)h; (void)s; g_loads++; return 0; }
static int mock_stock(int w) { (void)w; g_stocks++; return 0; }
static int mock_quiet(void) { g_quiets++; return 0; }
static void mock_back(void) { g_backs++; }

static int worker_ok(const volatile int *stop, void *ctx) { (void)stop; (void)ctx; return 0; }
static int worker_crash(const volatile int *stop, void *ctx) { (void)stop; (void)ctx; raise(SIGSEGV); return 0; }

int main(void)
{
    char root[] = "/tmp/tg-sdr-lock-XXXXXX";
    if (!mkdtemp(root)) return 1;
    setenv("TG_RUN_ROOT", root, 1);
    setenv("TG_ANALOG_DIR", root, 1);

    /* 1. Acquire lock & verify cross-process contention */
    sdr_lock_t l;
    CHECK(sdr_lock_acquire(&l, "riebart_sdr") == SDR_LOCK_OK);
    pid_t p = fork();
    if (p == 0) {
        sdr_lock_t l2;
        int r = sdr_lock_acquire(&l2, "analog");
        _exit(r == SDR_LOCK_BUSY ? 0 : 1);
    }
    int st = 0;
    waitpid(p, &st, 0);
    CHECK(WIFEXITED(st) && WEXITSTATUS(st) == 0);
    sdr_lock_release(&l);

    /* 2. O4 armed gate blocks acquisition & supervisor without touching radio */
    char armed[300];
    snprintf(armed, sizeof armed, "%s/radio/armed", root);
    FILE *f = fopen(armed, "w");
    CHECK(f != NULL);
    if (f) fclose(f);
    CHECK(sdr_o4_armed() == 1);
    const sdr_radio_ops_t ops = { mock_load, mock_stock, mock_quiet, mock_back };
    CHECK(sdr_supervisor_run("hook.bin", &ops, worker_ok, NULL) == SDR_LOCK_ARMED);
    CHECK(g_loads == 0 && g_stocks == 0);
    unlink(armed);
    CHECK(sdr_o4_armed() == 0);

    /* 3. Supervisor normal exit restores stock radio & releases lock */
    g_loads = g_stocks = g_quiets = g_backs = 0;
    CHECK(sdr_supervisor_run("hook.bin", &ops, worker_ok, NULL) == 0);
    CHECK(g_loads == 1 && g_quiets == 1 && g_backs == 1 && g_stocks == 1);
    CHECK(sdr_lock_acquire(&l, "after_ok") == SDR_LOCK_OK);
    sdr_lock_release(&l);

    /* 4. Supervisor worker crash STILL restores stock radio & releases lock */
    g_loads = g_stocks = g_quiets = g_backs = 0;
    CHECK(sdr_supervisor_run("hook.bin", &ops, worker_crash, NULL) != 0);
    CHECK(g_loads == 1 && g_quiets == 1 && g_backs == 1 && g_stocks == 1);
    CHECK(sdr_lock_acquire(&l, "after_crash") == SDR_LOCK_OK);
    sdr_lock_release(&l);

    char cmd[320];
    snprintf(cmd, sizeof cmd, "rm -rf %s", root);
    int rm_rc = system(cmd);
    (void)rm_rc;
    if (g_fails) printf("%d failure(s)\n", g_fails);
    return g_fails != 0;
}

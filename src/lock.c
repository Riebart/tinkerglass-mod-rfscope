// SPDX-License-Identifier: AGPL-3.0-or-later
#define _GNU_SOURCE
#include "lock.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#ifndef TG_PATH_RUN
#define TG_PATH_RUN "/data/tinkerglass/run"
#endif

static volatile sig_atomic_t g_sup_stop;

static void on_sup_sig(int sig)
{
    (void)sig;
    g_sup_stop = 1;
}

static const char *run_root(void)
{
    const char *r = getenv("TG_RUN_ROOT");
    return (r && *r) ? r : TG_PATH_RUN;
}

static int mkdir_p(const char *dir)
{
    char tmp[300];
    if (snprintf(tmp, sizeof tmp, "%s", dir) >= (int)sizeof tmp) return -1;
    for (char *p = tmp + 1; *p; p++) {
        if (*p == '/') {
            *p = '\0';
            if (mkdir(tmp, 0755) != 0 && errno != EEXIST) return -1;
            *p = '/';
        }
    }
    return (mkdir(tmp, 0755) == 0 || errno == EEXIST) ? 0 : -1;
}

int sdr_lock_path(char *out, size_t n)
{
    if (!out || n == 0) return -1;
    int r = snprintf(out, n, "%s/radio/sparrow2.lock", run_root());
    return (r > 0 && (size_t)r < n) ? 0 : -1;
}

int sdr_o4_armed(void)
{
    char p[300];
    if (snprintf(p, sizeof p, "%s/radio/armed", run_root()) < (int)sizeof p &&
        access(p, F_OK) == 0) {
        return 1;
    }
    const char *analog_dir = getenv("TG_ANALOG_DIR");
    if (analog_dir && *analog_dir) {
        if (snprintf(p, sizeof p, "%s/flying", analog_dir) < (int)sizeof p &&
            access(p, F_OK) == 0) {
            return 1;
        }
    } else if (access("/data/tinkerglass/data/analog/flying", F_OK) == 0) {
        return 1;
    }
    return 0;
}

int sdr_lock_acquire(sdr_lock_t *l, const char *owner)
{
    if (!l) return SDR_LOCK_ERR;
    l->fd = -1;
    l->path[0] = '\0';

    if (sdr_o4_armed()) return SDR_LOCK_ARMED;
    if (sdr_lock_path(l->path, sizeof l->path) != 0) return SDR_LOCK_ERR;

    char dir[300];
    snprintf(dir, sizeof dir, "%s/radio", run_root());
    if (mkdir_p(dir) != 0) return SDR_LOCK_ERR;

    int fd = open(l->path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return SDR_LOCK_ERR;

    if (flock(fd, LOCK_EX | LOCK_NB) != 0) {
        const int e = errno;
        close(fd);
        return (e == EWOULDBLOCK || e == EAGAIN) ? SDR_LOCK_BUSY : SDR_LOCK_ERR;
    }

    if (ftruncate(fd, 0) == 0) {
        char meta[128];
        int n = snprintf(meta, sizeof meta, "owner=%s\npid=%ld\n",
                         (owner && *owner) ? owner : "sdr", (long)getpid());
        if (n > 0 && (size_t)n < sizeof meta) {
            ssize_t wr = write(fd, meta, (size_t)n);
            (void)wr;
        }
    }
    l->fd = fd;
    return SDR_LOCK_OK;
}

void sdr_lock_release(sdr_lock_t *l)
{
    if (!l || l->fd < 0) return;
    (void)flock(l->fd, LOCK_UN);
    close(l->fd);
    l->fd = -1;
}

int sdr_supervisor_run(const char *hook_path,
                       const sdr_radio_ops_t *ops,
                       int (*worker)(const volatile int *stop, void *ctx),
                       void *ctx)
{
    if (!ops || !ops->load || !ops->stock || !worker) return SDR_LOCK_ERR;

    sdr_lock_t lock;
    int rc = sdr_lock_acquire(&lock, "riebart_sdr");
    if (rc != SDR_LOCK_OK) return rc;

    g_sup_stop = 0;
    struct sigaction sa, old_term, old_int;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_sup_sig;
    sigemptyset(&sa.sa_mask);
    rc = SDR_LOCK_ERR;
    if (sigaction(SIGTERM, &sa, &old_term) != 0) goto unlock;
    if (sigaction(SIGINT, &sa, &old_int) != 0) goto restore_term;
    if (g_sup_stop) goto restore_int;

    int load_rc = ops->load(hook_path, &g_sup_stop);
    if (load_rc == SDR_LOAD_REJECTED) goto restore_int;
    if (load_rc < 0) goto restore_stock;
    if (g_sup_stop) goto restore_stock;
    if (ops->gfsk_quiet) (void)ops->gfsk_quiet();
    if (g_sup_stop) goto restore_gfsk;

    pid_t parent = getpid();
    pid_t pid = fork();
    if (pid < 0) goto restore_gfsk;
    if (pid == 0) {
        if (prctl(PR_SET_PDEATHSIG, SIGTERM) != 0 || getppid() != parent || g_sup_stop)
            _exit(1);
        int wrc = worker(&g_sup_stop, ctx);
        _exit(wrc == 0 ? 0 : 1);
    }

    int status;
    int forwarded = 0;
    for (;;) {
        if (g_sup_stop && !forwarded) {
            (void)kill(pid, SIGTERM);
            forwarded = 1;
        }
        /* A bounded sleep closes the check-to-wait race without relying on EINTR. */
        pid_t w = waitpid(pid, &status, WNOHANG);
        if (w == pid) {
            if (WIFEXITED(status) && WEXITSTATUS(status) == 0) rc = SDR_LOCK_OK;
            break;
        }
        if (w < 0) {
            if (errno == EINTR) continue;
            break;
        }
        usleep(10000);
    }

restore_gfsk:
    if (ops->gfsk_back) ops->gfsk_back();
restore_stock:
    if (ops->stock(1) != 0) {
        fprintf(stderr, "sdr: stock radio restoration failed\n");
        rc = SDR_LOCK_ERR;
    }
restore_int:
    sigaction(SIGINT, &old_int, NULL);
restore_term:
    sigaction(SIGTERM, &old_term, NULL);
unlock:
    sdr_lock_release(&lock);
    return rc;
}

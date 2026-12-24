// SPDX-License-Identifier: AGPL-3.0-or-later
#include "radio.h"
#include "headband.h"
#include "tg_contract.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#define IFACE   10
#define MAGIC   0x494a444fu             /* every request and response of the hook */
enum { CMD_PING = 1, CMD_READ = 4, CMD_WRITE = 8, CMD_TUNE = 9 };

typedef struct { uint32_t magic, cmd, a[4]; } req_t;
typedef struct { uint32_t magic, cmd, status, len; } rsp_t;

/* The kernel keeps receiving into these while the thread is not scheduled (70 ms) */
#define PARK (2284u + 5633u - 5470u)    /* no analog channel, and away from O4's (5746 and 5200 MHz) */
#define URBS 128
#define CHUNK 64u                       /* frames per request, 34 ms; the next one is sent ahead */
#define APPLIED 8u                      /* frames after a gapless change's write by which its gain is in the samples (2 to 7 measured) */
#define RING 128u                       /* frames the decoder may lag behind */

static struct usbdevfs_urb g_out;
static struct {
    int fd, ep_in, ep_out;
    struct usbdevfs_urb in[URBS];
    req_t out_req;
    int queued, out_busy;
    unsigned head;                      /* next URB to complete */
    unsigned off, len; int have;        /* the one being read is head - 1 */
    uint8_t *buf;

    pthread_t th; int running;
    int stop;                           /* atomic */
    req_t first;
    pthread_mutex_t mu; pthread_cond_t cv;
    radio_frame_t *ring; unsigned wr, rd;
    int gain_want, gain_now, gain_ok;
    uint32_t epoch, epoch_wait;         /* radio_frame_t.gain_epoch; frames until it counts the last change */
    int gain_in;                        /* radio_frame_t.gain */
    int hasty;                          /* only looking: the stock firmware never answers */
    unsigned urb;                       /* bytes an IN transfer: the stream's frame size */
    uint32_t pos, run;                  /* radio_frame_t's, of the next frame */
    uint32_t carry;                     /* samples dropped here, owed to the next frame's `lost` */
    uint64_t good_us;                   /* when the radio's last report came */
    radio_stats_t st;
} R = { .fd = -1, .mu = PTHREAD_MUTEX_INITIALIZER, .gain_want = RADIO_GAIN_NONE, .gain_now = RADIO_GAIN_NONE };

uint64_t now_us(void) {
    struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

/* ---- the device ---- */
static long sysfs_num(const char *dev, const char *file, int base) {
    char p[300], b[32];
    snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", dev, file);
    int fd = open(p, O_RDONLY | O_CLOEXEC);
    ssize_t n = fd >= 0 ? read(fd, b, sizeof b - 1) : -1;
    if (fd >= 0) close(fd);
    if (n <= 0) return -1;
    b[n] = 0;
    return strtol(b, NULL, base);
}

static int bulk(int ep, void *data, unsigned len, unsigned ms) {
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = data };
    return ioctl(R.fd, USBDEVFS_BULK, &b);
}

static int command(uint32_t cmd, uint32_t a0, uint32_t *status) {
    req_t q = { MAGIC, cmd, { a0, 0, 0, 0 } };
    rsp_t r;
    uint8_t body[1024];
    if (bulk(R.ep_out, &q, sizeof q, R.hasty ? 150 : 1000) != (int)sizeof q) return -1;
    if (bulk(R.ep_in, body, sizeof body, R.hasty ? 150 : 3000) != (int)sizeof r) return -1;
    memcpy(&r, body, sizeof r);
    if (r.magic != MAGIC || r.cmd != cmd || r.len > sizeof body) return -1;
    for (uint32_t got = 0; got < r.len;) {
        int n = bulk(R.ep_in, body, sizeof body, 3000);
        if (n <= 0) return -1;
        got += (uint32_t)n;
    }
    if (status) *status = r.status;
    return 0;
}

static int read_word_tmo(uint32_t addr, uint32_t *v, unsigned ms) {
    const req_t q = { MAGIC, CMD_READ, { addr, 4, 0, 0 } };
    uint8_t b[1024];
    unsigned out_ms = ms < 1000u ? ms : 1000u;
    unsigned in_ms  = ms < 3000u ? ms : 3000u;
    if (out_ms == 0) out_ms = 1u;
    if (in_ms  == 0) in_ms  = 1u;
    if (bulk(R.ep_out, (void *)&q, sizeof q, out_ms) != (int)sizeof q) return -1;
    if (bulk(R.ep_in, b, sizeof b, in_ms) != (int)sizeof(rsp_t)) return -1;
    if (bulk(R.ep_in, b, sizeof b, in_ms) != 4) return -1;
    memcpy(v, b, 4);
    return 0;
}

static int read_word(uint32_t addr, uint32_t *v) {
    return read_word_tmo(addr, v, 3000u);
}

static int endpoints(void) {
    uint8_t d[4096];
    ssize_t n = pread(R.fd, d, sizeof d, 0);
    int ours = 0;
    R.ep_in = R.ep_out = 0;
    for (ssize_t i = 0; i + 2 <= n && d[i] >= 2 && i + d[i] <= n; i += d[i]) {
        if (d[i + 1] == 4 && d[i] >= 9) ours = d[i + 2] == IFACE && d[i + 3] == 0;
        if (d[i + 1] == 5 && d[i] >= 7 && ours && (d[i + 3] & 3) == 2) {
            if (d[i + 2] & 0x80) R.ep_in = d[i + 2]; else R.ep_out = d[i + 2];
        }
    }
    return R.ep_in && R.ep_out ? 0 : -1;
}

static int gain_known(void);
static int gain_set_idle(int db);
static int ensure_fd(void);

static int attach(int quiet) {
    DIR *dir = opendir(TG_PATH_USB_SYSFS);
    if (!dir) return -1;
    char path[64] = "";
    for (struct dirent *e; !path[0] && (e = readdir(dir));) {
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        if (sysfs_num(e->d_name, "idVendor", 16) != 0x2ca3 || sysfs_num(e->d_name, "idProduct", 16) != 0x1020) continue;
        snprintf(path, sizeof path, TG_PATH_USB_NODES "/%03ld/%03ld", sysfs_num(e->d_name, "busnum", 10),
                 sysfs_num(e->d_name, "devnum", 10));
    }
    closedir(dir);
    const char *why = "not on USB";
    uint32_t proto = 0;
    if (path[0] && (R.fd = open(path, O_RDWR | O_CLOEXEC)) < 0) why = strerror(errno);
    if (R.fd >= 0) {
        unsigned iface = IFACE;
        if (endpoints() < 0 || ioctl(R.fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) {
            why = "its interface is taken";
        } else {
            uint8_t drain[1024];
            for (int i = 0; i < 4; i++) {
                if (bulk(R.ep_in, drain, sizeof drain, 50) <= 0) break;
            }
            if (command(CMD_PING, 0, &proto) < 0) why = "the receive hook does not answer";
            else if (proto != IQP_PROTO) why = "the receive hook is another version's";
            else return 0;
        }
        close(R.fd);
        R.fd = -1;
    }
    if (!quiet) fprintf(stderr, "radio: %s\n", why);
    return -1;
}

int radio_hooked(void) {
    R.hasty = 1;
    const int ok = attach(1) == 0;
    R.hasty = 0;
    if (ok) close(R.fd);
    R.fd = -1;
    return ok;
}

static unsigned rem_ms_until(uint64_t end) {
    uint64_t now = now_us();
    if (now >= end) return 0u;
    uint64_t diff = (end - now + 999u) / 1000u;
    return diff > 3000u ? 3000u : (unsigned)diff;
}

#define SCAN_CH    0x71286ab0u
#define SCAN_STOCK 0x00040a00u
#define TUNED      0x71248f7cu
int radio_park(int wait_ms, const volatile int *stop) {
    static const struct { req_t q; uint32_t w[4][2]; } m = { { MAGIC, CMD_WRITE, { 4, 0, 0, 0 } }, {
        { SCAN_CH, 0x00040000u | PARK }, { 0x71286ab8u, PARK << 16 | 1u }, { 0x71286ac4u, 0x00040000u | PARK }, { 0x71286ac8u, 0x00050000u | PARK } } };
    const uint64_t end = now_us() + (uint64_t)wait_ms * 1000u;
    int there = 0;
    while (!there && !(stop && *stop) && now_us() < end) {
        R.hasty = 1;
        const int ok = attach(1) == 0;
        R.hasty = 0;
        if (!ok) { usleep(5000); continue; }
        uint32_t v;
        while (!there && !(stop && *stop)) {
            unsigned rem = rem_ms_until(end);
            if (rem == 0u || read_word_tmo(SCAN_CH, &v, rem) != 0) break;
            rsp_t r;
            if (v == SCAN_STOCK) {
                if ((stop && *stop) || (rem = rem_ms_until(end)) == 0u) break;
                unsigned out_ms = rem < 1000u ? rem : 1000u;
                if (bulk(R.ep_out, (void *)&m, sizeof m, out_ms) != (int)sizeof m) break;
                if ((rem = rem_ms_until(end)) == 0u) break;
                if (bulk(R.ep_in, &r, sizeof r, rem) != (int)sizeof r) break;
            }
            if (v == m.w[0][1]) {
                if ((stop && *stop) || (rem = rem_ms_until(end)) == 0u) break;
                if (read_word_tmo(TUNED, &v, rem) == 0 && !(stop && *stop) && now_us() < end) {
                    there = (v & 0xffffu) == PARK;
                }
            }
            usleep(200);
        }
        close(R.fd);
        R.fd = -1;
    }
    return there ? 0 : -1;
}

int radio_ready(void) {
    R.hasty = 1;
    const int ok = attach(1) == 0;
    R.hasty = 0;
    const int ready = ok && gain_known();
    if (ok) close(R.fd);
    R.fd = -1;
    return ready;
}

static void release(void) {
    if (R.fd >= 0) { close(R.fd); R.fd = -1; }
    free(R.buf); free(R.ring);
    R.buf = NULL; R.ring = NULL;
}

static void cond_init(void) {
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(&R.cv, &a);
    pthread_condattr_destroy(&a);
}

int radio_open(void) {
    static pthread_once_t once = PTHREAD_ONCE_INIT;
    if (pthread_once(&once, cond_init) != 0 || attach(0) < 0) return -1;
    R.buf = malloc((size_t)URBS * RADIO_FRAME_MAX);
    R.urb = RADIO_FRAME;
    R.ring = malloc(RING * sizeof *R.ring);
    R.gain_ok = gain_known();
    if (!R.gain_ok) fprintf(stderr, "radio: unknown firmware, the gain stays automatic\n");
    else R.gain_want = 0;
    R.gain_now = RADIO_GAIN_NONE;
    if (R.buf && R.ring) return 0;
    release();
    return -1;
}

int radio_tune(int mhz) {
    uint32_t st = 1;
    if (mhz < 5470 || mhz > 5969 || ensure_fd() < 0) return -1;
    if (R.gain_ok && R.gain_want != R.gain_now) {
        if (gain_set_idle(R.gain_want) < 0) return -1;
        R.gain_now = R.gain_want;
    }
    for (int i = 0; i < 5; i++) {
        if (command(CMD_TUNE, 2284u + (uint32_t)(mhz - 5470), &st) < 0) return -1;
        if (st == 0) {
            usleep(35000);
            return 0;
        }
    }
    return -1;
}

#define RXDFE_PWR_BASE 0x52041038u
int radio_read_pwr(uint32_t pwr[4]) {
    if (R.running || !pwr || ensure_fd() < 0) return -1;
    for (unsigned c = 0; c < 4u; c++) {
        uint32_t v = 0;
        if (read_word(RXDFE_PWR_BASE + c * 0x1000u, &v) < 0) return -1;
        pwr[c] = v & 0x00ffffffu;
    }
    return 0;
}

/* ---- the stream ---- */
static int submit(struct usbdevfs_urb *u, int ep, void *data, int len) {
    memset(u, 0, sizeof *u);
    u->type = USBDEVFS_URB_TYPE_BULK;
    u->endpoint = (unsigned char)ep;
    u->buffer = data;
    u->buffer_length = len;
    return ioctl(R.fd, USBDEVFS_SUBMITURB, u);
}

static int submit_in(unsigned i) {
    if (submit(&R.in[i], R.ep_in, R.buf + (size_t)i * RADIO_FRAME_MAX, (int)R.urb) < 0) return -1;
    R.queued++;
    return 0;
}

static struct usbdevfs_urb *reap(int ms) {
    for (;;) {
        struct usbdevfs_urb *u = NULL;
        if (ioctl(R.fd, USBDEVFS_REAPURBNDELAY, &u) == 0) {
            if (u == &g_out) R.out_busy = 0; else R.queued--;
            return u;
        }
        if (errno != EAGAIN) return NULL;
        struct pollfd p = { .fd = R.fd, .events = POLLOUT };
        if (poll(&p, 1, ms) <= 0 || (p.revents & ~POLLOUT)) return NULL;
    }
}

/* Returns 0 if every discarded URB was reaped cleanly, -1 if unreaped URBs remain. */
static int queue_stop(void) {
    if (R.fd < 0) return -1;
    for (int i = 0; i < URBS; i++) ioctl(R.fd, USBDEVFS_DISCARDURB, &R.in[i]);
    if (R.out_busy) ioctl(R.fd, USBDEVFS_DISCARDURB, &g_out);
    while ((R.queued > 0 || R.out_busy) && reap(500)) { }
    return (R.queued == 0 && !R.out_busy) ? 0 : -1;
}

static int ask(const req_t *q) {
    if (R.out_busy) return -1;
    R.out_req = *q;
    if (submit(&g_out, R.ep_out, &R.out_req, sizeof R.out_req) < 0) return -1;
    R.out_busy = 1;
    return 0;
}

static int read_exact(void *dst, unsigned n) {
    uint8_t *o = dst;
    while (n) {
        if (R.have && R.off < R.len) {
            unsigned c = R.len - R.off < n ? R.len - R.off : n;
            memcpy(o, R.buf + (size_t)((R.head + URBS - 1) % URBS) * RADIO_FRAME_MAX + R.off, c);
            o += c; n -= c; R.off += c;
            continue;
        }
        if (R.have) { R.have = 0; if (submit_in((R.head + URBS - 1) % URBS) < 0) return -1; }
        struct usbdevfs_urb *u = reap(__atomic_load_n(&R.stop, __ATOMIC_ACQUIRE) ? 200 : 1000);
        if (!u || u->status != 0) return -1;
        if (u == &g_out) continue;
        if (u != &R.in[R.head]) return -1;
        R.len = (unsigned)u->actual_length; R.off = 0; R.have = 1;
        R.head = (R.head + 1) % URBS;
    }
    return 0;
}

static int take_frame(unsigned bytes) {
    static radio_frame_t spare;
    pthread_mutex_lock(&R.mu);
    const int full = R.wr - R.rd >= RING;
    pthread_mutex_unlock(&R.mu);
    radio_frame_t *f = full ? &spare : &R.ring[R.wr % RING];
    if (read_exact(f->u.bytes, bytes) < 0) return -1;
    if (f->u.h.magic != IQP_MAGIC || f->u.h.n + sizeof f->u.h > bytes) return -1;
    if (R.epoch_wait && --R.epoch_wait == 0) { R.epoch++; R.gain_in = R.gain_now; }
    f->led = ((R.first.a[3] & (IQP_F_FAST_GAIN | IQP_F_RF_GAIN)) != 0u) && f->u.h.shift >= IQP_GAIN_LEAST;
    if (f->led) {
        const int db = (int)f->u.h.shift - IQP_GAIN_ZERO;
        if (db != R.gain_in) { R.gain_in = db; R.epoch++; pthread_mutex_lock(&R.mu); R.st.gains++; pthread_mutex_unlock(&R.mu); }
    }
    f->gain_epoch = R.epoch; f->gain = R.gain_in;
    R.pos += f->u.h.lost;
    f->pos = R.pos; f->run = R.run;
    R.pos += f->u.h.n;
    if (full) R.carry += f->u.h.n + f->u.h.lost;
    else { f->u.h.lost += R.carry; R.carry = 0; f->t_us = now_us(); }
    pthread_mutex_lock(&R.mu);
    R.st.frames++;
    if (full) R.st.overruns++;
    else { R.wr++; pthread_cond_signal(&R.cv); }
    pthread_mutex_unlock(&R.mu);
    return 0;
}

static int chunk(const req_t *q, const req_t *next) {
    rsp_t r;
    struct iqp_stats st;
    if (read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_IQ_STREAM_PACKED) return -1;
    const unsigned f = IQP_STATUS_FMT(r.status), n = IQP_STATUS_N(r.status);
    const unsigned bytes = (f == IQP_FMT_IQ8X4 ? n * 8u : f == IQP_FMT_PH8X2 ? n * 2u + IQP_PH8X2_PRELUDE :
                            f == IQP_FMT_IQ8_MRC4 ? n * 2u + IQP_IQ8_MRC4_PRELUDE : n) + (unsigned)sizeof(struct iqp_frame_hdr);
    if ((q->a[3] & IQP_F_CONTINUE) && !IQP_STATUS_RESUMED(r.status)) { R.pos = 0; R.run++; }
    if (bytes > RADIO_FRAME_MAX || (next && ask(next) < 0)) return -1;
    for (uint32_t i = 0; i < (q->a[0] & 0xffffu); i++) if (take_frame(bytes) < 0) return -1;
    if (read_exact(&st, sizeof st) < 0 || st.magic != IQP_STATS_MAGIC) return -1;
    pthread_mutex_lock(&R.mu);
    R.st.ring_lost += st.lost; R.st.paused += st.paused; R.st.pauses += st.pauses;
    R.st.pack_cycles += (uint64_t)st.pack_cycles_hi << 32 | st.pack_cycles_lo; R.st.packed += st.samples; R.st.usb_cycles += (uint64_t)st.usb_cycles_hi << 32 | st.usb_cycles_lo;
    pthread_mutex_unlock(&R.mu);
    R.good_us = now_us();
    return 0;
}

/* ---- gain ---- */
#define SEARCH_WORD  0x7302a690u
#define SEARCH_STOCK 0xe027e146u
#define GAIN_TABLES  5u
static const struct { uint32_t addr, a, b; } GAIN[GAIN_TABLES] = {
    { 0x71277468u, 0x0aec1900u, 0x06121e2du }, { 0x712775a4u, 0x0aec1900u, 0x06121e2du },
    { 0x712776e0u, 0x0aec1900u, 0x06121e2du }, { 0x7127781cu, 0x0aec1900u, 0x06121e28u },
    { 0x71277958u, 0x0aec1900u, 0x06121e2du },
};
#define DC_WORDS 8u
#define DC_STOCK 0x01000100u
#define DC_TRACK 0x00000100u
static const uint32_t DC[DC_WORDS] = { 0x7120ebd4u, 0x7120ebf0u, 0x7120ec0cu, 0x7120ec28u,
                                       0x7120ec44u, 0x7120ec60u, 0x7120ec7cu, 0x7120ec98u };
typedef struct { req_t q; uint32_t w[2 * GAIN_TABLES + DC_WORDS + 1][2]; } gain_msg_t;

static void gain_msg(gain_msg_t *m, int db) {
    const uint32_t g = (uint8_t)(int8_t)db;
    unsigned n = 0;
    for (unsigned i = 0; i < GAIN_TABLES; i++) {
        const int stock = db == RADIO_GAIN_NONE;
        m->w[n][0] = GAIN[i].addr;     m->w[n++][1] = stock ? GAIN[i].a : (GAIN[i].a & 0xffffu) | g << 16 | g << 24;
        m->w[n][0] = GAIN[i].addr + 4; m->w[n++][1] = stock ? GAIN[i].b : (GAIN[i].b & ~0xffu) | g;
    }
    for (unsigned i = 0; i < DC_WORDS; i++) {
        const int stock = db == RADIO_GAIN_NONE;
        m->w[n][0] = DC[i]; m->w[n++][1] = stock ? DC_STOCK : DC_TRACK;
    }
    m->w[n][0] = SEARCH_WORD; m->w[n++][1] = SEARCH_STOCK;
    m->q = (req_t){ MAGIC, CMD_WRITE, { n, 0, 0, 0 } };
}

static int gain_known(void) {
    uint32_t v;
    for (unsigned i = 0; i < GAIN_TABLES; i++) {
        if (read_word(GAIN[i].addr, &v) < 0 || (v & 0xffffu) != (GAIN[i].a & 0xffffu)) return 0;
        if (read_word(GAIN[i].addr + 4, &v) < 0 || (v & ~0xffu) != (GAIN[i].b & ~0xffu)) return 0;
    }
    for (unsigned i = 0; i < DC_WORDS; i++)
        if (read_word(DC[i], &v) < 0 || (v & ~(DC_STOCK | 1u))) return 0;
    return 1;
}

static int gain_set_idle(int db) {
    gain_msg_t m;
    rsp_t r;
    gain_msg(&m, db);
    if (bulk(R.ep_out, &m, sizeof m, 1000) != (int)sizeof m || bulk(R.ep_in, &r, sizeof r, 3000) != (int)sizeof r) return -1;
    return r.magic == MAGIC && r.cmd == CMD_WRITE && r.status == m.q.a[0] ? 0 : -1;
}

static int write_streaming(gain_msg_t *pm) {
    static gain_msg_t m;
    rsp_t r;
    if (R.out_busy) return -1;
    m = *pm;
    if (submit(&g_out, R.ep_out, &m, (int)(sizeof m.q + m.q.a[0] * sizeof m.w[0])) < 0) return -1;
    R.out_busy = 1;
    return read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_WRITE || r.status != m.q.a[0] || r.len ? -1 : 0;
}

#define SEARCH_STATE 0x71248f40u
static int gain_set_gapless(int db) {
    gain_msg_t m;
    gain_msg(&m, db);
    m.w[m.q.a[0] - 1][0] = SEARCH_STATE;
    m.w[m.q.a[0] - 1][1] = 1u;
    return write_streaming(&m);
}

/* Returns 1 if new step written, 2 if already at step, 0 on failure (fallback to gapless). */
static int gain_set_rf_fast(int db) {
    static req_t q;
    rsp_t r;
    if (R.out_busy) return 0;
    q = (req_t){ MAGIC, CMD_SET_RF_GAIN, { (uint32_t)(int32_t)db, 0, 0, 0 } };
    if (submit(&g_out, R.ep_out, &q, (int)sizeof q) < 0) return 0;
    R.out_busy = 1;
    if (read_exact(&r, sizeof r) < 0 || r.magic != MAGIC || r.cmd != CMD_SET_RF_GAIN || r.len) return 0;
    if (r.status == 0u) return 1;
    if (r.status == 2u) return 2;
    return 0;
}

void radio_gain(int db) {
    db = db < RADIO_GAIN_MIN ? RADIO_GAIN_MIN : db > RADIO_GAIN_MAX ? RADIO_GAIN_MAX : db;
    if (R.gain_ok) __atomic_store_n(&R.gain_want, db, __ATOMIC_RELAXED);
}

static struct { uint32_t run, at, len16; } g_fields;
void radio_fields(uint32_t run, uint32_t at, uint32_t len16) {
    pthread_mutex_lock(&R.mu);
    g_fields.run = run; g_fields.at = at; g_fields.len16 = len16;
    pthread_mutex_unlock(&R.mu);
}

static req_t with_fields(req_t q) {
    pthread_mutex_lock(&R.mu);
    const uint32_t at = g_fields.at, len16 = g_fields.run == R.run ? g_fields.len16 : HB_NONE;
    pthread_mutex_unlock(&R.mu);
    q.a[0] = hb_a0(q.a[0], len16); q.a[1] = hb_a1(q.a[1], at);
    return q;
}

static int g_again;
void radio_gain_again(int db) {
    if (!R.gain_ok) return;
    radio_gain(db);
    __atomic_store_n(&g_again, 1, __ATOMIC_RELEASE);
}

/* The reader retires the fd when it stops with USB transfers it could not reap. Without this the radio stays
 * unusable (every tune and start fails on fd < 0) until the app is restarted. The hook is still loaded in the
 * radio, so reattach, and forget the gain and gain-change state, which is unknown now. */
static int ensure_fd(void) {
    if (R.fd >= 0) return 0;
    if (R.running || !R.buf || !R.ring) return -1;
    if (attach(1) < 0) return -1;
    R.gain_now = RADIO_GAIN_NONE;
    R.epoch_wait = 0;
    __atomic_store_n(&g_again, 0, __ATOMIC_RELEASE);
    return 0;
}

static int stream(void) {
    if (R.fd < 0) return -1;
    R.head = R.off = R.len = 0; R.pos = 0; R.run++; R.have = R.queued = R.out_busy = 0;
    for (unsigned i = 0; i < URBS; i++) if (submit_in(i) < 0) return -1;
    req_t q = R.first, more = R.first, last = R.first;
    more.a[3] |= IQP_F_CONTINUE;
    last.a[0] = 1; last.a[3] = (last.a[3] | IQP_F_CONTINUE) & ~IQP_F_KEEP;
    if (ask(&q) < 0) return -1;
    while (!__atomic_load_n(&R.stop, __ATOMIC_ACQUIRE)) {
        const int want = __atomic_load_n(&R.gain_want, __ATOMIC_RELAXED);
        const int again = __atomic_load_n(&g_again, __ATOMIC_ACQUIRE);
        if (want == R.gain_now && !again) {
            const req_t next = with_fields(more);
            if (chunk(&q, &next) < 0) return -1;
            q = next;
            continue;
        }
        if (chunk(&q, NULL) < 0) return -1;
        int rf_rc = (R.first.a[3] & IQP_F_RF_GAIN) ? gain_set_rf_fast(want) : 0;
        if (rf_rc == 2) {
            R.epoch++;
        } else if (rf_rc == 0) {
            if (gain_set_gapless(want) < 0) return -1;
            R.epoch_wait = APPLIED;
        }
        if (ask(&more) < 0) return -1;
        R.gain_now = want;
        if (again) __atomic_store_n(&g_again, 0, __ATOMIC_RELEASE);
        pthread_mutex_lock(&R.mu);
        R.st.gains++;
        pthread_mutex_unlock(&R.mu);
        q = more;
    }
    return chunk(&q, &last) < 0 || chunk(&last, NULL) < 0 ? -1 : 0;
}

static void *reader(void *arg) {
    (void)arg;
    struct sched_param sp = { .sched_priority = 10 };
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    for (int tries = 0;; tries++) {
        const uint32_t before = R.st.frames;
        const int r = stream();
        const int drained = (queue_stop() == 0);
        if (!drained && R.fd >= 0) {
            /* Retire fd so unreaped pre-reset completions cannot leak into a restarted stream. */
            close(R.fd);
            R.fd = -1;
        }
        if (r == 0 && drained) break;
        if (R.st.frames - before > 500) tries = 0;
        const int over = __atomic_load_n(&R.stop, __ATOMIC_ACQUIRE) || tries >= 3;
        pthread_mutex_lock(&R.mu);
        if (over) R.st.failed = 1;
        else R.st.restarts++;
        R.st.silent_ms = (uint32_t)((now_us() - R.good_us) / 1000u);
        pthread_mutex_unlock(&R.mu);
        if (over) break;
        usleep(300000);
        if (R.fd < 0 && attach(1) < 0) {
            pthread_mutex_lock(&R.mu);
            R.st.failed = 1;
            pthread_mutex_unlock(&R.mu);
            break;
        }
        uint8_t junk[16384];
        while (bulk(R.ep_in, junk, sizeof junk, 50) > 0) { }
    }
    pthread_mutex_lock(&R.mu);
    pthread_cond_signal(&R.cv);
    pthread_mutex_unlock(&R.mu);
    return NULL;
}

int radio_start_chunk(int antennas, uint32_t flags, uint32_t chunk_frames) {
    if (ensure_fd() < 0) return -1;
    if (chunk_frames == 0 || chunk_frames > CHUNK) chunk_frames = CHUNK;
    const int cp = (flags & IQP_F_CP_OFFLOAD) && (flags & IQP_F_FOUR) && antennas == RADIO_ALL;
    const int four = !cp && (flags & IQP_F_FOUR) && antennas == RADIO_ALL, raw = four || ((flags & IQP_F_COMBINE) && antennas == RADIO_ALL);
    const unsigned hdr = (unsigned)sizeof(struct iqp_frame_hdr);
    R.urb = four ? RADIO_FRAME_MAX : raw || cp ? RADIO_FRAME_2 : RADIO_FRAME;
    R.first = (req_t){ MAGIC, CMD_IQ_STREAM_PACKED, { chunk_frames, (uint32_t)antennas,
        four ? (RADIO_FRAME_MAX - 1024u - hdr) / 8u : cp ? (RADIO_FRAME_2 - hdr - IQP_IQ8_MRC4_PRELUDE) / 2u :
        raw ? (RADIO_FRAME_2 - hdr - IQP_PH8X2_PRELUDE) / 2u : RADIO_FRAME - hdr, flags | IQP_F_KEEP } };
    __atomic_store_n(&R.stop, 0, __ATOMIC_RELEASE); R.wr = R.rd = 0; R.carry = 0;
    R.epoch_wait = 0;
    __atomic_store_n(&g_again, 0, __ATOMIC_RELEASE);
    R.gain_in = R.gain_now;
    memset(&R.st, 0, sizeof R.st);
    R.good_us = now_us();
    if (pthread_create(&R.th, NULL, reader, NULL) != 0) return -1;
    R.running = 1;
    return 0;
}

int radio_start(int antennas, uint32_t flags) {
    return radio_start_chunk(antennas, flags, CHUNK);
}

radio_frame_t *radio_next(int ms) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    t.tv_nsec += (long)(ms % 1000) * 1000000L; t.tv_sec += ms / 1000;
    if (t.tv_nsec >= 1000000000L) { t.tv_nsec -= 1000000000L; t.tv_sec++; }
    pthread_mutex_lock(&R.mu);
    while (R.wr == R.rd && !R.st.failed)
        if (pthread_cond_timedwait(&R.cv, &R.mu, &t) != 0) break;
    radio_frame_t *f = R.wr == R.rd ? NULL : &R.ring[R.rd % RING];
    pthread_mutex_unlock(&R.mu);
    return f;
}

void radio_done(void) {
    pthread_mutex_lock(&R.mu);
    R.rd++;
    pthread_mutex_unlock(&R.mu);
}

void radio_stats(radio_stats_t *s) { pthread_mutex_lock(&R.mu); *s = R.st; pthread_mutex_unlock(&R.mu); }

void radio_stop(void) {
    if (!R.running) return;
    __atomic_store_n(&R.stop, 1, __ATOMIC_RELEASE);
    pthread_join(R.th, NULL);
    R.running = 0;
}

void radio_close(void) {
    radio_stop();
    if (R.fd < 0) ensure_fd();
    if (R.fd >= 0) {
        if (R.gain_ok && gain_set_idle(RADIO_GAIN_NONE) < 0) fprintf(stderr, "radio: the stock gains were not restored\n");
        if (command(CMD_TUNE, PARK, NULL) < 0) fprintf(stderr, "radio: its search did not leave the channel\n");
    }
    release();
}

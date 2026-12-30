// SPDX-License-Identifier: GPL-2.0-or-later
/* direct.c — see direct.h */

#include "direct.h"

#include "bidcos_mac.h"
#include "frame.h"
#include "hmip_setup.h"
#include "linkstate.h"
#include "port.h"
#include "radio_dualcopro.h"

#include <errno.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/random.h>
#include <time.h>
#include <unistd.h>

#define NO_CLIENT_POLL_MS   50      /* nothing reports an open(), so look */
#define ANSWER_MS           800     /* our own questions to the module */
#define DUTY_CYCLE_MS       10000
#define QUESTION_MS         500     /* no answer for so long: is it still there? */
#define DOUBT_MS            900     /* it gets no more BidCoS telegrams then */
#define SILENT_MS           3000    /* and the caller has to do something */
#define REQUEST_KEEP_MS     20000   /* no answer comes later than that */
#define ADAPTER_QUEUE       8       /* waiting commands of HMIPServer */

/* Sub-systems that have no name in frame.h; both belong to HomeMatic IP. */
#define DST_ROUTER          0x0a
#define DST_BACKBONE        0x0c

#define HMIP_GET_SGTIN      0x04        /* the first thing HMIPServer asks */
#define HMIP_GET_COUNTER    0x0a        /* frame counter */
#define ADAPTER_GET_VERSION 0x02

/* What HMIPServer is told instead of the module's real application. */
#define HMIP_TAG_APP        "HMIP_TRX_App"
#define HMIP_TAG_BL         "HMIP_TRX_Bl"

enum owner { FREE = 0, SELF, BIDCOS, HMIP,
             NOBODY,            /* any more: the answer is thrown away */
             UNSENT };          /* the module does not know of it */

struct request {
    uint8_t  owner;
    uint8_t  dst;
    uint8_t  cnt;               /* HMIP: the counter HMIPServer has used */
    uint8_t  cmd;
    uint64_t at;
    uint64_t nth;               /* since the start of the program */
};

/* Counters a destination has seen, see radio_dualcopro.h: the next command there
 * must have another one, or it is not executed.  -1 = none. */
struct last {
    int16_t  sent;              /* the last one, … */
    int16_t  answered;          /* … and what it was if that was lost or refused */
};

struct answer {                 /* of the module, kept for HMIPServer */
    uint8_t  data[32];
    size_t   len;               /* 0 = not known */
};

struct waiting {                /* command of HMIPServer to the adapter */
    uint8_t  cnt;
    uint8_t  data[32];
    size_t   len;
};

struct direct {
    struct direct_cfg cfg;
    struct port       bidcos, hmip;         /* master_fd = -1: not wanted */
    hmu_decoder_t     from_module, from_rfd, from_hmip;
    struct bidcos_mac *mac;                 /* NULL without --bidcos */

    struct request    req[256];             /* by our counter */
    uint8_t           next;
    struct last       last[256];            /* by destination */

    bool              up;
    bool              has_bidcos, has_hmip; /* the module's application does it */
    enum { ASK_SGTIN, ASK_COUNTER, ASK_VERSION, KNOWN } step;
    int               refused;              /* error answers in this step */
    uint64_t          ask_again;            /* no answer until then: once more */
    struct answer     version, sgtin;
    uint8_t           duty_cycle;           /* units of 0.5 % */
    uint64_t          duty_cycle_at;        /* next reading */

    /* Does the module still answer? */
    uint64_t          asked, heard;         /* .nth of the last command, and of the
                                             * last one it has answered */
    uint64_t          asked_at;             /* .at of the oldest one after that,
                                             * 0 = none */
    int               unheard;              /* questions since then */

    /* The adapter, destination 0x01, gets one command at a time. */
    uint64_t          adapter_until;        /* waiting for its answer, 0 = no */
    struct waiting    waiting[ADAPTER_QUEUE];
    size_t            n_waiting;

    /* HMIPServer */
    uint8_t           hmip_events;          /* counter of the events it gets */
    bool              hmip_bl;              /* it has "started the bootloader" */
    bool              hmip_restart;         /* has to set the module up again */
    struct hmip_setup setup;                /* does it get through with that? */
};

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000) + 1;
}

static void dump(const struct direct *d, const char *what, uint8_t dst, uint8_t cnt,
                 const uint8_t *p, size_t n)
{
    if (d->cfg.verbose <= 1) return;
    fprintf(stderr, "%s: %02x #%02x", what, dst, cnt);
    for (size_t k = 0; k < n && k < 80; ++k) fprintf(stderr, " %02x", p[k]);
    fprintf(stderr, "\n");
}

/* ─── to the module ──────────────────────────────────────────────────── */

/* The module has not answered for so long that the way to it may be blocked. */
static bool in_doubt(const struct direct *d, uint64_t now)
{
    return d->asked_at && now - d->asked_at >= DOUBT_MS;
}

/* Returns the counter used, or -1. */
static int ask(struct direct *d, enum owner owner, uint8_t client_cnt,
               uint8_t dst, const uint8_t *p, size_t n)
{
    if (!d->up) return -1;
    uint64_t now = now_ms();

    /* Not one that may still get an answer meant for somebody else, … */
    struct last *last = &d->last[dst];
    int tries = 0;
    while ((d->req[d->next].owner != FREE && now - d->req[d->next].at < REQUEST_KEEP_MS)
           || d->next == last->sent || d->next == last->answered) {     /* … nor this */
        if (++tries == 256) return -1;
        d->next++;
    }
    uint8_t cnt = d->next++;

    uint8_t frame[HMU_MAX_FRAME_ESC];
    int len = hmu_frame_encode(dst, cnt, p, n, frame, sizeof(frame));
    if (len < 0) return -1;
    d->req[cnt] = (struct request){ .owner = (uint8_t)owner, .dst = dst, .cnt = client_cnt,
                                    .cmd = n ? p[0] : 0, .at = now, .nth = ++d->asked };

    /* Telegrams would pile up on the way and be transmitted all together when it
     * is free again.  bidcos_mac.c copes with a command that is not answered.  Its
     * questions, one byte long, do no harm: at the end of a stall they are asked
     * while answers to older ones are still coming in. */
    if (owner == BIDCOS && n > 1 && in_doubt(d, now)) {
        d->req[cnt].owner = UNSENT;
        return cnt;
    }

    if (!d->asked_at) d->asked_at = now;
    last->sent = cnt;
    if (d->cfg.to_module(d->cfg.ctx, frame, (size_t)len) < 0) {
        d->req[cnt].owner = FREE;
        return -1;
    }
    return cnt;
}

/* One command to the adapter; the caller has made sure that it is free. */
static int ask_adapter(struct direct *d, enum owner owner, uint8_t client_cnt,
                       const uint8_t *p, size_t n)
{
    int cnt = ask(d, owner, client_cnt, HMU_DST_APP, p, n);
    if (cnt >= 0) d->adapter_until = now_ms() + ANSWER_MS;
    return cnt;
}

/* Everything that has to be asked first is known: let the BidCoS half begin. */
static void start_bidcos(struct direct *d)
{
    static const uint8_t unknown[3];
    /* 04 01, then the versions of the application, the bootloader and the
     * operating system */
    const uint8_t *app  = d->version.len >= 8 ? d->version.data + 2 : unknown;
    const uint8_t *boot = d->version.len >= 8 ? d->version.data + 5 : unknown;
    bidcos_mac_module_up(d->mac, now_ms(), boot, app);
}

/* The module may have been running for longer than this program, and then nobody
 * knows which counters it has seen last.  So what matters must not be the first
 * command to a destination.  At the HomeMatic IP part that would be one of
 * HMIPServer's; for the version see own_answer(). */
static bool counter_unknown(const struct direct *d)
{
    return d->has_hmip && d->hmip.master_fd >= 0 && d->last[HMU_DST_HMIP].sent < 0;
}

/* What has to be known about the module before the servers may use it, one
 * question after the other. */
static void ask_step(struct direct *d)
{
    static const uint8_t version = ADAPTER_GET_VERSION, sgtin = HMIP_GET_SGTIN,
                         frame_counter = HMIP_GET_COUNTER;
    if (d->step == ASK_COUNTER && !counter_unknown(d)) d->step = ASK_VERSION;
    d->ask_again = now_ms() + ANSWER_MS;
    switch (d->step) {
    case ASK_SGTIN:
        ask(d, SELF, 0, HMU_DST_COMMON, &sgtin, 1);
        break;
    case ASK_COUNTER:       /* only once, the answer does not matter */
        ask(d, SELF, 0, HMU_DST_HMIP, &frame_counter, 1);
        break;
    case ASK_VERSION:
        ask_adapter(d, SELF, 0, &version, 1);
        break;
    case KNOWN:
        d->duty_cycle_at = now_ms() + DUTY_CYCLE_MS;
        if (d->mac && d->has_bidcos) start_bidcos(d);
        break;
    }
}

/* Returns false if the module has answered with an error. */
static bool keep(struct answer *a, const uint8_t *p, size_t n)
{
    if (n < 3 || n > sizeof(a->data) || p[1] != 0x01) return false;
    memcpy(a->data, p, n);
    a->len = n;
    return true;
}

/* first: nothing else has come from there since the start of the program. */
static void own_answer(struct direct *d, uint8_t cmd, bool first, const uint8_t *p, size_t n)
{
    if (d->step == KNOWN) {
        if (cmd != 0x03 || n < 3 || p[1] != 0x01) return;
        d->duty_cycle = p[2];
        if (d->mac) bidcos_mac_duty_cycle(d->mac, now_ms(), p[2]);
        return;
    }
    if (cmd != (d->step == ASK_VERSION ? ADAPTER_GET_VERSION :
                d->step == ASK_COUNTER ? HMIP_GET_COUNTER : HMIP_GET_SGTIN)) return;
    /* Until the HomeMatic IP part has answered, it would refuse HMIPServer's
     * commands as "busy".  The version may have been the first command. */
    if (d->step == ASK_COUNTER || (first && d->step == ASK_VERSION)) { ask_step(d); return; }
    struct answer *a = d->step == ASK_VERSION ? &d->version : &d->sgtin;
    if (!keep(a, p, n)) {
        if (++d->refused < 3) { ask_step(d); return; }
        fprintf(stderr, "direct: the module does not tell its %s\n",
                d->step == ASK_VERSION ? "version" : "SGTIN");
        a->len = 0;                         /* not that of another module */
        if (d->step == ASK_SGTIN) {
            /* HMIPServer asks only once and waits for the answer for ever. */
            static const uint8_t zeros[14] = { 0x05, 0x01 };
            keep(a, zeros, sizeof(zeros));
        }
    }
    d->refused = 0;
    d->step++;
    ask_step(d);
}

/* ─── to the servers ─────────────────────────────────────────────────── */

static bool to_port(struct direct *d, struct port *port, const char *what,
                    uint8_t dst, uint8_t cnt, const uint8_t *p, size_t n)
{
    uint8_t frame[HMU_MAX_FRAME_ESC];
    int len = hmu_frame_encode(dst, cnt, p, n, frame, sizeof(frame));
    if (len < 0 || !port_send(port, frame, (size_t)len)) return false;
    dump(d, what, dst, cnt, p, n);
    return true;
}

static void hmip_event(struct direct *d, uint8_t dst, const uint8_t *p, size_t n)
{
    if (!d->hmip.client) return;
    to_port(d, &d->hmip, "hmip <", dst, d->hmip_events++, p, n);
}

/* An answer for HMIPServer; cnt is the counter of its command. */
static void hmip_answer(struct direct *d, uint8_t dst, uint8_t cnt, const uint8_t *p, size_t n)
{
    if (to_port(d, &d->hmip, "hmip <", dst, cnt, p, n))
        hmip_setup_answer(&d->setup, now_ms(), dst, cnt, p, n);
}

/* The message with which a module's program starts.  "HMIP_TRX_App" makes
 * HMIPServer set the module up from the beginning. */
static void hmip_started(struct direct *d, const char *tag)
{
    uint8_t p[32] = { 0x00 };
    size_t n = strlen(tag);
    memcpy(p + 1, tag, n);
    hmip_event(d, HMU_DST_COMMON, p, n + 1);
}

/* The parts of the module HMIPServer has to do with. */
static bool for_hmip(uint8_t dst)
{
    return dst == HMU_DST_APP || dst == HMU_DST_HMIP || dst == DST_ROUTER || dst == DST_BACKBONE;
}

/* Two servers share the module, so HMIPServer must not restart it nor send
 * BidCoS telegrams, and it need not ask again what is known. */
static bool hmip_answered_here(struct direct *d, uint8_t dst, uint8_t cnt,
                               const uint8_t *p, size_t n)
{
    uint8_t a[48] = { 0x05, 0x01 };
    size_t len = 2;
    const char *started = NULL;
    uint8_t cmd = n ? p[0] : 0xff;

    if (dst == HMU_DST_APP && cmd == ADAPTER_GET_VERSION && d->version.len) {
        hmip_answer(d, dst, cnt, d->version.data, d->version.len);
        return true;
    }
    if (dst == HMU_DST_APP && cmd == 0x03) {
        const uint8_t dc[] = { 0x04, 0x01, d->duty_cycle };
        hmip_answer(d, dst, cnt, dc, sizeof(dc));
        return true;
    }
    if (for_hmip(dst)) return false;
    if (dst != HMU_DST_COMMON) return true;         /* no answer */

    switch (cmd) {
    case 0x01: {                                    /* who are you? */
        const char *tag = d->hmip_bl ? HMIP_TAG_BL : HMIP_TAG_APP;
        memcpy(a + len, tag, strlen(tag));
        len += strlen(tag);
        break;
    }
    case 0x02:                                      /* start your bootloader */
        d->hmip_bl = true;
        started = HMIP_TAG_BL;
        break;
    case 0x03:                                      /* start your application */
        d->hmip_bl = false;
        started = HMIP_TAG_APP;
        break;
    case HMIP_GET_SGTIN:
        /* While the module is away, it may be another one that comes back.
         * hmip_start_over() answers then. */
        if (d->up && d->step != ASK_SGTIN)
            hmip_answer(d, dst, cnt, d->sgtin.data, d->sgtin.len);
        return true;
    default:
        return true;
    }
    hmip_answer(d, dst, cnt, a, len);
    if (started) {
        hmip_started(d, started);
        if (!d->hmip_bl) hmip_setup_begins(&d->setup, now_ms());
    }
    return true;
}

/* A command that will not be answered.  While HMIPServer sets the module up it
 * waits for the answer for ever; later it gives up by itself. */
static void hmip_lost(struct direct *d)
{
    if (hmip_setup_running(&d->setup)) d->hmip_restart = true;
}

static void on_hmip_frame(void *ctx, uint8_t dst, uint8_t cnt, const uint8_t *p, size_t n)
{
    struct direct *d = ctx;
    dump(d, "hmip >", dst, cnt, p, n);
    hmip_setup_request(&d->setup, now_ms(), dst, cnt, p, n);
    if (hmip_answered_here(d, dst, cnt, p, n)) return;
    /* It has to begin again as soon as the module is known, and does not wait for
     * the answer to this any more.  A telegram would keep the module busy for five
     * seconds, and HMIPServer would not get through. */
    if (d->hmip_restart && !direct_ready(d)) return;
    if (dst != HMU_DST_APP) {
        if (ask(d, HMIP, cnt, dst, p, n) < 0) hmip_lost(d);
        return;
    }
    if (d->up && (d->adapter_until || d->n_waiting)) {
        struct waiting *w = &d->waiting[d->n_waiting];
        if (d->n_waiting == ADAPTER_QUEUE || n > sizeof(w->data)) { hmip_lost(d); return; }
        w->cnt = cnt;
        w->len = n;
        memcpy(w->data, p, n);
        d->n_waiting++;
        return;
    }
    if (ask_adapter(d, HMIP, cnt, p, n) < 0) hmip_lost(d);
}

/* The adapter has answered, or it will not any more. */
static void adapter_free(struct direct *d)
{
    d->adapter_until = 0;
    while (d->n_waiting && !d->adapter_until) {
        struct waiting w = d->waiting[0];
        memmove(d->waiting, d->waiting + 1, --d->n_waiting * sizeof(w));
        if (ask_adapter(d, HMIP, w.cnt, w.data, w.len) < 0) hmip_lost(d);
    }
}

static void on_rfd_frame(void *ctx, uint8_t dst, uint8_t cnt, const uint8_t *p, size_t n)
{
    struct direct *d = ctx;
    /* Keys do not belong into the log. */
    bool key = dst == HMU_DST_APP && n && (p[0] == 0x03 || p[0] == 0x0b || p[0] == 0x0f);
    dump(d, key ? "rfd > (key)" : "rfd >", dst, cnt, p, key ? 1 : n);
    bidcos_mac_rfd_frame(d->mac, now_ms(), dst, cnt, p, n);
}

/* ─── from the module ────────────────────────────────────────────────── */

/* First byte of an answer, by sub-system.  Everything else the module sends on
 * its own account, with a counter of its own. */
static bool is_answer(uint8_t dst, const uint8_t *p, size_t n)
{
    if (!n) return false;
    switch (dst) {
    case HMU_DST_OS:      return p[0] == 0x04;
    case HMU_DST_APP:     return p[0] == 0x04;
    case HMU_DST_HMIP:    return p[0] == 0x06;
    case HMU_DST_LLMAC:   return p[0] == 0x01;
    case DST_ROUTER:      return p[0] == 0x03;
    case DST_BACKBONE:    return p[0] == 0x03;
    case HMU_DST_COMMON:  return p[0] == 0x05;
    default:              return false;
    }
}

/* The module has got all commands up to this one.  What it reports by itself does
 * not show that. */
static void module_heard(struct direct *d, uint64_t nth)
{
    if (nth > d->heard) d->heard = nth;     /* some answers take longer than others */
    d->unheard = 0;
    d->asked_at = 0;
    for (int i = 0; i < 256; ++i) {
        const struct request *r = &d->req[i];
        if (r->owner == FREE || r->owner == UNSENT || r->nth <= d->heard) continue;
        if (!d->asked_at || r->at < d->asked_at) d->asked_at = r->at;
    }
}

static void on_module_frame(void *ctx, uint8_t dst, uint8_t cnt, const uint8_t *p, size_t n)
{
    struct direct *d = ctx;
    struct request *r = &d->req[cnt];

    if (is_answer(dst, p, n)) {
        if (r->owner == FREE || r->owner == UNSENT || r->dst != dst) return;
        struct request q = *r;
        bool taken = n < 2 || p[1] != 0x02;         /* not "busy" */
        bool first = taken && d->last[dst].answered < 0;
        r->owner = FREE;
        if (taken) d->last[dst].answered = cnt;
        module_heard(d, q.nth);
        if (dst == HMU_DST_APP) adapter_free(d);
        switch (q.owner) {
        case SELF:
            own_answer(d, q.cmd, first, p, n);
            break;
        case BIDCOS:
            bidcos_mac_module_answer(d->mac, now_ms(), cnt, p, n);
            break;
        case HMIP:
            hmip_answer(d, dst, q.cnt, p, n);
            break;
        }
        return;
    }
    if (dst == HMU_DST_LLMAC) {
        if (d->mac) bidcos_mac_module_event(d->mac, now_ms(), dst, p, n);
        return;
    }
    /* That a program has started is noticed and handled by the caller, who then
     * calls direct_module_up().  HMIPServer learns it from hmip_started(). */
    if ((dst == HMU_DST_OS || dst == HMU_DST_COMMON) && n && p[0] == 0x00) return;
    if (dst == HMU_DST_OS || dst == HMU_DST_COMMON || for_hmip(dst))
        hmip_event(d, dst, p, n);
}

/* ─── bidcos_mac.c ───────────────────────────────────────────────────── */

static int mac_to_module(void *ctx, uint8_t dst, const uint8_t *p, size_t n)
{
    return ask(ctx, BIDCOS, 0, dst, p, n);
}

static void mac_to_rfd(void *ctx, uint8_t dst, uint8_t cnt, const uint8_t *p, size_t n)
{
    struct direct *d = ctx;
    to_port(d, &d->bidcos, "rfd <", dst, cnt, p, n);
}

static void mac_random(void *ctx, uint8_t *out, size_t n)
{
    (void)ctx;
    /* Up to 256 bytes come at once and without an error, except in the first
     * moments after the system has booted. */
    while (getrandom(out, n, 0) != (ssize_t)n)
        if (errno != EINTR) abort();
}

static void mac_log(void *ctx, int level, const char *fmt, va_list ap)
{
    struct direct *d = ctx;
    if (level > d->cfg.verbose) return;
    fputs("bidcos: ", stderr);
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
}

static const struct bidcos_mac_ops mac_ops = {
    .to_module = mac_to_module,
    .to_rfd    = mac_to_rfd,
    .random    = mac_random,
    .log       = mac_log,
};

/* ─── the two ports ──────────────────────────────────────────────────── */

static void look_for_clients(struct direct *d)
{
    if (port_look_for_client(&d->bidcos)) {
        hmu_decoder_init(&d->from_rfd, on_rfd_frame, d);
        bidcos_mac_rfd_opened(d->mac, now_ms());
    }
    if (port_look_for_client(&d->hmip)) {
        hmu_decoder_init(&d->from_hmip, on_hmip_frame, d);
        d->hmip_restart = d->hmip_bl = false;
        d->hmip_events = 0;
        hmip_setup_reset(&d->setup);
    }
    link_note_ports(d->mac ? d->bidcos.client : -1,
                    d->hmip.master_fd >= 0 ? d->hmip.client : -1);
}

static void serve(struct direct *d, struct port *port, hmu_decoder_t *dec, short revents)
{
    if (revents & POLLOUT) port_flush(port);
    if (!(revents & ~POLLOUT)) return;

    uint8_t buf[2048];
    ssize_t n = read(port->master_fd, buf, sizeof(buf));
    if (n > 0) {
        hmu_decoder_feed(dec, buf, (size_t)n);
        return;
    }
    if (revents & POLLHUP) {
        port_client_left(port);
        if (port == &d->bidcos) {
            bidcos_mac_rfd_closed(d->mac, now_ms());
        } else {
            /* The next one must not get the answers. */
            hmip_setup_reset(&d->setup);
            d->n_waiting = 0;
            for (int i = 0; i < 256; ++i)
                if (d->req[i].owner == HMIP) d->req[i].owner = NOBODY;
        }
    }
}

static struct pollfd port_pollfd(const struct port *p)
{
    return (struct pollfd){ .fd = p->client ? p->master_fd : -1,
                            .events = (short)(POLLIN | (p->queued ? POLLOUT : 0)) };
}

/* ─── interface ──────────────────────────────────────────────────────── */

struct direct *direct_new(const struct direct_cfg *cfg)
{
    struct direct *d = calloc(1, sizeof(*d));
    if (!d) return NULL;
    d->cfg = *cfg;
    d->bidcos = (struct port){ .tag = "bidcos", .link_path = cfg->bidcos_path,
                               .verbose = cfg->verbose, .master_fd = -1 };
    d->hmip   = (struct port){ .tag = "hmip", .link_path = cfg->hmip_path,
                               .verbose = cfg->verbose, .master_fd = -1 };
    hmu_decoder_init(&d->from_module, on_module_frame, d);
    for (int i = 0; i < 256; ++i) d->last[i] = (struct last){ -1, -1 };

    if (cfg->bidcos_path) {
        d->mac = bidcos_mac_new(&mac_ops, d);
        if (!d->mac || port_open(&d->bidcos) < 0) { direct_free(d); return NULL; }
    }
    if (cfg->hmip_path && port_open(&d->hmip) < 0) { direct_free(d); return NULL; }
    return d;
}

void direct_free(struct direct *d)
{
    if (!d) return;
    port_close(&d->bidcos);
    port_close(&d->hmip);
    if (d->mac) bidcos_mac_free(d->mac);
    free(d);
}

void direct_module_down(struct direct *d)
{
    if (!d->up) return;
    d->up = false;
    d->adapter_until = 0;
    d->asked_at = 0;
    d->unheard = 0;
    hmip_lost(d);
    d->n_waiting = 0;
    for (int i = 0; i < 256; ++i) d->req[i].owner = FREE;
    if (d->mac) bidcos_mac_module_down(d->mac, now_ms());
}

void direct_module_late(struct direct *d)
{
    if (!d->up) return;
    for (int i = 0; i < 256; ++i)
        if (d->req[i].owner == SELF || d->req[i].owner == BIDCOS) d->req[i].owner = NOBODY;
    d->asked_at = 0;
    d->unheard = 0;
    d->step = ASK_VERSION;
    d->refused = 0;
    if (d->mac) bidcos_mac_module_down(d->mac, now_ms());
    ask_step(d);
}

static bool does_bidcos(const char *tag)
{
    return strncmp(tag, "DualCoPro", 9) == 0;
}

static bool does_hmip(const char *tag)
{
    return does_bidcos(tag) || strncmp(tag, "HMIP_TRX", 8) == 0;
}

bool direct_can_serve(const struct direct *d, const char *tag)
{
    return (d->bidcos.master_fd >= 0 && does_bidcos(tag))
        || (d->hmip.master_fd   >= 0 && does_hmip(tag));
}

void direct_module_up(struct direct *d, const char *tag, bool restarted)
{
    direct_module_down(d);
    d->up = true;
    /* It has just been asked with those. */
    if (d->next < RADIO_START_COUNTERS) d->next = RADIO_START_COUNTERS;
    if (restarted) d->hmip_restart = true;
    d->has_bidcos = does_bidcos(tag);
    d->has_hmip   = does_hmip(tag);
    hmu_decoder_init(&d->from_module, on_module_frame, d);
    d->step = ASK_SGTIN;                    /* may be another module by now */
    d->refused = 0;
    ask_step(d);
}

bool direct_ready(const struct direct *d)
{
    return d->up && d->step == KNOWN && (!d->mac || !d->has_bidcos || bidcos_mac_ready(d->mac));
}

/* Let the server in, if the module's firmware can serve it at all. */
static void offer(struct port *p, bool can, const char *protocol)
{
    if (p->master_fd < 0) return;
    if (!can) {
        fprintf(stderr, "%s: this module's firmware does not do %s\n", p->tag, protocol);
        return;
    }
    if (p->published) return;
    port_publish(p);
    fprintf(stderr, "%s: PTY %s <- %s\n", p->tag, p->link_path, p->slave_name);
}

/* Make HMIPServer set the module up (again).  Until it has got the SGTIN it waits
 * for that and does not take notice of anything else. */
static void hmip_start_over(struct direct *d)
{
    const struct hmip_command *q = hmip_setup_question(&d->setup);
    d->hmip_restart = d->hmip_bl = false;
    if (q && q->cmd == HMIP_GET_SGTIN)
        hmip_answer(d, HMU_DST_COMMON, q->cnt, d->sgtin.data, d->sgtin.len);
    else
        hmip_started(d, HMIP_TAG_APP);
}

void direct_begin(struct direct *d)
{
    offer(&d->bidcos, d->has_bidcos, "BidCoS");
    offer(&d->hmip, d->has_hmip, "HomeMatic IP");
    if (d->hmip.client && (d->hmip_restart || hmip_setup_question(&d->setup))) {
        fprintf(stderr, "hmip: HMIPServer has to set the module up%s\n", d->hmip_restart ? " again" : "");
        hmip_setup_begins(&d->setup, now_ms());
        hmip_start_over(d);
    }
    d->hmip_restart = false;
}

void direct_from_module(struct direct *d, const uint8_t *buf, size_t n)
{
    hmu_decoder_feed(&d->from_module, buf, n);
}

/* When own_business() is due. */
static uint64_t own_due(const struct direct *d)
{
    if (!d->up) return UINT64_MAX;
    if (d->step != KNOWN) return d->ask_again;
    uint64_t due = d->adapter_until ? d->adapter_until : d->duty_cycle_at;
    if (d->asked_at && !d->adapter_until && d->asked_at + QUESTION_MS < due)
        due = d->asked_at + QUESTION_MS;
    if (d->asked_at && d->unheard >= 2 && d->asked_at + SILENT_MS < due)
        due = d->asked_at + SILENT_MS;
    return due;
}

bool direct_silent(const struct direct *d)
{
    /* Not by the clock alone: this process may have been stopped for a while. */
    return d->up && d->step == KNOWN && d->asked_at && d->unheard >= 2
        && now_ms() - d->asked_at >= SILENT_MS;
}

static void own_business(struct direct *d, uint64_t now)
{
    static const uint8_t version = ADAPTER_GET_VERSION, duty_cycle = 0x03;
    if (d->step != KNOWN) {
        ask_step(d);
        return;
    }
    if (d->adapter_until && now >= d->adapter_until) {      /* no answer in time */
        if (d->asked_at) d->unheard++;
        adapter_free(d);
    }
    if (d->adapter_until || direct_silent(d) || now < own_due(d)) return;

    /* A command without an answer: is the module still there?  Its version it has
     * told before, or it would not have got this far. */
    bool ask_version = d->asked_at && now - d->asked_at >= QUESTION_MS;
    if (!ask_version) d->duty_cycle_at = now + DUTY_CYCLE_MS;
    if (ask_adapter(d, SELF, 0, ask_version ? &version : &duty_cycle, 1) < 0)
        d->adapter_until = now + ANSWER_MS;
}

int direct_poll(struct direct *d, int module_fd, int timeout_ms)
{
    look_for_clients(d);

    uint64_t now = now_ms(), due = now + (uint64_t)(timeout_ms > 0 ? timeout_ms : 0);
    uint64_t mac = d->mac ? bidcos_mac_deadline(d->mac) : UINT64_MAX;
    if (mac < due) due = mac;
    if (own_due(d) < due) due = own_due(d);
    if (direct_ready(d) && hmip_setup_due(&d->setup) < due) due = hmip_setup_due(&d->setup);
    int wait = due > now ? (int)(due - now) : 0;
    if (((d->bidcos.published && !d->bidcos.client) || (d->hmip.published && !d->hmip.client))
        && wait > NO_CLIENT_POLL_MS)
        wait = NO_CLIENT_POLL_MS;

    struct pollfd pfd[3] = {
        { .fd = module_fd, .events = POLLIN },
        port_pollfd(&d->bidcos),
        port_pollfd(&d->hmip),
    };
    int r = poll(pfd, 3, wait);
    if (r < 0) {
        if (errno == EINTR) return 0;
        fprintf(stderr, "direct: poll: %s\n", strerror(errno));
        return -1;
    }
    /* The module first: an answer to a BidCoS device has to be ready within
     * 0.1 s, everything else can wait. */
    if (pfd[0].revents) return pfd[0].revents;

    if (pfd[1].revents) serve(d, &d->bidcos, &d->from_rfd, pfd[1].revents);
    if (pfd[2].revents) serve(d, &d->hmip, &d->from_hmip, pfd[2].revents);

    now = now_ms();
    if (d->mac && bidcos_mac_deadline(d->mac) <= now) bidcos_mac_tick(d->mac, now);
    if (now >= own_due(d)) own_business(d, now);
    if (direct_ready(d) && hmip_setup_stopped(&d->setup, now)) {
        fprintf(stderr, "hmip: HMIPServer has not finished setting the module up — once more\n");
        hmip_start_over(d);
    }
    return 0;
}

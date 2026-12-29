// SPDX-License-Identifier: GPL-2.0-or-later
/* transport_eth.c — UDP-Transport für HB-RF-ETH-Boxen
 *
 * Spec-Quelle: piVCCU `hb_rf_eth.c` (GPLv2-or-later, Alexander Reinert).
 * Wire-protocol details siehe `transport_eth.h`.
 *
 * Lizenz: GPL-2.0-or-later
 */

#include "transport_eth.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#define ETH_BUF_SIZE  2048
#define HB_RF_ETH_PROTOCOL_VERSION 2

/* Session numbers ("endpoint identifier"), as handled by the HB-RF-ETH
 * firmware (rawuartudplistener.cpp): the box starts with 1 after power-on,
 * a connect with 0 opens a new session (number + 2), a connect with the
 * current number resumes it, and a connect with any other number is dropped
 * without an answer.  A session number we were given is therefore never 1. */
#define ETH_EID_NEW         0
#define ETH_EID_POWER_ON    1

#define ETH_HANDSHAKE_MS    500
#define ETH_SILENCE_MS      5000

struct eth_state {
    struct transport *t;          /* owner, for the link callback */
    char           host[128];
    int            port;
    int            udp_fd;
    int            caller_fd;     /* socketpair[0], handed via t->fd */
    int            helper_fd;     /* socketpair[1], used by thread */
    pthread_t      thread;
    int            thread_started;
    atomic_int     stop_flag;
    pthread_mutex_t udp_lock;     /* serializes write to udp_fd from
                                   * helper-thread + main (reset_pulse) */
    uint8_t        ourEID;
    uint8_t        boxEID;
    int            connected;
    int            skip_reset;    /* 1 = transport_eth_new_noreset variant */
};

/* Forward decl — definition further below; needed because eth_thread_fn
 * (defined before the reconnect helper) drives the reconnect loop. */
static int eth_reconnect(struct eth_state *st);

static void eth_report(struct eth_state *st, enum transport_link ev)
{
    if (st->t && st->t->on_link) st->t->on_link(st->t->on_link_arg, ev);
}

/* Monotonic clock helper — for rx-watchdog + host-side keep-alive timing.
 * CLOCK_MONOTONIC ignores wall-clock changes (NTP step etc.) which is
 * what we want for liveness timers. */
static uint64_t monotonic_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + (uint64_t)(ts.tv_nsec / 1000000);
}

/* Same CRC as piVCCU hb_rf_eth_calc_crc + bmcond hmu_crc16. */
static uint16_t eth_crc16(const uint8_t *buf, size_t len)
{
    uint16_t crc = 0xd77f;
    while (len--) {
        crc ^= (uint16_t)(*buf++) << 8;
        for (int i = 0; i < 8; ++i) {
            if (crc & 0x8000) { crc <<= 1; crc ^= 0x8005; }
            else              { crc <<= 1; }
        }
    }
    return crc;
}

/* Encode + send UDP packet.  payload (cmd + seq + data) is N bytes;
 * we append 2 bytes CRC and send total = N+2 bytes.  Caller must hold
 * udp_lock if multi-threaded. */
static int eth_send_packet(struct eth_state *st,
                           uint8_t cmd, uint8_t seq,
                           const uint8_t *data, size_t data_len)
{
    if (data_len + 4 > ETH_BUF_SIZE) { errno = E2BIG; return -1; }
    uint8_t pkt[ETH_BUF_SIZE];
    pkt[0] = cmd;
    pkt[1] = seq;
    if (data_len) memcpy(pkt + 2, data, data_len);
    uint16_t crc = eth_crc16(pkt, 2 + data_len);
    pkt[2 + data_len + 0] = (uint8_t)(crc >> 8);
    pkt[2 + data_len + 1] = (uint8_t)(crc & 0xff);
    ssize_t n = send(st->udp_fd, pkt, 4 + data_len, 0);
    return (n == (ssize_t)(4 + data_len)) ? 0 : -1;
}

static int eth_recv_packet_blocking(struct eth_state *st,
                                    uint8_t *out, size_t cap,
                                    int timeout_ms)
{
    struct pollfd p = { .fd = st->udp_fd, .events = POLLIN };
    int r = poll(&p, 1, timeout_ms);
    if (r <= 0) return -1;
    ssize_t n = recv(st->udp_fd, out, cap, 0);
    if (n < 4) return -1;
    /* Verify CRC */
    uint16_t got = ((uint16_t)out[n-2] << 8) | out[n-1];
    uint16_t want = eth_crc16(out, n - 2);
    if (got != want) {
        fprintf(stderr, "transport_eth: rx packet CRC mismatch (got 0x%04x want 0x%04x)\n",
                got, want);
        return -1;
    }
    return (int)n;
}

/* Helper thread: poll UDP + caller-pipe; relay cmd=7 bytes both ways.
 *
 * Liveness model (mirrors piVCCU hb_rf_eth.c kernel-driver):
 *   - We send cmd=2 host→box every 1 s (keeps NAT state-table warm,
 *     tells box we are alive).
 *   - We track last_rx_ms — any valid box→host packet (cmd=2 or cmd=7)
 *     resets it.
 *   - 5 s of rx-silence ⇒ declare connection dead ⇒ eth_reconnect()
 *     with 500 ms→5 s exponential backoff.  Resuming the session
 *     re-issues cmd=5 (UART tunnel) but NOT cmd=4 (would reset
 *     the radio module and trash runtime state).
 *   - Caller bytes that arrive during a reconnect window are dropped, as
 *     hb_rf_eth.c does ("Error sending packet, not connected").  Queueing
 *     them would switch a light on minutes after somebody asked for it.
 *     Upper-layer protocols (AskSin/HmIP) handle losses via their own
 *     ACK/retry mechanisms. */
static void *eth_thread_fn(void *arg)
{
    struct eth_state *st = arg;
    uint8_t pkt[ETH_BUF_SIZE];
    uint8_t buf[1024];
    uint8_t tx_seq = 0;
    uint64_t last_rx_ms = monotonic_ms();
    uint64_t last_keepalive_tx_ms = 0;
    bool module_heard = false;          /* in this session */
    while (!st->stop_flag) {
        uint64_t now = monotonic_ms();

        if (now - last_keepalive_tx_ms >= 1000) {
            pthread_mutex_lock(&st->udp_lock);
            eth_send_packet(st, 2, 0, NULL, 0);
            /* The box does not confirm cmd=5.  If that got lost, everything
             * looks fine, but nothing from the module arrives.  The box only
             * sets a flag, so it may get cmd=5 any number of times. */
            if (!module_heard) eth_send_packet(st, 5, 0, NULL, 0);
            pthread_mutex_unlock(&st->udp_lock);
            last_keepalive_tx_ms = now;
        }

        if (now - last_rx_ms > ETH_SILENCE_MS) {
            fprintf(stderr,
                "transport_eth: no UDP rx for %llu ms → reconnecting\n",
                (unsigned long long)(now - last_rx_ms));
            eth_report(st, TRANSPORT_LINK_LOST);
            if (eth_reconnect(st) < 0) break;   /* stop_flag set during retry */
            last_rx_ms = monotonic_ms();
            last_keepalive_tx_ms = last_rx_ms;
            module_heard = false;
            continue;
        }

        struct pollfd fds[2] = {
            { .fd = st->udp_fd,    .events = POLLIN },
            { .fd = st->helper_fd, .events = POLLIN },
        };
        int r = poll(fds, 2, 500);
        if (r < 0) { if (errno == EINTR) continue; break; }
        if (st->stop_flag) break;
        if (r == 0) continue;
        if (fds[0].revents & POLLIN) {
            ssize_t n = recv(st->udp_fd, pkt, sizeof(pkt), 0);
            if (n >= 4) {
                uint16_t got = ((uint16_t)pkt[n-2] << 8) | pkt[n-1];
                uint16_t want = eth_crc16(pkt, n - 2);
                if (got == want) {
                    /* Any well-formed packet (cmd=2 keep-alive or cmd=7
                     * UART data) is liveness evidence — piVCCU does the
                     * same in recv_threadproc. */
                    last_rx_ms = monotonic_ms();
                    uint8_t cmd = pkt[0];
                    if (cmd == 7 && n > 4) {
                        /* UART-bytes from box → forward to caller */
                        module_heard = true;
                        ssize_t off = 0;
                        size_t inner = (size_t)n - 4;  /* skip cmd, seq, crc */
                        while ((size_t)off < inner) {
                            ssize_t w = write(st->helper_fd, pkt + 2 + off,
                                              inner - off);
                            if (w <= 0) { if (errno == EINTR) continue; break; }
                            off += w;
                        }
                    }
                    /* cmd 2 = keep-alive, already counted as liveness */
                }
            }
        }
        if (fds[1].revents & POLLIN) {
            ssize_t n = read(st->helper_fd, buf, sizeof(buf));
            if (n > 0) {
                pthread_mutex_lock(&st->udp_lock);
                eth_send_packet(st, 7, tx_seq++, buf, (size_t)n);
                pthread_mutex_unlock(&st->udp_lock);
            } else if (n == 0 || (n < 0 && errno != EINTR && errno != EAGAIN)) {
                /* peer closed or error → exit thread */
                break;
            }
        }
    }
    return NULL;
}

/* Public reset-pulse — synchron, sendet UDP cmd=4 + 100ms settle. */
static int eth_reset_pulse(struct eth_state *st)
{
    pthread_mutex_lock(&st->udp_lock);
    int rc = eth_send_packet(st, 4, 0, NULL, 0);
    pthread_mutex_unlock(&st->udp_lock);
    fprintf(stderr, "transport_eth: reset_pulse → cmd=4 (rc=%d)\n", rc);
    if (rc == 0) usleep(100 * 1000);  /* settle */
    return rc;
}

/* Connect handshake with the box, asking for session `eid`: ETH_EID_NEW for a
 * new one, or a number to resume.  On success st->boxEID holds the session the
 * box confirmed.  Returns 0 ok, -1 no (usable) answer. */
static int eth_handshake(struct eth_state *st, uint8_t eid)
{
    uint8_t hello[2] = { HB_RF_ETH_PROTOCOL_VERSION, eid };
    pthread_mutex_lock(&st->udp_lock);
    int sent = eth_send_packet(st, 0, 0, hello, sizeof(hello));  /* box echoes them */
    pthread_mutex_unlock(&st->udp_lock);
    if (sent != 0) return -1;

    /* 500 ms — piVCCU uses 50 ms inside a kernel-driver (LAN-only target);
     * we cover WLAN where Phase-0 measured p99.9=267 ms ICMP-RTT, so an
     * occasional stall can exceed 200 ms without indicating real failure. */
    uint64_t deadline = monotonic_ms() + ETH_HANDSHAKE_MS;
    for (;;) {
        uint64_t now = monotonic_ms();
        uint8_t reply[ETH_BUF_SIZE];
        int n = now < deadline
              ? eth_recv_packet_blocking(st, reply, sizeof(reply), (int)(deadline - now))
              : -1;
        if (n < 0 && monotonic_ms() >= deadline) return -1;
        if (n < 0) {
            /* CRC error, or ECONNREFUSED because nobody listens there (yet) */
            usleep(20 * 1000);
            continue;
        }
        /* Keep-alives and UART data of a session that is still running. */
        if (reply[0] != 0) continue;
        /* Reply layout: [0][?][PROTOVER=2][ourEID][boxEID][crc_hi][crc_lo] */
        if (n < 7 || reply[2] != HB_RF_ETH_PROTOCOL_VERSION) {
            fprintf(stderr, "transport_eth: handshake — unexpected reply (n=%d [2]=0x%02x)\n",
                    n, reply[2]);
            return -1;
        }
        st->boxEID = reply[4];
        fprintf(stderr, "transport_eth: handshake OK protover=%u ourEID=%u boxEID=%u\n",
                reply[2], reply[3], reply[4]);
        return 0;
    }
}

/* Open a fresh UDP socket connected to st->host:st->port, store into
 * st->udp_fd.  Caller must have st->udp_fd == -1.  Used by both initial
 * open and reconnect. */
static int eth_connect_socket(struct eth_state *st)
{
    char host[128]; snprintf(host, sizeof(host), "%s", st->host);
    char port[16];  snprintf(port, sizeof(port),  "%d", st->port);
    struct addrinfo hints = { .ai_family = AF_INET, .ai_socktype = SOCK_DGRAM };
    struct addrinfo *res = NULL;
    int gai = getaddrinfo(host, port, &hints, &res);
    if (gai) {
        fprintf(stderr, "transport_eth: getaddrinfo(%s:%s) failed: %s\n",
                host, port, gai_strerror(gai));
        errno = EHOSTUNREACH; return -1;
    }
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) { freeaddrinfo(res); return -1; }
    if (connect(fd, res->ai_addr, res->ai_addrlen) < 0) {
        int saved = errno; close(fd); freeaddrinfo(res); errno = saved; return -1;
    }
    freeaddrinfo(res);
    st->udp_fd = fd;
    return 0;
}

/* Throw away what the caller wrote while there was no connection. */
static void eth_drop_caller_bytes(struct eth_state *st)
{
    uint8_t buf[1024];
    size_t total = 0;
    ssize_t n;
    while ((n = recv(st->helper_fd, buf, sizeof(buf), MSG_DONTWAIT)) > 0)
        total += (size_t)n;
    if (total)
        fprintf(stderr, "transport_eth: dropped %zu bytes written during the outage\n", total);
}

/* Is the box back?  Returns 0 = our session was resumed, 1 = the box has been
 * restarted and we opened a new session, -1 = no answer.
 *
 * Normally the box still knows our session.  After a restart it does not, and
 * it drops the resume request silently — asking with the old number only (as
 * hb_rf_eth.c does) would never succeed again.  So ask for the power-on number
 * as well: only a box that was restarted and that nobody has connected to
 * since accepts it.  ETH_EID_NEW would always work, but it would end a session
 * that has been opened in the meantime.
 *
 * *restarted is set when the box has accepted the power-on number.  From then
 * on it is asked for a new session only.  It counts on with each of these
 * requests, so if just the answer is lost, it knows neither of the two numbers
 * any more. */
static int eth_try_reconnect(struct eth_state *st, uint8_t session, bool *restarted)
{
    if (eth_connect_socket(st) < 0) return -1;
    if (!*restarted) {
        if (eth_handshake(st, session) == 0) return 0;
        if (eth_handshake(st, ETH_EID_POWER_ON) < 0) return -1;
        if (st->boxEID == session) return 0;  /* late answer to the first request */
        fprintf(stderr, "transport_eth: box has been restarted — opening a new session\n");
        *restarted = true;
    }
    return eth_handshake(st, ETH_EID_NEW) == 0 ? 1 : -1;
}

/* Rx-watchdog tripped — close the old UDP socket and try to re-establish
 * the session.  Loops with 500 ms → 5 s exponential backoff until either
 * success or stop_flag goes high.  On success re-issues cmd=5 to re-arm
 * the UART tunnel (box almost certainly tore down its session-state
 * during the silence).
 *
 * A resumed session deliberately does NOT issue cmd=4 reset — that would
 * re-enter the bootloader and destroy the radio module's runtime state, which
 * is the opposite of what a transparent reconnect should do.  After a restart
 * of the box there is no such state left: the box resets the module at the end
 * of its own start-up, and the module's boot message went out before we were
 * connected.  Resetting it once more, as eth_open() does, makes the module
 * announce itself again so that the host can set it up. */
static int eth_reconnect(struct eth_state *st)
{
    uint8_t session = st->boxEID;
    bool restarted = false;
    if (st->udp_fd >= 0) { close(st->udp_fd); st->udp_fd = -1; }
    int delay_ms = 500;
    for (unsigned attempt = 1; !st->stop_flag; ++attempt) {
        bool before = restarted;
        if (eth_try_reconnect(st, session, &restarted) >= 0) {
            pthread_mutex_lock(&st->udp_lock);
            eth_send_packet(st, 5, 0, NULL, 0);
            pthread_mutex_unlock(&st->udp_lock);
            if (restarted && !st->skip_reset) eth_reset_pulse(st);
            fprintf(stderr,
                "transport_eth: reconnect OK (boxEID=%u, %s)\n", st->boxEID,
                restarted ? "box was restarted" : "session resumed");
            eth_drop_caller_bytes(st);
            eth_report(st, restarted ? TRANSPORT_LINK_RESTARTED
                                     : TRANSPORT_LINK_RESUMED);
            return 0;
        }
        if (st->udp_fd >= 0) { close(st->udp_fd); st->udp_fd = -1; }
        /* 1st, 2nd, 4th, 8th … attempt: an outage may last for days */
        if ((attempt & (attempt - 1)) == 0)
            fprintf(stderr, "transport_eth: no answer from %s:%d (attempt %u)\n",
                    st->host, st->port, attempt);
        if (restarted && !before) delay_ms = 500;       /* it is there again */
        for (int slept = 0; slept < delay_ms && !st->stop_flag; slept += 100)
            usleep(100 * 1000);
        if (delay_ms < 5000) delay_ms *= 2;
        if (delay_ms > 5000) delay_ms = 5000;
    }
    return -1;
}

/* ───── transport_ops ─────────────────────────────────────────────── */

static int eth_open(struct transport *t)
{
    struct eth_state *st = t->priv;
    if (st->udp_fd >= 0) {
        /* Already open — caller should close first.  No-op: signal success. */
        return 0;
    }

    /* socketpair for caller fd ↔ helper-thread */
    int sp[2];
    if (socketpair(AF_UNIX, SOCK_STREAM, 0, sp) < 0) return -1;
    st->caller_fd = sp[0];
    st->helper_fd = sp[1];

    if (eth_connect_socket(st) < 0) {
        close(sp[0]); close(sp[1]);
        st->caller_fd = -1; st->helper_fd = -1;
        return -1;
    }

    if (eth_handshake(st, ETH_EID_NEW) < 0) {
        fprintf(stderr, "transport_eth: no answer from %s:%d\n", st->host, st->port);
        close(st->udp_fd); st->udp_fd = -1;
        close(sp[0]); close(sp[1]);
        st->caller_fd = -1; st->helper_fd = -1;
        errno = ETIMEDOUT;
        return -1;
    }

    pthread_mutex_lock(&st->udp_lock);
    eth_send_packet(st, 5, 0, NULL, 0);   /* start UART tunnel */
    pthread_mutex_unlock(&st->udp_lock);

    /* Reset-pulse so the module comes up in BL — analog zu transport_usb.
     * Skip wenn Caller (z.B. transport_rfnethm) den Reset extern macht.
     * Only for a new session; resuming one never resets (would brick runtime). */
    if (!st->skip_reset) {
        eth_reset_pulse(st);
    } else {
        fprintf(stderr, "transport_eth: skip_reset=1 (caller manages reset)\n");
    }

    /* Spawn helper thread */
    st->stop_flag = 0;
    if (pthread_create(&st->thread, NULL, eth_thread_fn, st) != 0) {
        close(st->udp_fd); close(sp[0]); close(sp[1]);
        st->udp_fd = -1; st->caller_fd = -1; st->helper_fd = -1;
        return -1;
    }
    st->thread_started = 1;

    t->fd = sp[0];
    fprintf(stderr, "transport_eth: opened %s:%d (fd=%d)\n", st->host, st->port, t->fd);
    return 0;
}

static void eth_close(struct transport *t)
{
    struct eth_state *st = t->priv;
    if (st->thread_started) {
        st->stop_flag = 1;
        /* Wakes the poll() in the helper thread.  shutdown, not close: the
         * thread still uses the descriptor until it has been joined. */
        if (st->helper_fd >= 0) shutdown(st->helper_fd, SHUT_RDWR);
        pthread_join(st->thread, NULL);
        st->thread_started = 0;
    }
    /* Clean disconnect — piVCCU sends cmd=1 in hb_rf_eth_disconnect.
     * Without it the box waits for its own 5s keep-alive watchdog to
     * declare us dead (visible as hb.ka_timeouts++ in RFNETHM stats).
     * Best-effort: ignore send errors; we're closing anyway. */
    if (st->udp_fd >= 0) {
        eth_send_packet(st, 1, 0, NULL, 0);
    }
    if (st->caller_fd >= 0) { close(st->caller_fd); st->caller_fd = -1; }
    if (st->helper_fd >= 0) { close(st->helper_fd); st->helper_fd = -1; }
    if (st->udp_fd >= 0)    { close(st->udp_fd);    st->udp_fd    = -1; }
    t->fd = -1;
}

static void eth_free(struct transport *t)
{
    if (!t) return;
    eth_close(t);
    if (t->priv) {
        struct eth_state *st = t->priv;
        pthread_mutex_destroy(&st->udp_lock);
        free(st);
    }
    free(t);
}

static const struct transport_ops eth_ops = {
    .open  = eth_open,
    .close = eth_close,
    .free  = eth_free,
};

static struct transport *transport_eth_new_internal(const char *host_port,
                                                     int skip_reset);

struct transport *transport_eth_new(const char *host_port)
{
    return transport_eth_new_internal(host_port, 0);
}

struct transport *transport_eth_new_noreset(const char *host_port)
{
    return transport_eth_new_internal(host_port, 1);
}

static struct transport *transport_eth_new_internal(const char *host_port,
                                                     int skip_reset)
{
    if (!host_port || !*host_port) { errno = EINVAL; return NULL; }
    struct transport *t = calloc(1, sizeof(*t));
    struct eth_state *st = calloc(1, sizeof(*st));
    if (!t || !st) { free(t); free(st); errno = ENOMEM; return NULL; }
    t->ops = &eth_ops;
    t->fd = -1;
    t->priv = st;
    st->t = t;
    snprintf(t->label, sizeof(t->label), "eth");
    snprintf(t->target, sizeof(t->target), "%s", host_port);

    /* Parse host:port (default port 3008 if not present). */
    const char *colon = strchr(host_port, ':');
    if (colon) {
        size_t hlen = (size_t)(colon - host_port);
        if (hlen >= sizeof(st->host)) hlen = sizeof(st->host) - 1;
        memcpy(st->host, host_port, hlen);
        st->host[hlen] = 0;
        st->port = atoi(colon + 1);
        if (st->port <= 0 || st->port > 65535) st->port = TRANSPORT_ETH_DEFAULT_PORT;
    } else {
        snprintf(st->host, sizeof(st->host), "%s", host_port);
        st->port = TRANSPORT_ETH_DEFAULT_PORT;
    }
    pthread_mutex_init(&st->udp_lock, NULL);
    st->udp_fd = -1;
    st->caller_fd = -1;
    st->helper_fd = -1;
    st->skip_reset = skip_reset;
    return t;
}

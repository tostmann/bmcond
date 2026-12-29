// SPDX-License-Identifier: GPL-2.0-or-later
/* TCP-Transport — implementiert struct transport_ops via getaddrinfo+connect. */

#include "transport_tcp.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <linux/tcp.h>              /* that of the C library knows less */
#include <netdb.h>

/* A host that does not answer at all would otherwise block connect() for
 * about two minutes. */
#define TCP_CONNECT_MS      5000
/* From the old port it works soon or not at all: the other side answers at once,
 * and the kernel repeats the SYN after 1 and 3 seconds. */
#define TCP_SAME_PORT_MS    3500
/* A connection that has lasted so long was not refused. */
#define TCP_STABLE_MS       5000

/* A peer that vanished without closing the connection (power cut, cable) goes
 * unnoticed until something is sent, which in quiet times can take hours.
 * Probe after 10 s of silence, give up after three probes. */
#define TCP_KEEP_IDLE_S     10
#define TCP_KEEP_INTVL_S    5
#define TCP_KEEP_CNT        3

#define STATE_CLOSE         7       /* TCP_CLOSE in the C library's <netinet/tcp.h> */

/* A connection as the other side knows it. */
struct tcp_conn {
    struct sockaddr_storage peer;
    socklen_t peer_len;             /* 0 = none */
    in_port_t port;                 /* ours, in network byte order */
};

struct tcp_priv {
    char *host;
    char *port;
    struct tcp_conn now;            /* the last one we have opened, … */
    uint64_t        since;          /* … and when */
    struct tcp_conn lost;           /* the other side may still believe in it */
};

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000);
}

/* connect() with a time limit.  Leaves fd non-blocking. */
static int connect_timed(int fd, const struct sockaddr *sa, socklen_t len, int timeout_ms)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) return -1;
    if (connect(fd, sa, len) == 0) return 0;
    if (errno != EINPROGRESS) return -1;

    struct pollfd p = { .fd = fd, .events = POLLOUT };
    int r = poll(&p, 1, timeout_ms);
    if (r <= 0) {
        if (r == 0) errno = ETIMEDOUT;
        return -1;
    }
    int err = 0;
    socklen_t elen = sizeof(err);
    if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &elen) < 0) return -1;
    if (err) { errno = err; return -1; }
    return 0;
}

static void set_opt(int fd, int level, int opt, int val)
{
    setsockopt(fd, level, opt, &val, sizeof(val));
}

static in_port_t local_port(int fd)
{
    struct sockaddr_storage a = {0};
    socklen_t len = sizeof(a);
    if (getsockname(fd, (struct sockaddr *)&a, &len) < 0) return 0;
    return a.ss_family == AF_INET6 ? ((struct sockaddr_in6 *)&a)->sin6_port
                                   : ((struct sockaddr_in *)&a)->sin_port;
}

/* If that port is not free any more, connect() takes another one. */
static void take_port(int fd, int family, in_port_t port)
{
    struct sockaddr_in  a4 = { .sin_family  = AF_INET,  .sin_port  = port };
    struct sockaddr_in6 a6 = { .sin6_family = AF_INET6, .sin6_port = port };
    set_opt(fd, SOL_SOCKET, SO_REUSEADDR, 1);
    if (family == AF_INET6) bind(fd, (struct sockaddr *)&a6, sizeof(a6));
    else                    bind(fd, (struct sockaddr *)&a4, sizeof(a4));
}

/* port 0: any */
static int connect_from(in_port_t port, const struct addrinfo *a, int timeout_ms)
{
    int fd = socket(a->ai_family, a->ai_socktype | SOCK_CLOEXEC, a->ai_protocol);
    if (fd < 0) return -1;
    if (port) take_port(fd, a->ai_family, port);
    if (connect_timed(fd, a->ai_addr, a->ai_addrlen, timeout_ms) == 0) return fd;
    int err = errno;
    close(fd);
    errno = err;
    return -1;
}

static int connect_again(struct tcp_priv *p, const struct addrinfo *a)
{
    int fd = connect_from(p->lost.port, a, TCP_SAME_PORT_MS);
    if (fd >= 0 && local_port(fd) == p->lost.port) p->lost.peer_len = 0;
    return fd;
}

static int connect_to(struct tcp_priv *p, const struct addrinfo *a)
{
    /* A server that takes only one client refuses us, or lets us wait in line, as
     * long as it believes in the lost connection.  An attempt from the same port
     * tells it better (RFC 9293, "Half-Open Connections"). */
    bool lost = p->lost.peer_len == a->ai_addrlen
             && memcmp(&p->lost.peer, a->ai_addr, a->ai_addrlen) == 0;
    if (lost) {
        int fd = connect_again(p, a);
        if (fd >= 0 || errno == EINTR) return fd;
    }
    int fd = connect_from(0, a, TCP_CONNECT_MS);
    if (fd >= 0 && lost) {
        /* So the server can be reached.  Maybe it could not a moment ago. */
        int again = connect_again(p, a);
        if (again >= 0) {
            close(fd);
            fd = again;
        }
    }
    return fd;
}

static int tcp_open_op(struct transport *t)
{
    struct tcp_priv *p = t->priv;
    struct addrinfo hints = {0}, *res = NULL;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_family   = AF_UNSPEC;
    int gai = getaddrinfo(p->host, p->port, &hints, &res);
    if (gai != 0) {
        fprintf(stderr, "TCP: getaddrinfo(%s:%s) → %s\n",
                p->host, p->port, gai_strerror(gai));
        errno = EHOSTUNREACH;
        return -1;
    }

    int fd = -1;
    int saved_errno = 0;
    for (struct addrinfo *a = res; a; a = a->ai_next) {
        fd = connect_to(p, a);
        if (fd >= 0) {
            memcpy(&p->now.peer, a->ai_addr, a->ai_addrlen);
            p->now.peer_len = a->ai_addrlen;
            break;
        }
        saved_errno = errno;
        if (errno == EINTR) break;          /* we shall end */
    }
    freeaddrinfo(res);
    if (fd < 0) {
        errno = saved_errno;
        return -1;
    }

    set_opt(fd, IPPROTO_TCP, TCP_NODELAY, 1);
    set_opt(fd, SOL_SOCKET,  SO_KEEPALIVE, 1);
    set_opt(fd, IPPROTO_TCP, TCP_KEEPIDLE,  TCP_KEEP_IDLE_S);
    set_opt(fd, IPPROTO_TCP, TCP_KEEPINTVL, TCP_KEEP_INTVL_S);
    set_opt(fd, IPPROTO_TCP, TCP_KEEPCNT,   TCP_KEEP_CNT);
    /* The same limit for data that is not acknowledged. */
    set_opt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT,
            (TCP_KEEP_IDLE_S + TCP_KEEP_CNT * TCP_KEEP_INTVL_S) * 1000);

    p->now.port = local_port(fd);
    p->since = mono_ms();
    t->fd = fd;
    return 0;
}

static void tcp_close_op(struct transport *t)
{
    if (t->fd < 0) return;
    struct tcp_priv *p = t->priv;
    struct tcp_info info = {0};
    socklen_t len = sizeof(info);
    int queued = 0;
    getsockopt(t->fd, IPPROTO_TCP, TCP_INFO, &info, &len);
    ioctl(t->fd, TIOCOUTQ, &queued);
    /* STATE_CLOSE: the kernel has given up, or the other side has reset it */
    bool cut = queued > 0 || info.tcpi_state == STATE_CLOSE;
    /* If this one has not lasted or nothing has come through it, the lost one may
     * be the reason: we were refused, or have been waiting in line behind it. */
    bool served = mono_ms() - p->since >= TCP_STABLE_MS && info.tcpi_bytes_received;
    if (!p->lost.peer_len || served) {
        p->lost = p->now;
        if (!cut) p->lost.peer_len = 0;
    }
    if (queued > 0) {
        /* What the other side has not confirmed is thrown away.  The kernel would
         * go on trying to deliver it, and a radio command must not arrive late. */
        struct linger now = { .l_onoff = 1, .l_linger = 0 };
        setsockopt(t->fd, SOL_SOCKET, SO_LINGER, &now, sizeof(now));
    } else {
        shutdown(t->fd, SHUT_RDWR);
    }
    close(t->fd);
    t->fd = -1;
}

static void tcp_free_op(struct transport *t)
{
    if (!t) return;
    tcp_close_op(t);
    struct tcp_priv *p = t->priv;
    if (p) {
        free(p->host);
        free(p->port);
        free(p);
    }
    free(t);
}

static const struct transport_ops tcp_ops = {
    .open  = tcp_open_op,
    .close = tcp_close_op,
    .free  = tcp_free_op,
};

struct transport *transport_tcp_new(const char *host_port)
{
    if (!host_port) { errno = EINVAL; return NULL; }
    /* Letzter ':' trennt host:port (für IPv6-Hostnames). */
    const char *colon = strrchr(host_port, ':');
    if (!colon || colon == host_port) { errno = EINVAL; return NULL; }
    size_t hlen = (size_t)(colon - host_port);
    if (hlen == 0 || *(colon + 1) == 0) { errno = EINVAL; return NULL; }

    struct transport *t = calloc(1, sizeof(*t));
    if (!t) return NULL;
    struct tcp_priv  *p = calloc(1, sizeof(*p));
    if (!p) { free(t); return NULL; }

    p->host = strndup(host_port, hlen);
    p->port = strdup(colon + 1);
    if (!p->host || !p->port) {
        free(p->host); free(p->port); free(p); free(t);
        return NULL;
    }
    t->priv = p;
    t->ops  = &tcp_ops;
    t->fd   = -1;
    snprintf(t->target, sizeof(t->target), "%s", host_port);
    snprintf(t->label,  sizeof(t->label),  "tcp");
    return t;
}

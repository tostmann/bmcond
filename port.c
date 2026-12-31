// SPDX-License-Identifier: GPL-2.0-or-later
/* port.c — see port.h */

#include "port.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

/* ─── a socket instead of the PTY ────────────────────────────────────── */

#define PREFIX          "unix:"
#define WAITING_MAX     8       /* clients that can wait for their turn */

const char *port_socket_path(const char *path)
{
    size_t n = strlen(PREFIX);
    return path && strncmp(path, PREFIX, n) == 0 ? path + n : NULL;
}

const char *port_socket_fault(const char *path)
{
    struct sockaddr_un a;
    if (path[0] != '/') return "the path of a socket has to be absolute";
    if (strlen(path) >= sizeof(a.sun_path)) return "the path of a socket cannot be longer than 107 bytes";
    return NULL;
}

static int new_socket(void)
{
    return socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
}

static struct sockaddr_un address(const char *path)
{
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    snprintf(a.sun_path, sizeof(a.sun_path), "%s", path);
    return a;
}

/* Can a socket be created there?  One that nobody listens on has been left behind by
 * an instance that was killed.  It has to go, because clients wait for the path.
 * Nothing else is ours to remove. */
static bool make_room(const struct port *p, const char *path)
{
    const char *why = NULL;
    struct stat st;
    if (lstat(path, &st) < 0) {
        if (errno != ENOENT) why = strerror(errno);
    } else if (!S_ISSOCK(st.st_mode)) {
        why = "it exists and is not a socket";
    } else {
        struct sockaddr_un a = address(path);
        int fd = new_socket();
        if (fd >= 0 && (connect(fd, (struct sockaddr *)&a, sizeof(a)) == 0 || errno == EAGAIN))
            why = "another program is listening there";
        else if (errno != ENOENT && (errno != ECONNREFUSED || (unlink(path) < 0 && errno != ENOENT)))
            why = strerror(errno);
        if (fd >= 0) close(fd);
    }
    if (why) fprintf(stderr, "%s: cannot use %s: %s\n", p->tag, path, why);
    return !why;
}

static int start_listening(struct port *p, const char *path)
{
    if (!make_room(p, path)) return -1;
    struct sockaddr_un a = address(path);
    int fd = new_socket();
    if (fd < 0 || bind(fd, (struct sockaddr *)&a, sizeof(a)) < 0 || listen(fd, WAITING_MAX) < 0) {
        fprintf(stderr, "%s: cannot listen on %s: %s\n", p->tag, path, strerror(errno));
        if (fd >= 0) close(fd);
        return -1;
    }
    p->listen_fd = fd;
    p->published = true;
    return 0;
}

static short events(int fd)
{
    struct pollfd m = { .fd = fd, .events = POLLIN };
    return poll(&m, 1, 0) >= 0 ? m.revents : POLLHUP;
}

/* A second client is not turned away: it may be a server that has been restarted, and
 * its old connection has been closed just now. */
static bool let_in(struct port *p)
{
    if (!p->published) return false;
    if (p->client) {
        if (!p->waiting && (events(p->listen_fd) & POLLIN) && !(port_events(p) & POLLHUP)) {
            p->waiting = true;
            fprintf(stderr, "%s: another client is waiting\n", p->tag);
        }
        return false;
    }
    p->waiting = false;
    p->master_fd = accept4(p->listen_fd, NULL, NULL, SOCK_NONBLOCK | SOCK_CLOEXEC);
    /* Too many open files, for example: it stays in the queue, and poll() would report
     * it again and again. */
    bool refused = p->master_fd < 0 && errno != EAGAIN && errno != EINTR;
    if (refused && !p->refused)
        fprintf(stderr, "%s: cannot let the client in: %s\n", p->tag, strerror(errno));
    p->refused = refused;
    return p->master_fd >= 0;
}

/* ─── both kinds ─────────────────────────────────────────────────────── */

static int open_pty(struct port *p)
{
    int slave_fd = -1;
    if (openpty(&p->master_fd, &slave_fd, p->slave_name, NULL, NULL) < 0) {
        fprintf(stderr, "%s: openpty failed: %s\n", p->tag, strerror(errno));
        p->master_fd = -1;
        return -1;
    }
    tcgetattr(slave_fd, &p->tio);
    cfmakeraw(&p->tio);
    cfsetspeed(&p->tio, B115200);
    tcsetattr(slave_fd, TCSANOW, &p->tio);
    close(slave_fd);
    fcntl(p->master_fd, F_SETFL, fcntl(p->master_fd, F_GETFL, 0) | O_NONBLOCK);
    return 0;
}

int port_open(struct port *p)
{
    const char *sock = port_socket_path(p->link_path);
    if (sock ? !make_room(p, sock) : open_pty(p) < 0) return -1;

    p->queue = malloc(PORT_QUEUE_MAX);
    if (!p->queue) {
        fprintf(stderr, "%s: out of memory\n", p->tag);
        port_close(p);
        return -1;
    }
    p->open = true;
    return 0;
}

void port_close(struct port *p)
{
    const char *sock = port_socket_path(p->link_path);
    if (sock && p->published) {
        unlink(sock);           /* first: a client that is told now may look for it */
        close(p->listen_fd);
        p->published = false;
    }
    if (p->master_fd >= 0) close(p->master_fd);
    p->master_fd = -1;
    if (p->published) unlink(p->link_path);
    p->published = false;
    free(p->queue);
    p->queue = NULL;
    p->queued = 0;
    p->open = p->client = false;
}

int port_publish(struct port *p)
{
    if (p->published) return 0;
    const char *sock = port_socket_path(p->link_path);
    if (sock) return start_listening(p, sock);

    unlink(p->link_path);
    if (symlink(p->slave_name, p->link_path) < 0) {
        fprintf(stderr,
            "%s: symlink %s -> %s failed: %s — the client has to open %s itself\n",
            p->tag, p->link_path, p->slave_name, strerror(errno), p->slave_name);
    } else {
        p->published = true;
    }
    return 0;
}

struct pollfd port_pollfd(const struct port *p)
{
    bool listening = port_socket_path(p->link_path) && p->published && !p->refused;
    return (struct pollfd){ .fd = p->client ? p->master_fd : listening ? p->listen_fd : -1,
                            .events = (short)(POLLIN | (p->queued ? POLLOUT : 0)) };
}

bool port_has_to_look(const struct port *p)
{
    return p->published && !p->client && (p->refused || !port_socket_path(p->link_path));
}

short port_events(const struct port *p)
{
    return events(p->master_fd);
}

/* POLLHUP on the master = nobody has the slave side open. */
static bool pty_opened(const struct port *p)
{
    if (p->client || p->master_fd < 0) return false;
    short ev = port_events(p);
    /* POLLIN | POLLHUP: opened, written to and closed again since we last
     * looked.  Treat it like a client that is about to leave. */
    return !(ev & POLLHUP) || (ev & POLLIN);
}

bool port_look_for_client(struct port *p)
{
    if (!(port_socket_path(p->link_path) ? let_in(p) : pty_opened(p))) return false;
    p->client = true;
    fprintf(stderr, "%s: client attached\n", p->tag);
    return true;
}

ssize_t port_read(struct port *p, uint8_t *buf, size_t size, short revents)
{
    ssize_t n = read(p->master_fd, buf, size);
    if (n > 0) return n;
    /* 0: closed, or the client will not send any more.  That is the end as well. */
    bool gone = port_socket_path(p->link_path) ? n == 0 || (errno != EAGAIN && errno != EINTR)
                                               : revents & POLLHUP;
    return gone ? -1 : 0;
}

/* Whatever the client did not read is still queued on the slave side and would
 * be the first thing the next client gets, so it has to go.  Only somebody who
 * has the slave side open can empty that queue. */
static bool empty_slave_side(const struct port *p, size_t *stale)
{
    int flags = O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC;
    int fd = ioctl(p->master_fd, TIOCGPTPEER, flags);
    if (fd < 0) fd = open(p->slave_name, flags);
    if (fd < 0) {
        fprintf(stderr, "%s: cannot empty %s: %s\n", p->tag, p->slave_name, strerror(errno));
        return false;
    }
    uint8_t buf[1024];
    ssize_t n;
    while ((n = read(fd, buf, sizeof(buf))) > 0) *stale += (size_t)n;
    tcflush(fd, TCIFLUSH);
    tcsetattr(fd, TCSANOW, &p->tio);
    close(fd);
    return true;
}

void port_client_left(struct port *p)
{
    size_t stale = p->queued;
    p->client = false;
    p->queued = 0;
    p->overrun = false;
    fprintf(stderr, "%s: client detached\n", p->tag);

    if (port_socket_path(p->link_path)) {
        close(p->master_fd);            /* what is on its way is lost as well, uncounted */
        p->master_fd = -1;
    } else if (!empty_slave_side(p, &stale)) {
        return;
    }
    if (stale && p->verbose) fprintf(stderr, "%s: %zu unread bytes discarded\n", p->tag, stale);
}

/* Is that why writing has failed?  A client that has only shut down its receiving
 * direction counts as gone, too, but poll() would not tell. */
static bool reads_no_more(const struct port *p)
{
    if (errno != EPIPE && errno != ECONNRESET) return false;
    shutdown(p->master_fd, SHUT_RDWR);
    return true;
}

bool port_send(struct port *p, const uint8_t *frame, size_t n)
{
    /* Look again right now: for a client that left since the last poll() these
     * bytes would stay behind and greet the next one. */
    if (!p->client || (port_events(p) & POLLHUP)) return false;

    if (!p->queued) {
        ssize_t w = write(p->master_fd, frame, n);
        if (w == (ssize_t)n) return true;
        if (w > 0) {
            frame += w;
            n -= (size_t)w;
        } else if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
            if (!reads_no_more(p))
                fprintf(stderr, "%s: %s write: %s\n", p->tag,
                        port_socket_path(p->link_path) ? "socket" : "pty", strerror(errno));
            return false;
        }
        /* A part of the frame is out, so the rest has to follow. */
    }
    if (n > PORT_QUEUE_MAX - p->queued) {
        if (!p->overrun)
            fprintf(stderr, "%s: the client does not read — frames are dropped\n", p->tag);
        p->overrun = true;
        return false;
    }
    memcpy(p->queue + p->queued, frame, n);
    p->queued += n;
    return true;
}

void port_flush(struct port *p)
{
    if (!p->queued) return;
    ssize_t w = write(p->master_fd, p->queue, p->queued);
    if (w < 0) reads_no_more(p);
    if (w <= 0) return;                 /* not ready, or POLLHUP will follow */
    p->queued -= (size_t)w;
    memmove(p->queue, p->queue + w, p->queued);
    if (p->overrun && !p->queued) {
        fprintf(stderr, "%s: the client reads again\n", p->tag);
        p->overrun = false;
    }
}

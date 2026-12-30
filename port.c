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
#include <unistd.h>

int port_open(struct port *p)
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

    p->queue = malloc(PORT_QUEUE_MAX);
    if (!p->queue) {
        fprintf(stderr, "%s: out of memory\n", p->tag);
        port_close(p);
        return -1;
    }
    return 0;
}

void port_close(struct port *p)
{
    if (p->master_fd >= 0) close(p->master_fd);
    p->master_fd = -1;
    if (p->published) unlink(p->link_path);
    p->published = false;
    free(p->queue);
    p->queue = NULL;
    p->queued = 0;
}

void port_publish(struct port *p)
{
    if (p->published) return;
    unlink(p->link_path);
    if (symlink(p->slave_name, p->link_path) < 0) {
        fprintf(stderr,
            "%s: symlink %s -> %s failed: %s — the client has to open %s itself\n",
            p->tag, p->link_path, p->slave_name, strerror(errno), p->slave_name);
    } else {
        p->published = true;
    }
}

short port_events(const struct port *p)
{
    struct pollfd m = { .fd = p->master_fd, .events = POLLIN };
    return poll(&m, 1, 0) >= 0 ? m.revents : POLLHUP;
}

/* POLLHUP on the master = nobody has the slave side open. */
bool port_look_for_client(struct port *p)
{
    if (p->client || p->master_fd < 0) return false;
    short ev = port_events(p);
    /* POLLIN | POLLHUP: opened, written to and closed again since we last
     * looked.  Treat it like a client that is about to leave. */
    if ((ev & POLLHUP) && !(ev & POLLIN)) return false;
    p->client = true;
    fprintf(stderr, "%s: client attached\n", p->tag);
    return true;
}

/* Whatever the client did not read is still queued on the slave side and would
 * be the first thing the next client gets, so it has to go.  Only somebody who
 * has the slave side open can empty that queue. */
void port_client_left(struct port *p)
{
    size_t stale = p->queued;
    p->client = false;
    p->queued = 0;
    p->overrun = false;
    fprintf(stderr, "%s: client detached\n", p->tag);

    int flags = O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC;
    int fd = ioctl(p->master_fd, TIOCGPTPEER, flags);
    if (fd < 0) fd = open(p->slave_name, flags);
    if (fd < 0) {
        fprintf(stderr, "%s: cannot empty %s: %s\n", p->tag, p->slave_name, strerror(errno));
        return;
    }
    uint8_t buf[1024];
    ssize_t n;
    while ((n = read(fd, buf, sizeof(buf))) > 0) stale += (size_t)n;
    tcflush(fd, TCIFLUSH);
    tcsetattr(fd, TCSANOW, &p->tio);
    close(fd);
    if (stale && p->verbose) fprintf(stderr, "%s: %zu unread bytes discarded\n", p->tag, stale);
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
            fprintf(stderr, "%s: pty write: %s\n", p->tag, strerror(errno));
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
    if (w <= 0) return;                 /* not ready, or POLLHUP will follow */
    p->queued -= (size_t)w;
    memmove(p->queue, p->queue + w, p->queued);
    if (p->overrun && !p->queued) {
        fprintf(stderr, "%s: the client reads again\n", p->tag);
        p->overrun = false;
    }
}

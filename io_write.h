// SPDX-License-Identifier: GPL-2.0-or-later
/* io_write.h — bounded full-write helper for transport / PTY fds.
 *
 * A single write() can short-write or return EAGAIN on a non-blocking fd:
 * the USB socketpair (transport_usb.c sets O_NONBLOCK on sv[0]), the TCP
 * and UART transports, and the PTY master in the shim are all O_NONBLOCK.
 * The naive `write(fd, buf, n) == n ? 0 : -1` pattern therefore silently
 * drops or truncates HMU/DualCoPro frames under back-pressure (radio module
 * slow, USB tx_thread backlogged, multimacd not draining the PTY), which
 * corrupts the on-wire byte stream and loses frame sync.
 *
 * io_write_all() loops over partial writes and poll()s for writability on
 * EAGAIN, advancing the offset, with a BOUNDED total timeout (monotonic
 * deadline) so the single-threaded shim can never block forever — an
 * unbounded block on one pump direction would deadlock the other.
 *
 * Returns 0 if all `len` bytes were written, -1 on hard error or timeout
 * (errno set; ETIMEDOUT when the bounded poll gives up, EIO on POLLHUP/ERR).
 * A blocking fd (transport_eth's socketpair is intentionally left blocking
 * for back-pressure) takes the fast path: write() completes in-kernel and
 * poll() is only reached on the rare EINTR/partial — the deliberate ETH
 * back-pressure behaviour is preserved.
 *
 * Lizenz: GPL-2.0-or-later
 */

#ifndef BUSMATIC_IO_WRITE_H
#define BUSMATIC_IO_WRITE_H

#include <errno.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

/* gettimeofday() for time limits: setting the clock does not change it.  A
 * Raspberry Pi does that shortly after it has booted. */
static inline void mono_timeval(struct timeval *tv)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    tv->tv_sec  = ts.tv_sec;
    tv->tv_usec = ts.tv_nsec / 1000;
}

static inline int io_write_all(int fd, const void *buf, size_t len, int timeout_ms)
{
    const uint8_t *p = (const uint8_t *)buf;
    size_t off = 0;
    struct timespec start;
    clock_gettime(CLOCK_MONOTONIC, &start);

    while (off < len) {
        ssize_t w = write(fd, p + off, len - off);
        if (w > 0) { off += (size_t)w; continue; }
        if (w < 0 && errno == EINTR) continue;
        if (w < 0 && errno != EAGAIN && errno != EWOULDBLOCK) return -1;
        /* w == 0 or EAGAIN/EWOULDBLOCK: buffer full — wait for writability,
         * but only for the remaining slice of the total timeout. */
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        long elapsed_ms = (now.tv_sec - start.tv_sec) * 1000L
                        + (now.tv_nsec - start.tv_nsec) / 1000000L;
        int remaining = timeout_ms - (int)elapsed_ms;
        if (remaining <= 0) { errno = ETIMEDOUT; return -1; }

        struct pollfd pfd = { .fd = fd, .events = POLLOUT, .revents = 0 };
        int pr = poll(&pfd, 1, remaining);
        if (pr < 0) { if (errno == EINTR) continue; return -1; }
        if (pr == 0) { errno = ETIMEDOUT; return -1; }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) { errno = EIO; return -1; }
    }
    return 0;
}

#endif

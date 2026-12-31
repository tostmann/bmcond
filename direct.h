// SPDX-License-Identifier: GPL-2.0-or-later
/* direct.h — one radio module, two servers, no multimacd in between.
 *
 *   rfd        ── PTY (--bidcos) ──┐
 *                                  ├── bmcond ── transport ── module
 *   HMIPServer ── PTY (--hmip) ────┘
 *
 * Each of the two PTYs can also be a Unix socket, see port.h.
 *
 * HMIPServer speaks the module's own protocol, so its commands are passed on.
 * They only get a counter of ours, because two parties share the module, and
 * what would disturb the other one is answered here.  rfd expects a different
 * kind of module; bidcos_mac.c plays that one for it.
 *
 * Everything runs in the thread of the caller, which owns the transport.  It must
 * not stop calling direct_poll() for long, not even while the module is away:
 * rfd waits only 4 s for an answer.
 */

#ifndef BUSMATIC_DIRECT_H
#define BUSMATIC_DIRECT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct direct;

struct direct_cfg {
    const char *bidcos_path;    /* for rfd, NULL = no such port */
    const char *hmip_path;      /* for HMIPServer, NULL = no such port */
    int         verbose;        /* 1 = -v, 2 = -V */

    /* Hand a complete frame to the module.  Returns -1 if it was lost. */
    int       (*to_module)(void *ctx, const uint8_t *frame, size_t n);
    void       *ctx;
};

/* Opens the ports, but nobody finds them yet. */
struct direct *direct_new(const struct direct_cfg *cfg);
void direct_free(struct direct *d);

/* Is the application `tag` of any use for at least one of the servers? */
bool direct_can_serve(const struct direct *d, const char *tag);

/* The module's application `tag` is running.  restarted: it has forgotten what
 * it was told.  bmcond then asks the module for a few things; as soon as
 * direct_ready() returns true, call direct_begin() to let the servers in.  That
 * returns -1 if one of them has no way to get in. */
void direct_module_up(struct direct *d, const char *tag, bool restarted);
bool direct_ready(const struct direct *d);
int  direct_begin(struct direct *d);

/* The module cannot be reached, or it was reset.  May be called repeatedly. */
void direct_module_down(struct direct *d);

/* It should be there, but has not answered several questions in a row. */
bool direct_silent(const struct direct *d);

/* What to do about that first, because the answers may only be late: rfd is told
 * that the module cannot be used, and gets no more telegrams through.  What
 * HMIPServer has asked stays open.  The module is asked every second, and once
 * it has answered direct_ready() returns true again. */
void direct_module_late(struct direct *d);

/* Bytes from the module. */
void direct_from_module(struct direct *d, const uint8_t *buf, size_t n);

/* Serve the two ports and wait for the module, but not longer than timeout_ms.
 * module_fd may be -1.  Returns the poll() events of module_fd, 0 = none, or -1
 * on error.  To be called in a loop; the module is served first. */
int  direct_poll(struct direct *d, int module_fd, int timeout_ms);

#endif

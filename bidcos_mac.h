// SPDX-License-Identifier: GPL-2.0-or-later
/* bidcos_mac.h — the BidCoS half of a radio module, for rfd.
 *
 * rfd expects a module that repeats, acknowledges, wakes devices up and signs
 * by itself ("Co_CPU_App").  A module with the dual-protocol application
 * ("DualCoPro_App") offers rfd none of this.  All it has for BidCoS is raw
 * access to the air, the "LLMAC" sub-system (destination 0x03): send this
 * telegram at that time; this telegram has been received at that time.
 *
 * This file is the difference.  It does no I/O and has no clock, no threads and
 * no global state: the caller passes in what happens and when, and gets frames
 * back through callbacks.  That way it can be tested in virtual time.
 *
 * Times are milliseconds of a monotonic clock with an arbitrary start.  They
 * have to be > 0 and must not go backwards.
 */

#ifndef BUSMATIC_BIDCOS_MAC_H
#define BUSMATIC_BIDCOS_MAC_H

#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct bidcos_mac;

struct bidcos_mac_ops {
    /* Send a command to the module.  Returns a number >= 0 that comes back with
     * the module's answer, or -1 if it could not be sent.  The numbers of
     * commands that are still waiting for an answer differ from each other. */
    int  (*to_module)(void *ctx, uint8_t dst, const uint8_t *payload, size_t len);

    /* Send a frame to rfd: an answer, with the counter of rfd's request, or an
     * event, with a counter of our own. */
    void (*to_rfd)(void *ctx, uint8_t dst, uint8_t cnt,
                   const uint8_t *payload, size_t len);

    /* Unpredictable bytes, for challenges and signatures. */
    void (*random)(void *ctx, uint8_t *out, size_t len);

    /* A line for the log, without newline.  May be NULL.
     * level 0 = something is wrong, 1 = verbose. */
    void (*log)(void *ctx, int level, const char *fmt, va_list ap);
};

/* The operations and the context have to stay valid until bidcos_mac_free(). */
struct bidcos_mac *bidcos_mac_new(const struct bidcos_mac_ops *ops, void *ctx);
void bidcos_mac_free(struct bidcos_mac *m);

/* The module's application is running, and it does not know anything we told it
 * before: called at the start, after a reset of the module and after a loss of
 * the connection.  No command sent earlier will be answered any more.
 * boot, app: the versions of its two programs, three bytes each, zero if it did
 * not tell them. */
void bidcos_mac_module_up(struct bidcos_mac *m, uint64_t now,
                          const uint8_t boot[3], const uint8_t app[3]);

/* True as soon as the module has answered what has to be known before rfd can be
 * let in.  Stays true while the module is down. */
bool bidcos_mac_ready(const struct bidcos_mac *m);

/* The module cannot be reached.  rfd is still served as far as possible. */
void bidcos_mac_module_down(struct bidcos_mac *m, uint64_t now);

/* What the module says.  `id` is the return value of to_module(). */
void bidcos_mac_module_answer(struct bidcos_mac *m, uint64_t now, int id,
                              const uint8_t *payload, size_t len);
void bidcos_mac_module_event(struct bidcos_mac *m, uint64_t now, uint8_t dst,
                             const uint8_t *payload, size_t len);

/* The duty cycle the module has used up, in units of 0.5 %.  Called after every
 * reading, about every 10 s. */
void bidcos_mac_duty_cycle(struct bidcos_mac *m, uint64_t now, uint8_t value);

/* rfd has opened or closed its port. */
void bidcos_mac_rfd_opened(struct bidcos_mac *m, uint64_t now);
void bidcos_mac_rfd_closed(struct bidcos_mac *m, uint64_t now);

/* A frame from rfd. */
void bidcos_mac_rfd_frame(struct bidcos_mac *m, uint64_t now, uint8_t dst,
                          uint8_t cnt, const uint8_t *payload, size_t len);

/* When bidcos_mac_tick() has to be called next, UINT64_MAX = not at all.  To
 * be asked again after every other call.  A tick that comes too early does no
 * harm. */
uint64_t bidcos_mac_deadline(const struct bidcos_mac *m);
void bidcos_mac_tick(struct bidcos_mac *m, uint64_t now);

#endif

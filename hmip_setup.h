// SPDX-License-Identifier: GPL-2.0-or-later
/* hmip_setup.h — does HMIPServer get through with setting the module up?
 *
 * It does that when it has opened its port, and again whenever the module's
 * application reports that it has started: a dozen commands, each sent when the
 * one before has been answered.  It takes an answer only if that belongs to its
 * last command to the same part of the module.  If it has sent something else
 * there in between (it does that 10 s after every setup and every 300 s, among
 * other things), or if an answer is lost, the setup stops, and HomeMatic IP does
 * not work until HMIPServer is told once more that the application has started.
 *
 * It begins with the question for the module's SGTIN.  Until it has got the
 * answer it ignores the application's message, so the question has to be repeated.
 *
 * At the end it asks which link partners the module knows, and adds the others.
 * When the module has been restarted, that is every device.  If one of these
 * commands is lost, HMIPServer goes on, and that device is left out until the
 * next setup.
 *
 * This finds out when HMIPServer needs help, and which of the two.
 */

#ifndef BUSMATIC_HMIP_SETUP_H
#define BUSMATIC_HMIP_SETUP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct hmip_command {
    uint8_t  cmd;
    uint8_t  cnt;
    bool     open;          /* it has not been answered */
};

struct hmip_setup {
    bool     seen;          /* the client has sent something */
    bool     hmipserver;    /* … and that was what HMIPServer begins with */
    bool     unfinished;    /* it is setting the module up, … */
    bool     may_rest;      /* … but it may also leave it at that */
    bool     partner_lost;  /* the module may not know all link partners */
    int      stops;         /* so often since the module has started, … */
    uint64_t told;          /* … and this was the last time */
    uint64_t due;           /* everything should be finished by then, 0 = it is */
    uint64_t listed;        /* when it got the list; 0 = not yet, or it has gone on */
    struct hmip_command common, adapter, hmip;  /* its last command to each part */
    struct hmip_command partner;                /* the last one about a link partner */
    struct hmip_command doubt;                  /* a telegram so soon after the list that
                                                 * it may not have taken that */
    uint64_t queue_until;   /* its queue waits so long for an answer it may not take */
    int      refused;       /* so often in a row "busy" to a command of the setup */
    int      owed;          /* commands to the HomeMatic IP part without an answer; … */
    uint64_t owed_until;    /* … after this time they do not count any more */
};

/* All times in ms. */

/* The port has been opened or closed. */
void hmip_setup_reset(struct hmip_setup *s);

/* The module's application has started, and the client has been told. */
void hmip_setup_begins(struct hmip_setup *s, uint64_t now);

/* A frame from the client … */
void hmip_setup_request(struct hmip_setup *s, uint64_t now, uint8_t dst, uint8_t cnt,
                        const uint8_t *p, size_t n);

/* … and one that it has got, with the counter it has seen. */
void hmip_setup_answer(struct hmip_setup *s, uint64_t now, uint8_t dst, uint8_t cnt,
                       const uint8_t *p, size_t n);

/* It is setting the module up and would not get over the loss of a command or an
 * answer. */
bool hmip_setup_running(const struct hmip_setup *s);

/* Returns true if it has stopped and has to be told now.  Not to be called while
 * the module cannot be used. */
bool hmip_setup_stopped(struct hmip_setup *s, uint64_t now);

/* It returns false before this time, unless something happens in between. */
uint64_t hmip_setup_due(const struct hmip_setup *s);

/* What the client has asked the module as a whole and not got an answer to that
 * it can use, or NULL.  May be repeated any time. */
const struct hmip_command *hmip_setup_question(const struct hmip_setup *s);

#endif /* BUSMATIC_HMIP_SETUP_H */

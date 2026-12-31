// SPDX-License-Identifier: GPL-2.0-or-later
/* hmip_setup.c — see hmip_setup.h */

#include "hmip_setup.h"

#include "frame.h"

/* HMIPServer needs less than two seconds.  If one of its other commands has
 * stopped it, the next ones may follow after 5, 10, 15 … s, or a little more on a
 * slow host.  This is in between, or else they would stop it every time. */
#define SETUP_MS        13000

/* Trouble can last for minutes.  So the attempts go on after the first few, but
 * the pause doubles every time, up to an hour.  They do end, because a version of
 * HMIPServer may finish in some other way. */
#define STOPS_QUICK     5
#define STOPS_MAX       13

/* HMIPServer has taken an answer by then.  After it has read something it looks
 * for more only 20 ms later, and on a slow host all of this takes longer: up to
 * 0.3 s with a quarter of a processor core, 0.7 s with less.  The longer this is,
 * the more often HMIPServer has to begin again without need. */
#define READS_MS        500

/* A telegram that comes sooner after the list of link partners than this may have
 * been sent before HMIPServer had read that, see hmip_request(). */
#define DOUBT_MS        1000

/* Its commands about link partners and its telegrams wait in a queue.  The next
 * one follows the answer to the one before.  If HMIPServer does not get that, or
 * is setting the module up and does not take it, it follows after this time. */
#define QUEUE_PARTNER_MS        5000
#define QUEUE_TELEGRAM_MS       15000
#define QUEUE_LATE_MS           3000    /* or later, if the host is busy */

/* Until the module has answered a command to its HomeMatic IP part, it refuses the
 * next ones there as "busy".  HMIPServer tries three times at once and then stops, so
 * it must not begin again before.  The longest answer took 5.2 s, for a telegram. */
#define ANSWER_MS       6000
#define TRIES           3

#define COMMON_IDENTIFY         0x01
#define COMMON_GET_SGTIN        0x04
#define COMMON_ANSWER           0x05
#define ADAPTER_ANSWER          0x04
#define ADAPTER_GET_TYPE        0x09
#define HMIP_SET_ADDRESS        0x00
#define HMIP_SEND               0x03
#define HMIP_ADD_PARTNER        0x04
#define HMIP_REMOVE_PARTNER     0x05
#define HMIP_ANSWER             0x06
#define HMIP_LIST_PARTNERS      0x12

#define STATUS_ERROR            0x00    /* second byte of an answer */
#define STATUS_OK               0x01
#define STATUS_BUSY             0x02

static struct hmip_command *last_command(struct hmip_setup *s, uint8_t dst)
{
    switch (dst) {
    case HMU_DST_COMMON: return &s->common;
    case HMU_DST_APP:    return &s->adapter;
    case HMU_DST_HMIP:   return &s->hmip;
    default:             return NULL;
    }
}

static bool is_answer(uint8_t dst, uint8_t first)
{
    return first == (dst == HMU_DST_COMMON ? COMMON_ANSWER :
                     dst == HMU_DST_APP    ? ADAPTER_ANSWER : HMIP_ANSWER);
}

static bool is_question(const struct hmip_command *c)
{
    return c->cmd == COMMON_IDENTIFY || c->cmd == COMMON_GET_SGTIN;
}

static void watch(struct hmip_setup *s, uint64_t now)
{
    s->unfinished = s->hmipserver;
    s->may_rest = false;
    s->due = s->hmipserver ? now + SETUP_MS : 0;
    s->listed = 0;
    s->hmip.open = false;       /* a late answer does not belong to this setup */
    s->partner = (struct hmip_command){0};
    s->partner_lost = false;
    s->doubt = (struct hmip_command){0};
    s->refused = 0;
}

void hmip_setup_reset(struct hmip_setup *s)
{
    *s = (struct hmip_setup){0};
}

void hmip_setup_begins(struct hmip_setup *s, uint64_t now)
{
    s->stops = 0;
    s->owed = 0;
    watch(s, now);
}

/* Not part of the setup. */
static bool from_queue(const struct hmip_command *c)
{
    return c->cmd == HMIP_SEND || c->cmd == HMIP_ADD_PARTNER || c->cmd == HMIP_REMOVE_PARTNER;
}

static void hmip_request(struct hmip_setup *s, uint64_t now, const struct hmip_command *c)
{
    bool telegram = c->cmd == HMIP_SEND;
    bool partner = from_queue(c) && !telegram, too_early;

    if (s->doubt.cmd && !s->doubt.open && from_queue(c)) {
        /* It has taken the answer to that telegram, so it is not setting the module
         * up any more.  Otherwise its queue would wait for longer than SETUP_MS.
         * This comes soon enough: 10 s after every setup it sends something. */
        s->unfinished = false;
        s->doubt.cmd = 0;
    }
    if (s->listed) {
        /* What comes before HMIPServer must have read the list shows that it may
         * not have taken it.  If its queue has been waiting this is the next one
         * there, and to begin once more only costs time: that of the setup, and it
         * adds the link partners that are still missing again.  If not, the first
         * link partner shows that it has read the list.  A telegram does not, but
         * a device is about to answer that, and HMIPServer would not hear it while
         * it begins once more.  So that has to wait until it is certain. */
        uint64_t passed = now - s->listed;
        bool waited = now < s->queue_until + QUEUE_LATE_MS;
        bool doubt = telegram && !waited && passed < DOUBT_MS && s->unfinished;
        too_early = passed < READS_MS && (waited || !from_queue(c));
        if (doubt) {
            s->doubt = *c;
            s->due = now + SETUP_MS;
        } else if (!too_early) {
            s->unfinished = false;
        }
        s->listed = 0;
    } else {
        /* It does not take the answer to the one before any more. */
        too_early = s->hmip.open && !from_queue(&s->hmip);
    }
    /* If that was the queue, the next one there has to wait now, and there is no
     * better time to begin again.  Otherwise it is done when the time is up; that
     * may have been in between. */
    if (too_early && s->unfinished && (from_queue(c) || !s->due)) s->due = now;

    if (partner) s->queue_until = now + QUEUE_PARTNER_MS;
    else if (telegram) s->queue_until = now + QUEUE_TELEGRAM_MS;
    /* This is what follows its questions, with or without the answers. */
    if (c->cmd == HMIP_SET_ADDRESS) s->common.open = false;

    if (partner && s->hmipserver) {
        if (s->partner.open) s->partner_lost = true;    /* it has given up waiting */
        s->partner = *c;
        /* Those that are left over from the last setup do not put this one off. */
        if (!s->unfinished) s->due = now + SETUP_MS;
    }
}

void hmip_setup_request(struct hmip_setup *s, uint64_t now, uint8_t dst, uint8_t cnt,
                        const uint8_t *p, size_t n)
{
    struct hmip_command *last = last_command(s, dst);
    if (!n) return;

    struct hmip_command c = { .cmd = p[0], .cnt = cnt, .open = true };
    if (!s->seen) {
        s->seen = true;
        s->hmipserver = dst == HMU_DST_COMMON && c.cmd == COMMON_GET_SGTIN;
    }
    if (dst == HMU_DST_COMMON && is_question(&c)) watch(s, now);
    if (dst == HMU_DST_HMIP) {
        hmip_request(s, now, &c);
        s->owed++;
        s->owed_until = now + ANSWER_MS;
    }
    if (last) *last = c;
}

void hmip_setup_answer(struct hmip_setup *s, uint64_t now, uint8_t dst, uint8_t cnt,
                       const uint8_t *p, size_t n)
{
    struct hmip_command *last = last_command(s, dst);
    if (!last || !n || !is_answer(dst, p[0])) return;
    uint8_t status = n > 1 ? p[1] : STATUS_ERROR;

    if (dst == HMU_DST_HMIP && s->owed)
        s->owed = cnt == last->cnt && status != STATUS_BUSY ? 0 : s->owed - 1;

    /* "Busy": HMIPServer sends the command again, unless it has given up waiting
     * by the time it reads that. */
    bool again = status == STATUS_BUSY && cnt == last->cnt && now + READS_MS < s->queue_until;
    if (dst == HMU_DST_HMIP && cnt == s->partner.cnt && (status != STATUS_BUSY || again))
        s->partner.open = false;
    if (dst == HMU_DST_HMIP && cnt == s->doubt.cnt) s->doubt.open = false;
    if (!last->open || cnt != last->cnt) return;
    if (dst == HMU_DST_COMMON && status != STATUS_OK) return;   /* it still has to know */
    last->open = false;
    if (dst == HMU_DST_HMIP && !s->unfinished) s->queue_until = 0;

    if (dst == HMU_DST_HMIP && !from_queue(last)) {
        s->refused = status == STATUS_BUSY ? s->refused + 1 : 0;
        /* It has stopped.  If one of its own commands was in the way, it can begin
         * again as soon as that has been answered. */
        if (s->refused == TRIES && s->owed && s->unfinished) s->due = now;
    }

    if (dst == HMU_DST_COMMON && last->cmd == COMMON_GET_SGTIN) {
        /* The next question is up to HMIPServer.  It does not ask it if this is
         * a new module and it cannot tell which one it replaces.  It takes no
         * answer to a command from its queue either way. */
        s->may_rest = true;
    } else if (dst == HMU_DST_APP && last->cmd == ADAPTER_GET_TYPE) {
        /* If the module does not know its type, HMIPServer does without the rest.
         * It also does if the module is only busy, but then it should not. */
        if (status != STATUS_OK && status != STATUS_BUSY) s->unfinished = false;
    } else if (dst == HMU_DST_HMIP && last->cmd == HMIP_LIST_PARTNERS) {
        s->listed = now;        /* or refused, also "busy": then it adds them all */
        /* What was lost before does not matter any more. */
        s->common.open = s->partner.open = s->partner_lost = false;
    }
}

bool hmip_setup_running(const struct hmip_setup *s)
{
    if (s->may_rest) return false;
    return (s->unfinished && !s->listed) || s->partner.open || s->partner_lost
        || hmip_setup_question(s);
}

uint64_t hmip_setup_due(const struct hmip_setup *s)
{
    if (!s->due) return UINT64_MAX;
    return s->owed && s->due < s->owed_until ? s->owed_until : s->due;
}

bool hmip_setup_stopped(struct hmip_setup *s, uint64_t now)
{
    if (now < hmip_setup_due(s)) return false;
    s->due = 0;
    s->owed = 0;
    if (!hmip_setup_running(s) || s->stops == STOPS_MAX) return false;

    if (s->stops >= STOPS_QUICK) {
        uint64_t again = s->told + ((uint64_t)SETUP_MS << (s->stops - STOPS_QUICK + 1));
        if (now < again) {
            s->due = again;
            return false;
        }
    }
    s->stops++;
    s->told = now;
    watch(s, now);
    return true;
}

const struct hmip_command *hmip_setup_question(const struct hmip_setup *s)
{
    return s->common.open && is_question(&s->common) ? &s->common : NULL;
}

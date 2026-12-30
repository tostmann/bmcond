// SPDX-License-Identifier: GPL-2.0-or-later
/* linkstate.c — see linkstate.h */

#include "linkstate.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static pthread_mutex_t  g_mu = PTHREAD_MUTEX_INITIALIZER;
static struct link_info g_li = {         /* the *_ms members are unused here */
    .bidcos_client = -1, .hmip_client = -1,
};
static uint64_t         g_since;         /* 0 = never set */
static uint64_t         g_last_rx;       /* 0 = none yet */
static uint64_t         g_unanswered;    /* 0 = nothing outstanding */

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    /* +1: a value of 0 means "never" in this file */
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000) + 1;
}

const char *link_state_name(link_state_t s)
{
    switch (s) {
    case LINK_CONNECTING: return "connecting";
    case LINK_STARTING:   return "starting";
    case LINK_UP:         return "up";
    case LINK_DOWN:       return "down";
    }
    return "?";
}

static void set_locked(link_state_t s, const char *reason)
{
    if (s != g_li.state || !g_since) {
        if (s == LINK_DOWN && (g_li.state == LINK_UP || g_li.state == LINK_STARTING))
            g_li.losses++;
        if (s != LINK_UP) g_unanswered = 0;
        g_li.state = s;
        g_since = mono_ms();
    }
    snprintf(g_li.reason, sizeof(g_li.reason), "%s",
             (reason && s != LINK_UP) ? reason : "");
}

void link_set(link_state_t s, const char *reason)
{
    pthread_mutex_lock(&g_mu);
    set_locked(s, reason);
    pthread_mutex_unlock(&g_mu);
}

bool link_move(link_state_t from, link_state_t to, const char *reason)
{
    pthread_mutex_lock(&g_mu);
    bool ok = g_li.state == from;
    if (ok) set_locked(to, reason);
    pthread_mutex_unlock(&g_mu);
    return ok;
}

link_state_t link_get_state(void)
{
    pthread_mutex_lock(&g_mu);
    link_state_t s = g_li.state;
    pthread_mutex_unlock(&g_mu);
    return s;
}

void link_note_client(bool present)
{
    pthread_mutex_lock(&g_mu);
    g_li.client = present;
    pthread_mutex_unlock(&g_mu);
}

void link_note_ports(int bidcos_client, int hmip_client)
{
    pthread_mutex_lock(&g_mu);
    g_li.bidcos_client = bidcos_client;
    g_li.hmip_client = hmip_client;
    g_li.client = bidcos_client > 0 || hmip_client > 0;
    pthread_mutex_unlock(&g_mu);
}

void link_note_module(const char *tag, bool started)
{
    pthread_mutex_lock(&g_mu);
    snprintf(g_li.module, sizeof(g_li.module), "%s", tag ? tag : "");
    if (started) g_li.module_starts++;
    pthread_mutex_unlock(&g_mu);
}

void link_count_rx(size_t passed, size_t discarded)
{
    pthread_mutex_lock(&g_mu);
    g_li.rx_bytes     += passed;
    g_li.rx_discarded += discarded;
    g_last_rx = mono_ms();
    g_unanswered = 0;
    pthread_mutex_unlock(&g_mu);
}

void link_count_tx(size_t passed, size_t discarded)
{
    pthread_mutex_lock(&g_mu);
    g_li.tx_bytes     += passed;
    g_li.tx_discarded += discarded;
    if (passed && !g_unanswered) g_unanswered = mono_ms();
    pthread_mutex_unlock(&g_mu);
}

void link_get(struct link_info *out)
{
    pthread_mutex_lock(&g_mu);
    uint64_t now = mono_ms();
    *out = g_li;
    out->since_ms      = g_since ? now - g_since : 0;
    out->last_rx_ms    = g_last_rx ? (int64_t)(now - g_last_rx) : -1;
    out->unanswered_ms = g_unanswered ? (int64_t)(now - g_unanswered) : -1;
    pthread_mutex_unlock(&g_mu);
}

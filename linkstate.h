// SPDX-License-Identifier: GPL-2.0-or-later
/* linkstate.h — state of the path between bmcond and the radio module.
 *
 * bmcond drives exactly one module, so there is exactly one state.  The pump
 * and the transport's helper thread write it, the API thread reads it; every
 * function here is thread-safe.
 *
 * The kernel drivers bmcond replaces make this visible as `connection_state`
 * and `is_connected` in sysfs.  Without it nobody can tell a silent radio
 * from a dead connection: the PTY stays open either way.
 *
 * "up" means that the transport is connected to its peer (the HB-RF-ETH box
 * answers, TCP is connected, the USB or UART device is open) and, with
 * --start-app, that the module's application is running.  It does not prove
 * that the module still answers — see unanswered_ms.  With --bidcos/--hmip a
 * module that stops answering does not stay "up" for more than a few seconds.
 */

#ifndef BUSMATIC_LINKSTATE_H
#define BUSMATIC_LINKSTATE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    LINK_CONNECTING = 0,   /* not connected yet since bmcond started */
    LINK_STARTING,         /* connected, but the module is not ready for use */
    LINK_UP,
    LINK_DOWN,             /* connection lost, reconnecting */
} link_state_t;

struct link_info {
    link_state_t state;
    uint64_t since_ms;       /* time spent in this state */
    char     reason[96];     /* why the link is not up, "" if it is */
    unsigned losses;         /* how often an established link was lost */
    char     module[32];     /* last identification seen by bmcond itself */
    unsigned module_starts;  /* how often bmcond started the application */
    bool     client;         /* somebody holds the PTY open, or one of the two */
    int      bidcos_client;  /* with --bidcos/--hmip, one by one: 1 or 0, */
    int      hmip_client;    /* -1 = there is no such port */
    int64_t  last_rx_ms;     /* age of the last byte from the module, -1 = none yet */
    int64_t  unanswered_ms;  /* age of the oldest byte handed to the transport
                              * since the module last sent anything, -1 = none.
                              * A module that works answers every command, so a
                              * value that keeps growing means it is dead. */
    uint64_t rx_bytes;       /* module → client */
    uint64_t tx_bytes;       /* client → module */
    uint64_t rx_discarded;   /* from the module while nobody had the PTY open */
    uint64_t tx_discarded;   /* from the client while the link was not up */
};

/* reason may be NULL.  Entering the same state again keeps its start time. */
void link_set(link_state_t s, const char *reason);

/* Like link_set(), but only if the current state is `from` — for the pump,
 * which must not overwrite a loss reported by the transport's thread in the
 * meantime.  Returns true if the state was changed. */
bool link_move(link_state_t from, link_state_t to, const char *reason);

link_state_t link_get_state(void);
const char  *link_state_name(link_state_t s);

void link_note_client(bool present);
void link_note_ports(int bidcos_client, int hmip_client);
void link_note_module(const char *tag, bool started);

void link_count_rx(size_t passed, size_t discarded);
void link_count_tx(size_t passed, size_t discarded);

void link_get(struct link_info *out);

#endif

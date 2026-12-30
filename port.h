// SPDX-License-Identifier: GPL-2.0-or-later
/* port.h — a PTY that stands in for the serial device of a radio module.
 *
 * The client opens it through a symlink.  Nothing reports an open(), so
 * port_look_for_client() has to be called every now and then.  That the last
 * client has closed it shows up as POLLHUP on the master side.
 */

#ifndef BUSMATIC_PORT_H
#define BUSMATIC_PORT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <termios.h>

/* Bytes port_send() keeps for a client that does not read.  More than a busy
 * hour of radio traffic; a client that far behind is stuck. */
#define PORT_QUEUE_MAX  65536

struct port {
    /* set by the caller */
    const char *tag;            /* start of its log lines */
    const char *link_path;      /* the symlink */
    int         verbose;

    int         master_fd;      /* -1 = not open */
    char        slave_name[128];
    struct termios tio;         /* line settings a client finds */
    bool        published;      /* link_path exists */
    bool        client;         /* somebody has the slave side open */

    uint8_t    *queue;          /* port_send(): what the client did not take yet */
    size_t      queued;
    bool        overrun;        /* queue is full, frames are being dropped */
};

int   port_open(struct port *p);
void  port_close(struct port *p);           /* also removes the symlink */

/* Create the symlink.  The path is what clients wait for. */
void  port_publish(struct port *p);

/* poll() events of the master side, without waiting. */
short port_events(const struct port *p);

/* Returns true if somebody has opened the port since the last call. */
bool  port_look_for_client(struct port *p);

/* The last client is gone (POLLHUP): forget what it did not read. */
void  port_client_left(struct port *p);

/* Pass a frame on without ever waiting for the client.  What it does not take
 * right away is kept in order and written by port_flush() when poll() reports
 * POLLOUT.  Returns false if the frame was dropped as a whole, because nobody
 * is there or because the client has stopped reading. */
bool  port_send(struct port *p, const uint8_t *frame, size_t n);
void  port_flush(struct port *p);

#endif

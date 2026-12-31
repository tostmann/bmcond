// SPDX-License-Identifier: GPL-2.0-or-later
/* port.h — a PTY that stands in for the serial device of a radio module, or a
 * Unix socket for a client in another container.
 *
 * The client opens the PTY through a symlink.  Nothing reports an open(), so
 * port_look_for_client() has to be called every now and then.  That the last
 * client has closed it shows up as POLLHUP on the master side.
 *
 * A PTY exists only in the container that has made it.  With "unix:" in front of
 * the path there is a socket instead, and the same bytes run over it.  It has one
 * client at a time, too: the next one waits until the first has gone.
 */

#ifndef BUSMATIC_PORT_H
#define BUSMATIC_PORT_H

#include <poll.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>
#include <termios.h>

/* Bytes port_send() keeps for a client that does not read.  More than a busy
 * hour of radio traffic; a client that far behind is stuck. */
#define PORT_QUEUE_MAX  65536

struct port {
    /* set by the caller */
    const char *tag;            /* start of its log lines */
    const char *link_path;      /* the symlink, or "unix:" and the path of a socket */
    int         verbose;

    bool        open;           /* false = there is no such port */
    int         master_fd;      /* -1 = not open; socket: the client's connection */
    char        slave_name[128];
    struct termios tio;         /* line settings a client finds */
    bool        published;      /* link_path exists */
    bool        client;         /* somebody has the slave side open, or is connected */

    /* socket: */
    int         listen_fd;      /* while published */
    bool        waiting;        /* there is a second client, and the log says so */
    bool        refused;        /* the last try to let a client in has failed */

    uint8_t    *queue;          /* port_send(): what the client did not take yet */
    size_t      queued;
    bool        overrun;        /* queue is full, frames are being dropped */
};

/* The path of the socket, if `path` means one, or NULL. */
const char *port_socket_path(const char *path);

/* What is wrong with the path of a socket, or NULL. */
const char *port_socket_fault(const char *path);

/* Fails if a socket cannot be created later because of what is at its path now. */
int   port_open(struct port *p);
void  port_close(struct port *p);           /* also removes the symlink or socket */

/* Create the symlink or the socket.  The path is what clients wait for.  Returns
 * -1 if there is no socket.  A missing symlink is not an error: the client can open
 * the PTY itself. */
int   port_publish(struct port *p);

/* What poll() has to wait for.  If port_has_to_look() returns true, poll() will not
 * tell that there is a new client. */
struct pollfd port_pollfd(const struct port *p);
bool  port_has_to_look(const struct port *p);

/* poll() events of the master side or the connection, without waiting. */
short port_events(const struct port *p);

/* Returns true if somebody has opened the port since the last call. */
bool  port_look_for_client(struct port *p);

/* Read what the client has sent.  Returns 0 if there is nothing at the moment, and
 * -1 if the client is gone and nothing is left. */
ssize_t port_read(struct port *p, uint8_t *buf, size_t size, short revents);

/* The last client is gone: forget what it did not read. */
void  port_client_left(struct port *p);

/* Pass a frame on without ever waiting for the client.  What it does not take
 * right away is kept in order and written by port_flush() when poll() reports
 * POLLOUT.  Returns false if the frame was dropped as a whole, because nobody
 * is there or because the client has stopped reading. */
bool  port_send(struct port *p, const uint8_t *frame, size_t n);
void  port_flush(struct port *p);

#endif

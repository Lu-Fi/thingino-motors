/*
 * Optional WebSocket control (make WS=1, motors.ws_enabled): the listener and
 * its clients live in the daemon's poll loop and call the engine directly,
 * like the /dev/md handler. Frames and auth are those of the earlier
 * thingino-motors-websocket daemon, so its web UI works unchanged.
 */
#ifndef MOTORS_WS_LOOP_H
#define MOTORS_WS_LOOP_H

#ifdef MOTORS_WS

#include <poll.h>
#include <stdbool.h>

#include "engine.h"

#define MWS_MAX_FDS 13 /* listener + clients */

/* Read motors.ws_* from conf; returns 0 also when the listener is disabled. */
int mws_start(const char *conf, struct engine *e, void (*take_over)(void));
void mws_stop(void);
/* Fill up to MWS_MAX_FDS poll entries; returns how many. */
int mws_pollfds(struct pollfd *p);
/* p/n: the entries mws_pollfds() filled, with revents set. */
void mws_handle(const struct pollfd *p, int n, long now);
/* Timers: leases, pushes, keepalive, handshake deadlines. */
void mws_tick(long now);
/* ms until the next timer, -1 = none */
int mws_timeout(long now);
/* Another frontend took the axes: a WS close must not stop its move. */
void mws_drop_owner(void);

#endif
#endif

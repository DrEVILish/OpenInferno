/* relay.h - fail-closed IPv4 packet relay over an AF_UNIX socketpair for port F control daemons
 * (AOIP-05, dante-headamp-design §3.3). Part of OpenProSeries inferno-portd. Licence: GPL-3.0-or-later.
 */
#ifndef PORTD_RELAY_H
#define PORTD_RELAY_H

#include "net.h"

#include <stdint.h>

#define RELAY_MAX_UDP  16
#define RELAY_MAX_GRP  8
#define RELAY_MAX_Q    64
#define RELAY_TCP_MIN  50000
#define RELAY_TCP_MAX  59999

typedef struct relay relay_t;

typedef struct {
    int      open;
    uint16_t tcp_lo, tcp_hi;
    int      nudp, ngrp;
    uint64_t rx_pkts, tx_pkts, rx_drops, tx_denied;
} relay_stats_t;

relay_t *relay_new(net_t *n);
void     relay_free(relay_t *r);

/* Open a non-blocking AF_UNIX SOCK_SEQPACKET pair; attaches one end to r and returns the peer fd (>= 0),
 * or -1 if net_ready(n) is false or the relay is already open. */
int      relay_open_pair(relay_t *r);
/* Attach an already-open non-blocking fd (primarily for unit tests). Returns 0 or -1. */
int      relay_attach(relay_t *r, int fd);
/* Close the relay fd (peer sees EOF), drop all claims, and leave all relay-joined multicast groups. */
void     relay_close(relay_t *r);

int      relay_claim_tcp(relay_t *r, uint16_t lo, uint16_t hi);
void     relay_unclaim_tcp(relay_t *r);
int      relay_claim_udp(relay_t *r, uint16_t port);
int      relay_unclaim_udp(relay_t *r, uint16_t port);
int      relay_join(relay_t *r, uint32_t group);
int      relay_leave(relay_t *r, uint32_t group);

/* Non-blocking RX hook called by net_input() for unclaimed IPv4 TCP/UDP packets. */
void     relay_rx_ip(relay_t *r, const uint8_t *ip, int len);
/* Called from port_tick() after audio/clock work: drains bounded RX queue, reads up to 16 TX packets,
 * and closes fail-closed if !net_ready(n) or peer disconnected. */
void     relay_poll(relay_t *r, uint64_t now);
void     relay_get_stats(const relay_t *r, relay_stats_t *st);

#endif

/* relay.c - see relay.h. Part of OpenProSeries inferno-portd. Licence: GPL-3.0-or-later. */
#include "relay.h"
#include "util.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define RELAY_TX_BUDGET 16

struct relay {
    net_t   *n;
    int      fd;
    uint16_t tcp_lo, tcp_hi;
    uint16_t udp[RELAY_MAX_UDP];
    int      nudp;
    uint32_t grp[RELAY_MAX_GRP];
    int      ngrp;
    struct { uint8_t d[1500]; int len; } q[RELAY_MAX_Q];
    int      q_head, q_n;
    uint64_t rx_pkts, tx_pkts, rx_drops, tx_denied;
    uint64_t drop_log, deny_log;
};

static int reserved_udp_port(uint16_t port)
{
    switch (port) {
    case 0:
    case 319:  case 320:              /* PTP event / general */
    case 4440: case 4455:             /* ARC / flow control */
    case 5353:                        /* mDNS */
    case 8700: case 8702: case 8708:  /* info / ConMon portd */
    case 8800:                        /* CMC */
        return 1;
    default:
        return 0;
    }
}

static int reserved_mcast_group(uint32_t group)
{
    if ((group >> 28) != 0xE) return 1;            /* not IPv4 multicast 224.0.0.0/4 */
    if (group == IP4(224, 0, 0, 251)) return 1;    /* mDNS */
    if (group == IP4(224, 0, 1, 129)) return 1;    /* PTP */
    if ((group >> 24) == 239) return 1;            /* AoIP media multicast 239/8 */
    return 0;
}

static int has_udp(const relay_t *r, uint16_t port)
{
    for (int i = 0; i < r->nudp; i++)
        if (r->udp[i] == port) return 1;
    return 0;
}

static int has_grp(const relay_t *r, uint32_t group)
{
    for (int i = 0; i < r->ngrp; i++)
        if (r->grp[i] == group) return 1;
    return 0;
}

static void rx_trampoline(void *ctx, const uint8_t *ip, int len)
{
    relay_rx_ip((relay_t *)ctx, ip, len);
}

relay_t *relay_new(net_t *n)
{
    relay_t *r = calloc(1, sizeof(*r));
    r->n = n;
    r->fd = -1;
    net_set_relay(n, rx_trampoline, r);
    return r;
}

void relay_close(relay_t *r)
{
    if (!r) return;
    if (r->fd >= 0) {
        close(r->fd);
        r->fd = -1;
    }
    for (int i = 0; i < r->ngrp; i++)
        net_leave(r->n, r->grp[i]);
    r->ngrp = 0;
    r->nudp = 0;
    r->tcp_lo = r->tcp_hi = 0;
    r->q_head = r->q_n = 0;
}

void relay_free(relay_t *r)
{
    if (!r) return;
    net_set_relay(r->n, NULL, NULL);
    relay_close(r);
    free(r);
}

static int set_nonblock(int fd)
{
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl < 0) return -1;
    return fcntl(fd, F_SETFL, fl | O_NONBLOCK);
}

int relay_attach(relay_t *r, int fd)
{
    if (!r || fd < 0 || r->fd >= 0 || !net_ready(r->n)) return -1;
    if (set_nonblock(fd) != 0) return -1;
    r->fd = fd;
    r->q_head = r->q_n = 0;
    return 0;
}

int relay_open_pair(relay_t *r)
{
    if (!r || r->fd >= 0 || !net_ready(r->n)) return -1;
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET, 0, sv) != 0) return -1;
    if (set_nonblock(sv[0]) != 0 || set_nonblock(sv[1]) != 0) {
        close(sv[0]); close(sv[1]);
        return -1;
    }
    r->fd = sv[0];
    r->q_head = r->q_n = 0;
    return sv[1];
}

int relay_claim_tcp(relay_t *r, uint16_t lo, uint16_t hi)
{
    if (!r || r->fd < 0 || !net_ready(r->n)) return -1;
    if (lo < RELAY_TCP_MIN || hi > RELAY_TCP_MAX || lo > hi) return -1;
    r->tcp_lo = lo;
    r->tcp_hi = hi;
    return 0;
}

void relay_unclaim_tcp(relay_t *r)
{
    if (!r) return;
    r->tcp_lo = r->tcp_hi = 0;
}

int relay_claim_udp(relay_t *r, uint16_t port)
{
    if (!r || r->fd < 0 || !net_ready(r->n)) return -1;
    if (reserved_udp_port(port) || net_udp_is_bound(r->n, port)) return -1;
    if (has_udp(r, port)) return 0;
    if (r->nudp >= RELAY_MAX_UDP) return -1;
    r->udp[r->nudp++] = port;
    return 0;
}

int relay_unclaim_udp(relay_t *r, uint16_t port)
{
    if (!r) return -1;
    for (int i = 0; i < r->nudp; i++) {
        if (r->udp[i] == port) {
            r->udp[i] = r->udp[--r->nudp];
            return 0;
        }
    }
    return -1;
}

int relay_join(relay_t *r, uint32_t group)
{
    if (!r || r->fd < 0 || !net_ready(r->n)) return -1;
    if (reserved_mcast_group(group)) return -1;
    if (has_grp(r, group)) return 0;
    if (r->ngrp >= RELAY_MAX_GRP) return -1;
    r->grp[r->ngrp++] = group;
    net_join(r->n, group);
    return 0;
}

int relay_leave(relay_t *r, uint32_t group)
{
    if (!r) return -1;
    for (int i = 0; i < r->ngrp; i++) {
        if (r->grp[i] == group) {
            r->grp[i] = r->grp[--r->ngrp];
            net_leave(r->n, group);
            return 0;
        }
    }
    return -1;
}

static int rx_allowed(const relay_t *r, const uint8_t *ip, int len)
{
    if (r->fd < 0 || !net_ready(r->n) || len < 20 || len > 1500) return 0;
    int ihl = (ip[0] & 15) * 4;
    if ((ip[0] >> 4) != 4 || ihl < 20 || ihl > len) return 0;
    uint8_t proto = ip[9];
    uint32_t dip = get32(ip + 16);
    uint32_t myip = net_ip(r->n);
    const uint8_t *pl = ip + ihl;
    int plen = len - ihl;

    if (proto == 6) {
        if (dip != myip || plen < 20 || !r->tcp_lo) return 0;
        uint16_t dport = get16(pl + 2);
        return dport >= r->tcp_lo && dport <= r->tcp_hi;
    }
    if (proto == 17) {
        if (plen < 8) return 0;
        uint16_t dport = get16(pl + 2);
        if (reserved_udp_port(dport) || !has_udp(r, dport)) return 0;
        if (dip == myip || dip == 0xFFFFFFFFu) return 1;
        uint32_t mask = net_mask(r->n);
        if (mask && (dip | mask) == 0xFFFFFFFFu) return 1;
        if ((dip >> 28) == 0xE && has_grp(r, dip)) return 1;
        return 0;
    }
    return 0;
}

void relay_rx_ip(relay_t *r, const uint8_t *ip, int len)
{
    if (!r || !rx_allowed(r, ip, len)) return;
    if (r->q_n >= RELAY_MAX_Q) {
        r->rx_drops++;
        uint64_t now = g_now();
        if (!r->drop_log || now - r->drop_log >= 5000000000ull) {
            LOGW("relay: RX queue full (%d), dropped %llu packet(s)", RELAY_MAX_Q, (unsigned long long)r->rx_drops);
            r->drop_log = now;
        }
        return;
    }
    int slot = (r->q_head + r->q_n) % RELAY_MAX_Q;
    memcpy(r->q[slot].d, ip, (size_t)len);
    r->q[slot].len = len;
    r->q_n++;
}

static int tx_allowed(const relay_t *r, const uint8_t *ip, int len, uint32_t *out_dip, int *out_tot)
{
    if (len < 20 || len > 1500) return 0;
    int ihl = (ip[0] & 15) * 4;
    if ((ip[0] >> 4) != 4 || ihl < 20 || ihl > len) return 0;
    int tot = get16(ip + 2);
    if (tot < ihl || tot > len || tot > 1500) return 0;
    if (get16(ip + 6) & 0x3FFF) return 0;           /* fragments forbidden */
    if (inet_csum(ip, ihl, 0) != 0) return 0;
    uint32_t sip = get32(ip + 12), dip = get32(ip + 16);
    if (sip != net_ip(r->n) || dip == 0) return 0;  /* never spoof source IP */
    uint8_t proto = ip[9];
    const uint8_t *pl = ip + ihl;
    int plen = tot - ihl;

    if (proto == 6) {
        if (plen < 20 || !r->tcp_lo) return 0;
        if ((dip >> 28) == 0xE || dip == 0xFFFFFFFFu) return 0;
        uint16_t sport = get16(pl);
        if (sport < r->tcp_lo || sport > r->tcp_hi) return 0;
        *out_dip = dip; *out_tot = tot;
        return 1;
    }
    if (proto == 17) {
        if (plen < 8) return 0;
        uint16_t sport = get16(pl);
        if (reserved_udp_port(sport) || !has_udp(r, sport)) return 0;
        if ((dip >> 28) == 0xE && (reserved_mcast_group(dip) || !has_grp(r, dip))) return 0;
        *out_dip = dip; *out_tot = tot;
        return 1;
    }
    return 0;
}

void relay_poll(relay_t *r, uint64_t now)
{
    if (!r || r->fd < 0) return;
    /* Fail closed if port F is down / lost IP */
    if (!net_ready(r->n)) {
        LOGW("relay: port F not ready; closing relay fail-closed");
        relay_close(r);
        return;
    }
    /* Drain queued RX packets to peer */
    while (r->q_n > 0) {
        int slot = r->q_head;
        ssize_t w = send(r->fd, r->q[slot].d, (size_t)r->q[slot].len, MSG_DONTWAIT | MSG_NOSIGNAL);
        if (w < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            LOGI("relay: peer disconnected on send (%s); clearing claims", strerror(errno));
            relay_close(r);
            return;
        }
        r->q_head = (r->q_head + 1) % RELAY_MAX_Q;
        r->q_n--;
        r->rx_pkts++;
    }
    /* Read bounded TX packets from peer */
    uint8_t buf[1500];
    for (int i = 0; i < RELAY_TX_BUDGET && r->fd >= 0; i++) {
        ssize_t n = recv(r->fd, buf, sizeof(buf), MSG_DONTWAIT);
        if (n == 0) {
            LOGI("relay: peer closed socketpair; clearing claims");
            relay_close(r);
            return;
        }
        if (n < 0) {
            if (errno == EINTR) { i--; continue; }
            if (errno == EAGAIN || errno == EWOULDBLOCK) break;
            LOGI("relay: peer error on recv (%s); clearing claims", strerror(errno));
            relay_close(r);
            return;
        }
        uint32_t dip = 0;
        int tot = 0;
        if (!tx_allowed(r, buf, (int)n, &dip, &tot)) {
            r->tx_denied++;
            if (!r->deny_log || now - r->deny_log >= 5000000000ull) {
                LOGW("relay: denied unclaimed or invalid TX packet (denied=%llu)", (unsigned long long)r->tx_denied);
                r->deny_log = now;
            }
            continue;
        }
        if (net_ip_send_raw(r->n, dip, buf, tot) == 0) r->tx_pkts++;
    }
}

void relay_get_stats(const relay_t *r, relay_stats_t *st)
{
    memset(st, 0, sizeof(*st));
    if (!r) return;
    st->open = r->fd >= 0;
    st->tcp_lo = r->tcp_lo;
    st->tcp_hi = r->tcp_hi;
    st->nudp = r->nudp;
    st->ngrp = r->ngrp;
    st->rx_pkts = r->rx_pkts;
    st->tx_pkts = r->tx_pkts;
    st->rx_drops = r->rx_drops;
    st->tx_denied = r->tx_denied;
}

#include "../src/relay.h"
#include <errno.h>
#include <sys/socket.h>
#include <unistd.h>
/* Incoming IPv4 bounds and UDP checksum regressions. Licence: GPL-3.0-or-later. */
#include "test.h"
#include "../src/fpga_model.h"
#include "../src/net.h"
#include "../src/util.h"

static int received;
static void on_udp(void *ctx, uint32_t sip, uint16_t sport, uint32_t dip, uint16_t dport,
                   const uint8_t *d, int len, const stamp_t *ts)
{
    (void)ctx; (void)sip; (void)sport; (void)dip; (void)dport; (void)d; (void)len; (void)ts;
    CHECK(len == 3 && !memcmp(d, "abc", 3));
    received++;
}

static void ipv4(uint8_t *f, int size, uint8_t proto)
{
    memset(f, 0, (size_t)size);
    put16(f + 12, 0x0800); f[14] = 0x45;
    put16(f + 16, (uint16_t)(size - 14));
    f[22] = 64; f[23] = proto;
    put32(f + 26, IP4(192, 168, 1, 3)); put32(f + 30, IP4(192, 168, 1, 2));
    put16(f + 24, inet_csum(f + 14, 20, 0));
}


static int build_ip_tcp(uint8_t *ip, uint32_t sip, uint32_t dip, uint16_t sport, uint16_t dport, const char *pay)
{
    int plen = (int)strlen(pay);
    int tot = 20 + 20 + plen;
    memset(ip, 0, (size_t)tot);
    ip[0] = 0x45; put16(ip + 2, (uint16_t)tot); ip[8] = 64; ip[9] = 6;
    put32(ip + 12, sip); put32(ip + 16, dip);
    put16(ip + 10, inet_csum(ip, 20, 0));
    uint8_t *t = ip + 20;
    put16(t, sport); put16(t + 2, dport); t[12] = 0x50; t[13] = 0x02; /* SYN */
    memcpy(t + 20, pay, (size_t)plen);
    return tot;
}

static int build_ip_udp(uint8_t *ip, uint32_t sip, uint32_t dip, uint16_t sport, uint16_t dport, const char *pay)
{
    int plen = (int)strlen(pay);
    int ulen = 8 + plen;
    int tot = 20 + ulen;
    memset(ip, 0, (size_t)tot);
    ip[0] = 0x45; put16(ip + 2, (uint16_t)tot); ip[8] = 64; ip[9] = 17;
    put32(ip + 12, sip); put32(ip + 16, dip);
    put16(ip + 10, inet_csum(ip, 20, 0));
    uint8_t *u = ip + 20;
    put16(u, sport); put16(u + 2, dport); put16(u + 4, (uint16_t)ulen);
    memcpy(u + 8, pay, (size_t)plen);
    return tot;
}

static void inject_eth_ip(net_t *n, const uint8_t *ip, int iplen)
{
    uint8_t f[1514];
    memset(f, 0, 14);
    f[12] = 0x08; f[13] = 0x00;
    memcpy(f + 14, ip, (size_t)iplen);
    stamp_t ts = { 0 };
    net_input(n, f, 14 + iplen, &ts);
}

static void test_relay(void)
{
    uint8_t mac[6] = { 2, 0, 0, 0, 0, 2 };
    model_cfg_t mc = { 0 };
    mc.id = 2; mc.port_base = 0x1000; mc.clock_base = 0x1000; mc.dclk_base = 0xffffffff; mc.cs2k_base = 0xffffffff; mc.phy_fd = -1;
    hw_t *h = model_open(&mc);
    net_t *n = net_new(h, mac);
    uint32_t myip = IP4(10, 0, 0, 1), peerip = IP4(10, 0, 0, 2), mgrp = IP4(224, 0, 0, 232);
    net_set_ip(n, myip, IP4(255, 255, 255, 0), 0);
    received = 0;
    CHECK(net_udp_bind(n, 4440, on_udp, NULL) == 4440);
    CHECK(net_udp_bind(n, 9999, on_udp, NULL) == 9999);
    relay_t *r = relay_new(n);
    relay_stats_t st;

    TEST("relay: fail-closed when closed, and reserved portd ports / multicast groups refused at claim time");
    CHECK(relay_claim_tcp(r, 50000, 50999) == -1);   /* closed */
    int peer = relay_open_pair(r);
    CHECK(peer >= 0);
    CHECK(relay_open_pair(r) == -1);                 /* already open */
    static const uint16_t reserved[] = { 0, 319, 320, 4440, 4455, 5353, 8700, 8702, 8708, 8800, 9999 };
    for (size_t i = 0; i < sizeof(reserved) / sizeof(reserved[0]); i++)
        CHECKF(relay_claim_udp(r, reserved[i]) == -1, "reserved/bound udp %u must be refused", reserved[i]);
    CHECK(relay_claim_tcp(r, 80, 90) == -1);
    CHECK(relay_claim_tcp(r, 50010, 50000) == -1);
    CHECK(relay_join(r, IP4(224, 0, 0, 251)) == -1);  /* mDNS */
    CHECK(relay_join(r, IP4(224, 0, 1, 129)) == -1);  /* PTP */
    CHECK(relay_join(r, IP4(239, 255, 1, 1)) == -1);  /* AoIP media */
    CHECK(relay_join(r, peerip) == -1);               /* unicast */

    TEST("relay: fail-closed denial on unclaimed RX and unclaimed/spoofed/ICMP TX");
    uint8_t pkt[256], rxbuf[1500];
    int l = build_ip_tcp(pkt, peerip, myip, 49280, 50010, "hi");
    inject_eth_ip(n, pkt, l);
    l = build_ip_udp(pkt, peerip, myip, 8705, 8705, "mbc");
    inject_eth_ip(n, pkt, l);
    relay_poll(r, 1000000000ull);
    CHECK(recv(peer, rxbuf, sizeof(rxbuf), MSG_DONTWAIT) < 0 && (errno == EAGAIN || errno == EWOULDBLOCK));

    /* unclaimed TCP TX, unclaimed UDP TX, spoofed SIP TX, ICMP TX: all denied */
    l = build_ip_tcp(pkt, myip, peerip, 50010, 49280, "t1");
    CHECK(send(peer, pkt, (size_t)l, 0) == l);
    l = build_ip_udp(pkt, myip, peerip, 8705, 8705, "u1");
    CHECK(send(peer, pkt, (size_t)l, 0) == l);
    l = build_ip_tcp(pkt, IP4(10, 0, 0, 99), peerip, 50010, 49280, "spoof");
    CHECK(send(peer, pkt, (size_t)l, 0) == l);
    uint8_t icmp[28]; memset(icmp, 0, sizeof(icmp));
    icmp[0] = 0x45; put16(icmp + 2, 28); icmp[8] = 64; icmp[9] = 1;
    put32(icmp + 12, myip); put32(icmp + 16, peerip);
    put16(icmp + 10, inet_csum(icmp, 20, 0));
    CHECK(send(peer, icmp, sizeof(icmp), 0) == (ssize_t)sizeof(icmp));
    relay_poll(r, 2000000000ull);
    relay_get_stats(r, &st);
    CHECKF(st.tx_denied == 4 && st.tx_pkts == 0 && st.rx_pkts == 0,
           "denied=%llu tx=%llu rx=%llu", (unsigned long long)st.tx_denied,
           (unsigned long long)st.tx_pkts, (unsigned long long)st.rx_pkts);

    TEST("relay: claimed TCP, UDP and multicast round-trip; portd-bound UDP never leaked to relay");
    CHECK(relay_claim_tcp(r, 50000, 50999) == 0);
    CHECK(relay_claim_udp(r, 8705) == 0);
    CHECK(relay_join(r, mgrp) == 0);
    /* claimed TCP RX */
    l = build_ip_tcp(pkt, peerip, myip, 49280, 50010, "scp");
    inject_eth_ip(n, pkt, l);
    /* out-of-range TCP RX (51000) must NOT be forwarded */
    int l2 = build_ip_tcp(pkt, peerip, myip, 49280, 51000, "nope");
    inject_eth_ip(n, pkt, l2);
    /* claimed multicast UDP RX */
    int l3 = build_ip_udp(pkt, peerip, mgrp, 8705, 8705, "mbc");
    inject_eth_ip(n, pkt, l3);
    /* portd-bound ARC UDP 4440 goes to portd only, never relay */
    int l4 = build_ip_udp(pkt, peerip, myip, 12345, 4440, "abc");
    inject_eth_ip(n, pkt, l4);
    CHECK(received == 1);
    relay_poll(r, 3000000000ull);
    ssize_t rn = recv(peer, rxbuf, sizeof(rxbuf), MSG_DONTWAIT);
    CHECKF(rn == l && rxbuf[9] == 6 && get16(rxbuf + 22) == 50010, "tcp rx rn=%zd", rn);
    rn = recv(peer, rxbuf, sizeof(rxbuf), MSG_DONTWAIT);
    CHECKF(rn == l3 && rxbuf[9] == 17 && get16(rxbuf + 22) == 8705, "udp mcast rx rn=%zd", rn);
    CHECK(recv(peer, rxbuf, sizeof(rxbuf), MSG_DONTWAIT) < 0 && (errno == EAGAIN || errno == EWOULDBLOCK));

    /* claimed TCP + UDP multicast TX accepted; unclaimed UDP 8706 denied */
    l = build_ip_tcp(pkt, myip, peerip, 50010, 49280, "tx1");
    CHECK(send(peer, pkt, (size_t)l, 0) == l);
    l = build_ip_udp(pkt, myip, mgrp, 8705, 8705, "tx2");
    CHECK(send(peer, pkt, (size_t)l, 0) == l);
    l = build_ip_udp(pkt, myip, peerip, 8706, 8706, "bad");
    CHECK(send(peer, pkt, (size_t)l, 0) == l);
    relay_poll(r, 4000000000ull);
    relay_get_stats(r, &st);
    CHECKF(st.rx_pkts == 2 && st.tx_pkts == 2 && st.tx_denied == 5,
           "rx=%llu tx=%llu denied=%llu", (unsigned long long)st.rx_pkts,
           (unsigned long long)st.tx_pkts, (unsigned long long)st.tx_denied);

    TEST("relay: bounded 64-packet RX queue drops overflow without stalling");
    l = build_ip_tcp(pkt, peerip, myip, 49280, 50020, "q");
    for (int i = 0; i < RELAY_MAX_Q + 6; i++) inject_eth_ip(n, pkt, l);
    relay_get_stats(r, &st);
    CHECKF(st.rx_drops == 6, "rx_drops=%llu (want 6)", (unsigned long long)st.rx_drops);
    relay_poll(r, 5000000000ull);
    for (int i = 0; i < RELAY_MAX_Q; i++) CHECK(recv(peer, rxbuf, sizeof(rxbuf), MSG_DONTWAIT) == l);

    TEST("relay: socketpair disconnect clears all claims and allows clean reopen");
    close(peer);
    relay_poll(r, 6000000000ull);
    relay_get_stats(r, &st);
    CHECKF(!st.open && st.tcp_lo == 0 && st.nudp == 0 && st.ngrp == 0,
           "after disconnect: open=%d tcp_lo=%u nudp=%d ngrp=%d", st.open, st.tcp_lo, st.nudp, st.ngrp);

    TEST("relay: port F down (!net_ready) closes relay fail-closed; peer sees EOF");
    peer = relay_open_pair(r);
    CHECK(peer >= 0 && relay_claim_tcp(r, 50000, 50999) == 0);
    net_set_ip(n, 0, 0, 0);
    relay_poll(r, 7000000000ull);
    relay_get_stats(r, &st);
    CHECK(!st.open && st.tcp_lo == 0);
    CHECK(recv(peer, rxbuf, sizeof(rxbuf), MSG_DONTWAIT) == 0);   /* EOF */
    close(peer);
    CHECK(relay_open_pair(r) == -1);   /* refused while port F down */

    relay_free(r);
    net_free(n);
    h->ops->close(h);
}

int main(void)
{
    model_cfg_t cfg = {0}; cfg.phy_fd = -1;
    hw_t *h = model_open(&cfg);
    const uint8_t mac[6] = {2, 0, 0, 0, 0, 1};
    net_t *n = net_new(h, mac);
    net_set_ip(n, IP4(192, 168, 1, 2), IP4(255, 255, 255, 0), 0);
    CHECK(net_udp_bind(n, 5555, on_udp, NULL) == 5555);
    stamp_t ts = {0}; uint8_t f[1600]; net_stats_t stats;
    TEST("oversized ICMP is rejected before reading its payload");
    ipv4(f, sizeof(f), 1); f[34] = 8;
    net_input(n, f, sizeof(f), &ts);
    net_get_stats(n, &stats); CHECK(stats.icmp == 0);
    TEST("maximum-sized IPv4 ICMP remains supported");
    ipv4(f, 1514, 1); f[34] = 8;
    net_input(n, f, 1514, &ts);
    net_get_stats(n, &stats); CHECK(stats.icmp == 1);
    TEST("INF-03: ICMP echo ignores broadcast/multicast dip and spoofed/broadcast/self sip");
    static const struct { uint32_t sip, dip; } bad_icmp[] = {
        { IP4(192, 168, 1, 3), IP4(192, 168, 1, 255) },
        { IP4(192, 168, 1, 3), 0xFFFFFFFFu },
        { IP4(192, 168, 1, 3), IP4(224, 0, 0, 1) },
        { 0u,                  IP4(192, 168, 1, 2) },
        { 0xFFFFFFFFu,         IP4(192, 168, 1, 2) },
        { IP4(192, 168, 1, 255), IP4(192, 168, 1, 2) },
        { IP4(224, 0, 0, 1),   IP4(192, 168, 1, 2) },
        { IP4(127, 0, 0, 1),   IP4(192, 168, 1, 2) },
        { IP4(192, 168, 1, 2), IP4(192, 168, 1, 2) },
    };
    for (size_t i = 0; i < ARRAY_LEN(bad_icmp); i++) {
        ipv4(f, 64, 1); f[34] = 8;
        put32(f + 26, bad_icmp[i].sip); put32(f + 30, bad_icmp[i].dip);
        put16(f + 24, 0); put16(f + 24, inet_csum(f + 14, 20, 0));
        net_input(n, f, 64, &ts);
        net_get_stats(n, &stats);
        CHECKF(stats.icmp == 1, "bad ICMP case %zu answered (icmp=%llu)", i, (unsigned long long)stats.icmp);
    }
    TEST("valid odd-length UDP, corrupt UDP, and optional zero checksum");
    ipv4(f, 45, 17);
    uint8_t *u = f + 34;
    put16(u, 5000); put16(u + 2, 5555); put16(u + 4, 11);
    memcpy(u + 8, "abc", 3);
    uint32_t sip = get32(f + 26), dip = get32(f + 30);
    uint32_t ps = (sip >> 16) + (sip & 65535) + (dip >> 16) + (dip & 65535) + 17 + 11;
    uint16_t sum = inet_csum(u, 11, ps); put16(u + 6, sum ? sum : 65535);
    net_input(n, f, 45, &ts); CHECK(received == 1);
    u[8] ^= 1;
    net_input(n, f, 45, &ts); CHECK(received == 1);
    u[8] ^= 1;
    put16(u + 6, 0);
    net_input(n, f, 45, &ts); CHECK(received == 2);
    TEST("malformed IPv4/UDP lengths, header checksum and fragments never reach a callback");
    uint8_t good[45]; memcpy(good, f, sizeof(good));
    for (int i = 0; i < 9; i++) {
        memcpy(f, good, sizeof(good));
        int len = 45;
        switch (i) {
        case 0: len = 33; break;                         /* incomplete IP header */
        case 1: put16(f + 16, 19); break;               /* total below IHL */
        case 2: len = 44; break;                       /* IP payload missing */
        case 3: f[14] = 0x44; break;                   /* IHL below minimum */
        case 4: f[14] = 0x4f; break;                   /* options missing */
        case 5: f[22] ^= 1; break;                     /* bad IP checksum */
        case 6: put16(f + 20, 0x2000); break;          /* more fragments */
        case 7: put16(f + 38, 7); break;               /* UDP length below header */
        case 8: put16(f + 38, 12); break;              /* UDP length beyond IP payload */
        }
        if (i == 1 || i == 3 || i == 6) {
            put16(f + 24, 0); put16(f + 24, inet_csum(f + 14, 20, 0));
        }
        net_input(n, f, len, &ts); CHECKF(received == 2, "malformed case %d dispatched", i);
    }
    TEST("IPv4 options do not shift the UDP callback payload incorrectly");
    ipv4(f, 49, 17); f[14] = 0x46;
    memcpy(f + 38, good + 34, 11);
    put16(f + 24, 0); put16(f + 24, inet_csum(f + 14, 24, 0));
    net_input(n, f, 49, &ts); CHECK(received == 3);
    net_free(n); h->ops->close(h);
    test_relay();
    return t_done("test_net");
}

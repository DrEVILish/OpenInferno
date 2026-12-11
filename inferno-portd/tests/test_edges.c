/* Failure-path regressions for control, flows and persistence. Licence: GPL-3.0-or-later. */
#include "test.h"
#include "../src/ctl.h"
#include "../src/daemon.h"
#include "../src/fpga_model.h"
#include "../src/ptp.h"
#include "../src/regs.h"
#include "../src/util.h"
#include <errno.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
int settings_apply_line(port_t *p, const char *line, int at_start);

static uint64_t now = 5000000000ull;
static uint64_t vnow(void) { return now; }
static port_t p;
static void setup(void)
{
    port_defaults(&p); p.cfg_ip = IP4(192, 0, 2, 10);
    model_cfg_t m = {0}; m.phy_fd = -1; m.maxlat = 3;
    m.port_base = m.clock_base = 0x1000; m.dclk_base = m.cs2k_base = 0xffffffffu;
    portd_opts_t o = {0}; o.log_sync = -2;
    CHECK(portd_start(&p, model_open(&m), &o) == 0);
}
static void teardown(void)
{
    p.state_path[0] = 0;
    portd_stop(&p); p.hw->ops->close(p.hw);
}
static int request(int nch, int fpp, int port, int *code)
{
    uint8_t q[600], out[64]; uint16_t ch[MAXFCH];
    for (int i = 0; i < MAXFCH; i++) ch[i] = (uint16_t)(i + 1);
    int n = fc_build_request(&p, 1, 48000, 24, (uint16_t)fpp, ch, nch, (uint16_t)port, "edge", q, sizeof(q));
    int r = flowctl_handle(&p, p.cfg_ip, q, n, out, sizeof(out));
    CHECK(r >= RR_HDR);
    *code = r >= RR_HDR ? get16(out + 8) : 0;
    return *code == 1 && r >= RR_HDR + 6 ? (int)get32(out + 10) : -1;
}
static void test_reused_flow_budget(void)
{
    TEST("reused destination: over-budget fpp update is rejected without mutation"); setup();
    int code, a = request(32, 32, 50000, &code), b = request(32, 32, 50001, &code);
    CHECK(a >= 0 && b >= 0);
    if (a >= 0 && b >= 0) {
        request(32, 2, 50000, &code); CHECK(code == 1);
        request(32, 2, 50001, &code);
        CHECK(code == 0x0315); CHECK(p.tx[b].fpp == 32);
        CHECK(tx_load_bps(&p, 0, 0, 0) <= TX_BUDGET_BPS);
    }
    teardown();
}
static void test_handle_update_budget(void)
{
    TEST("handle update: increasing channel count cannot exceed the link budget"); setup();
    int code, first = -1;
    for (int i = 0; i < NTXF; i++) {
        int f = request(1, 8, 50000 + i, &code); CHECK(f >= 0);
        if (!i) first = f;
    }
    if (first >= 0) {
        uint8_t body[8 + 2 * MAXFCH], q[128], out[64];
        put32(body, (uint32_t)first); put16(body + 4, p.tx[first].cookie); put16(body + 6, MAXFCH);
        for (int i = 0; i < MAXFCH; i++) put16(body + 8 + i * 2, (uint16_t)(i + 1));
        int n = rr_make(q, DBCP1, 2, 0x0102, 0, body, sizeof(body));
        CHECK(flowctl_handle(&p, p.cfg_ip, q, n, out, sizeof(out)) >= RR_HDR);
        CHECK(get16(out + 8) == 0x0315); CHECK(p.tx[first].nch == 1);
        CHECK(tx_load_bps(&p, 0, 0, 0) <= TX_BUDGET_BPS);
    }
    teardown();
}
static void test_save_failure(void)
{
    TEST("buffered write failure preserves the previous state file"); setup();
    char dir[] = "/tmp/openinferno-save-XXXXXX", tmp[300];
    CHECK(mkdtemp(dir) != NULL);
    snprintf(p.state_path, sizeof(p.state_path), "%s/state", dir);
    FILE *f = fopen(p.state_path, "w"); CHECK(f != NULL);
    if (f) { fputs("old", f); fclose(f); }
    snprintf(tmp, sizeof(tmp), "%s.tmp", p.state_path);
    CHECK(symlink("/dev/full", tmp) == 0);
    CHECK(settings_save(&p) == -1);
    char old[4] = {0}; f = fopen(p.state_path, "r"); CHECK(f != NULL);
    if (f) { CHECK(fread(old, 1, 3, f) == 3); fclose(f); }
    CHECK(!strcmp(old, "old"));
    unlink(tmp); unlink(p.state_path); rmdir(dir); teardown();
}
static void test_save_retry(void)
{
    TEST("a failed save stays dirty and succeeds after the directory becomes available"); setup();
    char dir[] = "/tmp/openinferno-retry-XXXXXX", parent[256]; CHECK(mkdtemp(dir) != NULL);
    snprintf(parent, sizeof(parent), "%s/later", dir);
    snprintf(p.state_path, sizeof(p.state_path), "%s/state", parent);
    p.dirty = 1; p.next_save = 0; port_tick(&p, now);
    CHECK(p.dirty);
    CHECK(mkdir(parent, 0700) == 0);
    now += 2000000000ull; port_tick(&p, now);
    CHECK(access(p.state_path, F_OK) == 0); CHECK(!p.dirty);
    unlink(p.state_path); rmdir(parent); rmdir(dir); teardown();
}
static void arp(const uint8_t mac[6])
{
    uint8_t f[42] = {0}; stamp_t ts = {0};
    memcpy(f, p.mac, 6); memcpy(f + 6, mac, 6); put16(f + 12, 0x0806);
    put16(f + 14, 1); put16(f + 16, 0x0800); f[18] = 6; f[19] = 4; put16(f + 20, 2);
    memcpy(f + 22, mac, 6); put32(f + 28, p.cfg_ip); put32(f + 38, p.cfg_ip);
    /* The requester helper uses this port's IP as the receiver IP; use an actual peer instead. */
    put32(f + 28, IP4(192, 0, 2, 11));
    net_input(p.net, f, sizeof(f), &ts);
}
static void test_mac_refresh(void)
{
    TEST("ARP changes update the MAC programmed for an active flow"); setup();
    const uint8_t a[6] = {2, 0, 0, 0, 0, 1}, b[6] = {2, 0, 0, 0, 0, 2};
    arp(a);
    uint8_t q[600], out[64]; uint16_t ch = 1;
    int n = fc_build_request(&p, 1, 48000, 24, 8, &ch, 1, 50000, "edge", q, sizeof(q));
    put32(q + get16(q + RR_HDR + 14) + 4, IP4(192, 0, 2, 11));
    CHECK(flowctl_handle(&p, IP4(192, 0, 2, 11), q, n, out, sizeof(out)) == RR_HDR + 6);
    int f = (int)get32(out + RR_HDR); CHECK(f >= 0 && f < NTXF);
    if (f >= 0 && f < NTXF) {
        CHECK(p.tx[f].programmed); CHECK(tbl_read(p.hw, TBL_TX(f, 2)) == get32(a + 2));
        arp(b); txflows_tick(&p, now);
        uint8_t learned[6]; CHECK(net_mac_of(p.net, IP4(192, 0, 2, 11), learned));
        CHECK(!memcmp(learned, b, 6)); CHECK(tbl_read(p.hw, TBL_TX(f, 2)) == get32(b + 2));
    }
    teardown();
}
static void test_control_backpressure(void)
{
    TEST("slow control reader receives one complete reply per executed command"); setup();
    char dir[] = "/tmp/openinferno-ctl-XXXXXX", path[108]; CHECK(mkdtemp(dir) != NULL);
    snprintf(path, sizeof(path), "%s/control", dir);
    ctl_t c; CHECK(ctl_listen(&c, path) == 0);
    int fd[2]; CHECK(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, fd) == 0);
    int small = 1024; CHECK(setsockopt(fd[0], SOL_SOCKET, SO_SNDBUF, &small, sizeof(small)) == 0);
    c.cl[0].fd = fd[0];
    char commands[1400]; for (int i = 0; i < 200; i++) memcpy(commands + 7 * i, "status\n", 7);
    CHECK(write(fd[1], commands, sizeof(commands)) == (ssize_t)sizeof(commands));
    ctl_poll(&c, &p);
    int replies = 0, state = 0;
    for (int i = 0; i < 500; i++) {
        char out[4096]; ssize_t len;
        while ((len = read(fd[1], out, sizeof(out))) > 0)
            for (ssize_t j = 0; j < len; j++) {
                if (out[j] == "ok\n"[state]) { if (++state == 3) { replies++; state = 0; } }
                else state = out[j] == 'o' ? 1 : 0;
            }
        ctl_poll(&c, &p);
    }
    CHECKF(replies == 200, "received %d of 200 replies", replies);
    close(fd[1]); ctl_close(&c); rmdir(dir); teardown();
}
static void test_control_eof(void)
{
    TEST("control peer half-close delivers complete commands and discards incomplete ones"); setup();
    char dir[] = "/tmp/openinferno-eof-XXXXXX", path[108]; CHECK(mkdtemp(dir) != NULL);
    snprintf(path, sizeof(path), "%s/control", dir);
    for (int complete = 0; complete < 2; complete++) {
        ctl_t c; CHECK(ctl_listen(&c, path) == 0);
        int fd[2]; CHECK(socketpair(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0, fd) == 0);
        c.cl[0].fd = fd[0];
        const char *cmd = complete ? "status\n" : "sta";
        CHECK(write(fd[1], cmd, strlen(cmd)) == (ssize_t)strlen(cmd));
        CHECK(shutdown(fd[1], SHUT_WR) == 0);
        ctl_poll(&c, &p); ctl_poll(&c, &p);
        CHECK(c.cl[0].fd == -1);
        char out[16384] = ""; ssize_t n = read(fd[1], out, sizeof(out) - 1);
        if (complete) CHECK(n > 0 && strstr(out, "ok\n"));
        else CHECK(n == 0);
        close(fd[1]); ctl_close(&c);
    }
    rmdir(dir); teardown();
}

static void test_control_errors(void)
{
    TEST("invalid subscriptions and refused multicast commands report errors"); setup();
    char out[256];
    CHECK(ctl_exec(&p, "sub 0 01@peer", out, sizeof(out)) == -1);
    CHECK(!strncmp(out, "err ", 4));
    CHECK(ctl_exec(&p, "mcast 0 1", out, sizeof(out)) == -1);
    CHECK(!strncmp(out, "err ", 4));
    CHECK(ctl_exec(&p, "mcast 1 1", out, sizeof(out)) == 0);
    CHECK(ctl_exec(&p, "mcast 1 1", out, sizeof(out)) == -1);
    CHECK(!strncmp(out, "err ", 4));
    teardown();
}

static const struct hw_ops *real_ops;
static uint32_t caps_value;
static uint32_t test_caps_read(hw_t *h, uint32_t addr)
{
    return addr == h->port_base + INF_CAPS ? caps_value : real_ops->rd(h, addr);
}
static void test_capabilities(void)
{
    TEST("FPGA capacities beyond the daemon's tables, or with no flows, are rejected before configuration");
    /* INF_CAPS: 31:24 RX flows, 23:16 TX flows, 15:8 channels per flow, 7:0 columns */
    const uint32_t bad[] = {0x10102000u, 0x10102041u, 0x10102140u, 0x10100040u, 0x10112040u, 0x11102040u, 0x00002040u};
    for (size_t i = 0; i < ARRAY_LEN(bad); i++) {
        model_cfg_t m = {0}; m.phy_fd = -1; m.maxlat = 3; m.port_base = m.clock_base = 0x1000;
        m.dclk_base = m.cs2k_base = 0xffffffffu;
        hw_t *h = model_open(&m);
        real_ops = h->ops;
        struct hw_ops ops = *real_ops; ops.rd = test_caps_read; h->ops = &ops; caps_value = bad[i];
        port_defaults(&p); portd_opts_t o = {0}; o.log_sync = -2;
        CHECK(portd_start(&p, h, &o) == -1);
        CHECK(p.net == NULL); h->ops->close(h);
    }
    TEST("an explicit /0 mask is not replaced by the default /16"); setup();
    CHECK(net_mask(p.net) == IP4(255,255,0,0)); teardown();
    port_defaults(&p); p.cfg_ip = IP4(192,0,2,10); p.cfg_mask = 0;
    model_cfg_t m = {0}; m.phy_fd = -1; m.maxlat = 3; m.port_base = m.clock_base = 0x1000;
    m.dclk_base = m.cs2k_base = 0xffffffffu;
    hw_t *h = model_open(&m); portd_opts_t o = {0}; o.log_sync = -2;
    CHECK(portd_start(&p,h,&o) == 0); CHECK(net_mask(p.net) == 0); teardown();
}

static void test_discovery_flood(void)
{
    TEST("repeated discovery questions are coalesced and replies are paced"); setup();
    uint8_t frame[512] = {0};
    uint8_t *ip = frame + 14, *u = ip + 20, *d = u + 8;
    int pos = 12; put16(d + 4, 5);
    for (int i = 0; i < 5; i++) {
        pos += dns_put_name(d + pos, 400 - pos, "_netaudio-chan._udp.local");
        put16(d + pos, 12); put16(d + pos + 2, 1); pos += 4;
    }
    put16(frame + 12, 0x0800); ip[0] = 0x45; put16(ip + 2, (uint16_t)(28 + pos));
    ip[8] = 255; ip[9] = 17; put32(ip + 12, IP4(192,0,2,11)); put32(ip + 16, MDNS_GROUP);
    put16(ip + 10, inet_csum(ip,20,0)); put16(u,5353); put16(u + 2,5353); put16(u + 4,(uint16_t)(8 + pos));
    stamp_t ts = {0}; mdns_stats_t before, after; net_stats_t ns_before, ns_after;
    mdns_get_stats(p.mdns, &before); net_get_stats(p.net, &ns_before);
    for (int i = 0; i < 20; i++) net_input(p.net,frame,42 + pos,&ts);
    mdns_get_stats(p.mdns, &after); CHECK(after.tx_responses == before.tx_responses);
    /* Drain initial announcements before measuring query replies in isolation. */
    for (int i = 0; i < 2200; i++) { now += 1000000ull; port_tick(&p, now); }
    mdns_get_stats(p.mdns, &before); net_get_stats(p.net, &ns_before);
    for (int i = 0; i < 20; i++) net_input(p.net,frame,42 + pos,&ts);
    for (int i = 0; i < 100; i++) { now += 1000000ull; port_tick(&p,now); }
    mdns_get_stats(p.mdns, &after); net_get_stats(p.net, &ns_after);
    CHECK(after.tx_responses > before.tx_responses);
    CHECK(after.tx_responses - before.tx_responses <= 40);
    CHECK(ns_after.drops == ns_before.drops);
    for (int i = 0; i < 300; i++) { now += 1000000ull; port_tick(&p,now); }
    mdns_get_stats(p.mdns, &after);
    CHECK(after.tx_responses - before.tx_responses == 64);
    teardown();
}

static void update_reply(int f)
{
    rxflow_t *r = &p.rx[f];
    uint8_t frame[64] = {0}, reply[16];
    int n = rr_make(reply, DBCP1, r->req_seq, 0x0102, 1, NULL, 0);
    uint8_t *ip = frame + 14, *u = ip + 20;
    put16(frame + 12, 0x0800); ip[0] = 0x45; ip[9] = 17; put16(ip + 2, (uint16_t)(28 + n));
    put32(ip + 12, r->ctl_ip); put32(ip + 16, p.cfg_ip); put16(ip + 10, inet_csum(ip,20,0));
    put16(u,4455); put16(u + 2,(uint16_t)p.fc_sock); put16(u + 4,(uint16_t)(8 + n)); memcpy(u + 8,reply,(size_t)n);
    stamp_t ts = {0}; net_input(p.net,frame,42 + n,&ts);
}
static void test_cancel_pending(void)
{
    TEST("a delayed update cannot resurrect an unsubscribed or reassigned column"); setup();
    rxflow_t *r = &p.rx[0];
    r->used = 1; r->state = 2; r->ctl_ip = IP4(192,0,2,11); r->req_seq = 7;
    r->nch = r->pend_nch = 1; r->bps = 3; r->col[0] = -1; r->pend_col[0] = 0; r->pend_txch[0] = 1;
    p.sub[0].active = 1; p.sub[0].flow = p.sub[0].slot = 0;
    sub_unsubscribe(&p,0); CHECK(r->pend_col[0] == -1);
    update_reply(0); CHECK(r->col[0] == -1); CHECK(!p.sub[0].active);
    r->state = 2; r->req_seq = 8; r->pend_col[0] = 0;
    p.sub[0].active = 1; p.sub[0].flow = 1; p.sub[0].slot = 0;
    update_reply(0); CHECK(r->col[0] == -1);
    teardown();
}
static void test_latency_transitions(void)
{
    TEST("latency changes recompute receiver shifts in both directions"); setup();
    rxflow_t *r = &p.rx[0]; r->used = r->state = 1; r->nch = 1; r->bps = 3; r->col[0] = 0;
    r->peer_latency_ns = r->latency_ns = 5000000; r->shift = 216;
    CHECK(port_set_latency(&p,3) == 0); CHECK(r->shift == 0); CHECK(tbl_read(p.hw,TBL_RX(0,3)) == 0);
    CHECK(port_set_latency(&p,0) == 0); CHECK(r->shift == 216); CHECK(tbl_read(p.hw,TBL_RX(0,3)) == 216);
    r->peer_latency_ns = 500000; CHECK(port_set_latency(&p,3) == 0); CHECK(r->latency_ns == 5000000);
    CHECK(port_set_latency(&p,0) == 0); CHECK(r->latency_ns == 500000 && r->shift == 0);
    teardown();
    TEST("an over-budget latency change is refused without changing hardware"); setup();
    CHECK(port_set_latency(&p,3) == 0); int16_t ch[8]; for (int i = 0; i < 8; i++) ch[i] = (int16_t)i;
    for (int f = 0; f < 8; f++) CHECK(txflow_create_mcast(&p,f,ch,8) == 0);
    CHECK(port_set_latency(&p,0) == -1); CHECK(p.lat_mode == 3); CHECK((port_rd(p.hw,INF_LATENCY) & 3) == 3);
    char out[256]; p.maxlat = 0;
    CHECK(ctl_exec(&p,"mode 3",out,sizeof(out)) == -1); CHECK(!strncmp(out,"err ",4));
    CHECK(ctl_exec(&p,"mode junk",out,sizeof(out)) == -1);
    teardown();
}
static void test_latency_fit(void)
{
    TEST("the full build (256 frames): every latency mode pair fits; the jitter buffer bounds the peer frame-exactly");
    setup();
    static const uint32_t L[4] = { 500000, 1000000, 2000000, 5000000 };
    for (int ours = 0; ours < 4; ours++) {
        CHECK(port_set_latency(&p, ours) == 0);
        for (int their = 0; their < 4; their++) CHECK(sub_latency_fits(&p, L[their]));
    }
    CHECK(port_set_latency(&p, 1) == 0);
    CHECK(sub_latency_fits(&p, 5333334));    /* 256 frames at 48 kHz: SHIFT 208 + offset 48 = the buffer */
    CHECK(!sub_latency_fits(&p, 5354167));   /* 257 frames */
    CHECK(!sub_latency_fits(&p, 10000000));
    CHECK(port_set_rate(&p, 96000) == 0);    /* 512 frames: the same time */
    CHECK(sub_latency_fits(&p, 5333334) && !sub_latency_fits(&p, 5343750));
    teardown();

    TEST("a 64-frame build (MAXLAT 1): 10 ms does not fit, 1 ms and the 64-frame boundary do");
    port_defaults(&p); p.cfg_ip = IP4(192, 0, 2, 10);
    model_cfg_t m = {0}; m.phy_fd = -1; m.maxlat = 1; m.jb_frames = 64;
    m.port_base = m.clock_base = 0x1000; m.dclk_base = m.cs2k_base = 0xffffffffu;
    portd_opts_t o = {0}; o.log_sync = -2;
    CHECK(portd_start(&p, model_open(&m), &o) == 0);
    CHECK((port_rd(p.hw, INF_JB_GEOM) & 0xFFFF) == 64);
    CHECK(port_set_latency(&p, 1) == 0);
    CHECK(sub_latency_fits(&p, 1000000) && sub_latency_fits(&p, 1333334));
    CHECK(!sub_latency_fits(&p, 1354167) && !sub_latency_fits(&p, 10000000));
    teardown();
}

static void test_rate_transitions(void)
{
    TEST("rate changes stop old unicast flows and restart desired subscriptions"); setup();
    int code, f = request(1,8,50000,&code); CHECK(f >= 0);
    int16_t channel = 0; CHECK(txflow_create_mcast(&p,1,&channel,1) == 0);
    p.tx[1].programmed = p.tx[1].mc_state = 1;
    CHECK(sub_subscribe(&p,0,"01","peer") == 0);
    p.sub[0].flow = p.sub[0].slot = 0; p.sub[0].status = SUB_RX_UNICAST;
    p.rx[0].used = p.rx[0].state = 1; p.rx[0].nch = 1; p.rx[0].col[0] = 0; p.rx[0].bps = 3;
    CHECK(port_set_rate(&p,96000) == 0); CHECK(p.fs == 96000 && p.channels == 32);
    CHECK(!p.rx[0].used && p.sub[0].active && p.sub[0].flow == -1);
    CHECK(p.sub[0].status == SUB_UNRESOLVED && p.resolve_now);
    if (f >= 0) CHECK(!p.tx[f].used);
    CHECK(tbl_read(p.hw,TBL_RX(0,0)) == 0);
    CHECK(p.tx[1].used && p.tx[1].multicast && p.tx[1].programmed);
    CHECK(tbl_read(p.hw,TBL_TX(1,0)) & 1);
    teardown();
    TEST("a rate change that overfills retained multicast bundles is refused atomically"); setup();
    CHECK(port_set_latency(&p,3) == 0); int16_t ch[16]; for (int i = 0; i < 16; i++) ch[i] = (int16_t)i;
    for (int f = 0; f < 4; f++) CHECK(txflow_create_mcast(&p,f,ch,16) == 0);
    CHECK(port_set_rate(&p,96000) == -1); CHECK(p.fs == 48000 && port_rd(p.hw,INF_MEDIA_FS) == 48000);
    CHECK(p.tx[0].used && p.channels == 64);
    teardown();
}
static void legacy_query(net_t *n, int peer, int port, int id)
{
    uint8_t frame[256] = {0}; uint8_t *ip = frame + 14, *u = ip + 20, *d = u + 8;
    int pos = 12; put16(d,(uint16_t)id); put16(d + 4,1);
    pos += dns_put_name(d + pos,200 - pos,"_netaudio-chan._udp.local");
    put16(d + pos,12); put16(d + pos + 2,1); pos += 4;
    put16(frame + 12,0x0800); ip[0] = 0x45; ip[9] = 17; put16(ip + 2,(uint16_t)(28 + pos));
    put32(ip + 12,IP4(192,0,2,peer)); put32(ip + 16,MDNS_GROUP); put16(ip + 10,inet_csum(ip,20,0));
    put16(u,(uint16_t)port); put16(u + 2,5353); put16(u + 4,(uint16_t)(8 + pos));
    stamp_t ts = {0}; net_input(n,frame,42 + pos,&ts);
}
/* a port on a model whose INF_CAPS is caps, at rate fs */
static int setup_caps(uint32_t caps, int fs)
{
    port_defaults(&p); p.cfg_ip = IP4(192, 0, 2, 10); p.fs = fs;
    model_cfg_t m = {0}; m.phy_fd = -1; m.maxlat = 3; m.caps = caps;
    m.port_base = m.clock_base = 0x1000; m.dclk_base = m.cs2k_base = 0xffffffffu;
    portd_opts_t o = {0}; o.log_sync = -2;
    return portd_start(&p, model_open(&m), &o);
}
static int arc(uint16_t op, const uint8_t *c, int clen, uint8_t *r, int max)
{
    uint8_t q[1500];
    return arc_handle(&p, q, rr_make(q, 0x27ff, 0x1234, op, 0, c, clen), r, max);
}
/* _netaudio-chan answers to one unicast PTR query (one per default-named TX channel) */
static uint64_t chan_answers(void)
{
    for (int i = 0; i < 2200; i++) { now += 1000000ull; port_tick(&p, now); }   /* the announcements */
    mdns_stats_t a, b; mdns_get_stats(p.mdns, &a);
    legacy_query(p.net, 11, 6000, 1);
    for (int i = 0; i < 100; i++) { now += 10000000ull; port_tick(&p, now); }
    mdns_get_stats(p.mdns, &b);
    return b.tx_responses - a.tx_responses;
}
/* Every page of a channel list (0x3000 RX, 0x2000 TX, 0x2010 TX friendly names) in the layout netaudio's page parser
 * (netaudio.core.binding.parse_page) accepts: both header bytes = the entries in the page, at most per of them
 * (16 RX, 32 TX), the strings right after the packed table, 0x8112 ("more") only on full pages. */
static void check_channel_pages(uint16_t op, int total, int per, int isz)
{
    uint8_t r[1500];
    int st = 1, pages = 0;
    for (;;) {
        uint8_t pg[4] = { 0, 0, (uint8_t)(st >> 8), (uint8_t)st };
        int n = arc(op, pg, 4, r, sizeof(r)), k = r[11], want = MIN(per, total - st + 1), last = st - 1 + k >= total;
        CHECKF(n > 12 && n <= 1472 && r[10] == k && k == want, "op %04x ch %d page %d: %d bytes, header %d/%d, want %d",
               op, total, st, n, r[10], k, want);
        CHECKF(get16(r + 8) == (last ? 1 : 0x8112), "op %04x ch %d page %d: code %04x", op, total, st, get16(r + 8));
        if (k != want || k == 0) return;
        int heap = 12 + k * isz + (op == 0x2010 ? 4 : 0), lo = 0xffff;   /* 0x2010: a u32 0 before the first name */
        for (int j = 0; j < k; j++) {
            const uint8_t *it = r + 12 + j * isz;
            int id = st + j, no = get16(it + (op == 0x3000 ? 10 : op == 0x2000 ? 6 : 4));
            char def[8];
            snprintf(def, sizeof(def), "%02d", id);
            const char *want_nm = op == 0x3000 ? p.rxname[id - 1] : op == 0x2000 ? def : p.txname[id - 1];
            CHECKF(get16(it) == id && no >= heap && no < n && !strcmp((char *)r + no, want_nm),
                   "op %04x ch %d entry %d: id %d name @%d", op, total, id, get16(it), no);
            if (op != 0x2010) { CHECK(get16(it + 4) == heap); lo = MIN(lo, get16(it + 4)); }
            else lo = MIN(lo, no);
        }
        CHECKF(lo == heap, "op %04x ch %d page %d: strings at %d, table ends at %d", op, total, st, lo, heap);
        pages++;
        if (last) break;
        st += k;
    }
    CHECK(pages == (total + per - 1) / per);
}
static void test_channel_pages(void)
{
    TEST("ARC channel lists: packed pages, at most 16 RX / 32 TX entries, for 2, 17, 33, 48 and 64 channels");
    static const int counts[] = { 2, 17, 33, 48, 64 };
    char out[64], cmd[32];
    for (size_t i = 0; i < sizeof(counts) / sizeof(counts[0]); i++) {
        setup();
        snprintf(cmd, sizeof(cmd), "channels %d", counts[i]);
        CHECK(ctl_exec(&p, cmd, out, sizeof(out)) == 0);
        check_channel_pages(0x3000, counts[i], 16, 20);
        check_channel_pages(0x2000, counts[i], 32, 8);
        check_channel_pages(0x2010, counts[i], 32, 6);
        teardown();
    }
    TEST("ARC 0x3000 with 31-character RX names and a subscription: still full pages of 16 (no soft-limit cut)");
    setup();
    for (int k = 0; k < p.channels; k++) {
        char nm[40];
        snprintf(nm, sizeof(nm), "ReceiveChannelLongNameXYZW%02d___", k + 1);
        port_rename_rx(&p, k, nm);
    }
    CHECK(strlen(p.rxname[0]) == 31);
    CHECK(sub_subscribe(&p, 0, "LongTransmitChannelName", "SomeLongTransmitterHostName") == 0);
    check_channel_pages(0x3000, p.channels, 16, 20);
    teardown();
}
/* the WARN log of a block of code: log_begin(); ...; log_end(buf) holds what it wrote to stderr */
static FILE *log_tf; static int log_fd = -1;
static void log_begin(void)
{
    fflush(stderr); log_tf = tmpfile(); log_fd = dup(2);
    if (log_tf) dup2(fileno(log_tf), 2);
    g_log_level = LOG_WARN;
}
static const char *log_end(char *buf, size_t sz)
{
    fflush(stderr); g_log_level = LOG_ERR; buf[0] = 0;
    if (log_fd >= 0) { dup2(log_fd, 2); close(log_fd); log_fd = -1; }
    if (log_tf) { rewind(log_tf); size_t n = fread(buf, 1, sz - 1, log_tf); buf[n] = 0; fclose(log_tf); log_tf = NULL; }
    return buf;
}
/* ARC 0x2201: one multicast flow id with the wire channel ids ids[0..nch) (1-based, 0 = unused) */
static int mcast_req(uint16_t id, const uint16_t *ids, int nch, uint8_t *r, int max)
{
    uint8_t c[54] = { 0 };
    c[1] = 1; put16(c + 2, RR_HDR + 4);
    uint8_t *d = c + 4;
    put16(d, id); put16(d + 2, 2); put16(d + 14, (uint16_t)nch);
    for (int k = 0; k < nch; k++) put16(d + 16 + 2 * k, ids[k]);
    return arc(0x2201, c, 4 + 16 + 2 * nch + 2, r, max);
}
static void test_mcast_channel_bounds(void)
{
    TEST("ARC 0x2201 multicast flow with TX channel id 65 / 1000 (the port has 64): refused, no flow, logged");
    setup();
    uint8_t r[1500]; char log[4096];
    static const uint16_t bad65[2] = { 1, 65 }, bad1000[1] = { 1000 }, good[2] = { 1, 64 };
    log_begin(); mcast_req(1, bad65, 2, r, sizeof(r)); log_end(log, sizeof(log));
    CHECK(get16(r + 8) == 0xFFFF); CHECK(!p.tx[0].used);
    CHECKF(strstr(log, "channel id 65") != NULL, "log: %s", log);
    log_begin(); mcast_req(2, bad1000, 1, r, sizeof(r)); log_end(log, sizeof(log));
    CHECK(get16(r + 8) == 0xFFFF); CHECK(!p.tx[1].used);
    CHECKF(strstr(log, "channel id 1000") != NULL, "log: %s", log);
    mcast_req(3, good, 2, r, sizeof(r));
    CHECK(get16(r + 8) == 1 && p.tx[2].used && p.tx[2].ch[1] == 63);   /* the last channel still works */
    TEST("state-file mcast line with an out-of-range TX channel: refused, no flow, logged");
    log_begin(); int rc = settings_apply_line(&p, "mcast 4 1,65\n", 1); log_end(log, sizeof(log));
    CHECK(rc == -1); CHECK(!p.tx[3].used);
    CHECKF(strstr(log, "channel id 65") != NULL, "log: %s", log);
    rc = settings_apply_line(&p, "mcast 5 -7\n", 1);
    CHECK(rc == -1); CHECK(!p.tx[4].used);
    CHECK(settings_apply_line(&p, "mcast 5 1,2x\n", 1) == -1 && !p.tx[4].used);   /* strict numbers */
    TEST("ctl verbs mcast 1 30000 / mcast 1 65 at 64 channels: err, no flow, logged; mcastdel finds nothing");
    char out[256];
    log_begin(); rc = ctl_exec(&p, "mcast 1 30000", out, sizeof(out)); log_end(log, sizeof(log));
    CHECK(rc == -1 && !strncmp(out, "err", 3)); CHECK(!p.tx[0].used);
    CHECKF(strstr(log, "channel id 30000") != NULL, "log: %s", log);
    log_begin(); rc = ctl_exec(&p, "mcast 1 65", out, sizeof(out)); log_end(log, sizeof(log));
    CHECK(rc == -1 && !strncmp(out, "err", 3)); CHECK(!p.tx[0].used);
    CHECKF(strstr(log, "channel id 65") != NULL, "log: %s", log);
    CHECK(ctl_exec(&p, "mcastdel 1", out, sizeof(out)) == -1);
    teardown();
}
/* ARC 0x3010: subscribe RX channel id (1-based) to ch@host */
static int sub_req(int id, const char *ch, const char *host, uint8_t *r, int max)
{
    uint8_t c[400] = { 0 };
    size_t lc = strlen(ch) + 1, lh = strlen(host) + 1;
    c[1] = 1;
    put16(c + 2, (uint16_t)id); put16(c + 4, RR_HDR + 8); put16(c + 6, (uint16_t)(RR_HDR + 8 + lc));
    memcpy(c + 8, ch, lc); memcpy(c + 8 + lc, host, lh);
    return arc(0x3010, c, (int)(8 + lc + lh), r, max);
}
static void test_sub_names(void)
{
    TEST("ARC 0x3010 with a TX channel name holding \"\\n\" + \"deskname x\": refused, not saved, nothing injected");
    setup();
    uint8_t r[1500]; char log[4096];
    log_begin(); sub_req(1, "Kick\ndeskname x", "FOH-1", r, sizeof(r)); log_end(log, sizeof(log));
    CHECK(get16(r + 8) == 0xFFFF); CHECK(!p.sub[0].active);
    CHECKF(strstr(log, "subscribe RX 1 refused") != NULL, "log: %s", log);
    char dir[] = "/tmp/openinferno-sub-XXXXXX";
    CHECK(mkdtemp(dir) != NULL);
    snprintf(p.state_path, sizeof(p.state_path), "%s/state", dir);
    CHECK(settings_save(&p) == 0);
    char st[8192] = { 0 }; FILE *f = fopen(p.state_path, "r"); CHECK(f != NULL);
    if (f) { size_t n = fread(st, 1, sizeof(st) - 1, f); st[n] = 0; fclose(f); }
    CHECKF(!strstr(st, "deskname x") && !strstr(st, "Kick"), "state file: %s", st);
    char desk[32]; snprintf(desk, sizeof(desk), "%s", p.desk);
    CHECK(settings_load(&p) == 0);
    CHECK(!strcmp(p.desk, desk) && !p.sub[0].active);
    unlink(p.state_path); rmdir(dir);
    TEST("ARC 0x3010 names: over-length, '@', '.', '=', control bytes refused (never truncated); 31 / 63 bytes pass");
    char ch32[40], host64[80], ch31[40], host63[80];
    memset(ch32, 'c', 32); ch32[32] = 0; memset(ch31, 'c', 31); ch31[31] = 0;
    memset(host64, 'h', 64); host64[64] = 0; memset(host63, 'h', 63); host63[63] = 0;
    sub_req(2, ch32, "FOH-1", r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, "01", host64, r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, "a@b", "FOH-1", r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, "01", "FOH@1", r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, "a.b", "FOH-1", r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, "a=b", "FOH-1", r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, "01", "foh.local", r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, "01", "FOH 1", r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, "a\tb", "FOH-1", r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF && !p.sub[1].active);
    sub_req(2, ch31, host63, r, sizeof(r));
    CHECK(get16(r + 8) == 1 && p.sub[1].active && !strcmp(p.sub[1].txch, ch31) && !strcmp(p.sub[1].txhost, host63));
    sub_req(3, "Kick In", "Dante-AVIO-1a2b3c", r, sizeof(r));   /* a space in a channel name is fine */
    CHECK(get16(r + 8) == 1 && p.sub[2].active);
    TEST("state-file sub lines go through the same check");
    CHECK(settings_apply_line(&p, "sub 4 a=b@FOH-1\n", 1) == -1 && !p.sub[3].active);
    CHECK(settings_apply_line(&p, "sub 4 01@foh.local\n", 1) == -1 && !p.sub[3].active);
    CHECK(settings_apply_line(&p, "sub 4 01@FOH-1\n", 1) == 0 && p.sub[3].active);
    TEST("flow request 0x0100 with a 64-byte host name: FC_BAD_REQUEST, no flow");
    uint8_t q[600], o[64]; uint16_t chs[1] = { 1 };
    char fl[80]; memset(fl, 'h', 64); fl[64] = 0;
    int n = fc_build_request(&p, 1, 48000, 24, 16, chs, 1, 50000, fl, q, sizeof(q));
    int foff = RR_HDR + 16 + 2 + 6;
    put16(q + RR_HDR, get16(q + foff + 2));   /* the host offset points at the 64-byte name */
    int used0 = 0; for (int i = 0; i < NTXF; i++) used0 += p.tx[i].used;
    CHECK(flowctl_handle(&p, p.cfg_ip, q, n, o, sizeof(o)) >= RR_HDR);
    CHECK(get16(o + 8) == 0x0302);
    int used1 = 0; for (int i = 0; i < NTXF; i++) used1 += p.tx[i].used; CHECK(used1 == used0);
    TEST("flow request 0x0100 with a host offset past the packet: FC_BAD_REQUEST");
    n = fc_build_request(&p, 2, 48000, 24, 16, chs, 1, 50000, "ok", q, sizeof(q));
    put16(q + RR_HDR, (uint16_t)(n + 10));
    CHECK(flowctl_handle(&p, p.cfg_ip, q, n, o, sizeof(o)) >= RR_HDR && get16(o + 8) == 0x0302);
    n = fc_build_request(&p, 3, 48000, 24, 16, chs, 1, 50000, "ok", q, sizeof(q));
    CHECK(flowctl_handle(&p, p.cfg_ip, q, n, o, sizeof(o)) >= RR_HDR && get16(o + 8) == 1);   /* the good one still works */
    teardown();
}
/* --wrap=fsync / --wrap=rename (Makefile): count the calls; fs_fail makes fsync fail with EIO */
int __real_fsync(int fd); int __wrap_fsync(int fd); int __real_rename(const char *a, const char *b);
int __wrap_rename(const char *a, const char *b);
static int fs_calls, fs_at_rename = -1, fs_fail, renames;
int __wrap_fsync(int fd)
{
    fs_calls++;
    if (fs_fail) { errno = EIO; return -1; }
    return __real_fsync(fd);
}
int __wrap_rename(const char *a, const char *b) { renames++; fs_at_rename = fs_calls; return __real_rename(a, b); }
static void test_save_fsync(void)
{
    TEST("settings_save: fsync of the new file before the rename, then of the directory");
    setup();
    char dir[] = "/tmp/openinferno-fsync-XXXXXX", tmp[300];
    CHECK(mkdtemp(dir) != NULL);
    snprintf(p.state_path, sizeof(p.state_path), "%s/state", dir);
    snprintf(tmp, sizeof(tmp), "%s.tmp", p.state_path);
    fs_calls = renames = 0; fs_at_rename = -1; fs_fail = 0;
    CHECK(settings_save(&p) == 0);
    CHECKF(fs_at_rename == 1 && renames == 1, "fsync calls before the rename: %d, renames %d", fs_at_rename, renames);
    CHECKF(fs_calls == 2, "fsync calls: %d", fs_calls);
    TEST("settings_save: a failing fsync keeps the old state file, removes the temporary one, no rename");
    FILE *f = fopen(p.state_path, "w"); CHECK(f != NULL);
    if (f) { fputs("old", f); fclose(f); }
    fs_calls = renames = 0; fs_fail = 1;
    CHECK(settings_save(&p) == -1);
    fs_fail = 0;
    CHECK(fs_calls >= 1); CHECK(renames == 0); CHECK(access(tmp, F_OK) != 0);
    char old[8] = { 0 }; f = fopen(p.state_path, "r"); CHECK(f != NULL);
    if (f) { CHECK(fread(old, 1, sizeof(old) - 1, f) == 3); fclose(f); }
    CHECK(!strcmp(old, "old"));
    unlink(p.state_path); rmdir(dir); teardown();
}
/* ARC 0x3014 (proto_arc.rs remove_rx_subscriptions): u16 count, then u32 channel ids; nids of them are sent */
static int unsub_req(int count, const uint32_t *ids, int nids, uint8_t *r, int max)
{
    uint8_t c[2 + 4 * 16] = { 0 };
    put16(c, (uint16_t)count);
    for (int i = 0; i < nids; i++) put32(c + 2 + 4 * i, ids[i]);
    return arc(0x3014, c, 2 + 4 * nids, r, max);
}
static void test_bulk_unsubscribe(void)
{
    TEST("ARC 0x3014 bulk unsubscribe: count 2, ids 1 and 2 clear both");
    setup();
    uint8_t r[1500];
    CHECK(sub_subscribe(&p, 0, "01", "FOH-1") == 0 && sub_subscribe(&p, 1, "02", "FOH-1") == 0);
    CHECK(sub_subscribe(&p, 2, "03", "FOH-1") == 0);
    static const uint32_t both[2] = { 1, 2 };
    unsub_req(2, both, 2, r, sizeof(r));
    CHECK(get16(r + 8) == 1); CHECK(!p.sub[0].active); CHECK(!p.sub[1].active); CHECK(p.sub[2].active);
    TEST("ARC 0x3014: a count past the content (3 ids claimed, 2 sent) is refused, nothing changes");
    CHECK(sub_subscribe(&p, 0, "01", "FOH-1") == 0 && sub_subscribe(&p, 1, "02", "FOH-1") == 0);
    unsub_req(3, both, 2, r, sizeof(r));
    CHECK(get16(r + 8) == 0xFFFF); CHECK(p.sub[0].active && p.sub[1].active && p.sub[2].active);
    unsub_req(0xFFFF, both, 2, r, sizeof(r));
    CHECK(get16(r + 8) == 0xFFFF); CHECK(p.sub[0].active && p.sub[1].active);
    TEST("ARC 0x3014: count 0, or no valid RX channel id: an error reply; a valid id next to a bad one still clears");
    unsub_req(0, both, 0, r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF);
    static const uint32_t none[2] = { 0, 65 }, mixed[2] = { 65, 3 };
    unsub_req(2, none, 2, r, sizeof(r)); CHECK(get16(r + 8) == 0xFFFF); CHECK(p.sub[0].active && p.sub[1].active);
    unsub_req(2, mixed, 2, r, sizeof(r)); CHECK(get16(r + 8) == 1); CHECK(!p.sub[2].active && p.sub[0].active);
    teardown();
}
/* one mDNS response (PTR + SRV + TXT + A) from 192.0.2.20, as a peer's announcement */
static void mdns_answer(const mdns_svc_t *s)
{
    uint8_t frame[1500] = {0}; uint8_t *ip = frame + 14, *u = ip + 20, *d = u + 8;
    int pos = mdns_build_response(s, IP4(192,0,2,20), 0, -1, d, 1400);
    CHECK(pos > 0);
    put16(frame + 12,0x0800); ip[0] = 0x45; ip[9] = 17; put16(ip + 2,(uint16_t)(28 + pos));
    put32(ip + 12,IP4(192,0,2,20)); put32(ip + 16,MDNS_GROUP); put16(ip + 10,inet_csum(ip,20,0));
    put16(u,5353); put16(u + 2,5353); put16(u + 4,(uint16_t)(8 + pos));
    stamp_t ts = {0}; net_input(p.net,frame,42 + pos,&ts);
}
/* FOH-1 offers TX channel 01 in multicast bundle 1 (239.255.1.1:4321, 8 channels); RX 1 subscribes to it.
 * chan_fpp / b_enc / b_fpp: the TXT values under test (NULL = left out). Returns the RXW0 of RX flow 1. */
static uint32_t bundle_offer(const char *chan_fpp, const char *b_enc, const char *b_fpp)
{
    mdns_svc_t c, b;
    memset(&c, 0, sizeof(c)); memset(&b, 0, sizeof(b));
    strcpy(c.inst, "01@FOH-1"); strcpy(c.type, "_netaudio-chan"); c.port = 4440; c.ttl = 120;
    strcpy(c.txt[c.ntxt++], "id=1"); strcpy(c.txt[c.ntxt++], "nchan=8"); strcpy(c.txt[c.ntxt++], "enc=24");
    strcpy(c.txt[c.ntxt++], "latency_ns=1000000"); strcpy(c.txt[c.ntxt++], "b.1=1");
    if (chan_fpp) snprintf(c.txt[c.ntxt++], 100, "fpp=%s", chan_fpp);
    strcpy(b.inst, "1@FOH-1"); strcpy(b.type, "_netaudio-bund"); b.port = 4321; b.ttl = 120;
    strcpy(b.txt[b.ntxt++], "a.0=239.255.1.1"); strcpy(b.txt[b.ntxt++], "p.0=4321"); strcpy(b.txt[b.ntxt++], "nchan=8");
    strcpy(b.txt[b.ntxt++], "latency_ns=1000000");
    if (b_enc) snprintf(b.txt[b.ntxt++], 100, "enc=%s", b_enc);
    if (b_fpp) snprintf(b.txt[b.ntxt++], 100, "fpp=%s", b_fpp);
    mdns_answer(&c); mdns_answer(&b);
    CHECK(sub_subscribe(&p, 0, "01", "FOH-1") == 0);
    for (int i = 0; i < 300; i++) { now += 10000000ull; port_tick(&p, now); }
    return tbl_read(p.hw, TBL_RX(0, 0));
}
static void test_mcast_format_bounds(void)
{
    char log[4096];
    TEST("a multicast bundle with enc=24, fpp=16: RX flow 1 joins it (RXW0 bps 3, 8 channels)");
    setup();
    uint32_t w0 = bundle_offer("16,2", "24", "16");
    CHECKF(p.rx[0].used && p.rx[0].multicast && w0 == RXW0(3, 8, 1), "used %d multicast %d RXW0 %08x",
           p.rx[0].used, p.rx[0].multicast, w0);
    teardown();
    static const struct { const char *cf, *enc, *bf, *why; } bad[] = {
        { "16,2", "40", "16", "enc 40" },       /* bps 5 does not fit RXW0's 3-bit field as a format */
        { "16,2", "20", "16", "enc 20" },
        { "16,2", "24", "0", "fpp 0" },         /* the bundle's packets */
        { "16,2", "24", "99999", "fpp 99999" },
        { "0", "24", "16", "fpp 0" },           /* the channel's advertised range */
        { "99999", "24", "16", "fpp 99999" },
        { "16,64", "24", "16", "fpp 64" },
    };
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char t[160];
        snprintf(t, sizeof(t), "multicast bundle with %s (channel fpp=%s, bundle enc=%s fpp=%s): refused, RXW0 unchanged, logged",
                 bad[i].why, bad[i].cf, bad[i].enc, bad[i].bf);
        TEST(t); setup();
        log_begin(); w0 = bundle_offer(bad[i].cf, bad[i].enc, bad[i].bf); log_end(log, sizeof(log));
        CHECKF(w0 == 0 && !p.rx[0].used, "RXW0 %08x used %d", w0, p.rx[0].used);
        CHECK(p.sub[0].active && p.sub[0].flow == -1 && p.sub[0].status == SUB_TX_FAIL);
        CHECKF(strstr(log, bad[i].why) != NULL, "log: %s", log);
        char *again = strstr(log, bad[i].why);
        CHECKF(again && !strstr(again + 1, bad[i].why), "logged more than once in 3 s: %s", log);
        teardown();
    }
}
static void test_arc_tx_flow_labels(void)
{
    TEST("ARC 0x2204 (TX flow labels, first page 0001 0001 0000): code 1, an empty page 02 00");
    setup();
    uint8_t r[1500];
    static const uint8_t pg[6] = { 0, 1, 0, 1, 0, 0 };
    static const uint8_t want[12] = { 0x27, 0xff, 0, 12, 0x12, 0x34, 0x22, 0x04, 0, 1, 0x02, 0x00 };
    int n = arc(0x2204, pg, 6, r, sizeof(r));
    CHECKF(n == 12 && !memcmp(r, want, 12), "%d bytes, code %04x", n, n >= RR_HDR ? get16(r + 8) : 0);
    teardown();
}
/* a request with opcode op, opcode2 op2 and clen zero bytes of content, to ARC (cmc = 0) or CMC (cmc = 1) */
static int unk_req(int cmc, uint16_t op, uint16_t op2, int clen, uint8_t *r, int max)
{
    uint8_t q[600], c[256] = { 0 };
    int n = rr_make(q, 0x27ff, 0x1234, op, op2, c, clen);
    return cmc ? cmc_handle(&p, q, n, r, max) : arc_handle(&p, q, n, r, max);
}
static int count_of(const char *s, const char *w)
{
    int n = 0;
    for (const char *x = s; (x = strstr(x, w)) != NULL; x++) n++;
    return n;
}
static void test_unknown_opcode(void)
{
    setup();
    uint8_t r[1500], q[64]; char log[4096];
    for (int cmc = 0; cmc < 2; cmc++) {
        const char *srv = cmc ? "CMC" : "ARC";
        char t[160];
        snprintf(t, sizeof(t), "%s op 0x9999 (with 200 content bytes): a header-only reply, code 0x30", srv);
        TEST(t);
        int n = unk_req(cmc, 0x9999, 0, 200, r, sizeof(r));
        CHECKF(n == RR_HDR && get16(r) == 0x27ff && get16(r + 2) == RR_HDR && get16(r + 4) == 0x1234 && get16(r + 6) == 0x9999
               && get16(r + 8) == 0x30, "%s: %d bytes, code %04x", srv, n, n >= RR_HDR ? get16(r + 8) : 0);
        snprintf(t, sizeof(t), "%s opcode2 5 on a known opcode: header-only, code 0x30; opcode2 0x30 (an error reply) gets none", srv);
        TEST(t);
        n = unk_req(cmc, cmc ? 0x1001 : 0x1000, 5, 0, r, sizeof(r));
        CHECKF(n == RR_HDR && get16(r + 8) == 0x30, "%s: %d bytes, code %04x", srv, n, n >= RR_HDR ? get16(r + 8) : 0);
        CHECK(unk_req(cmc, 0x9999, 0x30, 0, r, sizeof(r)) == 0);   /* two ports never bounce 0x30 replies */
        snprintf(t, sizeof(t), "%s: a packet shorter than a header gets no reply; the unknown-opcode log is rate-limited", srv);
        TEST(t);
        n = rr_make(q, 0x27ff, 0x1234, 0x9999, 0, NULL, 0);
        CHECK((cmc ? cmc_handle(&p, q, RR_HDR - 1, r, sizeof(r)) : arc_handle(&p, q, RR_HDR - 1, r, sizeof(r))) == 0);
        now += 2000000000ull;   /* past the lines of the requests above */
        log_begin();
        for (int i = 0; i < 5; i++) unk_req(cmc, 0x9999, 0, 4, r, sizeof(r));
        log_end(log, sizeof(log));
        CHECKF(count_of(log, "opcode 0x9999") == 1, "%s log: %s", srv, log);
        now += 2000000000ull;
        log_begin(); unk_req(cmc, 0x9999, 0, 4, r, sizeof(r)); log_end(log, sizeof(log));
        CHECKF(count_of(log, "opcode 0x9999") == 1, "%s log after 2 s: %s", srv, log);
    }
    TEST("CMC 0x1001 and ARC 0x1000 still answer as before");
    CHECK(unk_req(1, 0x1001, 0, 0, r, sizeof(r)) == RR_HDR + 22 && get16(r + 8) == 1);
    CHECK(unk_req(0, 0x1000, 0, 0, r, sizeof(r)) == RR_HDR + 34 && get16(r + 8) == 1);
    teardown();
}
static void test_small_builds(void)
{
    uint8_t r[1500]; int code;
    static const uint8_t pg1[4] = { 0, 0, 0, 1 };
    TEST("full build: 64 TX channels advertised (the reference for the smaller builds)");
    CHECK(setup_caps(0, 48000) == 0); CHECK(chan_answers() == 64);
    CHECK(arc(0x1000, NULL, 0, r, sizeof(r)) == 44);
    CHECK(get16(r + 18) == 32 && get16(r + 20) == 32);   /* max channels per TX / RX flow = the build's 32 */
    teardown();

    TEST("transmit-only build (2 TX flows x 8 ch, 4 columns, 0 RX flows): ARC 0x1000 offsets 8/10 = 4 / 0");
    CHECK(setup_caps(0x00020804u, 48000) == 0);
    CHECK(arc(0x1000, NULL, 0, r, sizeof(r)) == 44);
    CHECK(get16(r + 12) == 4 && get16(r + 22) == 2 && get16(r + 24) == 0);
    CHECK(get16(r + 18) == 4 && get16(r + 20) == 0);   /* 4 TX channels fit one 8-slot flow; no RX flows */
    teardown();

    TEST("receive-only build (2 RX flows x 8 ch, 2 columns, 0 TX flows): starts with no TX channels or TX flows");
    CHECK(setup_caps(0x02000802u, 48000) == 0);
    CHECK(p.channels == 2 && port_tx_channels(&p) == 0);
    CHECK(arc(0x1000, NULL, 0, r, sizeof(r)) == 44);
    CHECK(get16(r + 12) == 0 && get16(r + 14) == 2);
    CHECK(get16(r + 22) == 0 && get16(r + 24) == 2 && get16(r + 26) == 2);
    CHECK(get16(r + 18) == 0 && get16(r + 20) == 2);   /* max channels per TX / RX flow: no TX, 2 RX channels */
    arc(0x2000, pg1, 4, r, sizeof(r)); CHECK(r[11] == 0);   /* no TX channels listed */
    arc(0x2200, pg1, 4, r, sizeof(r)); CHECK(r[11] == 0);
    CHECK(request(1, 8, 50000, &code) < 0 && code != 1);
    CHECK(txflow_create_mcast(&p, 0, (const int16_t[]){0}, 1) == -1);
    int used = 0; for (int f = 0; f < NTXF; f++) used += p.tx[f].used; CHECK(used == 0);
    CHECK(chan_answers() == 0);
    CHECK(sub_subscribe(&p, 1, "01", "peer") == 0 && sub_subscribe(&p, 2, "01", "peer") == -1);
    teardown();

    TEST("small build (1 TX / 2 RX flows, 8 ch per flow, 2 columns): ARC reports it, larger requests are refused");
    CHECK(setup_caps(0x02010802u, 48000) == 0);
    CHECK(arc(0x1000, NULL, 0, r, sizeof(r)) == 44);
    CHECK(get16(r + 12) == 2 && get16(r + 14) == 2 && get16(r + 18) == 2);
    CHECK(get16(r + 22) == 1 && get16(r + 24) == 2 && get16(r + 26) == 4);
    CHECK(get16(r + 18) == 2 && get16(r + 20) == 2);   /* max channels per TX / RX flow: 2 channels, 8 slots */
    CHECK(chan_answers() == 2);
    char out[128];
    CHECK(ctl_exec(&p, "channels 3", out, sizeof(out)) == -1);
    request(9, 8, 50000, &code); CHECK(code == 0x0302);   /* more than 8 channels per flow */
    request(3, 8, 50000, &code); CHECK(code == 0x0302);   /* TX channel 3 of 2 */
    CHECK(request(2, 8, 50000, &code) >= 0);
    CHECK(request(1, 8, 50001, &code) < 0 && code == 0x0315);   /* the one TX flow is taken */
    CHECK(txflow_create_mcast(&p, 1, (const int16_t[]){0}, 1) == -1);
    teardown();

    TEST("96 kHz plays half the build's columns, not half of MAX_CH");
    CHECK(setup_caps(0x10102028u, 96000) == 0); CHECK(p.channels == 20);   /* 40 columns */
    CHECK(((port_rd(p.hw, INF_CTRL) >> 8) & 0x7F) == 20);
    char o2[64]; CHECK(ctl_exec(&p, "channels 21", o2, sizeof(o2)) == -1);
    teardown();
    CHECK(setup_caps(0x02010802u, 48000) == 0);
    CHECK(port_set_rate(&p, 96000) == 0); CHECK(p.channels == 1);
    teardown();

    TEST("the OpenProSeries 48-column port (16 / 16 flows, 32 ch per flow): 48 at 48 kHz, 24 at 96 kHz");
    char o3[64];
    CHECK(setup_caps(0x10102030u, 48000) == 0); CHECK(p.channels == 48 && chan_answers() == 48);
    CHECK(((port_rd(p.hw, INF_JB_GEOM) >> 16) & 0xFF) == 48);
    CHECK(ctl_exec(&p, "channels 49", o3, sizeof(o3)) == -1 && ctl_exec(&p, "channels 48", o3, sizeof(o3)) == 0);
    CHECK(port_set_rate(&p, 96000) == 0); CHECK(p.channels == 24);   /* the rate change clamps 48 to 24 */
    CHECK(((port_rd(p.hw, INF_CTRL) >> 8) & 0x7F) == 24 && ((port_rd(p.hw, INF_JB_GEOM) >> 16) & 0xFF) == 24);
    teardown();
    CHECK(setup_caps(0x10102030u, 96000) == 0); CHECK(p.channels == 24 && chan_answers() == 24);
    CHECK(ctl_exec(&p, "channels 25", o3, sizeof(o3)) == -1 && ctl_exec(&p, "channels 24", o3, sizeof(o3)) == 0);
    teardown();
    TEST("ARC 0x1000 offsets 2/4/16 (TX / RX / total channels) follow the build: full, TX-only, RX-only, small");
    static const struct { uint32_t caps; int tx, rx; } bc[] = {
        { 0, 64, 64 }, { 0x00020804u, 4, 0 }, { 0x02000802u, 0, 2 }, { 0x02010802u, 2, 2 } };
    for (size_t i = 0; i < sizeof(bc) / sizeof(bc[0]); i++) {
        CHECK(setup_caps(bc[i].caps, 48000) == 0);
        CHECK(arc(0x1000, NULL, 0, r, sizeof(r)) == 44);
        CHECKF(get16(r + 12) == bc[i].tx && get16(r + 14) == bc[i].rx && get16(r + 26) == bc[i].tx + bc[i].rx,
               "caps %08x: TX %d RX %d total %d, want %d/%d", bc[i].caps, get16(r + 12), get16(r + 14), get16(r + 26),
               bc[i].tx, bc[i].rx);
        teardown();
    }
    TEST("ARC 0x3000 RX channel list follows the build: full 64, TX-only 0, RX-only 2, small 2 entries");
    for (size_t i = 0; i < sizeof(bc) / sizeof(bc[0]); i++) {
        CHECK(setup_caps(bc[i].caps, 48000) == 0);
        if (bc[i].rx) check_channel_pages(0x3000, bc[i].rx, 16, 20);
        else { arc(0x3000, pg1, 4, r, sizeof(r)); CHECKF(r[11] == 0, "caps %08x: %d RX entries, want 0", bc[i].caps, r[11]); }
        teardown();
    }
}
static void test_distinct_discovery_clients(void)
{
    TEST("pending unicast replies retain distinct clients, ports and transaction IDs");
    model_cfg_t cfg = {0}; cfg.phy_fd = -1;
    hw_t *h = model_open(&cfg); uint8_t mac[6] = {2,0,0,0,0,1}; net_t *n = net_new(h,mac);
    net_set_ip(n,IP4(192,0,2,10),IP4(255,255,255,0),0); mdns_t *m = mdns_new(n);
    mdns_svc_t svc = {0}; strcpy(svc.inst,"01@desk"); strcpy(svc.type,"_netaudio-chan"); svc.port = 4455;
    CHECK(mdns_add(m,&svc) >= 0); mdns_tick(m,now); now += 1000000000ull; mdns_tick(m,now);
    mdns_stats_t before, after; mdns_get_stats(m,&before);
    legacy_query(n,11,6000,1); legacy_query(n,12,6000,1); legacy_query(n,11,6001,1); legacy_query(n,11,6000,2);
    legacy_query(n,11,6000,1); // exact duplicate must not consume a second slot
    for (int i = 0; i < 100; i++) { now += 10000000ull; mdns_tick(m,now); }
    mdns_get_stats(m,&after); CHECK(after.tx_responses - before.tx_responses == 4);
    mdns_free(m); net_free(n); h->ops->close(h);
}


static void inject_info_req(uint32_t sip, uint8_t op3)
{
    uint8_t frame[14 + 28 + 32];
    memset(frame, 0, sizeof(frame));
    uint32_t dip = IP4(224, 0, 0, 231);
    frame[0] = 0x01; frame[1] = 0x00; frame[2] = 0x5E;
    frame[3] = 0x00; frame[4] = 0x00; frame[5] = 231;
    frame[6] = 0x02; frame[11] = 0x99;
    frame[12] = 0x08; frame[13] = 0x00;
    uint8_t *ip = frame + 14;
    ip[0] = 0x45; put16(ip + 2, 28 + 32); ip[8] = 64; ip[9] = 17;
    put32(ip + 12, sip); put32(ip + 16, dip);
    put16(ip + 10, inet_csum(ip, 20, 0));
    uint8_t *u = ip + 20;
    put16(u, 45000); put16(u + 2, INFO_PORT); put16(u + 4, 8 + 32);
    uint8_t *m = u + 8;
    put16(m, 0xffff); put16(m + 2, 32);
    m[24] = 0x07; m[25] = 0x2a; m[26] = 0x00; m[27] = op3;
    stamp_t ts = { 0 };
    net_input(p.net, frame, (int)sizeof(frame), &ts);
}

static void test_info_rate_limit(void)
{
    TEST("INF-03/CLK-03: UDP 8700 ignores off-link requests and rate-limits local floods without dropping PTP");
    setup();
    for (int i = 0; i < 60; i++) { now += 100000000ull; port_tick(&p, now); }
    net_stats_t s0, s1, s2, s3;
    net_get_stats(p.net, &s0);

    int saved_lvl = g_log_level;
    g_log_level = LOG_WARN;
    fflush(stderr);
    FILE *tf = tmpfile(); int sfd = dup(2);
    if (tf) dup2(fileno(tf), 2);

    /* 1. Off-link source rejected with 0 replies */
    inject_info_req(IP4(10, 20, 30, 40), 0xc1);
    net_get_stats(p.net, &s1);
    CHECKF(s1.udp_tx == s0.udp_tx, "off-link 8700 request answered: udp_tx %llu -> %llu",
           (unsigned long long)s0.udp_tx, (unsigned long long)s1.udp_tx);

    /* 2. All 4 discovery opcodes from local subnet succeed back-to-back */
    static const uint8_t ops[4] = { 0x61, 0xc1, 0x13, 0x77 };
    for (int i = 0; i < 4; i++) inject_info_req(IP4(192, 0, 2, 50), ops[i]);
    net_get_stats(p.net, &s1);
    CHECKF(s1.udp_tx - s0.udp_tx == 4, "4 local info opcodes got %llu replies",
           (unsigned long long)(s1.udp_tx - s0.udp_tx));

    /* 3. Flood 200 local requests within 100 ms: capped at <= 16 total in 1 s window, zero net drops */
    for (int i = 0; i < 200; i++) {
        inject_info_req(IP4(192, 0, 2, 50), 0xc1);
        if (i % 10 == 0) { now += 5000000ull; port_tick(&p, now); }
    }
    net_get_stats(p.net, &s2);
    CHECKF(s2.udp_tx - s0.udp_tx <= 16, "8700 flood unbounded: %llu replies in 100 ms",
           (unsigned long long)(s2.udp_tx - s0.udp_tx));
    CHECKF(s2.drops == s0.drops, "net_drops %llu -> %llu", (unsigned long long)s0.drops, (unsigned long long)s2.drops);

    /* 4. After 1.1 s, next local request succeeds again */
    now += 1100000000ull;
    port_tick(&p, now);
    net_get_stats(p.net, &s2);
    inject_info_req(IP4(192, 0, 2, 50), 0xc1);
    net_get_stats(p.net, &s3);
    CHECKF(s3.udp_tx == s2.udp_tx + 1, "post-window 8700 request failed: %llu -> %llu",
           (unsigned long long)s2.udp_tx, (unsigned long long)s3.udp_tx);

    fflush(stderr); dup2(sfd, 2); close(sfd);
    g_log_level = saved_lvl;
    char log[4096] = { 0 };
    if (tf) { rewind(tf); size_t nr = fread(log, 1, sizeof(log) - 1, tf); log[nr] = 0; fclose(tf); }
    CHECKF(strstr(log, "rate-limited UDP 8700") != NULL, "missing rate-limit log: %s", log);
    teardown();
}

static const struct hw_ops *strict_orig_ops;
static int strict_wr_cnt;
static uint32_t strict_rd(hw_t *h, uint32_t addr) { return strict_orig_ops->rd(h, addr); }
static void strict_wr(hw_t *h, uint32_t addr, uint32_t v) { strict_wr_cnt++; strict_orig_ops->wr(h, addr, v); }

static void test_ctl_strictness(void)
{
    TEST("INF-03: ctl_exec rejects malformed arguments, parses rxname safely, and restricts colsrc to model hw");
    setup();
    char out[256];

    /* 1. rxname substring collision bugs */
    CHECK(ctl_exec(&p, "rxname 1 rxname Foo", out, sizeof(out)) == 0);
    CHECKF(!strcmp(p.rxname[0], "rxname Foo"), "rxname substring bug 1: got '%s'", p.rxname[0]);
    CHECK(ctl_exec(&p, "rxname 1 1 Kick In", out, sizeof(out)) == 0);
    CHECKF(!strcmp(p.rxname[0], "1 Kick In"), "rxname substring bug 2: got '%s'", p.rxname[0]);

    /* 2. colsrc must be rejected with 0 hw writes on non-model hw, accepted 1..MAX_CH on model */
    hw_t *orig_hw = p.hw;
    strict_orig_ops = orig_hw->ops;
    struct hw_ops fake_ops = *strict_orig_ops;
    fake_ops.rd = strict_rd;
    fake_ops.wr = strict_wr;
    hw_t fake = { 0 };
    fake.ops = &fake_ops;
    fake.port_base = orig_hw->port_base;
    fake.clock_base = orig_hw->clock_base;
    fake.dclk_base = orig_hw->dclk_base;
    fake.cs2k_base = orig_hw->cs2k_base;
    fake.sw_stamps = orig_hw->sw_stamps;
    fake.rx_stamp_ns = orig_hw->rx_stamp_ns;
    fake.tx_stamp_ns = orig_hw->tx_stamp_ns;
    fake.stamp_known = orig_hw->stamp_known;
    fake.priv = orig_hw->priv;
    strict_wr_cnt = 0;
    p.hw = &fake;
    CHECKF(ctl_exec(&p, "colsrc 1", out, sizeof(out)) == -1 && !strncmp(out, "err ", 4),
           "non-model colsrc accepted: out=%s", out);
    CHECKF(strict_wr_cnt == 0, "non-model colsrc wrote hardware (%d writes)", strict_wr_cnt);
    p.hw = orig_hw;

    CHECK(ctl_exec(&p, "colsrc 1", out, sizeof(out)) == 0);
    CHECKF(ctl_exec(&p, "colsrc 0", out, sizeof(out)) == -1, "colsrc 0 accepted");
    CHECKF(ctl_exec(&p, "colsrc 65", out, sizeof(out)) == -1, "colsrc 65 accepted");
    CHECKF(ctl_exec(&p, "colsrc abc", out, sizeof(out)) == -1, "colsrc abc accepted");

    /* 3. Strict numeric/enum checks reject junk without mutating state */
    int lat0 = p.lat_mode, ch0 = p.channels, fs0 = p.fs;
    static const char *const bad_lat[] = { "latency abc", "latency -1", "latency 0", "latency 99", "latency 1ms" };
    for (size_t i = 0; i < ARRAY_LEN(bad_lat); i++) {
        CHECKF(ctl_exec(&p, bad_lat[i], out, sizeof(out)) == -1 && !strncmp(out, "err ", 4),
               "bad %s accepted: %s", bad_lat[i], out);
    }
    CHECK(p.lat_mode == lat0);

    static const char *const bad_ch[] = { "channels 16foo", "channels 0", "channels 999" };
    for (size_t i = 0; i < ARRAY_LEN(bad_ch); i++) {
        CHECKF(ctl_exec(&p, bad_ch[i], out, sizeof(out)) == -1 && !strncmp(out, "err ", 4),
               "bad %s accepted: %s", bad_ch[i], out);
    }
    CHECK(p.channels == ch0);

    static const char *const bad_rate[] = { "rate 48000hz", "rate abc" };
    for (size_t i = 0; i < ARRAY_LEN(bad_rate); i++) {
        CHECKF(ctl_exec(&p, bad_rate[i], out, sizeof(out)) == -1 && !strncmp(out, "err ", 4),
               "bad %s accepted: %s", bad_rate[i], out);
    }
    CHECK(p.fs == fs0);

    static const char *const bad_other[] = {
        "unsub 0", "unsub 65", "unsub 1abc",
        "rxname 0 Foo", "rxname 65 Foo", "rxname 1abc Foo",
        "mcastdel 0", "mcastdel 1abc",
        "ptp bogus", "ptp leader bogus"
    };
    for (size_t i = 0; i < ARRAY_LEN(bad_other); i++) {
        CHECKF(ctl_exec(&p, bad_other[i], out, sizeof(out)) == -1 && !strncmp(out, "err ", 4),
               "bad '%s' accepted: %s", bad_other[i], out);
    }
    CHECKF(!strcmp(p.rxname[0], "1 Kick In"), "rxname mutated on rejected call: '%s'", p.rxname[0]);
    int steer = -1;
    CHECK(ptp_get_role(p.ptp, &steer) == PTP_ROLE_OFF);
    teardown();
}

static int ctl_connect_nb(const char *path)
{
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    CHECK(fd >= 0);
    struct sockaddr_un sa;
    memset(&sa, 0, sizeof(sa));
    sa.sun_family = AF_UNIX;
    snprintf(sa.sun_path, sizeof(sa.sun_path), "%s", path);
    CHECK(connect(fd, (struct sockaddr *)&sa, sizeof(sa)) == 0);
    CHECK(fcntl(fd, F_SETFL, O_NONBLOCK) == 0);
    return fd;
}

static int count_str(const char *s, const char *what)
{
    int n = 0;
    for (const char *q = s; (q = strstr(q, what)) != NULL; q += strlen(what)) n++;
    return n;
}

static void test_loop_gap_window(void)
{
    TEST("CLK-06: loop_gap_win_us since gapreset; loop_gap_max_us / loop_gap_max_at_ms since start; one rate-limited WARN");
    setup();
    static char out[8192];
    char log[4096];
    log_begin();
    now += 1000000ull; port_tick(&p, now);    /* the first tick: no gap yet */
    now += 1000000ull; port_tick(&p, now);    /* 1 ms */
    now += 20000000ull; port_tick(&p, now);   /* 20 ms, 22 ms after portd_start */
    CHECKF(ctl_exec(&p, "gapreset", out, sizeof(out)) == 0 && !strcmp(out, "ok\n"), "gapreset: %s", out);
    now += 2000000ull; port_tick(&p, now);    /* 2 ms: the only gap in the window */
    log_end(log, sizeof(log));
    CHECKF(count_str(log, "poll loop gap") == 1, "want one WARN for the 20 ms gap: %s", log);
    CHECKF(strstr(log, "poll loop gap 20.0 ms at 22 ms since start") != NULL, "log: %s", log);
    CHECK(ctl_exec(&p, "status", out, sizeof(out)) == 0);
    CHECKF(strstr(out, "\nloop_gap_win_us=2000\n") != NULL, "status: %s", out);
    CHECKF(strstr(out, "\nloop_gap_max_us=20000\n") != NULL, "status: %s", out);
    CHECKF(strstr(out, "\nloop_gap_max_at_ms=22\n") != NULL, "status: %s", out);

    /* a worse gap 0.3 s after the WARN: the new worst is recorded, its WARN is rate-limited */
    log_begin();
    now += 300000000ull; port_tick(&p, now);
    log_end(log, sizeof(log));
    CHECKF(count_str(log, "poll loop gap") == 0, "WARN not rate-limited: %s", log);
    CHECK(ctl_exec(&p, "status", out, sizeof(out)) == 0);
    CHECKF(strstr(out, "\nloop_gap_max_us=300000\n") != NULL && strstr(out, "\nloop_gap_max_at_ms=324\n") != NULL, "status: %s", out);

    /* PR #69 strictness: the exact token, no arguments; a refused form leaves the window alone */
    static const char *const bad[] = { "gapreset now", "gapreset 0", "gapresetx", "GAPRESET" };
    for (size_t i = 0; i < ARRAY_LEN(bad); i++)
        CHECKF(ctl_exec(&p, bad[i], out, sizeof(out)) == -1 && !strncmp(out, "err ", 4), "bad '%s' accepted: %s", bad[i], out);
    CHECK(ctl_exec(&p, "status", out, sizeof(out)) == 0);
    CHECKF(strstr(out, "\nloop_gap_win_us=300000\n") != NULL, "a refused gapreset reset the window: %s", out);
    teardown();
}

static void test_ctl_socket_hardening(void)
{
    TEST("INF-03: ctl socket uses 0600 perms, evicts idle slots > 2 s, and disconnects idle clients > 30 s");
    setup();
    char dir[] = "/tmp/openinferno-harden-XXXXXX", path[108];
    CHECK(mkdtemp(dir) != NULL);
    snprintf(path, sizeof(path), "%s/control", dir);
    ctl_t c;
    CHECK(ctl_listen(&c, path) == 0);

    /* 1. Socket permissions must be 0600 */
    struct stat st;
    CHECK(stat(path, &st) == 0);
    CHECKF((st.st_mode & 0777) == 0600, "ctl socket mode %04o != 0600", (unsigned)(st.st_mode & 0777));

    /* 2. Fill all CTL_CLIENTS slots with idle clients, advance 3 s, 5th client must evict & succeed */
    int f[CTL_CLIENTS + 1];
    for (int i = 0; i < CTL_CLIENTS; i++) {
        f[i] = ctl_connect_nb(path);
        ctl_poll(&c, &p);
    }
    now += 3000000000ull;
    f[CTL_CLIENTS] = ctl_connect_nb(path);
    CHECK(write(f[CTL_CLIENTS], "status\n", 7) == 7);
    char out[4096] = "";
    int got = 0;
    for (int i = 0; i < 10 && !strstr(out, "ok\n"); i++) {
        ctl_poll(&c, &p);
        ssize_t r = read(f[CTL_CLIENTS], out + got, sizeof(out) - 1 - (size_t)got);
        if (r > 0) { got += (int)r; out[got] = 0; }
    }
    CHECKF(strstr(out, "ok\n") != NULL, "5th client failed to evict >2s idle slot: out='%s'", out);
    for (int i = 0; i <= CTL_CLIENTS; i++) close(f[i]);
    for (int i = 0; i < 4; i++) ctl_poll(&c, &p);

    /* 3. Idle client closed at 31 s while active client refreshed at 15 s stays open */
    int ci = ctl_connect_nb(path);
    ctl_poll(&c, &p);
    int ca = ctl_connect_nb(path);
    ctl_poll(&c, &p);

    now += 15000000000ull;
    ctl_poll(&c, &p);
    CHECK(write(ca, "status\n", 7) == 7);
    memset(out, 0, sizeof(out)); got = 0;
    for (int i = 0; i < 10 && !strstr(out, "ok\n"); i++) {
        ctl_poll(&c, &p);
        ssize_t r = read(ca, out + got, sizeof(out) - 1 - (size_t)got);
        if (r > 0) { got += (int)r; out[got] = 0; }
    }
    CHECKF(strstr(out, "ok\n") != NULL, "active client failed at 15 s");

    now += 16000000000ull;
    ctl_poll(&c, &p);
    char tmp[32];
    ssize_t rc = read(ci, tmp, sizeof(tmp));
    CHECKF(rc == 0, "idle ctl client not disconnected at 31 s (rc=%zd errno=%d)", rc, errno);

    CHECK(write(ca, "status\n", 7) == 7);
    memset(out, 0, sizeof(out)); got = 0;
    for (int i = 0; i < 10 && !strstr(out, "ok\n"); i++) {
        ctl_poll(&c, &p);
        ssize_t r = read(ca, out + got, sizeof(out) - 1 - (size_t)got);
        if (r > 0) { got += (int)r; out[got] = 0; }
    }
    CHECKF(strstr(out, "ok\n") != NULL, "active client unexpectedly closed at 31 s");

    close(ci);
    close(ca);
    ctl_close(&c);
    rmdir(dir);
    teardown();
}

static void test_flowctl_reflection_hardening(void)
{
    TEST("flowctl rejects spoofed, multicast, loopback, broadcast, and subnet broadcast rip");
    setup();
    uint8_t q[600], out[64];
    uint16_t ch[2] = { 1, 2 };
    int n = fc_build_request(&p, 1, 48000, 24, 16, ch, 2, 50000, "1_0", q, sizeof(q));
    int m = flowctl_handle(&p, IP4(192, 0, 2, 99), q, n, out, sizeof(out));
    CHECK(m >= RR_HDR && get16(out + 8) == 0x0302);
    int rd = get16(q + 10 + 14);
    put32(q + rd + 4, IP4(239, 69, 1, 1));
    m = flowctl_handle(&p, IP4(239, 69, 1, 1), q, n, out, sizeof(out));
    CHECK(m >= RR_HDR && get16(out + 8) == 0x0302);
    put32(q + rd + 4, IP4(127, 0, 0, 1));
    m = flowctl_handle(&p, IP4(127, 0, 0, 1), q, n, out, sizeof(out));
    CHECK(m >= RR_HDR && get16(out + 8) == 0x0302);
    put32(q + rd + 4, 0xffffffffu);
    m = flowctl_handle(&p, 0xffffffffu, q, n, out, sizeof(out));
    CHECK(m >= RR_HDR && get16(out + 8) == 0x0302);
    net_set_ip(p.net, IP4(192, 0, 2, 10), IP4(255, 255, 255, 0), 0);
    put32(q + rd + 4, IP4(192, 0, 2, 255));
    m = flowctl_handle(&p, IP4(192, 0, 2, 255), q, n, out, sizeof(out));
    CHECK(m >= RR_HDR && get16(out + 8) == 0x0302);
    put32(q + rd + 4, IP4(192, 0, 2, 0));
    m = flowctl_handle(&p, IP4(192, 0, 2, 0), q, n, out, sizeof(out));
    CHECK(m >= RR_HDR && get16(out + 8) == 0x0302);
    teardown();
}

int main(void)
{
    g_log_level = LOG_ERR; g_now_ns = vnow;
    test_reused_flow_budget(); test_handle_update_budget(); test_save_failure(); test_save_retry();
    test_mac_refresh(); test_control_backpressure();
    test_control_eof(); test_control_errors(); test_capabilities(); test_discovery_flood();
    test_cancel_pending(); test_latency_transitions(); test_latency_fit(); test_rate_transitions(); test_distinct_discovery_clients();
    test_small_builds();
    test_channel_pages();
    test_mcast_channel_bounds();
    test_sub_names();
    test_save_fsync();
    test_bulk_unsubscribe();
    test_mcast_format_bounds();
    test_arc_tx_flow_labels();
    test_unknown_opcode();
    test_info_rate_limit();
    test_ctl_strictness();
    test_ctl_socket_hardening();
    test_loop_gap_window();
    test_flowctl_reflection_hardening();
    return t_done("test_edges");
}

#define _GNU_SOURCE
/* ctl.c - the local control socket: OMC (through the AMU relay, or directly in host tests) sets the port up with
 * one-line text commands and reads its state. Protocol (each command answers lines, then "ok" or "err <why>"):
 *   deskname <NAME>            the device becomes "<NAME>-<n>"
 *   rate 48000|96000           latency 0.5|1|2|5 (ms; or the mode 0..3 as "mode <m>")
 *   channels <1..CAPS columns> (half at 96 kHz)   txname <k> <name>   rxname <k> <name>
 *   sub <k> <txchannel>@<device>   unsub <k>
 *   mcast <id> <ch,ch,...>     mcastdel <id>
 *   ptp off|auto|leader|follower [steer]    clock owner|none
 *   clockfail holdover|leader  the desk clock on source loss (GO LEADER: also "master", "internal"); at once if lost now
 *   clockmode leader|follow    leader - Desk leads, follow - Sync to Dante: the live clock mode switch (the desk clock
 *                              owner only), saved
 *   status                     key=value lines            quit
 *   gapreset                   zero loop_gap_win_us (the worst poll-loop gap since the reset; loop_gap_max_us and
 *                              loop_gap_max_at_ms stay since start)
 * Part of OpenProSeries inferno-portd. Licence: GPL-3.0-or-later.
 */
#include "ctl.h"
#include "clock.h"
#include "fpga_model.h"
#include "ptp.h"
#include "relay.h"
#include "regs.h"
#include "util.h"

#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

int settings_apply_line(port_t *p, const char *line, int at_start);

static int parse_long(const char *s, long *out)
{
    if (!s || !*s) return -1;
    errno = 0;
    char *end;
    long v = strtol(s, &end, 10);
    if (errno || end == s || *end) return -1;
    *out = v;
    return 0;
}

static void outf(char *out, size_t sz, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
static void outf(char *out, size_t sz, const char *fmt, ...)
{
    size_t l = strlen(out);
    if (l + 1 >= sz) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(out + l, sz - l, fmt, ap);
    va_end(ap);
}

static void status(port_t *p, char *o, size_t sz)
{
    char b[16];
    outf(o, sz, "name=%s\nport=%d\nip=%s\nrate=%d\nlatency_ns=%u\nchannels=%d\n", p->name, p->n + 1, ip_str(net_ip(p->net), b), p->fs,
         port_latency_ns(p), p->channels);
    if (p->ptp) {
        ptp_stats_t s;
        ptp_get_stats(p->ptp, &s);
        outf(o, sz, "ptp_state=%s\nptp_offset_ns=%.0f\nptp_delay_ns=%.0f\nptp_samples=%llu\nptp_syncs_rx=%llu\nptp_syncs_tx=%llu\n",
             ptp_state_name(s.state), s.offset_ns, s.delay_ns, (unsigned long long)s.samples, (unsigned long long)s.syncs_rx,
             (unsigned long long)s.syncs_tx);
        outf(o, sz, "ptp_fups_rx=%llu\nptp_dreq_tx=%llu\nptp_dreq_rx=%llu\nptp_dresp_tx=%llu\nptp_dresp_rx=%llu\nptp_servo=%d\n",
             (unsigned long long)s.fups_rx, (unsigned long long)s.dreq_tx, (unsigned long long)s.dreq_rx, (unsigned long long)s.dresp_tx,
             (unsigned long long)s.dresp_rx, s.servo_state);
        outf(o, sz, "ptp_leader=%02x%02x%02x%02x%02x%02x\n", s.leader_uuid[0], s.leader_uuid[1], s.leader_uuid[2], s.leader_uuid[3],
             s.leader_uuid[4], s.leader_uuid[5]);
        if (s.competing_leader) {
            char cb[32];
            outf(o, sz, "ptp_notice=Another PTP leader on the Dante network: %s/%02x:%02x:%02x:%02x:%02x:%02x\n",
                 ip_str(s.competing_ip, cb), s.competing_uuid[0], s.competing_uuid[1], s.competing_uuid[2],
                 s.competing_uuid[3], s.competing_uuid[4], s.competing_uuid[5]);
        }
    }
    outf(o, sz, "clock_ready=%d\n", !p->ptp || p->clock_ready);
    /* the desk clock owner: leader - Desk leads, follow - Sync to Dante (ctl clockmode); the mode in force, not the saved word */
    if (p->ptp && p->clk && dclock_owner(p->clk)) outf(o, sz, "clockmode=%s\n", port_clockmode(p) == CLOCKMODE_FOLLOW ? "follow" : "leader");
    if (p->clk) {
        dclock_stats_t c;
        dclock_get_stats(p->clk, &c);
        outf(o, sz, "clock_mode=%d\nclock_locked=%d\nclock_ppb=%.1f\nclock_steps=%llu\nmedia_loads=%llu\nmedia_err=%.2f\n", c.mode,
             c.locked, c.ppb, (unsigned long long)c.steps, (unsigned long long)c.media_loads, c.media_err);
        outf(o, sz, "audio_phase=%.4f\naudio_ppm=%.3f\ncs2k_ratio=0x%08x\ncs2k_ppm=%.3f\ncs2k_writes=%llu\nclock_fail=%s\n", c.audio_phase,
             c.audio_ppm, c.cs2k_ratio, c.cs2k_ppm, (unsigned long long)c.cs2k_writes, c.fail_leader ? "leader" : "holdover");
        outf(o, sz, "media_drift_alarm=%d\n", p->drift_alarm);
    }
    int ntx = 0, nrx = 0;
    for (int f = 0; f < NTXF; f++)
        if (p->tx[f].used) {
            ntx++;
            outf(o, sz, "txflow%d=%s %s:%u %dch fpp%d%s\n", f + 1, p->tx[f].multicast ? "mcast" : "ucast", ip_str(p->tx[f].dst_ip, b),
                 p->tx[f].dst_port, p->tx[f].nch, p->tx[f].fpp, p->tx[f].programmed ? "" : " (waiting)");
        }
    for (int f = 0; f < NRXF; f++)
        if (p->rx[f].used) {
            nrx++;
            outf(o, sz, "rxflow%d=%s %s %dch fpp%d state%d pkts%u\n", f + 1, p->rx[f].multicast ? "mcast" : "ucast", p->rx[f].host,
                 p->rx[f].nch, p->rx[f].fpp, p->rx[f].state, (uint32_t)(p->rx[f].pkts - p->rx[f].pkts_base));
        }
    outf(o, sz, "txflows=%d\nrxflows=%d\n", ntx, nrx);
    int subs = 0, rcv = 0;
    for (int k = 0; k < MAX_CH; k++)
        if (p->sub[k].active) {
            subs++;
            rcv += p->sub[k].status == SUB_RX_UNICAST || p->sub[k].status == SUB_RX_MULTICAST;
        }
    outf(o, sz, "subs=%d\nsubs_receiving=%d\nsubs_gen=%llu\n", subs, rcv, (unsigned long long)p->subs_gen);
    outf(o, sz, "hw_tx_packets=%u\nhw_rx_ok=%u\nhw_rx_late=%u\nhw_rx_early=%u\nhw_rx_bad=%u\nhw_rx_late_part=%u\n",
         port_rd(p->hw, INF_TX_PACKETS), port_rd(p->hw, INF_RX_OK), port_rd(p->hw, INF_RX_LATE), port_rd(p->hw, INF_RX_EARLY),
         port_rd(p->hw, INF_RX_BAD), port_rd(p->hw, INF_RX_LATE_PART));
    uint32_t pok = port_rd(p->hw, INF_MODEL_RXPAT_OK), pbad = port_rd(p->hw, INF_MODEL_RXPAT_BAD);
    if (pok || pbad) outf(o, sz, "model_pattern_ok=%u\nmodel_pattern_bad=%u\n", pok, pbad);
    net_stats_t ns;
    net_get_stats(p->net, &ns);
    outf(o, sz, "net_rx=%llu\nnet_tx=%llu\nnet_drops=%llu\n", (unsigned long long)ns.rx, (unsigned long long)ns.tx,
         (unsigned long long)ns.drops);
    if (p->hw->stamp_known) outf(o, sz, "stamp_corr=%+d/%+d\n", (int)p->hw->rx_stamp_ns, (int)p->hw->tx_stamp_ns);
    else outf(o, sz, "stamp_corr=unknown\n");
    if (p->relay) {
        relay_stats_t rs;
        relay_get_stats(p->relay, &rs);
        outf(o, sz, "relay=%s\nrelay_rx=%llu\nrelay_tx=%llu\nrelay_rx_drops=%llu\nrelay_tx_denied=%llu\n",
             rs.open ? "open" : "closed", (unsigned long long)rs.rx_pkts, (unsigned long long)rs.tx_pkts,
             (unsigned long long)rs.rx_drops, (unsigned long long)rs.tx_denied);
    }
    outf(o, sz, "loop_gap_max_us=%llu\nloop_gap_max_at_ms=%llu\nloop_gap_win_us=%llu\n", (unsigned long long)(p->tick_gap_max / 1000),
         (unsigned long long)(p->tick_gap_max_at / 1000000), (unsigned long long)(p->tick_gap_win / 1000));
}

static const char *sub_status_name(int st)
{
    switch (st) {
    case SUB_NONE:         return "none";
    case SUB_UNRESOLVED:   return "unresolved";
    case SUB_IN_PROGRESS:  return "in_progress";
    case SUB_TOO_MANY:     return "too_many";
    case SUB_TX_FAIL:      return "tx_fail";
    case SUB_LATENCY:      return "latency";
    case SUB_LATE:         return "late";
    case SUB_RX_UNICAST:   return "rx_unicast";
    case SUB_RX_MULTICAST: return "rx_multicast";
    default:               return "unknown";
    }
}

static void subs_list(const port_t *p, char *o, size_t sz)
{
    char b[16];
    for (int k = 0; k < MAX_CH; k++) {
        const sub_t *s = &p->sub[k];
        if (!s->active) continue;
        unsigned txnum = 0;
        uint32_t ip = 0;
        if (s->flow >= 0 && s->flow < NRXF && p->rx[s->flow].used) {
            const rxflow_t *r = &p->rx[s->flow];
            if (s->slot >= 0 && s->slot < MAXFCH) {
                txnum = r->txch[s->slot];
                if (!txnum && r->state == 2) txnum = r->pend_txch[s->slot];
            }
            ip = r->src_ip ? r->src_ip : r->ctl_ip;
        }
        outf(o, sz, "rx=%d txch=%s txdev=%s txnum=%u status=%s ip=%s\n",
             k + 1, s->txch, s->txhost, txnum, sub_status_name(s->status), ip_str(ip, b));
    }
}

int ctl_exec(port_t *p, const char *line, char *out, size_t sz)
{
    out[0] = 0;
    char cmd[32] = "", a[128] = "", b[128] = "";
    int n = sscanf(line, "%31s %127s %127s", cmd, a, b);
    if (n < 1) { outf(out, sz, "err empty\n"); return -1; }
    snprintf(p->ctl_last, sizeof(p->ctl_last), "%.15s", cmd);
    p->ctl_last_at = g_now();
    if (!strcmp(cmd, "status")) { status(p, out, sz); outf(out, sz, "ok\n"); return 0; }
    if (!strcmp(cmd, "subs")) { subs_list(p, out, sz); outf(out, sz, "ok\n"); return 0; }
    if (!strcmp(cmd, "relay")) {
        if (!p->relay) { outf(out, sz, "err no relay\n"); return -1; }
        char c1[32] = "", c2[32] = "", c3[64] = "", c4[64] = "";
        int rn = sscanf(line, "%*s %31s %31s %63s %63s", c1, c2, c3, c4);
        if (rn >= 1 && !strcmp(c1, "close")) { relay_close(p->relay); outf(out, sz, "ok\n"); return 0; }
        if (rn >= 4 && !strcmp(c1, "claim") && !strcmp(c2, "tcp-ephemeral")) {
            char *e1, *e2; long lo = strtol(c3, &e1, 10), hi = strtol(c4, &e2, 10);
            if (*e1 || *e2 || lo < 0 || hi > 65535 || relay_claim_tcp(p->relay, (uint16_t)lo, (uint16_t)hi)) {
                outf(out, sz, "err relay claim refused\n"); return -1;
            }
            outf(out, sz, "ok\n"); return 0;
        }
        if (rn >= 2 && !strcmp(c1, "unclaim") && !strcmp(c2, "tcp-ephemeral")) {
            relay_unclaim_tcp(p->relay); outf(out, sz, "ok\n"); return 0;
        }
        if (rn >= 3 && !strcmp(c1, "claim") && !strcmp(c2, "udp")) {
            char *e1; long pt = strtol(c3, &e1, 10);
            if (*e1 || pt < 0 || pt > 65535 || relay_claim_udp(p->relay, (uint16_t)pt)) {
                outf(out, sz, "err relay claim refused\n"); return -1;
            }
            outf(out, sz, "ok\n"); return 0;
        }
        if (rn >= 3 && !strcmp(c1, "unclaim") && !strcmp(c2, "udp")) {
            char *e1; long pt = strtol(c3, &e1, 10);
            if (*e1 || pt < 0 || pt > 65535 || relay_unclaim_udp(p->relay, (uint16_t)pt)) {
                outf(out, sz, "err relay unclaim failed\n"); return -1;
            }
            outf(out, sz, "ok\n"); return 0;
        }
        if (rn >= 2 && !strcmp(c1, "join")) {
            uint32_t grp = 0;
            if (parse_ip(c2, &grp) || relay_join(p->relay, grp)) {
                outf(out, sz, "err relay join refused\n"); return -1;
            }
            outf(out, sz, "ok\n"); return 0;
        }
        if (rn >= 2 && !strcmp(c1, "leave")) {
            uint32_t grp = 0;
            if (parse_ip(c2, &grp) || relay_leave(p->relay, grp)) {
                outf(out, sz, "err relay leave failed\n"); return -1;
            }
            outf(out, sz, "ok\n"); return 0;
        }
        outf(out, sz, "err bad relay command\n"); return -1;
    }
    if (!strcmp(cmd, "colsrc") && n >= 2) {
        /* model only: which transmitter column k plays */
        if (!p->hw || !p->hw->is_model) { outf(out, sz, "err model only\n"); return -1; }
        long k;
        if (parse_long(a, &k) || k < 1 || k > MAX_CH) { outf(out, sz, "err 1..%d\n", MAX_CH); return -1; }
        port_wr(p->hw, INF_MODEL_COLSRC, (uint32_t)(k - 1));
        uint32_t v = port_rd(p->hw, INF_MODEL_COLSRC);
        if (v & 0x80000000u) outf(out, sz, "colsrc=%u:%u\n", (v >> 16) & 15, (v & 63) + 1);
        else outf(out, sz, "colsrc=none\n");
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "latency") && n >= 2) {
        errno = 0;
        char *end;
        double ms = strtod(a, &end);
        if (errno || end == a || *end || !(ms > 0.0 && ms <= 5.0)) {
            outf(out, sz, "err 0.5|1|2|5\n"); return -1;
        }
        int m = ms <= 0.5 ? 0 : ms <= 1 ? 1 : ms <= 2 ? 2 : 3;
        if (port_set_latency(p, m)) { outf(out, sz, "err refused by the build\n"); return -1; }
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "mode") && n >= 2) {
        long mode;
        if (parse_long(a, &mode) || mode < 0 || mode > 3 || port_set_latency(p, (int)mode)) {
            outf(out, sz, "err refused latency mode\n"); return -1;
        }
        outf(out, sz, "ok\n"); return 0;
    }
    if (!strcmp(cmd, "channels") && n >= 2) {
        long k;
        int lim = p->fs > 50000 ? p->caps_ch / 2 : p->caps_ch;
        if (parse_long(a, &k) || k < 1 || k > lim) { outf(out, sz, "err 1..%d\n", lim); return -1; }
        port_unadvertise(p);
        p->channels = (int)k;
        port_apply_hw(p);
        port_advertise(p);
        p->dirty = 1;
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "rate") && n >= 2) {
        long fs;
        if (parse_long(a, &fs) || (fs != 48000 && fs != 96000)) { outf(out, sz, "err 48000 or 96000\n"); return -1; }
        if (port_set_rate(p, (int)fs)) { outf(out, sz, "err rate exceeds multicast budget\n"); return -1; }
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "unsub") && n >= 2) {
        long k;
        if (parse_long(a, &k) || k < 1 || k > MAX_CH) { outf(out, sz, "err 1..%d\n", MAX_CH); return -1; }
        sub_unsubscribe(p, (int)k - 1); outf(out, sz, "ok\n"); return 0;
    }
    if (!strcmp(cmd, "rxname") && n >= 3) {
        long k;
        if (parse_long(a, &k) || k < 1 || k > MAX_CH) { outf(out, sz, "err 1..%d\n", MAX_CH); return -1; }
        const char *name = line;
        while (*name == ' ' || *name == '\t') name++;
        while (*name && *name != ' ' && *name != '\t') name++;
        while (*name == ' ' || *name == '\t') name++;
        while (*name && *name != ' ' && *name != '\t') name++;
        while (*name == ' ' || *name == '\t') name++;
        port_rename_rx(p, (int)k - 1, name);
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "mcastdel") && n >= 2) {
        long id;
        if (parse_long(a, &id) || id < 1 || id > INT_MAX) { outf(out, sz, "err no such flow\n"); return -1; }
        int r = txflow_delete_mcast(p, (int)id - 1);
        outf(out, sz, r ? "err no such flow\n" : "ok\n");
        return r;
    }
    if (!strcmp(cmd, "ptp") && n >= 2 && p->ptp) {
        int role = !strcmp(a, "off") ? PTP_ROLE_OFF : !strcmp(a, "leader") ? PTP_ROLE_LEADER :
                   !strcmp(a, "follower") ? PTP_ROLE_FOLLOWER : !strcmp(a, "auto") ? PTP_ROLE_AUTO : -1;
        if (role < 0 || (n >= 3 && strcmp(b, "steer"))) {
            outf(out, sz, "err ptp off|auto|leader|follower [steer]\n"); return -1;
        }
        int steer = n >= 3;
        if (steer && !(p->clk && dclock_owner(p->clk))) { outf(out, sz, "err steer needs the desk clock owner (--owner)\n"); return -1; }
        ptp_set_role(p->ptp, role, steer);
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "clockfail") && n >= 2 && p->clk) {
        /* as the start option --fail-leader (--fail-master: the old alias), at run time; the words of OMC's ClockFailFromKey */
        int lead = !strcmp(a, "leader") || !strcmp(a, "master") || !strcmp(a, "internal");
        if (!lead && strcmp(a, "holdover")) { outf(out, sz, "err holdover or leader\n"); return -1; }
        dclock_set_fail(p->clk, lead);
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "clockmode") && n >= 2) {
        int m = !strcmp(a, "leader") ? CLOCKMODE_LEADER : !strcmp(a, "follow") ? CLOCKMODE_FOLLOW : 0;
        if (!m) { outf(out, sz, "err leader or follow\n"); return -1; }
        if (port_set_clockmode(p, m)) { outf(out, sz, "err clockmode needs the desk clock owner (--owner)\n"); return -1; }
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "gapreset")) {
        if (n != 1) { outf(out, sz, "err gapreset takes no arguments\n"); return -1; }
        p->tick_gap_win = 0;
        outf(out, sz, "ok\n");
        return 0;
    }
    if (!strcmp(cmd, "quit")) { outf(out, sz, "ok\n"); return 1; }
    if (settings_apply_line(p, line, 0) == 0) { outf(out, sz, "ok\n"); return 0; }
    outf(out, sz, "err unknown command\n");
    return -1;
}

/* ---- the socket */
int ctl_listen(ctl_t *c, const char *path)
{
    memset(c, 0, sizeof(*c));
    for (int i = 0; i < CTL_CLIENTS; i++) c->cl[i].fd = -1;
    c->lfd = socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK, 0);
    if (c->lfd < 0) return -1;
    struct sockaddr_un sa;
    memset(&sa, 0, sizeof(sa));
    sa.sun_family = AF_UNIX;
    snprintf(sa.sun_path, sizeof(sa.sun_path), "%s", path);
    unlink(path);
    if (bind(c->lfd, (struct sockaddr *)&sa, sizeof(sa)) || chmod(path, 0600) || listen(c->lfd, 4)) {
        close(c->lfd); unlink(path); c->lfd = -1; return -1;
    }
    snprintf(c->path, sizeof(c->path), "%s", path);
    return 0;
}

/* 1: fully sent; 0: backpressure; -1: connection failed. */
static int ctl_flush(struct ctl_client *k)
{
    while (k->out_pos < k->out_len) {
        ssize_t n = send(k->fd, k->out + k->out_pos, (size_t)(k->out_len - k->out_pos), MSG_NOSIGNAL);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 0;
        if (n <= 0) return -1;
        k->out_pos += (int)n;
    }
    k->out_pos = k->out_len = 0;
    return 1;
}

/* send "ok\n" with one attached fd via SCM_RIGHTS; returns 0 on success, -1 on failure */
static int send_fd_ok(int cfd, int pass_fd)
{
    char ok[3] = { 'o', 'k', '\n' };
    struct iovec iov = { ok, sizeof(ok) };
    union { char buf[CMSG_SPACE(sizeof(int))]; struct cmsghdr align; } u;
    memset(&u, 0, sizeof(u));
    struct msghdr mh;
    memset(&mh, 0, sizeof(mh));
    mh.msg_iov = &iov;
    mh.msg_iovlen = 1;
    mh.msg_control = u.buf;
    mh.msg_controllen = sizeof(u.buf);
    struct cmsghdr *cm = CMSG_FIRSTHDR(&mh);
    cm->cmsg_level = SOL_SOCKET;
    cm->cmsg_type = SCM_RIGHTS;
    cm->cmsg_len = CMSG_LEN(sizeof(int));
    memcpy(CMSG_DATA(cm), &pass_fd, sizeof(int));
    ssize_t n;
    do { n = sendmsg(cfd, &mh, MSG_NOSIGNAL); } while (n < 0 && errno == EINTR);
    return n == (ssize_t)sizeof(ok) ? 0 : -1;
}

#define CTL_IDLE_NS       30000000000ull
#define CTL_EVICT_IDLE_NS 2000000000ull

int ctl_poll(ctl_t *c, port_t *p)
{
    int quit = 0;
    if (c->lfd < 0) return 0;
    uint64_t now = g_now();
    for (int acc = 0; acc < CTL_CLIENTS + 2; acc++) {
        int fd = accept(c->lfd, NULL, NULL);
        if (fd < 0) break;
        struct ucred uc;
        socklen_t ul = sizeof(uc);
        if (getsockopt(fd, SOL_SOCKET, SO_PEERCRED, &uc, &ul) != 0 || ul != sizeof(uc) ||
            (uc.uid != geteuid() && uc.uid != 0) || fcntl(fd, F_SETFL, O_NONBLOCK) != 0) {
            close(fd);
            continue;
        }
        int slot = -1;
        for (int i = 0; i < CTL_CLIENTS; i++) {
            if (c->cl[i].fd < 0) { slot = i; break; }
        }
        if (slot < 0) {
            int ev = -1;
            for (int i = 0; i < CTL_CLIENTS; i++) {
                if (c->cl[i].last_active && now >= c->cl[i].last_active &&
                    now - c->cl[i].last_active >= CTL_EVICT_IDLE_NS) {
                    if (ev < 0 || c->cl[i].last_active < c->cl[ev].last_active) ev = i;
                }
            }
            if (ev >= 0) {
                close(c->cl[ev].fd);
                c->cl[ev].fd = -1;
                slot = ev;
            }
        }
        if (slot < 0) { close(fd); continue; }
        memset(&c->cl[slot], 0, sizeof(c->cl[slot]));
        c->cl[slot].fd = fd;
        c->cl[slot].last_active = now;
    }
    for (int i = 0; i < CTL_CLIENTS; i++) {
        struct ctl_client *k = &c->cl[i];
        if (k->fd < 0) continue;
        if (!k->last_active) k->last_active = now;
        int had_out = k->out_len > k->out_pos, prev_pos = k->out_pos;
        int sent = ctl_flush(k);
        if (sent < 0) { close(k->fd); k->fd = -1; continue; }
        if (had_out && (sent == 1 || k->out_pos != prev_pos)) k->last_active = now;
        if (!sent) {
            if (now >= k->last_active && now - k->last_active >= CTL_IDLE_NS) {
                close(k->fd); k->fd = -1;
            }
            continue;
        }
        if (k->quit) { quit = 1; continue; }
        ssize_t r = read(k->fd, k->buf + k->n, sizeof(k->buf) - 1 - (size_t)k->n);
        if ((r == 0 && !memchr(k->buf, '\n', (size_t)k->n)) || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
            close(k->fd); k->fd = -1; continue;
        }
        if (r > 0) { k->n += (int)r; k->last_active = now; }
        k->buf[k->n] = 0;
        char *nl;
        while ((nl = strchr(k->buf, '\n'))) {
            *nl = 0;
            if (nl > k->buf && nl[-1] == '\r') nl[-1] = 0;
            char r1[16] = "", r2[16] = "";
            if (sscanf(k->buf, "%15s %15s", r1, r2) == 2 && !strcmp(r1, "relay") && !strcmp(r2, "open")) {
                int peer = p->relay ? relay_open_pair(p->relay) : -1;
                if (peer >= 0) {
                    int ok = send_fd_ok(k->fd, peer);
                    close(peer);
                    if (ok != 0) { relay_close(p->relay); close(k->fd); k->fd = -1; break; }
                    k->out_len = 0;
                    k->last_active = now;
                    int used = (int)(nl + 1 - k->buf);
                    memmove(k->buf, nl + 1, (size_t)(k->n - used) + 1); k->n -= used;
                    continue;
                }
                snprintf(k->out, sizeof(k->out), "err relay unavailable\n");
                k->out_len = (int)strlen(k->out);
            } else {
                k->quit = ctl_exec(p, k->buf, k->out, sizeof(k->out)) == 1;
                k->out_len = (int)strlen(k->out);
            }
            k->last_active = now;
            int used = (int)(nl + 1 - k->buf);
            memmove(k->buf, nl + 1, (size_t)(k->n - used) + 1); k->n -= used;
            had_out = k->out_len > k->out_pos; prev_pos = k->out_pos;
            sent = ctl_flush(k);
            if (sent < 0) { close(k->fd); k->fd = -1; break; }
            if (had_out && (sent == 1 || k->out_pos != prev_pos)) k->last_active = now;
            if (!sent) break;
            if (k->quit) { quit = 1; break; }
        }
        if (k->fd >= 0 && (k->n >= (int)sizeof(k->buf) - 1 ||
            (!k->quit && now >= k->last_active && now - k->last_active >= CTL_IDLE_NS))) {
            close(k->fd); k->fd = -1;
        }
    }
    return quit;
}

void ctl_close(ctl_t *c)
{
    for (int i = 0; i < CTL_CLIENTS; i++) if (c->cl[i].fd >= 0) close(c->cl[i].fd);
    if (c->lfd >= 0) { close(c->lfd); unlink(c->path); }
}

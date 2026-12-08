/* daemon.c - brings one port up on a register backend (main.c and the in-process tests use it).
 * Part of OpenProSeries inferno-portd. Licence: GPL-3.0-or-later.
 */
#include "daemon.h"
#include "clock.h"
#include "pktq.h"
#include "ptp.h"
#include "relay.h"
#include "regs.h"
#include "util.h"

#include <stdio.h>

static void on_load(void *ctx) { txflows_reanchor((port_t *)ctx); }

static void clock_mute(void *ctx)
{
    port_t *p = ctx;
    p->clock_ready = 0;
    port_wr(p->hw, INF_CTRL, port_rd(p->hw, INF_CTRL) & ~3u);
}

int portd_start(port_t *p, hw_t *hw, const portd_opts_t *o)
{
    p->hw = hw;
    p->started_at = g_now();
    if (o->ptp_steer && !o->clock_owner) {   /* dclock_step / write_incs act only for the owner: the steps would vanish */
        LOGE("--steer needs --owner (only the desk clock owner can step or steer the clock)");
        return -1;
    }
    if (o->trim_ppm != 0.0 && !o->clock_owner) {   /* as --steer: only the owner writes PTP_INCR / MEDIA_INC */
        LOGE("--trim-ppm needs --owner (only the desk clock owner sets the clock's frequency)");
        return -1;
    }
    uint32_t id = port_rd(hw, AOIP_ID), iid = port_rd(hw, INF_ID);
    if (id != AOIP_ID_VALUE || iid != INF_ID_VALUE) {
        LOGE("port block: IDs 0x%08x / 0x%08x (want OAP2 / OIN2): not an Inferno-capable port", id, iid);
        return -1;
    }
    /* ptp_clock loads its media seconds from the clock port's +0x100 block (SET_MSEC / SET_MSUB, top_ecp5 smsec[0]):
     * either a full Inferno block (OIN2 at +0x100) or the clock-port media-seconds shim (OMS1 at +0x1FC). Without either
     * (io b32 / octet-15: Inferno on port F only), CLOCK_CMD bit 1 zeroes the desk's media seconds on every load. */
    if (o->clock_owner) {
        uint32_t cid = hw_rd(hw, hw->clock_base + INF_ID);
        uint32_t oms = hw_rd(hw, hw->clock_base + INF_OMS_ID);
        if (cid != INF_ID_VALUE && oms != INF_OMS_ID_VALUE) {
            LOGE("--owner: clock port has neither Inferno (0x%08x at +0x100, want OIN2) nor media-seconds shim "
                 "(0x%08x at +0x1FC, want OMS1): this io image cannot load the media clock", cid, oms);
            return -1;
        }
    }
    uint32_t caps = port_rd(hw, INF_CAPS), caps2 = port_rd(hw, INF_CAPS2);
    p->caps_ch = (int)(caps & 0xFF);
    p->caps_fch = (int)((caps >> 8) & 0xFF);
    p->caps_txf = (int)((caps >> 16) & 0xFF);
    p->caps_rxf = (int)(caps >> 24);
    p->maxlat = (int)((caps2 >> 8) & 3);
    if (p->caps_ch < p->channels) p->channels = p->caps_ch;
    /* the caps are the run-time limits; refuse only what the static tables cannot hold, or a port with no flows */
    if (p->caps_ch < 1 || p->caps_ch > MAX_CH || p->caps_fch < 1 || p->caps_fch > MAXFCH || p->caps_txf > NTXF ||
        p->caps_rxf > NRXF || p->caps_txf + p->caps_rxf == 0) {
        LOGE("incompatible FPGA: %d columns, %d TX / %d RX flows, %d ch per flow (supported: 1..%d columns, 0..%d / 0..%d flows "
             "but not none, 1..%d ch per flow)", p->caps_ch, p->caps_txf, p->caps_rxf, p->caps_fch, MAX_CH, NTXF, NRXF, MAXFCH);
        return -1;
    }
    if (pktq_init(hw)) return -1;
    p->net = net_new(hw, p->mac);
    p->relay = relay_new(p->net);
    net_set_ip(p->net, p->cfg_ip, p->cfg_mask, p->cfg_gw);
    p->mdns = mdns_new(p->net);
    port_set_identity(p);
    if (p->state_path[0]) settings_load(p);
    int limit = p->fs > 50000 ? p->caps_ch / 2 : p->caps_ch;   /* 96 kHz plays half the build's columns */
    if (p->channels > limit) p->channels = limit;
    port_set_identity(p);
    snprintf(g_log_tag, sizeof(g_log_tag), "%s", p->name);
    arc_init(p);
    cmc_init(p);
    flowctl_init(p);
    sub_init(p);
    if (p->state_path[0]) {   /* subscriptions and bundles of the state file (they need the stack) */
        FILE *f = fopen(p->state_path, "r");
        char line[256];
        int settings_apply_line(port_t *, const char *, int);
        if (f) {
            while (fgets(line, sizeof(line), f))
                if (!strncmp(line, "sub ", 4) || !strncmp(line, "mcast ", 6)) settings_apply_line(p, line, 1);
            fclose(f);
        }
        p->dirty = 0;
    }
    dclock_cfg_t dc = { o->clock_owner, p->fs, o->audio_loop, o->cs2k, o->cs2k_r0, o->fail_leader, o->acq_ppm_s, o->trim_ppm };
    p->clk = dclock_new(hw, &dc);
    dclock_on_load(p->clk, on_load, p);
    if (o->clock_owner) hw_wr(hw, hw->clock_base + INF_MEDIA_FS, (uint32_t)p->fs);   /* port 0's rate drives the desk clock */
    ptp_cfg_t pc = { o->ptp_role, o->log_sync, o->stratum ? o->stratum : 4, (int16_t)0xF060, o->ptp_steer,
                     ptp_ready_ns(hw->sw_stamps, o->ready_us) };
    LOGI("clock ready at |offset| < %.0f us held 1 s (%s)", pc.ready_ns / 1000.0,
         o->ready_us ? "--ready-us" : hw->sw_stamps ? "software stamps" : "hardware stamps");
    if (o->trim_ppm != 0.0)
        LOGI("--trim-ppm %+.3f: Desk leads glides the NCO there at %.0f ppm/s (Sync to Dante: the servo's frequency)", o->trim_ppm,
             DCLK_LEAD_GLIDE_PPM_S);
    p->ptp = ptp_new(p->net, p->clk, p->mac, &pc);
    ptp_on_mute(p->ptp, clock_mute, p);
    if (p->clockmode && port_set_clockmode(p, p->clockmode)) LOGW("saved clockmode needs --owner: kept the launch PTP role");
    port_apply_hw(p);
    if (net_ready(p->net)) {
        info_init(p);
        port_advertise(p);
    }
    LOGI("port %d up: %d TX / %d RX channels at %d Hz, latency %u ns, PTP role %d%s", p->n + 1, port_tx_channels(p), port_rx_channels(p), p->fs,
         port_latency_ns(p), o->ptp_role, o->clock_owner ? ", desk clock owner" : "");
    return 0;
}

void portd_stop(port_t *p)
{
    port_unadvertise(p);
    sub_shutdown(p);
    uint32_t z = 0;
    for (int f = 0; f < p->caps_txf; f++) tbl_write(p->hw, TBL_TX(f, 0), &z, 1);
    for (int f = 0; f < p->caps_rxf; f++) tbl_write(p->hw, TBL_RX(f, 0), &z, 1);
    if (p->state_path[0]) settings_save(p);
    if (p->ptp) ptp_free(p->ptp);
    if (p->clk) dclock_free(p->clk);
    mdns_free(p->mdns);
    if (p->relay) { relay_free(p->relay); p->relay = NULL; }
    net_free(p->net);
}

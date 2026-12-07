/* test_b32_owner.c - inferno-portd --owner read-only capability probe across three FPGA clock-port variants:
 *   clock_noinf = 0: Inferno clock port (OIN2 at +0x100, 0 at +0x1FC); --owner allowed and keeps media_sec locked.
 *   clock_noinf = 1: io b32 / octet-15 g_noinf (0 at +0x100, 0 at +0x1FC); --owner refused with 0 writes (non-owner ok).
 *   clock_noinf = 2: g_noinf + OMS1 media-seconds shim (0 at +0x100, OMS1 at +0x1FC); --owner allowed and locked.
 * Licence: GPL-3.0-or-later. */
#include "test.h"
#include "../src/clock.h"
#include "../src/ctl.h"
#include "../src/daemon.h"
#include "../src/fpga_model.h"
#include "../src/ptp.h"
#include "../src/regs.h"
#include "../src/util.h"

#include <math.h>
#include <string.h>

static uint64_t vt = 5000000000ull;
static uint64_t vnow(void) { return vt; }

typedef struct {
    hw_t     h;
    hw_t    *inner;
    uint64_t wr_count;
    uint64_t clk_wr_count;
} wr_watch_t;

static uint32_t w_rd(hw_t *h, uint32_t a)
{
    wr_watch_t *w = (wr_watch_t *)h;
    return w->inner->ops->rd(w->inner, a);
}
static int is_clock_reg(uint32_t a, uint32_t base)
{
    if (a < base || a >= base + 0x400) return 0;
    uint32_t o = a - base;
    return o == AOIP_PTP_INCR || o == AOIP_MEDIA_INC || (o >= AOIP_SET_SEC_HI && o <= AOIP_CLOCK_CMD) ||
           o == INF_MEDIA_FS || o == INF_SET_MSEC || o == INF_SET_MSUB;
}

static void w_wr(hw_t *h, uint32_t a, uint32_t v)
{
    wr_watch_t *w = (wr_watch_t *)h;
    w->wr_count++;
    if (is_clock_reg(a, h->port_base) || is_clock_reg(a, h->clock_base)) w->clk_wr_count++;
    w->inner->ops->wr(w->inner, a, v);
}
static int  w_fd(hw_t *h) { wr_watch_t *w = (wr_watch_t *)h; return w->inner->ops->pollfd(w->inner); }
static void w_svc(hw_t *h) { wr_watch_t *w = (wr_watch_t *)h; w->inner->ops->service(w->inner); }
static void w_cls(hw_t *h) { wr_watch_t *w = (wr_watch_t *)h; w->inner->ops->close(w->inner); }

static const struct hw_ops watch_ops = { w_rd, w_wr, w_fd, w_svc, w_cls };

static void run_case(const char *label, int noinf, int owner, int want_rc)
{
    printf("- %s\n", label);
    model_cfg_t m;
    memset(&m, 0, sizeof(m));
    m.id = 1; m.maxlat = 1;
    m.port_base = 0x6000; m.clock_base = 0x1000;   /* --port 6 --clock-port 1 --port-stride 0x1000 */
    m.dclk_base = m.cs2k_base = 0xFFFFFFFFu;
    m.phy_fd = -1; m.tod_start_ns = 20177ull * 1000000000ull;   /* ToD counted from FPGA load */
    m.iobuild = 32; m.clock_noinf = noinf;
    hw_t *inner = model_open(&m);

    uint32_t cid = hw_rd(inner, m.clock_base + INF_ID);
    uint32_t oms = hw_rd(inner, m.clock_base + INF_OMS_ID);
    uint32_t pid = hw_rd(inner, m.port_base + INF_ID);
    uint32_t poms = hw_rd(inner, m.port_base + INF_OMS_ID);
    CHECKF(pid == INF_ID_VALUE && poms == 0, "port 6 +0x100=0x%08x +0x1FC=0x%08x", pid, poms);
    if (noinf == 0) CHECKF(cid == INF_ID_VALUE && oms == 0, "noinf=0 +0x100=0x%08x +0x1FC=0x%08x", cid, oms);
    else if (noinf == 1) CHECKF(cid == 0 && oms == 0, "noinf=1 +0x100=0x%08x +0x1FC=0x%08x", cid, oms);
    else CHECKF(cid == 0 && oms == INF_OMS_ID_VALUE, "noinf=2 +0x100=0x%08x +0x1FC=0x%08x", cid, oms);

    wr_watch_t w = {
        { &watch_ops, inner->port_base, inner->clock_base, inner->dclk_base, inner->cs2k_base, inner->sw_stamps, 0, 0, 0, &w, 0 },
        inner, 0, 0
    };
    port_t P;
    port_defaults(&P);
    P.n = 5; P.mac[5] = 0x06;
    portd_opts_t o = { owner, 0, 0, 0, 0, owner ? PTP_ROLE_LEADER : PTP_ROLE_OFF, 0, -2, 0, 0, 0, 0 };
    int rc = portd_start(&P, &w.h, &o);
    CHECKF(rc == want_rc, "portd_start rc=%d want %d (writes %llu)", rc, want_rc, (unsigned long long)w.wr_count);
    if (want_rc < 0)
        CHECKF(w.wr_count == 0, "refused --owner wrote %llu registers (probe must be read-only)", (unsigned long long)w.wr_count);
    if (rc == 0) {
        for (int i = 0; i < 10000; i++) { vt += 1000000ull; port_tick(&P, vt); }   /* 10 s */
        dclock_stats_t c;
        dclock_get_stats(P.clk, &c);
        printf("  started: media_loads %llu media_err %.1f\n", (unsigned long long)c.media_loads, c.media_err);
        if (owner) {
            CHECKF(c.media_loads <= 1, "media loads %llu in 10 s (a reload loop)", (unsigned long long)c.media_loads);
            CHECKF(fabs(c.media_err) <= 2.0, "media_err %.1f samples", c.media_err);
        } else {
            CHECKF(c.media_loads == 0, "non-owner performed %llu media loads", (unsigned long long)c.media_loads);
        }
        portd_stop(&P);
    } else {
        printf("  portd_start refused (rc %d, writes %llu)\n", rc, (unsigned long long)w.wr_count);
    }
    /* what port 6's own Inferno engine stamps its flows with: shared media seconds against time of day */
    uint32_t tsec = hw_rd(inner, m.clock_base + AOIP_TOD_SEC_LO);
    uint32_t msec = hw_rd(inner, m.port_base + INF_MEDIA_SEC);
    printf("  port 6 INF_MEDIA_SEC %u, ToD sec %u\n", msec, tsec);
    CHECKF((int32_t)(tsec - msec) >= -1 && (int32_t)(tsec - msec) <= 1, "media seconds %u vs ToD %u", msec, tsec);
    w.h.ops->close(&w.h);
}


static void test_nonowner_media_err(void)
{
    printf("- CLK-01/02: non-owner measures media_err every 1 s (no loads, no clock writes)\n");
    model_cfg_t m;
    memset(&m, 0, sizeof(m));
    m.id = 1; m.maxlat = 1;
    m.port_base = 0x6000; m.clock_base = 0x1000;
    m.dclk_base = m.cs2k_base = 0xFFFFFFFFu;
    m.phy_fd = -1; m.tod_start_ns = 20177ull * 1000000000ull;
    m.iobuild = 32; m.clock_noinf = 1;
    hw_t *inner = model_open(&m);
    wr_watch_t w = {
        { &watch_ops, inner->port_base, inner->clock_base, inner->dclk_base, inner->cs2k_base, inner->sw_stamps, 0, 0, 0, &w, 0 },
        inner, 0, 0
    };
    port_t P;
    port_defaults(&P);
    P.n = 5; P.mac[5] = 0x06;
    portd_opts_t o = { 0, 0, 0, 0, 0, PTP_ROLE_OFF, 0, -2, 0, 0, 0, 0 };
    CHECK(portd_start(&P, &w.h, &o) == 0);
    for (int i = 0; i < 100; i++) { vt += 10000000ull; port_tick(&P, vt); }   /* 1 s warmup */
    uint64_t clk_wr0 = w.clk_wr_count;
    for (int i = 0; i < 2000; i++) { vt += 1000000000ull; port_tick(&P, vt); }   /* 2000 s @ +0.096 ppm => ~+9.2 samples */
    dclock_stats_t c;
    dclock_get_stats(P.clk, &c);
    char out[16384];
    CHECK(ctl_exec(&P, "status", out, sizeof(out)) == 0);
    printf("  noinf=1 non-owner after 2000 s: media_loads %llu media_err %.2f clk_writes +%llu\n",
           (unsigned long long)c.media_loads, c.media_err, (unsigned long long)(w.clk_wr_count - clk_wr0));
    CHECKF(c.media_err > 5.0 && c.media_err < 15.0, "expected ~+9.2 samples drift, got %.2f", c.media_err);
    CHECKF(c.media_loads == 0 && w.clk_wr_count == clk_wr0, "non-owner loads=%llu clk_writes=+%llu",
           (unsigned long long)c.media_loads, (unsigned long long)(w.clk_wr_count - clk_wr0));
    CHECKF(strstr(out, "media_err=0.00\n") == NULL && strstr(out, "media_err=") != NULL, "status: %s", out);
    portd_stop(&P);
    w.h.ops->close(&w.h);

    /* Case 2: clock_noinf = 0, owner = 0, tod_start_ns = 10 s while media_sec starts at 0 */
    memset(&m, 0, sizeof(m));
    m.id = 1; m.maxlat = 1;
    m.port_base = 0x6000; m.clock_base = 0x1000;
    m.dclk_base = m.cs2k_base = 0xFFFFFFFFu;
    m.phy_fd = -1; m.tod_start_ns = 10ull * 1000000000ull;
    m.clock_noinf = 0;
    inner = model_open(&m);
    wr_watch_t w2 = {
        { &watch_ops, inner->port_base, inner->clock_base, inner->dclk_base, inner->cs2k_base, inner->sw_stamps, 0, 0, 0, &w2, 0 },
        inner, 0, 0
    };
    port_defaults(&P);
    P.n = 5; P.mac[5] = 0x06;
    CHECK(portd_start(&P, &w2.h, &o) == 0);
    clk_wr0 = w2.clk_wr_count;
    for (int i = 0; i < 3; i++) { vt += 1000000000ull; port_tick(&P, vt); }
    dclock_get_stats(P.clk, &c);
    printf("  noinf=0 non-owner offset: media_loads %llu media_err %.2f clk_writes +%llu\n",
           (unsigned long long)c.media_loads, c.media_err, (unsigned long long)(w2.clk_wr_count - clk_wr0));
    CHECKF(c.media_err < -400000.0, "expected ~-480000 samples, got %.2f", c.media_err);
    CHECKF(c.media_loads == 0 && w2.clk_wr_count == clk_wr0, "non-owner loads=%llu clk_writes=+%llu",
           (unsigned long long)c.media_loads, (unsigned long long)(w2.clk_wr_count - clk_wr0));
    portd_stop(&P);
    w2.h.ops->close(&w2.h);
}

int main(void)
{
    g_log_level = getenv("V") ? LOG_DEBUG : LOG_WARN;
    g_now_ns = vnow;
    run_case("CLK-01/02: leader + --owner, clock port has OIN2 (control)", 0, 1, 0);
    run_case("CLK-01/02: leader + --owner, g_noinf clock port (b32 / octet-15) refused read-only", 1, 1, -1);
    run_case("CLK-01/02: non-owner on g_noinf clock port still allowed", 1, 0, 0);
    run_case("CLK-01/02: leader + --owner, g_noinf clock port with OMS1 shim at +0x1FC allowed", 2, 1, 0);
    test_nonowner_media_err();
    return t_done("test_b32_owner");
}

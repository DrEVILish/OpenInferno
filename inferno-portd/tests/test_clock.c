/* test_clock.c - the desk clock across a source loss and its return, in virtual time: a PTPv1 leader A and a follower
 * B whose desk clock has fs_phase and the CS2000 engine (model: oscillator +50 ppm, CS2000 reference +40 ppm, so B
 * tracks A at about -40 ppm of R0), the wire between them cut and joined again. The user's rule (2026-10-20): keep the
 * automatic return to the source, but glide instead of stepping; the audio never sees a step in the CS2000 ratio.
 * Checks: no ratio write moves more than cs2k_max_step() (the model records every write), GO LEADER glides to R0, the
 * return glides to the tracked ratio, a 4..8 s gap leaves holdover (the loss seen by the best-master choice, and by
 * the 4 s timer while still following), clockfail applies at run time.
 * Part of OpenProSeries inferno-portd. Licence: GPL-3.0-or-later.
 */
#include "test.h"
#include "../src/clock.h"
#include "../src/ctl.h"
#include "../src/daemon.h"
#include "../src/fpga_model.h"
#include "../src/ptp.h"
#include "../src/util.h"

#include <math.h>
#include <unistd.h>
#include <string.h>

#define R0 0x00200000u

static uint64_t vt = 5000000000ull;
static uint64_t vnow(void) { return vt; }

static port_t A, B;
static int64_t b_tod_off = 3123456789;   /* B's time of day at start, against A's */
static double desk_ppm = 40.0, acq_ppm_s;   /* B's CS2000 reference error (B tracks -desk_ppm), its acquisition glide */
static model_wire_t *W;

/* B every 125 ms: the ratio in force (the model's), the desk clock's mode and lock, the audio phase, the model's desk
 * frames - media frames (samples, what an elastic buffer between the two sees) */
typedef struct { uint64_t t; double ppm; int mode, locked; double phase, abs; } smp_t;
#define NSMP 16384
static smp_t S[NSMP];
static int ns;

static double ppm_of(uint32_t r) { return ((double)r / (double)R0 - 1.0) * 1e6; }

static hw_t *mk(int side, int id, double xppm, double dppm, uint64_t tod0, int desk)
{
    model_cfg_t m;
    memset(&m, 0, sizeof(m));
    m.id = id; m.xtal_ppm = xppm; m.desk_ppm = dppm; m.maxlat = 3;
    m.port_base = 0x1000; m.clock_base = 0x1000;
    m.dclk_base = desk ? 0x0200 : 0xFFFFFFFFu; m.cs2k_base = desk ? 0x0300 : 0xFFFFFFFFu; m.cs2k_r0 = R0;
    m.phy_fd = -1; m.wire = W; m.wire_side = side; m.wire_delay_ns = 5000; m.tod_start_ns = tod0;
    return model_open(&m);
}

static void run(double seconds)
{
    uint64_t end = vt + (uint64_t)(seconds * 1e9);
    while (vt < end) {
        vt += 1000000ull;
        port_tick(&A, vt);
        port_tick(&B, vt);
        if (vt % 125000000ull == 0 && ns < NSMP) {
            model_stats_t m;
            dclock_stats_t c;
            model_get_stats(B.hw, &m);
            dclock_get_stats(B.clk, &c);
            S[ns++] = (smp_t){ vt, ppm_of(m.cs2k_ratio), c.mode, c.locked, c.audio_phase, m.desk_pos - m.media_pos };
        }
    }
}

/* log_sync: B's own; 1 makes its qualification window 8 s, so a loss is seen by the 4 s timer while B is SLAVE */
static void setup(int fail_leader, int8_t log_sync)
{
    W = model_wire_new();
    port_defaults(&A);
    port_defaults(&B);
    A.n = 0; snprintf(A.desk, sizeof(A.desk), "FOH"); A.mac[5] = 0x11;
    B.n = 1; snprintf(B.desk, sizeof(B.desk), "MON"); B.mac[5] = 0x22;
    portd_opts_t oa = { 1, 0, 0, 0, 0, PTP_ROLE_LEADER, 1, -2, 0, 0, 0, 0 };
    portd_opts_t ob = { 1, 1, 1, fail_leader, R0, PTP_ROLE_FOLLOWER, 1, log_sync, 0, acq_ppm_s, 0, 0 };
    CHECK(portd_start(&A, mk(0, 1, 0.0, 0.0, 1760000000ull * 1000000000ull, 0), &oa) == 0);
    CHECK(portd_start(&B, mk(1, 2, 50.0, desk_ppm, (uint64_t)(1760000000ll * 1000000000ll + b_tod_off), 1), &ob) == 0);
    ns = 0;
}

static uint32_t max_step(void)
{
    model_stats_t m;
    model_get_stats(B.hw, &m);
    return m.cs2k_max_step;
}

static void teardown(void)
{
    hw_t *ha = A.hw, *hb = B.hw;
    portd_stop(&A);
    portd_stop(&B);
    ha->ops->close(ha);
    hb->ops->close(hb);
    free(W);
}

static double ratio_ppm(void) { return ns ? S[ns - 1].ppm : 0.0; }
static int mode(void) { return dclock_mode(B.clk); }

/* the samples from time t0 on: the most the ratio moved in any 1 s (8 samples), the largest |phase| while following */
static double worst_rate(uint64_t t0)
{
    double w = 0;
    for (int i = 8; i < ns; i++)
        if (S[i - 8].t >= t0 && fabs(S[i].ppm - S[i - 8].ppm) > w) w = fabs(S[i].ppm - S[i - 8].ppm);
    return w;
}
static double worst_phase(uint64_t t0, int want_mode)
{
    double w = 0;
    for (int i = 0; i < ns; i++)
        if (S[i].t >= t0 && S[i].mode == want_mode && fabs(S[i].phase) > w) w = fabs(S[i].phase);
    return w;
}
/* the first sample from t0 on whose ratio is within tol of ppm (-1: none) */
static int first_near(uint64_t t0, double ppm, double tol)
{
    for (int i = 0; i < ns; i++) if (S[i].t >= t0 && fabs(S[i].ppm - ppm) <= tol) return i;
    return -1;
}
static int first_off(uint64_t t0, double ppm, double tol)
{
    for (int i = 0; i < ns; i++) if (S[i].t >= t0 && fabs(S[i].ppm - ppm) > tol) return i;
    return -1;
}

/* frames an elastic buffer of +-1 sample, centred at the first sample after t0, repeats or drops from t0 on */
static int slips(uint64_t t0)
{
    int n = 0, have = 0;
    double c = 0;
    for (int i = 0; i < ns; i++) {
        if (S[i].t <= t0) continue;
        if (!have) { c = S[i].abs; have = 1; }
        while (S[i].abs - c > 1.0) { c += 1.0; n++; }
        while (c - S[i].abs > 1.0) { c -= 1.0; n++; }
    }
    return n;
}
static double worst_off(uint64_t t0, double ppm)
{
    double w = 0;
    for (int i = 0; i < ns; i++) if (S[i].t > t0 && fabs(S[i].ppm - ppm) > w) w = fabs(S[i].ppm - ppm);
    return w;
}

/* the dither moves the ratio by one LSB around the commanded value: 1 LSB = 0.477 ppm at R0 = 2.0 */
#define LSB_PPM (1e6 / (double)R0)

static double settle(void)
{
    run(200.0);
    dclock_stats_t c;
    dclock_get_stats(B.clk, &c);
    double r = ratio_ppm();
    CHECKF(c.mode == DCLK_FOLLOWER && c.locked, "mode %d locked %d", c.mode, c.locked);
    CHECKF(fabs(r + desk_ppm) < 1.0 && fabs(c.audio_phase) < 0.5, "ratio %.2f ppm, phase %.3f", r, c.audio_phase);
    return r;
}

static void test_holdover_gaps(int8_t log_sync)
{
    printf("- HOLDOVER (B's log_sync %d): gaps of 4.5 / 6 / 7.5 / 12 s: the ratio is held, then B follows the source again\n",
           log_sync);
    setup(0, log_sync);
    double track = settle();
    static const double gaps[] = { 4.5, 6.0, 7.5, 12.0 };
    for (int g = 0; g < 4; g++) {
        model_wire_cut(W, 1);
        uint64_t t0 = vt;
        run(gaps[g]);
        CHECKF(mode() == DCLK_HOLDOVER, "gap %.1f s: mode %d", gaps[g], mode());
        CHECKF(fabs(ratio_ppm() - track) < 1.5, "gap %.1f s: ratio %.2f (tracked %.2f)", gaps[g], ratio_ppm(), track);
        model_wire_cut(W, 0);
        run(40.0);
        dclock_stats_t c;
        dclock_get_stats(B.clk, &c);
        CHECKF(c.mode == DCLK_FOLLOWER && c.locked, "gap %.1f s: 40 s after the return mode %d locked %d", gaps[g], c.mode, c.locked);
        CHECKF(fabs(ratio_ppm() - track) < 1.0 && fabs(c.audio_phase) < 0.1, "gap %.1f s: ratio %.2f phase %.3f", gaps[g], ratio_ppm(),
               c.audio_phase);
        /* held through the gap and the return: only the dither's LSB moves */
        CHECKF(worst_rate(t0) <= 2.0 * LSB_PPM, "gap %.1f s: %.2f ppm in 1 s", gaps[g], worst_rate(t0));
        CHECKF(worst_phase(t0, DCLK_FOLLOWER) < 0.1, "gap %.1f s: phase %.3f samples", gaps[g], worst_phase(t0, DCLK_FOLLOWER));
    }
    uint32_t ms = max_step();
    CHECKF(ms <= cs2k_max_step(R0), "largest write %u LSB (limit %u)", ms, cs2k_max_step(R0));
    teardown();
}

static void test_go_leader(void)
{
    setup(1, -2);
    double track = settle();
    /* 20 s out: B's time of day (following its desk at +40 ppm) comes back 0.5 ms off, the PTP slews it; 60 s out:
     * 2 ms off, the PTP steps it (a media load) */
    for (int k = 0; k < 2; k++) {
        double outage = k ? 60.0 : 20.0;
        printf("- GO LEADER, %.0f s without the source: the ratio glides to R0 at <= 5 ppm/s, the time of day follows the "
               "desk\n", outage);
        model_wire_cut(W, 1);
        uint64_t t0 = vt;
        run(outage);
        CHECKF(mode() == DCLK_LEADER, "mode %d", mode());
        int a = first_off(t0, track, 2.0 * LSB_PPM), b = first_near(t0, 0.0, 0.0);
        CHECKF(a >= 0 && b > a, "left %d reached %d", a, b);
        if (a >= 0 && b > a) {
            double secs = (double)(S[b].t - S[a].t) * 1e-9;
            CHECKF(secs >= (fabs(track) - 2.0) / 5.0, "%.2f ppm in %.3f s", track, secs);
        }
        CHECKF(fabs(ratio_ppm()) < 1e-9, "ratio %.3f ppm", ratio_ppm());
        CHECKF(worst_rate(t0) <= 5.0 + 2.0 * LSB_PPM, "%.2f ppm in 1 s", worst_rate(t0));
        CHECKF(worst_phase(t0, DCLK_LEADER) < 0.1, "leader phase %.3f samples", worst_phase(t0, DCLK_LEADER));

        printf("- GO LEADER, the source back after %.0f s: step refused until clockmode follow, then glides from R0 to the tracked one\n",
               outage);
        dclock_stats_t c;
        dclock_get_stats(B.clk, &c);
        uint64_t steps = c.steps;
        model_wire_cut(W, 0);
        run(5.0);
        dclock_get_stats(B.clk, &c);
        CHECKF(c.steps == steps && c.mode == DCLK_LEADER && !c.locked, "step refused: steps %llu -> %llu mode %d locked %d",
               (unsigned long long)steps, (unsigned long long)c.steps, c.mode, c.locked);
        char out[256];
        CHECK(ctl_exec(&B, "clockmode follow", out, sizeof(out)) == 0 && strstr(out, "ok"));
        uint64_t t1 = vt;
        run(150.0);
        dclock_get_stats(B.clk, &c);
        CHECKF(c.mode == DCLK_FOLLOWER && c.locked, "mode %d locked %d", c.mode, c.locked);
        CHECKF(c.steps >= steps + 1 && c.steps <= steps + 2, "time of day steps %llu -> %llu", (unsigned long long)steps,
               (unsigned long long)c.steps);
        CHECKF(fabs(ratio_ppm() - track) < 1.0 && fabs(c.audio_phase) < 0.1, "ratio %.2f (tracked %.2f) phase %.3f", ratio_ppm(), track,
               c.audio_phase);
        a = first_off(t1, 0.0, 2.0 * LSB_PPM);
        b = first_near(t1, track, 1.0);
        CHECKF(a >= 0 && b > a, "left %d reached %d", a, b);
        if (a >= 0 && b > a) {
            double secs = (double)(S[b].t - S[a].t) * 1e-9;
            CHECKF(secs >= (fabs(track) - 3.0) / 5.0, "%.2f ppm in %.3f s", track, secs);
        }
        CHECKF(worst_rate(t1) <= 5.0 + 2.0 * LSB_PPM, "%.2f ppm in 1 s", worst_rate(t1));
        /* the ratio glides back during the PTP's pull-in, the loop starts on a settled lock at the tracked ratio: no
         * phase to pull back */
        CHECKF(worst_phase(t1, DCLK_FOLLOWER) < 0.25, "phase %.3f samples while following", worst_phase(t1, DCLK_FOLLOWER));
    }
    uint32_t ms = max_step();
    CHECKF(ms <= cs2k_max_step(R0), "largest write %u LSB (limit %u)", ms, cs2k_max_step(R0));
    teardown();
}

static void test_clockfail_runtime(void)
{
    TEST("clockfail at run time: holdover -> leader glides to R0, leader -> holdover holds, the next loss obeys it");
    setup(0, -2);
    double track = settle();
    char out[16384];
    CHECK(ctl_exec(&B, "clockfail toaster", out, sizeof(out)) != 0 && strstr(out, "err"));
    model_wire_cut(W, 1);
    run(6.0);
    CHECKF(mode() == DCLK_HOLDOVER && fabs(ratio_ppm() - track) < 1.5, "mode %d ratio %.2f", mode(), ratio_ppm());
    CHECK(ctl_exec(&B, "clockfail leader", out, sizeof(out)) == 0 && strstr(out, "ok"));
    CHECKF(mode() == DCLK_LEADER, "mode %d", mode());
    uint64_t t0 = vt;
    run(12.0);
    CHECKF(fabs(ratio_ppm()) < 1e-9, "ratio %.3f ppm", ratio_ppm());
    CHECKF(worst_rate(t0) <= 5.0 + 2.0 * LSB_PPM, "%.2f ppm in 1 s", worst_rate(t0));
    CHECK(ctl_exec(&B, "status", out, sizeof(out)) == 0 && strstr(out, "clock_fail=leader"));
    CHECK(ctl_exec(&B, "clockfail holdover", out, sizeof(out)) == 0 && strstr(out, "ok"));
    run(2.0);
    CHECKF(mode() == DCLK_HOLDOVER && fabs(ratio_ppm()) < 1e-9, "mode %d ratio %.3f", mode(), ratio_ppm());
    model_wire_cut(W, 0);
    run(5.0);
    CHECKF(mode() == DCLK_HOLDOVER, "step refused on return from R0: mode %d", mode());
    CHECK(ctl_exec(&B, "clockmode follow", out, sizeof(out)) == 0 && strstr(out, "ok"));
    run(150.0);
    CHECKF(mode() == DCLK_FOLLOWER && fabs(ratio_ppm() - track) < 1.0, "mode %d ratio %.2f", mode(), ratio_ppm());
    CHECK(ctl_exec(&B, "clockfail master", out, sizeof(out)) == 0 && strstr(out, "ok"));   /* the old word */
    CHECKF(mode() == DCLK_FOLLOWER, "following: clockfail only sets what the next loss does (mode %d)", mode());
    model_wire_cut(W, 1);
    run(6.0);
    CHECKF(mode() == DCLK_LEADER, "the next loss: mode %d", mode());
    uint32_t ms = max_step();
    CHECKF(ms <= cs2k_max_step(R0), "largest write %u LSB (limit %u)", ms, cs2k_max_step(R0));
    teardown();
}

/* issue 008: a rate change in the tick in which the audio loop is due: the media load and the loop's snapshot come at
 * the same instant, so fs_phase's latch is still from before the load (MEDIA_TS on the old count). The loop must not
 * take it as its new reference */
static void test_rate_change_stale(void)
{
    TEST("48 -> 96 kHz in the audio loop's tick (fs_phase's latch from before the media load): the loop re-locks, the ratio stays");
    setup(0, -2);
    double track = settle();
    /* the loop's tick: its phase changes there; the next one is 125 ms later */
    dclock_stats_t c;
    dclock_get_stats(B.clk, &c);
    double ph = c.audio_phase;
    for (int i = 0; i < 200 && c.audio_phase == ph; i++) { run(0.001); dclock_get_stats(B.clk, &c); }
    run(0.124);
    uint64_t loads = c.media_loads;
    CHECK(port_set_rate(&A, 96000) == 0 && port_set_rate(&B, 96000) == 0);
    uint64_t t0 = vt;
    run(40.0);
    dclock_get_stats(B.clk, &c);
    double off = worst_off(t0, track);
    int sl = slips(t0);
    printf("  after the change: ratio up to %.3f ppm off the tracked %.2f, %d slips, phase %.4f samples, %llu media loads\n",
           off, track, sl, c.audio_phase, (unsigned long long)(c.media_loads - loads));
    CHECKF(c.media_loads > loads, "media loads %llu", (unsigned long long)c.media_loads);
    CHECKF(c.mode == DCLK_FOLLOWER && c.locked, "mode %d locked %d", c.mode, c.locked);
    CHECKF(off < 2.0, "ratio %.3f ppm off the tracked one", off);
    CHECKF(sl == 0, "%d slips", sl);
    CHECKF(fabs(c.audio_phase) < 0.05, "phase %.4f samples 40 s after the change", c.audio_phase);
    teardown();
}

/* issue 007: power-up with the desk clock dppm off the leader. The loop starts DCLK_SETTLE_NS into the PTP's lock;
 * from there: the time until the ratio stays within 5 ppm of the one that tracks (frequency: the PTP's own settling
 * moves the media clock up to 4 ppm meanwhile, which the desk follows), the time until the phase
 * also stays within 0.05 samples of the loop's reference (phase), the largest |phase|, the largest move of the desk
 * against the media clock, the slips. The phase's tail is the PTP's own settling after its lock (the media clock moves
 * a few ppm for a few tens of seconds): the 0 ppm start shows it alone */
static void test_acquisition(double dppm, double acq, double max_freq_s, double max_phase_s, double max_peak, int max_slips)
{
    printf("- power-up, desk clock %+.0f ppm off the leader, acquisition glide %s%.0f ppm/s: frequency within %.1f s, phase "
           "within %.1f s\n", dppm, acq ? "" : "(default) ", acq ? acq : DCLK_SLEW_PPM_S, max_freq_s, max_phase_s);
    desk_ppm = dppm; acq_ppm_s = acq;
    setup(0, -2);
    run(150.0);
    /* the lock the loop starts on: the last one taken (a pull-in may lose it once); the loop's first tick within a
     * period of DCLK_SETTLE_NS into it */
    int l = ns;
    while (l > 0 && S[l - 1].mode == DCLK_FOLLOWER && S[l - 1].locked) l--;
    CHECKF(l < ns, "never locked");
    if (l < ns) {
        uint64_t t0 = S[l].t + DCLK_SETTLE_NS + DCLK_PERIOD_NS, t_set = t0, t_freq = t0;
        double peak = 0, exc = 0, a0 = 0, locked = 0;
        int have = 0;
        for (int i = l; i < ns; i++) {
            if (S[i].t < t0) continue;
            if (!have) { a0 = S[i].abs; have = 1; }
            if (fabs(S[i].phase) > peak) peak = fabs(S[i].phase);
            if (fabs(S[i].abs - a0) > exc) exc = fabs(S[i].abs - a0);
            if (fabs(S[i].ppm + dppm) > 5.0) t_freq = t_set = S[i].t;
            if (fabs(S[i].phase) > 0.05) t_set = S[i].t;
            if (S[i].t >= vt - 60000000000ull && fabs(S[i].phase) > locked) locked = fabs(S[i].phase);
        }
        double settle_s = (double)(t_set - t0) * 1e-9, freq_s = (double)(t_freq - t0) * 1e-9;
        int sl = slips(t0);
        printf("  after the loop's start: frequency %.2f s, phase %.2f s, phase peak %.3f samples, desk moved %.3f samples against the media "
               "clock, %d slips; last 60 s: phase <= %.4f samples, ratio %.2f ppm\n", freq_s, settle_s, peak, exc, sl, locked, ratio_ppm());
        CHECKF(freq_s <= max_freq_s, "frequency after %.2f s", freq_s);
        CHECKF(settle_s <= max_phase_s, "phase after %.2f s", settle_s);
        CHECKF(peak <= max_peak, "phase peak %.3f samples", peak);
        CHECKF(sl <= max_slips, "%d slips", sl);
        CHECKF(locked < 0.05, "locked phase %.4f samples", locked);
        CHECKF(fabs(ratio_ppm() + dppm) < 1.0, "ratio %.2f ppm", ratio_ppm());
    }
    uint32_t ms = max_step();
    /* the glide's writes move acq x 0.125 ppm (plus the dither's carry); the default's are the usual limit */
    uint32_t lim = acq ? (uint32_t)ceil((double)R0 * acq * 0.125e-6) + 1 : cs2k_max_step(R0);
    CHECKF(ms <= lim, "largest write %u LSB (limit %u)", ms, lim);
    teardown();
    desk_ppm = 40.0; acq_ppm_s = 0;
}

/* Ethernet + IPv4 (no options) + UDP to the PTP general port 320, the PTPv1 control byte at 32: a Delay_Resp */
static int drop_dresp(const uint8_t *f, int len)
{
    return len > 74 && f[12] == 0x08 && f[13] == 0x00 && f[23] == 17 && ((f[36] << 8) | f[37]) == 320 && f[74] == PTP1_DELAY_RESP;
}

/* clock design note 2026-11-14 section 3 (PR 2): a follower days off steps on its first Sync, from t2 - t1 alone (the
 * path delay is us), and never waits for a Delay_Resp to do it */
static void test_cold_start(double days)
{
    char name[160];
    snprintf(name, sizeof(name), "cold start, the leader %+.0f days ahead, Delay_Resp never answered: one step from Sync alone, then locked once delays arrive", days);
    TEST(name);
    b_tod_off = -(int64_t)llround(days * 86400e9);
    setup(0, -2);
    model_wire_drop(W, drop_dresp);
    dclock_stats_t c = { 0 };
    for (int i = 0; i < 30 && c.steps == 0; i++) {
        run(0.1);
        dclock_get_stats(B.clk, &c);
    }
    run(0.5);   /* hold with Delay_Resp still dropped: no second step before delays arrive */
    ptp_stats_t s;
    ptp_get_stats(B.ptp, &s);
    dclock_get_stats(B.clk, &c);
    uint32_t as, an, bs, bn;
    dclock_now(A.clk, &as, &an);
    dclock_now(B.clk, &bs, &bn);
    double tod = ((double)bs - (double)as) * 1e9 + ((double)bn - (double)an);
    CHECKF(s.state == PTP_SLAVE && s.dresp_rx == 0 && c.steps == 1 && fabs(tod) < 1e6,
           "%s dresp_rx %llu steps %llu B - A %.0f ns", ptp_state_name(s.state), (unsigned long long)s.dresp_rx,
           (unsigned long long)c.steps, tod);
    model_wire_drop(W, NULL);
    run(20.0);
    ptp_get_stats(B.ptp, &s);
    dclock_get_stats(B.clk, &c);
    CHECKF(s.dresp_rx > 0 && c.steps == 2 && fabs(s.offset_ns) < 20000.0 && c.locked, "dresp_rx %llu steps %llu offset %.0f ns locked %d",
           (unsigned long long)s.dresp_rx, (unsigned long long)c.steps, s.offset_ns, c.locked);
    teardown();
    b_tod_off = 3123456789;
}


static FILE *clk_log_tf;
static int clk_log_fd = -1;
static void clk_log_begin(void)
{
    fflush(stderr);
    clk_log_tf = tmpfile();
    clk_log_fd = dup(2);
    if (clk_log_tf) dup2(fileno(clk_log_tf), 2);
    g_log_level = LOG_WARN;
}
static void clk_log_end(char *buf, size_t sz)
{
    fflush(stderr);
    g_log_level = getenv("V") ? LOG_DEBUG : LOG_WARN;
    buf[0] = 0;
    if (clk_log_fd >= 0) { dup2(clk_log_fd, 2); close(clk_log_fd); clk_log_fd = -1; }
    if (clk_log_tf) {
        rewind(clk_log_tf);
        size_t n = fread(buf, 1, sz - 1, clk_log_tf);
        buf[n] = 0;
        fclose(clk_log_tf);
        clk_log_tf = NULL;
    }
}

/* CLK-04: once locked, never step ToD (enter HOLDOVER + log instead); step only on clockmode change or restart */
static void test_no_step_after_lock(void)
{
    setup(0, -2);
    double track = settle();
    dclock_stats_t c;
    dclock_get_stats(B.clk, &c);
    uint64_t steps0 = c.steps;
    char log[8192], out[256];

    TEST("CLK-04: leader steps +10 ms after lock: follower refuses step, enters HOLDOVER and logs it");
    clk_log_begin();
    dclock_step(A.clk, 10000000LL);
    run(5.0);
    clk_log_end(log, sizeof(log));
    dclock_get_stats(B.clk, &c);
    CHECKF(c.steps == steps0, "steps %llu -> %llu (must not step after lock)",
           (unsigned long long)steps0, (unsigned long long)c.steps);
    CHECKF(c.mode == DCLK_HOLDOVER && !c.locked, "mode %d locked %d (want HOLDOVER, unlocked)", c.mode, c.locked);
    CHECKF(fabs(ratio_ppm() - track) < 1.5, "ratio %.2f (tracked %.2f)", ratio_ppm(), track);
    CHECKF(strstr(log, "HOLDOVER") != NULL && strstr(log, "refusing step") != NULL, "log: %s", log);

    TEST("CLK-04: explicit clockmode change (leader -> follow) allows a step to re-lock");
    CHECK(ctl_exec(&B, "clockmode leader", out, sizeof(out)) == 0 && strstr(out, "ok"));
    run(1.0);
    CHECK(ctl_exec(&B, "clockmode follow", out, sizeof(out)) == 0 && strstr(out, "ok"));
    run(40.0);
    dclock_get_stats(B.clk, &c);
    CHECKF(c.steps > steps0 && c.mode == DCLK_FOLLOWER && c.locked,
           "after clockmode change: steps %llu -> %llu mode %d locked %d",
           (unsigned long long)steps0, (unsigned long long)c.steps, c.mode, c.locked);

    TEST("CLK-04: locked again, another +10 ms step is refused; restart allows a step to re-lock");
    uint64_t steps1 = c.steps;
    clk_log_begin();
    dclock_step(A.clk, 10000000LL);
    run(5.0);
    clk_log_end(log, sizeof(log));
    dclock_get_stats(B.clk, &c);
    CHECKF(c.steps == steps1 && c.mode == DCLK_HOLDOVER && !c.locked,
           "second jump: steps %llu -> %llu mode %d locked %d",
           (unsigned long long)steps1, (unsigned long long)c.steps, c.mode, c.locked);
    CHECKF(strstr(log, "HOLDOVER") != NULL && strstr(log, "refusing step") != NULL, "log: %s", log);

    hw_t *hb = B.hw;
    portd_stop(&B);
    port_defaults(&B);
    B.n = 1; snprintf(B.desk, sizeof(B.desk), "MON"); B.mac[5] = 0x22;
    portd_opts_t ob = { 1, 1, 1, 0, R0, PTP_ROLE_FOLLOWER, 1, -2, 0, acq_ppm_s, 0, 0 };
    CHECK(portd_start(&B, hb, &ob) == 0);
    run(40.0);
    dclock_get_stats(B.clk, &c);
    CHECKF(c.steps >= 1 && c.mode == DCLK_FOLLOWER && c.locked,
           "after restart: steps %llu mode %d locked %d",
           (unsigned long long)c.steps, c.mode, c.locked);

    teardown();
}

/* CLK-03: B's real Delay_Resp is held back on the wire and a copy with t4 moved by shift_ns is sent in its place: a
 * spoof that matches B's req_seq and the leader's uuid */
static uint8_t dresp_cap[60];
static int dresp_arm, dresp_got;
static int hold_dresp(const uint8_t *f, int len)
{
    if (!dresp_arm || len < 42 + 60 || !drop_dresp(f, len)) return 0;
    memcpy(dresp_cap, f + 42, 60);
    dresp_arm = 0;
    dresp_got = 1;
    return 1;
}

static void spoof_dresp(int64_t shift_ns, ptp_stats_t *before, ptp_stats_t *after, char *log, size_t lsz)
{
    dresp_arm = 1; dresp_got = 0;
    model_wire_drop(W, hold_dresp);
    for (int i = 0; i < 3000 && !dresp_got; i++) run(0.001);
    model_wire_drop(W, NULL);
    CHECK(dresp_got);
    ptp_get_stats(B.ptp, before);
    int64_t t4 = (int64_t)get32(dresp_cap + 40) * 1000000000LL + get32(dresp_cap + 44) + shift_ns;
    put32(dresp_cap + 40, (uint32_t)(t4 / 1000000000LL));
    put32(dresp_cap + 44, (uint32_t)(t4 % 1000000000LL));
    clk_log_begin();
    net_udp_send(A.net, PTP1_GENERAL, PTP1_GROUP, PTP1_GENERAL, dresp_cap, 60, NULL);
    run(0.01);
    clk_log_end(log, lsz);
    ptp_get_stats(B.ptp, after);
}

static void test_delay_resp_bound(void)
{
    char log[8192];
    ptp_stats_t s0, s1;
    setup(0, -2);
    settle();

    TEST("CLK-03: spoofed Delay_Resp (matching req_seq) with t4 = t3 + 19 ms: delay_ns unchanged, refused and logged");
    spoof_dresp(19000000LL, &s0, &s1, log, sizeof(log));
    CHECKF(s0.delay_ns > 0 && s1.delay_ns == s0.delay_ns, "delay_ns %.0f -> %.0f", s0.delay_ns, s1.delay_ns);
    CHECKF(strstr(log, "Delay_Resp") != NULL && strstr(log, "refused") != NULL, "log: %s", log);

    run(11.0);   /* past the 10 s log rate limit */
    TEST("CLK-03: spoofed Delay_Resp giving a negative delay (t4 1 ms early): delay_ns unchanged, refused and logged");
    spoof_dresp(-1000000LL, &s0, &s1, log, sizeof(log));
    CHECKF(s1.delay_ns == s0.delay_ns, "delay_ns %.0f -> %.0f", s0.delay_ns, s1.delay_ns);
    CHECKF(strstr(log, "Delay_Resp") != NULL && strstr(log, "refused") != NULL, "log: %s", log);

    TEST("CLK-03: a slightly negative delay (-2 us, stamp noise inside the 5 us ready window) is still taken");
    run(11.0);
    spoof_dresp(-14000LL, &s0, &s1, log, sizeof(log));   /* (5 + 5 - 14) / 2 us */
    CHECKF(s1.delay_ns != s0.delay_ns && strstr(log, "refused") == NULL, "delay_ns %.0f -> %.0f log: %s", s0.delay_ns,
           s1.delay_ns, log);

    TEST("CLK-03: the leader's real Delay_Resps are still taken afterwards");
    run(5.0);
    ptp_stats_t s2;
    dclock_stats_t c;
    ptp_get_stats(B.ptp, &s2);
    dclock_get_stats(B.clk, &c);
    CHECKF(s2.dresp_rx > s1.dresp_rx && fabs(s2.delay_ns - s0.delay_ns) < 1000.0 && c.locked,
           "dresp_rx %llu -> %llu delay %.0f -> %.0f locked %d", (unsigned long long)s1.dresp_rx,
           (unsigned long long)s2.dresp_rx, s0.delay_ns, s2.delay_ns, c.locked);
    teardown();
}


/* send a synthetic PTPv1 Sync from a competing leader with stratum=0, preferred=1, uuid=00:00:00:00:00:01 via sender->net */
static void send_competing_sync(port_t *sender, uint16_t seq, uint32_t sec, uint32_t ns)
{
    static const uint8_t cuuid[6] = { 0x00, 0x00, 0x00, 0x00, 0x00, 0x01 };
    ptp1_hdr_t h;
    memset(&h, 0, sizeof(h));
    memcpy(h.subdomain, "_DFLT", 5);
    h.msgtype = 1; h.comm = 1;
    memcpy(h.uuid, cuuid, 6);
    h.port = 1; h.seq = seq; h.control = PTP1_SYNC;
    ptp1_sync_t sy;
    memset(&sy, 0, sizeof(sy));
    sy.sec = sec; sy.ns = ns;
    sy.gm.preferred = 1;
    sy.gm.stratum = 0;   /* strictly better than stratum 4 */
    memcpy(sy.gm.ident, "DFLT", 4);
    sy.gm.variance = -4000;
    memcpy(sy.gm.uuid, cuuid, 6);
    sy.sync_interval = -2;
    sy.local_stratum = 0;
    memcpy(sy.local_ident, "DFLT", 4);
    sy.local_variance = -4000;
    uint8_t b[124];
    ptp1_put_sync(b, &h, &sy);
    net_udp_send(sender->net, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, b, 124, NULL);
}

static int count_substr(const char *hay, const char *ndl)
{
    int n = 0;
    for (const char *x = hay; (x = strstr(x, ndl)) != NULL; x++) n++;
    return n;
}

static void test_ptp_leader_pin_and_sticky(void)
{
    char log[8192], out[16384];
    ptp_stats_t ps;
    dclock_stats_t cs;

    /* 1. Desk-leads (PTP_ROLE_LEADER) pins MASTER against a stratum-0 preferred competitor */
    TEST("PTP Desk-leads: pins MASTER against stratum-0 preferred competitor, logs notice (rate-limited), exposes ptp_notice");
    W = model_wire_new();
    port_defaults(&A); port_defaults(&B);
    A.n = 0; snprintf(A.desk, sizeof(A.desk), "FOH"); A.mac[5] = 0x11;
    B.n = 1; snprintf(B.desk, sizeof(B.desk), "MON"); B.mac[5] = 0x22;
    portd_opts_t oa = { 1, 0, 0, 0, 0, PTP_ROLE_OFF, 0, -2, 0, 0, 0, 0 };
    portd_opts_t ob = { 1, 1, 1, 0, R0, PTP_ROLE_LEADER, 1, -2, 0, acq_ppm_s, 0, 0 };
    CHECK(portd_start(&A, mk(0, 1, 0.0, 0.0, 1760000000ull * 1000000000ull, 0), &oa) == 0);
    CHECK(portd_start(&B, mk(1, 2, 0.0, 0.0, 1760000000ull * 1000000000ull, 1), &ob) == 0);
    ns = 0;
    run(6.0);
    ptp_get_stats(B.ptp, &ps);
    CHECKF(ps.state == PTP_MASTER, "B should be MASTER, got %s", ptp_state_name(ps.state));

    clk_log_begin();
    for (uint16_t seq = 1; seq <= 24; seq++) {
        uint32_t sec, nsec;
        dclock_now(B.clk, &sec, &nsec);
        send_competing_sync(&A, seq, sec, nsec);
        run(0.25);
    }
    clk_log_end(log, sizeof(log));
    ptp_get_stats(B.ptp, &ps);
    CHECKF(ps.state == PTP_MASTER, "B yielded! state %s", ptp_state_name(ps.state));
    CHECK(ctl_exec(&B, "status", out, sizeof(out)) == 0);
    CHECKF(strstr(out, "ptp_notice=Another PTP leader on the Dante network:") != NULL &&
           strstr(out, "00:00:00:00:00:01") != NULL, "status missing ptp_notice: %s", out);
    CHECKF(count_substr(log, "Another PTP leader on the Dante network:") == 1,
           "expected 1 rate-limited warning in 6 s, log: %s", log);

    /* Competitor stops: after > 8 s expiry, ptp_notice clears */
    run(10.0);
    ptp_get_stats(B.ptp, &ps);
    CHECK(ps.state == PTP_MASTER);
    CHECK(ctl_exec(&B, "status", out, sizeof(out)) == 0 && strstr(out, "ptp_notice=") == NULL);
    teardown();

    /* 2. Sync-to-Dante (PTP_ROLE_FOLLOWER) refuses parent change while current leader is heard; switches on loss or re-select */
    TEST("PTP Sync-to-Dante: refuses parent switch while current leader is heard; switches after leader loss (0 steps)");
    setup(0, -2);
    settle();
    ptp_get_stats(B.ptp, &ps);
    dclock_get_stats(B.clk, &cs);
    uint64_t steps0 = cs.steps;
    CHECKF(ps.state == PTP_SLAVE && ps.leader_uuid[5] == 0x11 && cs.locked,
           "initial lock: state %s leader %02x locked %d", ptp_state_name(ps.state), ps.leader_uuid[5], cs.locked);

    clk_log_begin();
    for (uint16_t seq = 1; seq <= 24; seq++) {
        uint32_t sec, nsec;
        dclock_now(A.clk, &sec, &nsec);
        send_competing_sync(&A, seq, sec, nsec);
        run(0.25);
    }
    clk_log_end(log, sizeof(log));
    ptp_get_stats(B.ptp, &ps);
    dclock_get_stats(B.clk, &cs);
    CHECKF(ps.state == PTP_SLAVE && ps.leader_uuid[5] == 0x11 && cs.locked && cs.steps == steps0,
           "switched while leader alive! state %s leader %02x locked %d steps %llu->%llu",
           ptp_state_name(ps.state), ps.leader_uuid[5], cs.locked, (unsigned long long)steps0, (unsigned long long)cs.steps);
    CHECKF(count_substr(log, "ignoring competing leader") == 1, "expected 1 rate-limited ignore log, log: %s", log);

    /* Switch A to PTP_ROLE_OFF while competitor 00..01 keeps sending Syncs */
    ptp_set_role(A.ptp, PTP_ROLE_OFF, 0);
    for (uint16_t seq = 25; seq <= 72; seq++) {
        uint32_t sec, nsec;
        dclock_now(A.clk, &sec, &nsec);
        send_competing_sync(&A, seq, sec, nsec);
        run(0.25);
    }
    ptp_get_stats(B.ptp, &ps);
    dclock_get_stats(B.clk, &cs);
    CHECKF(ps.state == PTP_SLAVE && ps.leader_uuid[5] == 0x01 && cs.steps == steps0,
           "after leader loss: state %s leader %02x steps %llu->%llu",
           ptp_state_name(ps.state), ps.leader_uuid[5], (unsigned long long)steps0, (unsigned long long)cs.steps);
    teardown();
}


static void test_leader_skip_listening(void)
{
    ptp_stats_t pa, pb;

    TEST("CLK-01: forced Desk-leads starts straight in MASTER without 4 s LISTENING window (AUTO keeps 4 s listen)");
    W = model_wire_new();
    port_defaults(&A); port_defaults(&B);
    A.n = 0; snprintf(A.desk, sizeof(A.desk), "FOH"); A.mac[5] = 0x11;
    A.cfg_ip = IP4(169, 254, 10, 1); A.cfg_mask = IP4(255, 255, 0, 0);
    B.n = 1; snprintf(B.desk, sizeof(B.desk), "MON"); B.mac[5] = 0x22;
    B.cfg_ip = IP4(169, 254, 10, 2); B.cfg_mask = IP4(255, 255, 0, 0);
    portd_opts_t oa = { 1, 0, 0, 0, 0, PTP_ROLE_LEADER, 0, -2, 0, 0, 0, 0 };
    portd_opts_t ob = { 1, 0, 0, 0, 0, PTP_ROLE_AUTO,   0, -2, 0, 0, 0, 0 };
    CHECK(portd_start(&A, mk(0, 1, 0.0, 0.0, 1760000000ull * 1000000000ull, 0), &oa) == 0);
    CHECK(portd_start(&B, mk(1, 2, 0.0, 0.0, 1760000000ull * 1000000000ull, 0), &ob) == 0);
    ns = 0;
    run(0.5);
    ptp_get_stats(A.ptp, &pa);
    CHECKF(pa.state == PTP_MASTER && pa.syncs_tx >= 2 && pa.fups_tx >= 2,
           "forced leader at 0.5 s: state=%s syncs_tx=%llu fups_tx=%llu",
           ptp_state_name(pa.state), (unsigned long long)pa.syncs_tx, (unsigned long long)pa.fups_tx);
    teardown();

    /* Control: PTP_ROLE_AUTO alone on the wire still waits 4 s in LISTENING before becoming MASTER */
    W = model_wire_new();
    port_defaults(&A); port_defaults(&B);
    A.n = 0; snprintf(A.desk, sizeof(A.desk), "FOH"); A.mac[5] = 0x11;
    A.cfg_ip = IP4(169, 254, 10, 1); A.cfg_mask = IP4(255, 255, 0, 0);
    B.n = 1; snprintf(B.desk, sizeof(B.desk), "MON"); B.mac[5] = 0x22;
    B.cfg_ip = IP4(169, 254, 10, 2); B.cfg_mask = IP4(255, 255, 0, 0);
    portd_opts_t oa_off = { 0, 0, 0, 0, 0, PTP_ROLE_OFF, 0, -2, 0, 0, 0, 0 };
    CHECK(portd_start(&A, mk(0, 1, 0.0, 0.0, 1760000000ull * 1000000000ull, 0), &oa_off) == 0);
    CHECK(portd_start(&B, mk(1, 2, 0.0, 0.0, 1760000000ull * 1000000000ull, 0), &ob) == 0);
    ns = 0;
    run(1.0);
    ptp_get_stats(B.ptp, &pb);
    CHECKF(pb.state == PTP_LISTENING && pb.syncs_tx == 0,
           "AUTO at 1.0 s: state=%s syncs_tx=%llu", ptp_state_name(pb.state), (unsigned long long)pb.syncs_tx);
    run(4.0);
    ptp_get_stats(B.ptp, &pb);
    CHECKF(pb.state == PTP_MASTER && pb.syncs_tx >= 2,
           "AUTO at 5.0 s: state=%s syncs_tx=%llu", ptp_state_name(pb.state), (unsigned long long)pb.syncs_tx);
    teardown();

    /* Live switch F -> L enters PTP_MASTER immediately without LISTENING/HOLDOVER detour */
    setup(0, -2);
    settle();
    ptp_get_stats(B.ptp, &pb);
    uint64_t tx0 = pb.syncs_tx;
    ptp_set_role(B.ptp, PTP_ROLE_LEADER, 1);
    CHECKF(ptp_state(B.ptp) == PTP_MASTER && dclock_mode(B.clk) == DCLK_LEADER,
           "after F->L: state=%s dclk_mode=%d", ptp_state_name(ptp_state(B.ptp)), dclock_mode(B.clk));
    run(0.5);
    ptp_get_stats(B.ptp, &pb);
    CHECKF(pb.state == PTP_MASTER && pb.syncs_tx - tx0 >= 2,
           "0.5 s after F->L: state=%s syncs_tx=+%llu",
           ptp_state_name(pb.state), (unsigned long long)(pb.syncs_tx - tx0));
    teardown();
}


static void inject_udp(net_t *dst, uint32_t sip, uint16_t sport, uint32_t dip, uint16_t dport,
                       const uint8_t *pl, int plen, uint32_t ts_sec, uint32_t ts_ns)
{
    uint8_t f[1514];
    int tot = 28 + plen;
    memset(f, 0, (size_t)(14 + tot));
    if ((dip >> 28) == 0xE) {
        f[0] = 0x01; f[1] = 0x00; f[2] = 0x5E;
        f[3] = (uint8_t)((dip >> 16) & 0x7F); f[4] = (uint8_t)(dip >> 8); f[5] = (uint8_t)dip;
    } else {
        memcpy(f, net_mac(dst), 6);
    }
    f[6] = 0x02; f[11] = 0x99;
    f[12] = 0x08; f[13] = 0x00;
    uint8_t *ip = f + 14;
    ip[0] = 0x45;
    put16(ip + 2, (uint16_t)tot);
    ip[8] = 1; ip[9] = 17;
    put32(ip + 12, sip); put32(ip + 16, dip);
    put16(ip + 10, inet_csum(ip, 20, 0));
    uint8_t *u = ip + 20;
    put16(u, sport); put16(u + 2, dport); put16(u + 4, (uint16_t)(8 + plen));
    memcpy(u + 8, pl, (size_t)plen);
    stamp_t ts = { ts_sec, ts_ns };
    net_input(dst, f, 14 + tot, &ts);
}

static void build_ptp_sync(uint8_t *b, const uint8_t uuid[6], uint16_t seq, uint16_t flags, uint32_t sec, uint32_t ns)
{
    ptp1_hdr_t h;
    memset(&h, 0, sizeof(h));
    memcpy(h.subdomain, "_DFLT", 5);
    h.msgtype = 1; h.comm = 1;
    memcpy(h.uuid, uuid, 6);
    h.port = 1; h.seq = seq; h.control = PTP1_SYNC; h.flags = flags;
    ptp1_sync_t sy;
    memset(&sy, 0, sizeof(sy));
    sy.sec = sec; sy.ns = ns;
    sy.gm.comm = 1; memcpy(sy.gm.uuid, uuid, 6); sy.gm.port = 1; sy.gm.seq = seq;
    sy.gm.stratum = 4; memcpy(sy.gm.ident, "DFLT", 4); sy.gm.variance = (int16_t)0xF060; sy.gm.preferred = 1;
    sy.sync_interval = -2; sy.local_variance = (int16_t)0xF060; sy.local_stratum = 4;
    memcpy(sy.local_ident, "DFLT", 4); sy.parent_comm = 1; memcpy(sy.parent_uuid, uuid, 6); sy.parent_port = 1;
    ptp1_put_sync(b, &h, &sy);
}

static void build_ptp_dreq(uint8_t *b, const uint8_t uuid[6], uint16_t seq, uint32_t sec, uint32_t ns)
{
    ptp1_hdr_t h;
    memset(&h, 0, sizeof(h));
    memcpy(h.subdomain, "_DFLT", 5);
    h.msgtype = 1; h.comm = 1;
    memcpy(h.uuid, uuid, 6);
    h.port = 1; h.seq = seq; h.control = PTP1_DELAY_REQ;
    ptp1_sync_t sy;
    memset(&sy, 0, sizeof(sy));
    sy.sec = sec; sy.ns = ns;
    sy.gm.comm = 1; memcpy(sy.gm.uuid, uuid, 6); sy.gm.port = 1; sy.gm.seq = seq;
    sy.gm.stratum = 4; memcpy(sy.gm.ident, "DFLT", 4); sy.gm.variance = (int16_t)0xF060; sy.gm.preferred = 1;
    sy.sync_interval = 0x7f; sy.local_variance = (int16_t)0xF060; sy.local_stratum = 255;
    memcpy(sy.local_ident, "DFLT", 4); sy.parent_comm = 1; memcpy(sy.parent_uuid, uuid, 6); sy.parent_port = 1;
    ptp1_put_sync(b, &h, &sy);
}

static void test_ptp_leader_pin_ip_twostep(void)
{
    char log[8192];
    ptp_stats_t sb0, sb1;
    dclock_stats_t cs0, cs1;

    /* 1. Wrong source IP carrying leader UUID must not refresh last_leader_rx */
    TEST("CLK-03/04: Sync with leader UUID from wrong IP is rejected (source loss still fires HOLDOVER)");
    setup(0, -2);
    settle();
    uint32_t ip_a = net_ip(A.net), spoof_ip = ip_a ^ 1u;
    ptp_set_role(A.ptp, PTP_ROLE_OFF, 0);
    clk_log_begin();
    for (uint16_t seq = 1; seq <= 22; seq++) {
        uint32_t sec, nsec;
        dclock_now(B.clk, &sec, &nsec);
        uint8_t b[124];
        build_ptp_sync(b, A.mac, seq, PTP1_FLAG_ASSIST, sec, nsec);
        inject_udp(B.net, spoof_ip, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, b, 124, sec, nsec);
        run(0.25);
    }
    clk_log_end(log, sizeof(log));
    dclock_get_stats(B.clk, &cs1);
    CHECKF(dclock_mode(B.clk) == DCLK_HOLDOVER && !cs1.locked,
           "spoofed IP Sync kept follower from HOLDOVER: mode=%d locked=%d", dclock_mode(B.clk), cs1.locked);
    CHECKF(count_substr(log, "wrong IP") == 1, "expected 1 rate-limited wrong-IP warning, log: %s", log);
    teardown();

    /* 2. Flipped two-step flag from real leader IP must be ignored without corrupting locked servo */
    TEST("CLK-03/04: one-step Sync spoof from leader IP with flipped two-step flag is ignored; Follow_Up/Delay_Resp from wrong IP rejected");
    setup(0, -2);
    settle();
    ip_a = net_ip(A.net);
    spoof_ip = ip_a ^ 1u;
    ptp_get_stats(B.ptp, &sb0);
    dclock_get_stats(B.clk, &cs0);
    clk_log_begin();
    for (uint16_t seq = 1; seq <= 20; seq++) {
        uint32_t sec, nsec;
        dclock_now(A.clk, &sec, &nsec);
        uint8_t b[124];
        /* flags=0 flips two-step, sec+10 would push follower into step-holdover if accepted */
        build_ptp_sync(b, A.mac, seq, 0, sec + 10, nsec);
        inject_udp(B.net, ip_a, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, b, 124, sec, nsec);

        /* Also inject spoofed Follow_Up and Delay_Resp from wrong IP */
        ptp1_hdr_t fh;
        memset(&fh, 0, sizeof(fh));
        memcpy(fh.subdomain, "_DFLT", 5); fh.msgtype = 2; fh.comm = 1;
        memcpy(fh.uuid, A.mac, 6); fh.port = 1; fh.seq = seq; fh.control = PTP1_FOLLOW_UP;
        ptp1_fup_t fu = { seq, sec + 10, nsec };
        uint8_t fb[52];
        ptp1_put_followup(fb, &fh, &fu);
        inject_udp(B.net, spoof_ip, PTP1_GENERAL, PTP1_GROUP, PTP1_GENERAL, fb, 52, sec, nsec);

        run(0.25);
    }
    uint64_t fups_before = 0;
    ptp_get_stats(B.ptp, &sb0);
    fups_before = sb0.fups_rx;
    uint64_t dresp_before = sb0.dresp_rx;
    {
        uint32_t sec, nsec;
        dclock_now(A.clk, &sec, &nsec);
        ptp1_hdr_t fh;
        memset(&fh, 0, sizeof(fh));
        memcpy(fh.subdomain, "_DFLT", 5); fh.msgtype = 2; fh.comm = 1;
        memcpy(fh.uuid, A.mac, 6); fh.port = 1; fh.seq = 1; fh.control = PTP1_FOLLOW_UP;
        ptp1_fup_t fu = { 1, sec + 10, nsec };
        uint8_t fb[52];
        ptp1_put_followup(fb, &fh, &fu);
        inject_udp(B.net, spoof_ip, PTP1_GENERAL, PTP1_GROUP, PTP1_GENERAL, fb, 52, sec, nsec);

        fh.control = PTP1_DELAY_RESP;
        ptp1_dresp_t dr = { sec, nsec, 1, { 0 }, 1, 1 };
        memcpy(dr.req_uuid, B.mac, 6);
        uint8_t db[60];
        ptp1_put_delay_resp(db, &fh, &dr);
        inject_udp(B.net, spoof_ip, PTP1_GENERAL, PTP1_GROUP, PTP1_GENERAL, db, 60, sec, nsec);
    }
    clk_log_end(log, sizeof(log));
    ptp_get_stats(B.ptp, &sb1);
    dclock_get_stats(B.clk, &cs1);
    CHECKF(dclock_mode(B.clk) == DCLK_FOLLOWER && cs1.locked && sb1.servo_state == SERVO_LOCKED &&
           fabs(sb1.offset_ns) < 100.0 && cs1.steps == cs0.steps,
           "flipped two-step hurt servo: mode=%d locked=%d servo=%d off=%.0f steps=%llu->%llu",
           dclock_mode(B.clk), cs1.locked, sb1.servo_state, sb1.offset_ns,
           (unsigned long long)cs0.steps, (unsigned long long)cs1.steps);
    CHECKF(count_substr(log, "flipped two-step flag") == 1, "expected 1 rate-limited flag warning, log: %s", log);
    CHECKF(sb1.fups_rx == fups_before && sb1.dresp_rx == dresp_before,
           "wrong-IP general msg accepted: fups %llu->%llu dresp %llu->%llu",
           (unsigned long long)fups_before, (unsigned long long)sb1.fups_rx,
           (unsigned long long)dresp_before, (unsigned long long)sb1.dresp_rx);
    teardown();
}

static void test_ptp_dresp_rate_limit(void)
{
    char log[8192];
    ptp_stats_t sa0, sa1;
    net_stats_t na0, na1;

    TEST("CLK-01: Delay_Req flood rate-limits Delay_Resp replies without queue drops and recovers");
    setup(0, -2);
    settle();
    ptp_set_role(B.ptp, PTP_ROLE_OFF, 0);
    run(0.15);

    uint32_t ip_b = net_ip(B.net);
    ptp_get_stats(A.ptp, &sa0);
    net_get_stats(A.net, &na0);
    clk_log_begin();
    for (int ms = 0; ms < 10; ms++) {
        for (int j = 0; j < 10; j++) {
            uint32_t sec, nsec;
            dclock_now(A.clk, &sec, &nsec);
            uint8_t b[124];
            build_ptp_dreq(b, B.mac, (uint16_t)(ms * 10 + j + 1), sec, nsec);
            inject_udp(A.net, ip_b, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, b, 124, sec, nsec);
        }
        run(0.001);
    }
    clk_log_end(log, sizeof(log));
    ptp_get_stats(A.ptp, &sa1);
    net_get_stats(A.net, &na1);
    uint64_t dreq = sa1.dreq_rx - sa0.dreq_rx;
    uint64_t dresp = sa1.dresp_tx - sa0.dresp_tx;
    uint64_t drops = na1.drops - na0.drops;
    CHECKF(dreq == 100, "expected 100 Delay_Reqs, got %llu", (unsigned long long)dreq);
    CHECKF(dresp <= 8, "expected Delay_Resp rate-limited <= 8, got %llu", (unsigned long long)dresp);
    CHECKF(drops == 0, "expected net_drops == 0, got %llu", (unsigned long long)drops);
    CHECKF(count_substr(log, "rate-limited Delay_Resp") == 1, "expected 1 rate-limit warning, log: %s", log);

    /* Recovery after +150 ms (> 100 ms window) */
    run(0.15);
    ptp_get_stats(A.ptp, &sa0);
    {
        uint32_t sec, nsec;
        dclock_now(A.clk, &sec, &nsec);
        uint8_t b[124];
        build_ptp_dreq(b, B.mac, 101, sec, nsec);
        inject_udp(A.net, ip_b, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, b, 124, sec, nsec);
    }
    run(0.005);
    ptp_get_stats(A.ptp, &sa1);
    CHECKF(sa1.dresp_tx - sa0.dresp_tx == 1, "expected Delay_Resp recovery (+1), got +%llu",
           (unsigned long long)(sa1.dresp_tx - sa0.dresp_tx));
    teardown();
}

static void build_ptp_fup(uint8_t *b, const uint8_t uuid[6], uint16_t seq, uint16_t assoc_seq, uint32_t sec, uint32_t ns)
{
    ptp1_hdr_t h;
    memset(&h, 0, sizeof(h));
    memcpy(h.subdomain, "_DFLT", 5);
    h.msgtype = 2; h.comm = 1;
    memcpy(h.uuid, uuid, 6);
    h.port = 1; h.seq = seq; h.control = PTP1_FOLLOW_UP;
    ptp1_fup_t fu = { assoc_seq, sec, ns };
    ptp1_put_followup(b, &h, &fu);
}

static void test_ptp_rx_validation(void)
{
    ptp_stats_t sa0, sa1, sb0, sb1;
    dclock_stats_t cs0, cs1;

    TEST("CLK-01/02: PTP rejects invalid ns >= 1e9, unicast dip, off-link sip, and non-_DFLT subdomain");
    setup(0, -2);
    settle();
    uint32_t ip_a = net_ip(A.net), ip_b = net_ip(B.net);
    ptp_set_role(A.ptp, PTP_ROLE_OFF, 0);

    uint32_t sec, nsec;
    dclock_now(A.clk, &sec, &nsec);
    uint8_t sb[124], fb[52], db[124], rb[60];

    /* Direct parser bounds check for ns = 1000000000u */
    ptp1_sync_t ps;
    ptp1_fup_t pf;
    ptp1_dresp_t pr;
    build_ptp_sync(sb, A.mac, 1, 0, sec, 1000000000u);
    CHECKF(ptp1_get_sync(sb, 124, &ps) < 0, "ptp1_get_sync accepted ns=1000000000");
    build_ptp_fup(fb, A.mac, 1, 1, sec, 1000000000u);
    CHECKF(ptp1_get_followup(fb, 52, &pf) < 0, "ptp1_get_followup accepted ns=1000000000");
    {
        ptp1_hdr_t dh;
        memset(&dh, 0, sizeof(dh));
        memcpy(dh.subdomain, "_DFLT", 5); dh.msgtype = 2; dh.comm = 1;
        memcpy(dh.uuid, A.mac, 6); dh.port = 1; dh.seq = 1; dh.control = PTP1_DELAY_RESP;
        ptp1_dresp_t dr = { sec, 1000000000u, 1, { 0 }, 1, 1 };
        memcpy(dr.req_uuid, B.mac, 6);
        ptp1_put_delay_resp(rb, &dh, &dr);
        CHECKF(ptp1_get_delay_resp(rb, 60, &pr) < 0, "ptp1_get_delay_resp accepted ns=1000000000");
    }

    ptp_get_stats(B.ptp, &sb0);
    /* Packet-level ns = 1e9 Sync + Follow_Up */
    build_ptp_sync(sb, A.mac, 200, PTP1_FLAG_ASSIST, sec, 1000000000u);
    inject_udp(B.net, ip_a, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, sb, 124, sec, nsec);
    build_ptp_fup(fb, A.mac, 201, 200, sec, 1000000000u);
    inject_udp(B.net, ip_a, PTP1_GENERAL, PTP1_GROUP, PTP1_GENERAL, fb, 52, sec, nsec);
    /* Unicast dip */
    build_ptp_sync(sb, A.mac, 202, PTP1_FLAG_ASSIST, sec, nsec);
    inject_udp(B.net, ip_a, PTP1_EVENT, ip_b, PTP1_EVENT, sb, 124, sec, nsec);
    build_ptp_fup(fb, A.mac, 203, 202, sec, nsec);
    inject_udp(B.net, ip_a, PTP1_GENERAL, ip_b, PTP1_GENERAL, fb, 52, sec, nsec);
    /* Off-link sip */
    uint32_t offlink = IP4(10, 0, 0, 1);
    inject_udp(B.net, offlink, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, sb, 124, sec, nsec);
    inject_udp(B.net, offlink, PTP1_GENERAL, PTP1_GROUP, PTP1_GENERAL, fb, 52, sec, nsec);
    /* Wrong subdomain (prefix mismatch and trailing byte in 16-byte subdomain) */
    memcpy(sb + 4, "_ALT", 4);
    inject_udp(B.net, ip_a, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, sb, 124, sec, nsec);
    build_ptp_sync(sb, A.mac, 204, PTP1_FLAG_ASSIST, sec, nsec);
    sb[19] = 1;
    inject_udp(B.net, ip_a, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, sb, 124, sec, nsec);
    memcpy(fb + 4, "_ALT", 4);
    inject_udp(B.net, ip_a, PTP1_GENERAL, PTP1_GROUP, PTP1_GENERAL, fb, 52, sec, nsec);

    ptp_get_stats(B.ptp, &sb1);
    CHECKF(sb1.syncs_rx == sb0.syncs_rx && sb1.fups_rx == sb0.fups_rx,
           "invalid PTP RX reached follower: syncs +%llu fups +%llu",
           (unsigned long long)(sb1.syncs_rx - sb0.syncs_rx),
           (unsigned long long)(sb1.fups_rx - sb0.fups_rx));

    /* Unicast dip and off-link sip Delay_Req rejected on leader A */
    ptp_set_role(A.ptp, PTP_ROLE_LEADER, 1);
    run(0.05);
    ptp_get_stats(A.ptp, &sa0);
    build_ptp_dreq(db, B.mac, 300, sec, nsec);
    inject_udp(A.net, ip_b, PTP1_EVENT, ip_a, PTP1_EVENT, db, 124, sec, nsec);
    inject_udp(A.net, offlink, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, db, 124, sec, nsec);
    ptp_get_stats(A.ptp, &sa1);
    CHECKF(sa1.dreq_rx == sa0.dreq_rx, "invalid Delay_Req accepted by leader: +%llu",
           (unsigned long long)(sa1.dreq_rx - sa0.dreq_rx));

    /* 16-UUID unqualified flood while B is locked onto A: locked parent immune */
    dclock_get_stats(B.clk, &cs0);
    for (int k = 0; k < 16; k++) {
        uint8_t fuuid[6] = { 0x02, 0x4f, 0x50, 0x53, 0xaa, (uint8_t)(k + 1) };
        uint32_t fip = (ip_b & 0xFFFF0000u) | (uint32_t)(0x4100 + k + 1);
        dclock_now(A.clk, &sec, &nsec);
        build_ptp_sync(sb, fuuid, (uint16_t)(400 + k), PTP1_FLAG_ASSIST, sec + 10, nsec);
        inject_udp(B.net, fip, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, sb, 124, sec, nsec);
    }
    run(1.5);
    ptp_get_stats(B.ptp, &sb1);
    dclock_get_stats(B.clk, &cs1);
    CHECKF(ptp_state(B.ptp) == PTP_SLAVE && dclock_mode(B.clk) == DCLK_FOLLOWER &&
           sb1.servo_state == SERVO_LOCKED && fabs(sb1.offset_ns) < 100.0 && cs1.steps == cs0.steps,
           "16-UUID flood disrupted locked follower: state=%d mode=%d servo=%d off=%.0f",
           ptp_state(B.ptp), dclock_mode(B.clk), sb1.servo_state, sb1.offset_ns);
    teardown();

    /* 16-UUID unqualified flood before leader appears: eviction lets real leader join < 3 s */
    TEST("CLK-01/02: fm[] evicts unqualified flood entries so a real leader can still join");
    setup(0, -2);
    ptp_set_role(A.ptp, PTP_ROLE_OFF, 0);
    run(10.0); /* finish link-local ARP probe; B fm[] empty */
    ip_b = net_ip(B.net);
    for (int k = 0; k < 16; k++) {
        uint8_t fuuid[6] = { 0x02, 0x4f, 0x50, 0x53, 0xbb, (uint8_t)(k + 1) };
        uint32_t fip = (ip_b & 0xFFFF0000u) | (uint32_t)(0x4200 + k + 1);
        dclock_now(B.clk, &sec, &nsec);
        build_ptp_sync(sb, fuuid, (uint16_t)(500 + k), PTP1_FLAG_ASSIST, sec, nsec);
        inject_udp(B.net, fip, PTP1_EVENT, PTP1_GROUP, PTP1_EVENT, sb, 124, sec, nsec);
    }
    ptp_set_role(A.ptp, PTP_ROLE_LEADER, 1);
    run(3.0);
    CHECKF(ptp_state(B.ptp) == PTP_SLAVE, "real leader blocked from flooded fm[] (state=%s)",
           ptp_state_name(ptp_state(B.ptp)));
    teardown();
}

int main(void)
{
    g_log_level = getenv("V") ? LOG_DEBUG : LOG_WARN;
    g_now_ns = vnow;
    rnd_seed(11);
    test_holdover_gaps(-2);
    test_holdover_gaps(1);
    test_go_leader();
    test_clockfail_runtime();
    test_rate_change_stale();
    test_cold_start(34.0);
    test_cold_start(-34.0);
    test_no_step_after_lock();
    test_delay_resp_bound();
    test_ptp_leader_pin_and_sticky();
    test_leader_skip_listening();
    test_ptp_leader_pin_ip_twostep();
    test_ptp_dresp_rate_limit();
    test_ptp_rx_validation();
    /* the PRO1's default: the glide at the loop's 5 ppm/s (the phase moves with it), then locked */
    test_acquisition(50.0, 0, 12.0, 30.0, 13.0, 12);
    test_acquisition(-50.0, 0, 12.0, 30.0, 13.0, 12);
    test_acquisition(0.0, 0, 0.0, 15.0, 0.3, 0);    /* as before the acquisition */
    test_acquisition(5.0, 0, 0.0, 40.0, 1.0, 0);    /* below DCLK_ACQ_MIN_PPM: the phase loop alone, as before */
    /* a device with a frame or two of elastic buffer: a fast glide */
    test_acquisition(50.0, 200.0, 2.0, 40.0, 1.0, 1);
    test_acquisition(-50.0, 200.0, 2.0, 40.0, 1.0, 1);
    return t_done("test_clock");
}

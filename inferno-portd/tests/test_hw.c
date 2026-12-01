/* MMIO boundaries and startup allocation cleanup, with no hardware access; table access through a model whose
 * TBL_ADDR write lands late. Licence: GPL-3.0-or-later. */
#define _GNU_SOURCE
#include "test.h"
#include "../src/hw.h"
#include "../src/util.h"
#include <sys/types.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <unistd.h>

static int fail_at, calls, live, opens, closes, maps, unmaps;
static uint32_t memory[16];
void *hw_test_calloc(size_t n, size_t sz)
{
    if (++calls == fail_at) return NULL;
    void *p = calloc(n, sz); if (p) live++; return p;
}
void hw_test_free(void *p) { if (p) live--; free(p); }
int hw_test_open(const char *path, int flags, ...) { (void)path; (void)flags; opens++; return 99; }
int hw_test_close(int fd) { CHECK(fd == 99); closes++; return 0; }
void *hw_test_mmap(void *p, size_t n, int prot, int flags, int fd, off_t offset)
{
    (void)p; (void)prot; (void)flags; (void)offset;
    CHECK(fd == 99 && n == sizeof(memory)); maps++; return memory;
}
int hw_test_munmap(void *p, size_t n) { CHECK(p == memory && n == sizeof(memory)); unmaps++; return 0; }
/* Redirect this backend's calls only; never interpose on the C library. */
#define calloc hw_test_calloc
#define free hw_test_free
#define open hw_test_open
#define close hw_test_close
#define mmap hw_test_mmap
#define munmap hw_test_munmap
#include "../src/hw_devmem.c"
#undef calloc
#undef free
#undef open
#undef close
#undef mmap
#undef munmap
#include "../src/fpga_model.c"
#include <string.h>

/* stderr into buf while fn runs (LOG_WARN and up) */
static void capture(void (*fn)(void), char *buf, size_t sz)
{
    fflush(stderr);
    FILE *tf = tmpfile();
    int fd = dup(2), lvl = g_log_level;
    dup2(fileno(tf), 2);
    g_log_level = LOG_WARN;
    fn();
    fflush(stderr);
    g_log_level = lvl;
    dup2(fd, 2); close(fd);
    rewind(tf);
    size_t n = fread(buf, 1, sz - 1, tf);
    buf[n] = 0;
    fclose(tf);
}

static uint32_t bad_read;
static void read_unsettled(void)
{
    hw_t *h = hw_devmem_open(0, sizeof(memory));   /* INF_TBL_ADDR is outside the 64-byte window: it reads 0 */
    bad_read = tbl_read(h, TBL_RX(0, 2));
    h->ops->close(h);
}

int main(void)
{
    g_log_level = LOG_ERR;
    TEST("failed backend allocations never open hardware and leave no allocated objects");
    for (int i = 1; i <= 2; i++) {
        fail_at = i; calls = 0;
        CHECK(hw_devmem_open(0, sizeof(memory)) == NULL);
        CHECK(live == 0 && opens == 0 && maps == 0);
    }
    TEST("aligned boundary accesses work; wraparound and unaligned offsets do not touch memory");
    fail_at = 0; calls = 0;
    hw_t *h = hw_devmem_open(0, sizeof(memory)); CHECK(h != NULL);
    if (h) {
        hw_wr(h, 60, 123); CHECK(hw_rd(h, 60) == 123);
        const uint32_t bad[] = {61, 64, 1, 0xfffffffcU, 0xffffffffU};
        for (size_t i = 0; i < ARRAY_LEN(bad); i++) {
            hw_wr(h, bad[i], 456); CHECK(hw_rd(h, bad[i]) == 0);
            CHECK(memory[0] == 0 && memory[15] == 123);
        }
        h->ops->close(h);
    }
    CHECK(live == 0 && opens == 1 && closes == 1 && maps == 1 && unmaps == 1);

    TEST("INF-03: TBL_ADDR lands one access late (the bus clock crossing): a write then a read give the words written");
    model_cfg_t mc;
    memset(&mc, 0, sizeof(mc));
    mc.id = 1; mc.port_base = 0x1000; mc.clock_base = 0x1000;
    mc.dclk_base = mc.cs2k_base = 0xFFFFFFFFu; mc.phy_fd = -1; mc.tbl_addr_lag = 1;
    hw_t *m = model_open(&mc);
    const uint32_t w2[2] = { 0xC0A80AE2u, 0x1234 };
    tbl_write(m, TBL_RX(0, 1), w2, 2);
    uint32_t v2 = tbl_read(m, TBL_RX(0, 2)), v1 = tbl_read(m, TBL_RX(0, 1));
    CHECKF(v2 == 0x1234 && v1 == 0xC0A80AE2u, "TBL_RX(0,2) 0x%08x TBL_RX(0,1) 0x%08x", v2, v1);
    m->ops->close(m);

    TEST("INF-03: TBL_ADDR never echoes: the read is refused (0xFFFFFFFF) and logged, no word is taken");
    char log[1024];
    capture(read_unsettled, log, sizeof(log));
    CHECKF(bad_read == 0xFFFFFFFFu && strstr(log, "TBL_ADDR never echoed"), "read 0x%08x log: %s", bad_read, log);
    return t_done("test_hw");
}

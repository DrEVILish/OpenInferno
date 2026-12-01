/* hw_devmem.c - the IO FPGA window through /dev/mem (the AMU: MPC8315 local bus CS2, 16-bit GPCM; a 32-bit access
 * is two beats, high half first, which the FPGA's lbus_slave assembles; docs/68 section 10.1).
 * Part of OpenProSeries inferno-portd. Licence: GPL-3.0-or-later.
 */
#include "hw.h"
#include "regs.h"
#include "util.h"

#include <fcntl.h>
#include <stdlib.h>
#include <sys/mman.h>
#include <unistd.h>

typedef struct {
    volatile uint32_t *base;
    uint32_t size;
    int fd;
} devmem_t;

static uint32_t dm_rd(hw_t *h, uint32_t a)
{
    devmem_t *d = h->priv;
    if (!hw_offset_valid(a, d->size)) return 0;
    return d->base[a >> 2];
}
static void dm_wr(hw_t *h, uint32_t a, uint32_t v)
{
    devmem_t *d = h->priv;
    if (!hw_offset_valid(a, d->size)) return;
    d->base[a >> 2] = v;
    __sync_synchronize();   /* the window is cache-inhibited and guarded; keep the order of the bus beats */
}
static int dm_fd(hw_t *h) { (void)h; return -1; }
static void dm_service(hw_t *h) { (void)h; }
static void dm_close(hw_t *h)
{
    devmem_t *d = h->priv;
    munmap((void *)d->base, d->size);
    close(d->fd);
    free(d);
    free(h);
}
static const struct hw_ops dm_ops = { dm_rd, dm_wr, dm_fd, dm_service, dm_close };

hw_t *hw_devmem_open(uint64_t phys, uint32_t size)
{
    if (size < 4 || (size & 3u)) { LOGE("invalid MMIO window size"); return NULL; }
    devmem_t *d = calloc(1, sizeof(*d));
    hw_t *h = calloc(1, sizeof(*h));
    if (!d || !h) { LOGE("cannot allocate MMIO backend"); free(d); free(h); return NULL; }
    int fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) { LOGE("/dev/mem: cannot open"); free(d); free(h); return NULL; }
    void *p = mmap(NULL, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, (off_t)phys);
    if (p == MAP_FAILED) {
        LOGE("/dev/mem: cannot map 0x%llx", (unsigned long long)phys);
        close(fd); free(d); free(h); return NULL;
    }
    d->base = p; d->size = size; d->fd = fd;
    h->ops = &dm_ops; h->priv = d;
    return h;
}

/* INF-03: the TBL_ADDR write reaches the FPGA clock domain ~3 clocks after its bus beat and TBL_DATA reads the live
 * address, so a TBL_DATA access straight after the write can hit the old word (a torn read: old hi half, new lo half
 * on the desk). Read TBL_ADDR back until it echoes; 8 reads are far more than the crossing needs */
#define TBL_SETTLE_READS 8
static int tbl_settle(hw_t *h, uint32_t word_addr)
{
    static uint64_t last_log;
    port_wr(h, INF_TBL_ADDR, word_addr);
    for (int i = 0; i < TBL_SETTLE_READS; i++)
        if ((port_rd(h, INF_TBL_ADDR) & 0x3FF) == word_addr) return 0;
    uint64_t now = g_now();
    if (!last_log || now - last_log >= 10000000000ull) {
        LOGW("table word 0x%03x: TBL_ADDR never echoed in %d reads; access refused", word_addr, TBL_SETTLE_READS);
        last_log = now;
    }
    return -1;
}

int tbl_write(hw_t *h, uint32_t word_addr, const uint32_t *w, int n)
{
    if (tbl_settle(h, word_addr)) return -1;
    for (int i = 0; i < n; i++) port_wr(h, INF_TBL_DATA, w[i]);
    return 0;
}

uint32_t tbl_read(hw_t *h, uint32_t word_addr)
{
    return tbl_settle(h, word_addr) ? TBL_BAD : port_rd(h, INF_TBL_DATA);
}

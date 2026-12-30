#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/mman.h>
#include <sys/neutrino.h>

#define RC_PHYS        0xFD500000ULL
#define RC_MAP_SIZE    0xA000u
#define MBOX_PHYS      0xFE00B880ULL
#define RC_INIT        0x9210u
#define RC_DEBUG       0x4204u
#define RC_MSI_CLEAR   0x4508u
#define RC_MSIMASK_SET 0x4510u
#define RC_MISC_CTRL   0x4008u
#define RC_ID          0x043Cu
#define RC_REG_188     0x0188u
#define RC_PCIE_STATUS 0x4068u
#define RC_CFG_INDEX   0x9000u
#define RC_CFG_DATA    0x8000u
#define RC_BAR2_LO     0x4034u
#define RC_BAR2_HI     0x4038u
#define RC_MSI_BAR_LO  0x4044u
#define RC_MSI_BAR_HI  0x4048u
#define RC_MSI_DATA    0x404Cu

static volatile uint32_t *g_rc;

static inline uint32_t rc_read(uint32_t off)
{
    return g_rc[off / 4u];
}

static inline void rc_write(uint32_t off, uint32_t v)
{
    g_rc[off / 4u] = v;
    __sync_synchronize();
}

static void *map_phys(uint64_t phys, size_t size)
{
    void *p = mmap_device_memory(NULL, size, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                                 0, phys);
    if (p == MAP_FAILED) {
        fprintf(stderr, "pcie66: mmap %llx failed: %s\n",
                (unsigned long long)phys, strerror(errno));
        return NULL;
    }
    return p;
}

static uint32_t cfg_ptr(int bus, int dev, int fn, uint32_t reg)
{
    return ((uint32_t)bus << 20) | ((uint32_t)dev << 15) |
           ((uint32_t)fn << 12) | (reg & 0xffcu);
}

static uint32_t cfg_read32(int bus, int dev, int fn, uint32_t reg)
{
    reg &= 0xffcu;
    if (bus == 0) return rc_read(reg);
    rc_write(RC_CFG_INDEX, cfg_ptr(bus, dev, fn, reg));
    return rc_read(RC_CFG_DATA + reg);
}

static void cfg_write32(int bus, int dev, int fn, uint32_t reg, uint32_t val)
{
    reg &= 0xffcu;
    if (bus == 0) {
        rc_write(reg, val);
        return;
    }
    rc_write(RC_CFG_INDEX, cfg_ptr(bus, dev, fn, reg));
    rc_write(RC_CFG_DATA + reg, val);
}

static void rc_window_regs_zero(void)
{
    int n;
    for (n = 0; n < 4; n++) {
        rc_write(0x400Cu + 8u * (uint32_t)n, 0);
        rc_write(0x4010u + 8u * (uint32_t)n, 0);
        rc_write(0x4070u + 4u * (uint32_t)n, 0);
        rc_write(0x4080u + 8u * (uint32_t)n, 0);
        rc_write(0x4084u + 8u * (uint32_t)n, 0);
    }
}

static int wait_link(void)
{
    int i;
    for (i = 0; i < 500; i++) {
        uint32_t st = rc_read(RC_PCIE_STATUS);
        if ((st & 0x30u) == 0x30u) return 0;
        usleep(1000);
    }
    return -1;
}

static void rc_init_and_windows(void)
{
    uint32_t v;
    uint64_t base = 0x600000000ULL;
    uint64_t limit = base + 0x4000000ULL - 1ULL;
    uint32_t base_lo = (uint32_t)base;
    uint32_t limit_lo = (uint32_t)limit;
    uint32_t cpu_lo = (limit_lo & 0xfff00000u) | ((base_lo >> 20) << 4);

    v = rc_read(RC_INIT);
    rc_write(RC_INIT, v | 3u);
    usleep(125);
    v = rc_read(RC_INIT);
    rc_write(RC_INIT, v & ~2u);
    usleep(125);

    v = rc_read(RC_DEBUG);
    rc_write(RC_DEBUG, v & ~(1u << 27));

    rc_write(RC_MSI_CLEAR, 0xffffffffu);
    rc_write(RC_MSIMASK_SET, 0xffffffffu);
    rc_write(RC_MISC_CTRL, 0x3000u);
    rc_window_regs_zero();

    v = rc_read(RC_ID);
    rc_write(RC_ID, (v & 0xff000000u) | 0x00060400u);

    v = rc_read(RC_INIT);
    rc_write(RC_INIT, v & ~1u);
    if (wait_link() != 0) {
        printf("pcie66: PCIe link timeout status=%08x\n", rc_read(RC_PCIE_STATUS));
    } else {
        printf("pcie66: link up status=%08x\n", rc_read(RC_PCIE_STATUS));
    }

    v = rc_read(RC_DEBUG);
    rc_write(RC_DEBUG, v | 2u);
    v = rc_read(RC_REG_188);
    rc_write(RC_REG_188, v & ~0x0cu);

    rc_write(0x400Cu, 0xf8000000u);
    rc_write(0x4010u, 0u);
    rc_write(0x4070u, cpu_lo);
    rc_write(0x4080u, (uint32_t)(base >> 32));
    rc_write(0x4084u, (uint32_t)(limit >> 32));

    rc_write(RC_MISC_CTRL, 0x3000u | (17u << 27));
    rc_write(RC_BAR2_LO, 17u);
    rc_write(RC_BAR2_HI, 0u);

    rc_write(RC_MSI_BAR_LO, 0xfffffffdu);
    rc_write(RC_MSI_BAR_HI, 0x0000000fu);
    rc_write(RC_MSI_DATA, 0xffe06540u);
    printf("pcie66: RC windows cpu_lo=%08x misc=%08x\n",
           cpu_lo, rc_read(RC_MISC_CTRL));
}

static void configure_bridge(void)
{
    uint32_t v;
    v = cfg_read32(0, 0, 0, 0x18);
    v = (v & 0xff000000u) | 0x00010100u;
    cfg_write32(0, 0, 0, 0x18, v);

    v = cfg_read32(0, 0, 0, 0x04);
    v = (v & 0xffff0000u) | ((v | 6u) & 0xffffu);
    cfg_write32(0, 0, 0, 0x04, v);

    cfg_write32(0, 0, 0, 0x1c, 0u);
    cfg_write32(0, 0, 0, 0x20, 0xfb00f800u);
    cfg_write32(0, 0, 0, 0x24, 0xfb00f800u);
}

static int setup_vl805(void)
{
    uint32_t id;
    uint32_t bar;
    uint32_t cmd;
    uint32_t full;

    id = cfg_read32(1, 0, 0, 0x00);
    printf("pcie66: VL805 id=%08x\n", id);
    if (id != 0x34831106u) return -1;

    cfg_write32(1, 0, 0, 0x10, 0xffffffffu);
    bar = cfg_read32(1, 0, 0, 0x10);
    {
        uint32_t mask = bar & ~0xfu;
        uint32_t size = mask ? (~mask + 1u) : 0u;
        printf("pcie66: BAR0 mask=%08x size=%08x\n", bar, size);
    }

    cfg_write32(1, 0, 0, 0x10, 0xf8000000u);
    cfg_write32(1, 0, 0, 0x14, 0u);

    full = cfg_read32(1, 0, 0, 0x04);
    cmd = (full & ~0x407u) | 0x6u;
    full = (full & 0xffff0000u) | (cmd & 0xffffu);
    cfg_write32(1, 0, 0, 0x04, full);
    printf("pcie66: VL805 cmd=%08x fw=%08x\n",
           cfg_read32(1, 0, 0, 0x04), cfg_read32(1, 0, 0, 0x50));
    return 0;
}

static int vc_mailbox_tag(volatile uint32_t *mb, volatile uint32_t *buf,
                          uint32_t phys, uint32_t tag, uint32_t value)
{
    int timeout;
    uint32_t resp;

    buf[0] = 32u;
    buf[1] = 0u;
    buf[2] = tag;
    buf[3] = 4u;
    buf[4] = 0u;
    buf[5] = value;
    buf[6] = 0u;
    buf[7] = 0u;
    __sync_synchronize();

    timeout = 3000;
    while ((mb[0x38u / 4u] & 0x80000000u) != 0u) {
        if (--timeout <= 0) {
            printf("pcie66: mailbox write-full timeout status38=%08x\n", mb[0x38u / 4u]);
            return -1;
        }
        usleep(1000);
    }
    mb[0x20u / 4u] = (phys & ~0xfu) | 8u;
    __sync_synchronize();

    timeout = 3000;
    while ((mb[0x18u / 4u] & 0x40000000u) != 0u) {
        if (--timeout <= 0) {
            printf("pcie66: mailbox read-empty timeout status=%08x\n", mb[0x18u / 4u]);
            return -1;
        }
        usleep(1000);
    }
    resp = mb[0x00u / 4u];
    __sync_synchronize();
    printf("pcie66: mailbox tag=%08x val=%08x resp=%08x buf1=%08x\n",
           tag, value, resp, buf[1]);
    return 0;
}

int main(void)
{
    int fd;
    int mfd = -1;
    void *mbp;
    volatile uint32_t *mb;
    void *bufp;
    volatile uint32_t *buf;
    off_t phys_off = 0;
    size_t contig = 0;
    uint32_t fw;
    int dbg_i;

    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);
#ifdef CLEANROOM_DEBUG_DELAY
    for (dbg_i = 0; dbg_i < CLEANROOM_DEBUG_DELAY; dbg_i++) sleep(1);
#endif
    if (ThreadCtl(_NTO_TCTL_IO, 0) != 0) {
        fprintf(stderr, "pcie66: ThreadCtl failed: %s\n", strerror(errno));
        return 1;
    }
    g_rc = (volatile uint32_t *)map_phys(RC_PHYS, RC_MAP_SIZE);
    if (!g_rc) return 1;

    rc_init_and_windows();
    configure_bridge();
    if (setup_vl805() != 0) {
        printf("pcie66: VL805 not found\n");
        return 1;
    }

    fw = cfg_read32(1, 0, 0, 0x50);
    printf("pcie66: fw@0x50=%08x\n", fw);
    if (fw == 0u) {
        mbp = map_phys(MBOX_PHYS, 0x1000);
        if (!mbp) return 1;
        mb = (volatile uint32_t *)mbp;

        fd = posix_typed_mem_open("/memory/below4G", O_RDWR,
                                  POSIX_TYPED_MEM_ALLOCATE_CONTIG);
        if (fd < 0) {
            fd = posix_typed_mem_open("/memory/below4G", O_RDONLY,
                                      POSIX_TYPED_MEM_ALLOCATE_CONTIG);
        }
        if (fd < 0) {
            printf("pcie66: typed mem open failed: %s\n", strerror(errno));
            return 1;
        }
        bufp = mmap(NULL, 4096, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                    MAP_SHARED, fd, 0);
        if (bufp == MAP_FAILED) {
            printf("pcie66: typed mem mmap failed: %s\n", strerror(errno));
            return 1;
        }
        if (posix_mem_offset(bufp, 4096, &phys_off, &contig, &mfd) != 0) {
            printf("pcie66: posix_mem_offset failed: %s\n", strerror(errno));
            return 1;
        }
        printf("pcie66: mailbox buffer phys=%08x\n", (unsigned)phys_off);
        buf = (volatile uint32_t *)bufp;
        memset(bufp, 0, 4096);

        (void)vc_mailbox_tag(mb, buf, (uint32_t)phys_off,
                             0x00030058u, 0x00100000u);
        sleep(1);

        configure_bridge();
        (void)wait_link();
        if (setup_vl805() != 0) {
            printf("pcie66: VL805 setup after firmware reset failed\n");
            return 1;
        }
        fw = cfg_read32(1, 0, 0, 0x50);
        printf("pcie66: fw@0x50 after reset=%08x\n", fw);
    }

    if (fw != 0u) {
        printf("pcie66: OK fw=%08x\n", fw);
        return 0;
    }
    printf("pcie66: FAIL fw=0\n");
    return 1;
}

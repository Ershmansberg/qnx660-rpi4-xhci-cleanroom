#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/mman.h>
#include <sys/neutrino.h>

#include "rpi4_usb_shared.h"

#define TYPED_MEM_PATH "/memory/below4G"
#define TYPED_MEM_SIZE (4u * 1024u * 1024u)
#define BLOB_MAX_SIZE  (1024u * 1024u)
#define MAILBOX_PHYS   0xFF800000ULL
#define MAILBOX_CPU_OFF(cpu) (0x8c + 0x10 * (cpu))

struct usb_boot_info_local {
    uint32_t magic;
    uint32_t phys;
    uint32_t size;
    uint32_t proto;
};

static void write_all_file(const char *path, const void *data, size_t len)
{
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return;
    const uint8_t *p = (const uint8_t *)data;
    size_t done = 0;
    while (done < len) {
        ssize_t w = write(fd, p + done, len - done);
        if (w <= 0) break;
        done += (size_t)w;
    }
    close(fd);
}

static void write_text_file(const char *path, const char *text)
{
    write_all_file(path, text, strlen(text));
}

static void arm_barrier(void)
{
    __asm__ __volatile__("dsb sy" ::: "memory");
    __asm__ __volatile__("sev" ::: "memory");
}

static int read_blob(const char *path, uint8_t *dst, size_t maxlen, size_t *out_len)
{
    int fd = open(path, O_RDONLY);
    size_t total = 0;
    if (fd < 0) {
        fprintf(stderr, "usbhost: cannot open helper blob %s: %s\n", path, strerror(errno));
        return -1;
    }
    for (;;) {
        uint8_t tmp[4096];
        ssize_t n;
        if (total >= maxlen) {
            uint8_t extra;
            if (read(fd, &extra, 1) > 0) {
                fprintf(stderr, "usbhost: helper blob too large\n");
                close(fd);
                return -1;
            }
            break;
        }
        n = read(fd, tmp, sizeof(tmp));
        if (n < 0) {
            if (errno == EINTR) continue;
            close(fd);
            return -1;
        }
        if (n == 0) break;
        if (total + (size_t)n > maxlen) n = (ssize_t)(maxlen - total);
        memcpy(dst + total, tmp, (size_t)n);
        total += (size_t)n;
    }
    close(fd);
    if (total == 0) {
        fprintf(stderr, "usbhost: helper blob is empty\n");
        return -1;
    }
    *out_len = total;
    return 0;
}

static void build_tables(uint8_t *block, uint64_t P)
{
    static const uint32_t l2_off[3] = { L2_0_OFF, L2_1_OFF, L2_2_OFF };
    uint64_t *l1 = (uint64_t *)(block + L1_OFF);
    uint64_t *hi = (uint64_t *)(block + L2_HI_OFF);
    int i;
    uint32_t j;

    memset(block + L1_OFF, 0, 4096);
    memset(block + L2_0_OFF, 0, 4096);
    memset(block + L2_1_OFF, 0, 4096);
    memset(block + L2_2_OFF, 0, 4096);
    memset(block + L2_HI_OFF, 0, 4096);

    for (i = 0; i < 3; i++) {
        l1[i] = (P + (uint64_t)l2_off[i]) | 3ULL;
        uint64_t *l2 = (uint64_t *)(block + l2_off[i]);
        for (j = 0; j < 512; j++) {
            uint64_t pa = ((uint64_t)i << 30) | ((uint64_t)j << 21);
            l2[j] = pa | 0x705ULL;
        }
    }

    hi[0x100] = (P & ~0x1fffffULL) | 0x705ULL;
    hi[0x1C0] = 0x600000000ULL | 0x609ULL | (3ULL << 53);
    hi[0x1EA] = 0xFD400000ULL | 0x609ULL | (3ULL << 53);
    hi[0x1FC] = 0xFF800000ULL | 0x609ULL | (3ULL << 53);

    __sync_synchronize();
}

static void format_devices(char *buf, size_t bufsz, struct usb_ctrl *c, uint64_t P)
{
    int n;
    uint32_t i;
    uint32_t ports = c->num_ports;
    n = snprintf(buf, bufsz,
                 "usbhost status=%u magic=%08x proto=%u phys=%08x ports=%u mfindex=%u\n",
                 c->status, c->magic, c->proto, (uint32_t)P, ports, c->mfindex);
    if (ports > MAX_PORTS) ports = MAX_PORTS;
    for (i = 0; i < ports && n > 0 && (size_t)n < bufsz; i++) {
        n += snprintf(buf + n, bufsz - (size_t)n, "port%u portsc=%08x\n",
                      i + 1u, c->portsc[i]);
    }
}

int main(int argc, char **argv)
{
    const char *blob_path = "/dev/shmem/app/usbhelper.bin";
    int cpu = 1;
    int fd;
    int mfd = -1;
    int dbg_i;
    void *map;
    off_t phys_off = 0;
    size_t contig = 0;
    uint64_t phys;
    uint64_t P;
    uint8_t *block;
    struct usb_ctrl *c;
    struct usb_boot_info_local bi;
    size_t blob_len = 0;
    void *mbox;
    volatile uint32_t *mb;
    uint32_t last_log_len = 0xffffffffu;
    int i;
    char text[512];

    setvbuf(stdout, NULL, _IONBF, 0);
    setvbuf(stderr, NULL, _IONBF, 0);
#ifdef CLEANROOM_DEBUG_DELAY
    for (dbg_i = 0; dbg_i < CLEANROOM_DEBUG_DELAY; dbg_i++) sleep(1);
#endif
    if (argc >= 2 && argv[1] && argv[1][0]) blob_path = argv[1];
    if (argc >= 3 && argv[2] && argv[2][0]) cpu = atoi(argv[2]);
    if (cpu < 1 || cpu > 3) {
        fprintf(stderr, "usbhost: cpu must be 1..3\n");
        return 1;
    }
    (void)argc;
    (void)argv;

    if (ThreadCtl(_NTO_TCTL_IO, 0) != 0) {
        fprintf(stderr, "usbhost: ThreadCtl IO failed: %s\n", strerror(errno));
    }

    fd = posix_typed_mem_open(TYPED_MEM_PATH, O_RDWR, POSIX_TYPED_MEM_ALLOCATE_CONTIG);
    if (fd < 0) {
        fd = posix_typed_mem_open(TYPED_MEM_PATH, O_RDONLY, POSIX_TYPED_MEM_ALLOCATE_CONTIG);
    }
    if (fd < 0) {
        fprintf(stderr, "usbhost: posix_typed_mem_open %s failed: %s\n",
                TYPED_MEM_PATH, strerror(errno));
        return 1;
    }

    map = mmap(NULL, TYPED_MEM_SIZE, PROT_READ | PROT_WRITE | PROT_NOCACHE,
               MAP_SHARED, fd, 0);
    if (map == MAP_FAILED) {
        fprintf(stderr, "usbhost: mmap typed memory failed: %s\n", strerror(errno));
        close(fd);
        return 1;
    }

    if (posix_mem_offset(map, TYPED_MEM_SIZE, &phys_off, &contig, &mfd) != 0) {
        fprintf(stderr, "usbhost: posix_mem_offset failed: %s\n", strerror(errno));
        return 1;
    }
    phys = (uint64_t)phys_off;
    P = (phys + 0x1fffffULL) & ~0x1fffffULL;
    if (P + BLOCK_SIZE > phys + TYPED_MEM_SIZE) {
        fprintf(stderr, "usbhost: cannot align 2MB block in 4MB typed memory\n");
        return 1;
    }
    block = (uint8_t *)map + (size_t)(P - phys);
    memset(block, 0, BLOCK_SIZE);

    if (read_blob(blob_path, block, BLOB_MAX_SIZE, &blob_len) != 0) {
        return 1;
    }
    printf("usbhost: blob=%s size=%u phys=%08x\n", blob_path,
           (unsigned)blob_len, (unsigned)P);

    build_tables(block, P);

    c = (struct usb_ctrl *)(block + CTRL_OFF);
    c->magic = USB_HELPER_MAGIC;
    c->status = HELPER_STATUS_WAIT;
    c->stage = 0;
    c->proto = USB_PROTO_VERSION;
    c->log_len = 0;
    c->block_phys = (uint32_t)P;
    c->req_state = REQ_STATE_IDLE;
    __sync_synchronize();

    unlink("/dev/shmem/usb_helper_info");
    unlink("/dev/shmem/usb_helper_ready");

    bi.magic = USB_BOOT_MAGIC;
    bi.phys = (uint32_t)P;
    bi.size = BLOCK_SIZE;
    bi.proto = USB_PROTO_VERSION;
    {
        int ifd = open("/dev/shmem/usb_helper_info", O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (ifd < 0) {
            fprintf(stderr, "usbhost: cannot create info file: %s\n", strerror(errno));
            return 1;
        }
        if (write(ifd, &bi, sizeof(bi)) != (ssize_t)sizeof(bi)) {
            fprintf(stderr, "usbhost: info file write failed\n");
            close(ifd);
            return 1;
        }
        close(ifd);
    }

    mbox = mmap_device_memory(NULL, 0x1000, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                              0, MAILBOX_PHYS);
    if (mbox == MAP_FAILED) {
        fprintf(stderr, "usbhost: mailbox mmap failed: %s\n", strerror(errno));
        return 1;
    }
    mb = (volatile uint32_t *)mbox;
    mb[MAILBOX_CPU_OFF(cpu) / 4] = (uint32_t)P;
    __sync_synchronize();
    arm_barrier();
    printf("usbhost: started core%d at %08x (mailbox offset %x)\n",
           cpu, (unsigned)P, MAILBOX_CPU_OFF(cpu));

    {
        volatile uint32_t *st = &c->status;
        int ok = 0;
        uint32_t seen_log = 0xffffffffu;
        for (i = 0; i < 1200; i++) {
            uint32_t v = *st;
            uint32_t ll = c->log_len;
            if (ll > (uint32_t)sizeof(c->log)) ll = sizeof(c->log);
            if (ll != seen_log) {
                seen_log = ll;
                write_all_file("/dev/shmem/helper_live.log", c->log, ll);
            }
            if (v == HELPER_STATUS_READY) { ok = 1; break; }
            if (v == HELPER_STATUS_ERR) { ok = 0; break; }
            usleep(25000);
        }
        if (!ok) {
            fprintf(stderr, "usbhost: helper did not become READY (status=%u stage=%u)\n",
                    (unsigned)*st, (unsigned)c->stage);
            snprintf(text, sizeof(text),
                     "err magic=%08x proto=%u phys=%08x status=%u\n",
                     c->magic, c->proto, (unsigned)P, (unsigned)*st);
            write_text_file("/dev/shmem/usb_helper_ready", text);
        } else {
            uint32_t ll = c->log_len;
            if (ll > (uint32_t)sizeof(c->log)) ll = sizeof(c->log);
            write_all_file("/dev/shmem/helper.log", c->log, ll);
            fwrite(c->log, 1, ll, stdout);
            fflush(stdout);
            snprintf(text, sizeof(text),
                     "ready magic=%08x proto=%u phys=%08x ports=%u\n",
                     c->magic, c->proto, (unsigned)P, c->num_ports);
            write_text_file("/dev/shmem/usb_helper_ready", text);
            printf("usbhost: %s", text);
            last_log_len = c->log_len;
        }
    }

    format_devices(text, sizeof(text), c, P);
    write_text_file("/dev/shmem/usb_devices.txt", text);

    for (;;) {
        uint32_t ll;
        sleep(1);
        ll = c->log_len;
        if (ll > (uint32_t)sizeof(c->log)) ll = sizeof(c->log);
        if (ll != last_log_len) {
            last_log_len = ll;
            write_all_file("/dev/shmem/helper_live.log", c->log, ll);
        }
        format_devices(text, sizeof(text), c, P);
        write_text_file("/dev/shmem/usb_devices.txt", text);
    }
    return 0;
}

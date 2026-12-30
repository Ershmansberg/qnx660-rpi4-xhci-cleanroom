#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdarg.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <pthread.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/io-usb.h>

#include "rpi4_usb_shared.h"

#define DEV_DEVADDR   0
#define DEV_SPEED     12
#define DEV_PARENT    28
#define DEV_PORT      32
#define DEV_CLASS     48
#define DEV_DESC      44
#define DEV_ED0       64
#define DEV_ED0_MPS   68
#define DEV_ED0_HCD   84
#define DEV_HC        136
#define DEV_DEPTH     148
#define DEV_NPORTS    149

#define ED_EPADDR     2
#define ED_ATTR       3
#define ED_MPS        4
#define ED_INTERVAL   6
#define ED_HCD        20

#define URB_FLAGS     0
#define URB_STATUS    8
#define URB_TIMEOUT   28
#define URB_BUFPHYS   44
#define URB_LENGTH    48
#define URB_ACTUAL    52
#define URB_DIR       56
#define URB_BREQ      60
#define URB_TYPEBITS  64
#define URB_BMTYPE_LO 68
#define URB_WVAL_HI   72
#define URB_WVAL_LO   76
#define URB_WINDEX    80
#define URB_CALLBACK  88

#define HC_CAPS 0x04002877u

static volatile struct usb_ctrl *g_ctl;
static volatile uint8_t *g_blk;
static volatile uint32_t *g_gic;
static st_USB_Hc *g_hc;

static pthread_mutex_t g_req_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t g_pending_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_comp_thread;
static int g_running;
static int g_thread_started;
static int g_inited;
static uint32_t g_next_req_id = 1;

static char g_log_copy[32768];
static int g_dbg_count;

static void hcd_dbg(const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    int n;
    int fd;
    if (g_dbg_count >= 4000) return;
    g_dbg_count++;
    va_start(ap, fmt);
    n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (n > (int)sizeof(buf)) n = (int)sizeof(buf);
    fd = open("/dev/shmem/hcd.dbg", O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (fd >= 0) {
        (void)write(fd, buf, (size_t)n);
        close(fd);
    }
}

static inline uint32_t rd32(const void *p, unsigned off)
{
    return *(const volatile uint32_t *)((const uint8_t *)p + off);
}

static inline uint16_t rd16(const void *p, unsigned off)
{
    return *(const volatile uint16_t *)((const uint8_t *)p + off);
}

static inline uint8_t rd8(const void *p, unsigned off)
{
    return *(const volatile uint8_t *)((const uint8_t *)p + off);
}

static inline void wr32(void *p, unsigned off, uint32_t v)
{
    *(volatile uint32_t *)((uint8_t *)p + off) = v;
}

static inline void wr16(void *p, unsigned off, uint16_t v)
{
    *(volatile uint16_t *)((uint8_t *)p + off) = v;
}

static inline void wr8(void *p, unsigned off, uint8_t v)
{
    *(volatile uint8_t *)((uint8_t *)p + off) = v;
}

typedef struct dev_rec {
    int used;
    void *ddesc;
    uint32_t slot;
    uint32_t speed;
    uint32_t ep0_mps;
    int is_hub;
    uint32_t nports;
    void *eps[32];
} dev_rec;

static dev_rec g_devs[32];

typedef struct ep_rec {
    int used;
    int valid;
    uint32_t slot;
    uint32_t dci;
    uint32_t ep_type;
    uint32_t mps;
    uint32_t last_mps;
    void *ed;
    void *dev;
    int have_setup;
    uint8_t bm;
    uint8_t breq;
    uint16_t wlen;
    uint32_t setup_w0;
    uint32_t setup_w1;
    uint32_t data_phys;
    uint32_t data_len;
    int data_in;
} ep_rec;

static ep_rec g_eps[256];

typedef struct pending_rec {
    int used;
    int canceled;
    uint32_t req_id;
    void *urb;
    void *ed;
    uint32_t slot;
    uint32_t dci;
} pending_rec;

static pending_rec g_pending[128];

static void copy_req_from_shared(struct usb_req *q)
{
    volatile uint32_t *s = (volatile uint32_t *)&g_ctl->req;
    uint32_t *d = (uint32_t *)q;
    unsigned i;
    for (i = 0; i < sizeof(*q) / 4u; i++) d[i] = s[i];
}

static void copy_req_to_shared(const struct usb_req *q)
{
    volatile uint32_t *d = (volatile uint32_t *)&g_ctl->req;
    const uint32_t *s = (const uint32_t *)q;
    unsigned i;
    for (i = 0; i < sizeof(*q) / 4u; i++) d[i] = s[i];
}

static void copy_rsp_from_shared(struct usb_rsp *r)
{
    volatile uint32_t *s = (volatile uint32_t *)&g_ctl->rsp;
    uint32_t *d = (uint32_t *)r;
    unsigned i;
    for (i = 0; i < sizeof(*r) / 4u; i++) d[i] = s[i];
}

static void copy_comp_from_shared(struct usb_completion *c, uint32_t idx)
{
    volatile uint32_t *s = (volatile uint32_t *)&g_ctl->comp[idx & (COMP_RING_SIZE - 1u)];
    uint32_t *d = (uint32_t *)c;
    unsigned i;
    for (i = 0; i < 8u; i++) d[i] = s[i];
}

static int map_shared(void)
{
    struct usb_boot_info bi;
    int fd = -1;
    int i;
    ssize_t n;
    size_t maplen;
    void *p;

    for (i = 0; i < 200; i++) {
        fd = open("/dev/shmem/usb_helper_info", O_RDONLY);
        if (fd >= 0) break;
        usleep(25000);
    }
    if (fd < 0) return 19;
    n = read(fd, &bi, sizeof(bi));
    close(fd);
    if (n != (ssize_t)sizeof(bi)) return 19;
    if (bi.magic != USB_BOOT_MAGIC || bi.proto != USB_PROTO_VERSION || bi.phys == 0) {
        return 19;
    }
    if (ThreadCtl(_NTO_TCTL_IO, 0) != 0) return 19;
    maplen = bi.size > BLOCK_SIZE ? (size_t)bi.size : (size_t)BLOCK_SIZE;
    p = mmap_device_memory(NULL, maplen, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                           0, (uint64_t)bi.phys);
    if (p == MAP_FAILED) return 12;
    g_blk = (volatile uint8_t *)p;
    g_ctl = (volatile struct usb_ctrl *)(g_blk + CTRL_OFF);
    if (g_ctl->magic != USB_HELPER_MAGIC) return 19;
    for (i = 0; i < 200; i++) {
        uint32_t st = g_ctl->status;
        if (st == HELPER_STATUS_READY) {
            hcd_dbg("map_shared ok phys=%08x ports=%u\n", bi.phys, g_ctl->num_ports);
            return 0;
        }
        if (st == HELPER_STATUS_ERR) {
            hcd_dbg("map_shared helper ERR status=%u stage=%u\n", st, g_ctl->stage);
            return 19;
        }
        usleep(25000);
    }
    hcd_dbg("map_shared helper not ready status=%u stage=%u\n", g_ctl->status, g_ctl->stage);
    return 19;
}

static int map_gic(void)
{
    void *p;
    if (ThreadCtl(_NTO_TCTL_IO, 0) != 0) return 19;
    p = mmap_device_memory(NULL, 0x1000, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                           0, 0xFF841000ULL);
    if (p == MAP_FAILED) return 12;
    g_gic = (volatile uint32_t *)p;
    return 0;
}

static void cpu_kick(void)
{
    if (!g_gic) return;
    g_gic[0xF00u / 4u] = (2u << 16) | 15u;
    __sync_synchronize();
}

static int helper_req(struct usb_req *q, uint32_t timeout_ms, struct usb_rsp *r)
{
    uint32_t st;
    uint32_t i;
    uint32_t loops;

    pthread_mutex_lock(&g_req_lock);
    for (i = 0; i < 50000u; i++) {
        st = g_ctl->req_state;
        if (st != REQ_STATE_BUSY && st != REQ_STATE_PENDING) break;
        usleep(100);
    }
    st = g_ctl->req_state;
    if (st == REQ_STATE_BUSY || st == REQ_STATE_PENDING) {
        hcd_dbg("helper_req state busy timeout op=%u\n", q->op);
        pthread_mutex_unlock(&g_req_lock);
        return -1;
    }
    if (g_ctl->req_state == REQ_STATE_DONE) {
        g_ctl->req_state = REQ_STATE_IDLE;
        __sync_synchronize();
    }
    copy_req_to_shared(q);
    __sync_synchronize();
    g_ctl->req_state = REQ_STATE_PENDING;
    __sync_synchronize();
    cpu_kick();

    loops = timeout_ms * 10u + 50u;
    for (i = 0; i < loops; i++) {
        st = g_ctl->req_state;
        if (st == REQ_STATE_DONE) break;
        usleep(100);
    }
    if (st != REQ_STATE_DONE) {
        hcd_dbg("helper_req timeout op=%u timeout=%u\n", q->op, timeout_ms);
        g_ctl->req_state = REQ_STATE_IDLE;
        __sync_synchronize();
        pthread_mutex_unlock(&g_req_lock);
        return -1;
    }
    copy_rsp_from_shared(r);
    __sync_synchronize();
    g_ctl->req_state = REQ_STATE_IDLE;
    __sync_synchronize();
    pthread_mutex_unlock(&g_req_lock);
    return (int)r->status;
}

static dev_rec *find_dev(void *ddesc)
{
    int i;
    for (i = 0; i < 32; i++) {
        if (g_devs[i].used && g_devs[i].ddesc == ddesc) return &g_devs[i];
    }
    return NULL;
}

static dev_rec *alloc_dev(void *ddesc)
{
    int i;
    for (i = 0; i < 32; i++) {
        if (!g_devs[i].used) {
            memset(&g_devs[i], 0, sizeof(g_devs[i]));
            g_devs[i].used = 1;
            g_devs[i].ddesc = ddesc;
            return &g_devs[i];
        }
    }
    return NULL;
}

static void free_dev(dev_rec *d)
{
    if (!d) return;
    memset(d, 0, sizeof(*d));
}

static ep_rec *find_ep_ptr(void *ed)
{
    uint32_t p = rd32(ed, ED_HCD);
    int i;
    if (!p) return NULL;
    for (i = 0; i < 256; i++) {
        if ((void *)(uintptr_t)p == (void *)&g_eps[i]) {
            return g_eps[i].used ? &g_eps[i] : NULL;
        }
    }
    return NULL;
}

static ep_rec *alloc_ep(void)
{
    int i;
    for (i = 0; i < 256; i++) {
        if (!g_eps[i].used) {
            memset(&g_eps[i], 0, sizeof(g_eps[i]));
            g_eps[i].used = 1;
            return &g_eps[i];
        }
    }
    return NULL;
}

static uint32_t effective_ep0_mps(uint32_t speed, uint32_t mps)
{
    if (speed >= 3u) return 512u;
    if (speed == 2u) return 64u;
    return mps ? mps : 8u;
}

static uint32_t calc_route(void *ddesc)
{
    uint32_t route = 0;
    void *v = ddesc;
    int guard;
    for (guard = 0; guard < 8; guard++) {
        void *p = (void *)(uintptr_t)rd32(v, DEV_PARENT);
        void *pp;
        uint32_t port;
        if (!p) break;
        pp = (void *)(uintptr_t)rd32(p, DEV_PARENT);
        if (!pp) break;
        port = rd32(v, DEV_PORT) & 0x0fu;
        route = ((route << 4) | port) & 0xfffffu;
        v = p;
    }
    return route;
}

static uint32_t calc_root_port(void *ddesc)
{
    void *v = ddesc;
    int guard;
    for (guard = 0; guard < 8; guard++) {
        void *p = (void *)(uintptr_t)rd32(v, DEV_PARENT);
        void *pp;
        if (!p) break;
        pp = (void *)(uintptr_t)rd32(p, DEV_PARENT);
        if (!pp) break;
        v = p;
    }
    return rd32(v, DEV_PORT) & 0xffu;
}

static void calc_tt(void *ddesc, uint32_t speed, uint32_t *tt_slot, uint32_t *tt_port)
{
    void *child = ddesc;
    void *v;
    int guard;

    *tt_slot = 0;
    *tt_port = 0;
    if (speed >= 2u) return;
    v = (void *)(uintptr_t)rd32(ddesc, DEV_PARENT);
    for (guard = 0; guard < 8 && v; guard++) {
        uint32_t vparent = rd32(v, DEV_PARENT);
        uint32_t vspd = rd32(v, DEV_SPEED) & 0xffu;
        if (vspd == 2u && vparent != 0) {
            dev_rec *hd = find_dev(v);
            if (hd) {
                *tt_slot = hd->slot;
                *tt_port = rd32(child, DEV_PORT) & 0xffu;
                return;
            }
        }
        child = v;
        v = (void *)(uintptr_t)vparent;
    }
}

static uint32_t calc_interval(uint32_t eptype, uint32_t bInterval, uint32_t speed)
{
    if (eptype == 3u && bInterval != 0) {
        if (speed > 1u) return bInterval - 1u;
        {
            uint32_t v = bInterval * 8u;
            uint32_t e = 0;
            while (v > 1u) {
                v >>= 1;
                e++;
            }
            return e;
        }
    }
    return 0;
}

static void cancel_pending_slot(uint32_t slot, uint32_t dci, int all)
{
    int i;
    pthread_mutex_lock(&g_pending_lock);
    for (i = 0; i < 128; i++) {
        if (g_pending[i].used && g_pending[i].slot == slot &&
            (all || g_pending[i].dci == dci)) {
            g_pending[i].canceled = 1;
            g_pending[i].used = 0;
        }
    }
    pthread_mutex_unlock(&g_pending_lock);
}

static int write_file_trunc(const char *path, const void *data, size_t len)
{
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    const uint8_t *p = (const uint8_t *)data;
    size_t done = 0;
    if (fd < 0) return -1;
    while (done < len) {
        ssize_t w = write(fd, p + done, len - done);
        if (w <= 0) break;
        done += (size_t)w;
    }
    close(fd);
    return 0;
}

static void mirror_helper_log(void)
{
    uint32_t ll = g_ctl->log_len;
    uint32_t i;
    if (ll == 0 || ll > (uint32_t)sizeof(g_ctl->log)) return;
    for (i = 0; i < ll; i++) g_log_copy[i] = g_ctl->log[i];
    write_file_trunc("/dev/shmem/helper_via_hcd.log", g_log_copy, ll);
}

static void *completion_thread(void *arg)
{
    int iter = 0;
    uint32_t last_log = 0xffffffffu;
    (void)arg;

    while (g_running) {
        uint32_t head = g_ctl->comp_head;
        uint32_t tail = g_ctl->comp_tail;
        while (head != tail) {
            struct usb_completion c;
            void *urb = NULL;
            void (*cb)(void *) = NULL;
            int i;
            int pi = -1;

            copy_comp_from_shared(&c, head);
            __sync_synchronize();
            g_ctl->comp_head = head + 1u;
            head++;

            pthread_mutex_lock(&g_pending_lock);
            for (i = 0; i < 128; i++) {
                if (g_pending[i].used && g_pending[i].req_id == c.req_id) {
                    pi = i;
                    break;
                }
            }
            if (pi >= 0) {
                pending_rec *pp = &g_pending[pi];
                int canceled = pp->canceled;
                hcd_dbg("comp req=%u st=%u act=%u cancel=%d slot=%u dci=%u\n",
                        c.req_id, c.status, c.actual, canceled, pp->slot, pp->dci);
                urb = pp->urb;
                pp->used = 0;
                if (!canceled && urb) {
                    uint32_t cbp;
                    wr32(urb, URB_STATUS, c.status);
                    wr32(urb, URB_ACTUAL, c.actual);
                    cbp = rd32(urb, URB_CALLBACK);
                    if (cbp) cb = (void (*)(void *))(uintptr_t)cbp;
                }
            }
            pthread_mutex_unlock(&g_pending_lock);

            if (cb && urb) cb(urb);
            tail = g_ctl->comp_tail;
        }

        iter++;
        if (iter >= 500) {
            uint32_t ll;
            iter = 0;
            ll = g_ctl->log_len;
            if (ll != last_log && ll > 0 && ll <= (uint32_t)sizeof(g_ctl->log)) {
                last_log = ll;
                mirror_helper_log();
            }
        }
        usleep(1000);
    }
    return NULL;
}

static void maybe_update_hub(ep_rec *ep)
{
    dev_rec *dev;
    uint32_t nports;
    usb_req q;
    usb_rsp r;
    int rc;

    if (!ep || !ep->dev) return;
    dev = (dev_rec *)ep->dev;
    if (!dev->is_hub || !dev->ddesc) return;
    nports = rd8(dev->ddesc, DEV_NPORTS);
    if (!nports || nports == dev->nports) return;
    memset(&q, 0, sizeof(q));
    q.op = OP_UPDATE_HUB;
    q.dev = dev->slot;
    q.nports = nports;
    q.timeout_ms = 2000;
    rc = helper_req(&q, 2000, &r);
    if (rc == 0) dev->nports = nports;
}

static uint32_t hc_endpoint_enable(st_USB_Hc *hc, void *ddesc, void *ED)
{
    uint32_t p;
    ep_rec *ep;
    dev_rec *dev;
    int just_created = 0;
    uint32_t speed;
    uint32_t epaddr;
    uint32_t epnum;
    int dir_in;
    uint32_t eptype_raw;
    uint32_t dci;
    ep_rec *ne;
    usb_req q;
    usb_rsp r;
    int rc;

    (void)hc;
    if (ED && (rd8(ED, ED_ATTR) & 3u) == 1u) {
        hcd_dbg("ep_enable iso unsupported addr=%02x\n", rd8(ED, ED_EPADDR));
        return 48;
    }
    p = rd32(ED, ED_HCD);
    hcd_dbg("ep_enable ED=%08x ddesc=%08x hcd=%08x addr=%02x attr=%02x mps=%u\n",
            (unsigned)(uintptr_t)ED, (unsigned)(uintptr_t)ddesc, p,
            rd8(ED, ED_EPADDR), rd8(ED, ED_ATTR), rd16(ED, ED_MPS));
    if (p) {
        ep = find_ep_ptr(ED);
        if (!ep) {
            hcd_dbg("ep_enable invalid hcd ptr\n");
            return 19;
        }
        if (ep->dci == 1u) {
            if (ddesc) {
                uint32_t sp = rd8(ddesc, DEV_SPEED);
                uint32_t wm = rd16(ED, ED_MPS) & 0x7ffu;
                uint32_t eff = effective_ep0_mps(sp, wm);
                if (eff != ep->mps) {
                    memset(&q, 0, sizeof(q));
                    q.op = OP_UPDATE_EP0_MPS;
                    q.dev = ep->slot;
                    q.mps = eff;
                    q.timeout_ms = 3000;
                    rc = helper_req(&q, 3000, &r);
                    if (rc < 0) return 5;
                    if (r.status == 0) {
                        ep->mps = eff;
                        ep->last_mps = eff;
                        if (ep->dev) ((dev_rec *)ep->dev)->ep0_mps = eff;
                    }
                    return r.status;
                }
            }
            return 0;
        }
        memset(&q, 0, sizeof(q));
        q.op = OP_RESET_ENDPOINT;
        q.dev = ep->slot;
        q.dci = ep->dci;
        q.timeout_ms = 3000;
        rc = helper_req(&q, 3000, &r);
        if (rc < 0) return 5;
        return r.status;
    }

    if (!ddesc) return 19;
    dev = find_dev(ddesc);
    if (!dev) {
        uint32_t root_port;
        uint32_t route;
        uint32_t tt_slot = 0;
        uint32_t tt_port = 0;
        uint32_t mps;
        dev = alloc_dev(ddesc);
        if (!dev) return 12;
        speed = rd8(ddesc, DEV_SPEED);
        root_port = calc_root_port(ddesc);
        route = calc_route(ddesc);
        calc_tt(ddesc, speed, &tt_slot, &tt_port);
        mps = rd16(ddesc, DEV_ED0_MPS) & 0x7ffu;
        if (!mps) mps = 8;
        memset(&q, 0, sizeof(q));
        q.op = OP_CREATE_DEVICE;
        q.speed = speed;
        q.route = route;
        q.root_port = root_port;
        q.tt_slot = tt_slot;
        q.tt_port = tt_port;
        q.mps = mps;
        q.timeout_ms = 5000;
        rc = helper_req(&q, 5000, &r);
        hcd_dbg("create_dev speed=%u port=%u route=%x tt=%u/%u mps=%u rc=%d slot=%u st=%u\n",
                speed, root_port, route, tt_slot, tt_port, mps, rc, r.result0, r.status);
        if (rc < 0 || r.status != 0) {
            free_dev(dev);
            return (rc < 0) ? 5 : (r.status ? r.status : 5);
        }
        dev->slot = r.result0;
        dev->speed = speed;
        dev->ep0_mps = effective_ep0_mps(speed, mps);
        dev->is_hub = (rd8(ddesc, DEV_CLASS) == 9);
        dev->nports = rd8(ddesc, DEV_NPORTS);
        just_created = 1;
    }
    speed = dev->speed;
    epaddr = rd8(ED, ED_EPADDR);
    epnum = epaddr & 0x0fu;
    dir_in = (epaddr & 0x80) != 0;
    eptype_raw = rd8(ED, ED_ATTR) & 3u;
    dci = (epnum == 0) ? 1u : (epnum * 2u + (dir_in ? 1u : 0u));
    ne = alloc_ep();
    if (!ne) return 12;
    ne->slot = dev->slot;
    ne->dci = dci;
    ne->ed = ED;
    ne->dev = dev;
    ne->ep_type = (epnum == 0) ? 0u : eptype_raw;

    if (epnum == 0) {
        uint32_t wm = rd16(ED, ED_MPS) & 0x7ffu;
        uint32_t eff = effective_ep0_mps(speed, wm);
        if (!just_created && eff != dev->ep0_mps) {
            memset(&q, 0, sizeof(q));
            q.op = OP_UPDATE_EP0_MPS;
            q.dev = dev->slot;
            q.mps = eff;
            q.timeout_ms = 3000;
            rc = helper_req(&q, 3000, &r);
            if (rc < 0 || r.status != 0) {
                ne->used = 0;
                return (rc < 0) ? 5 : (r.status ? r.status : 5);
            }
            dev->ep0_mps = eff;
        }
        ne->mps = eff;
        ne->last_mps = eff;
        ne->valid = 1;
        dev->eps[1] = ne;
        wr32(ED, ED_HCD, (uint32_t)(uintptr_t)ne);
        hcd_dbg("ep0 ok slot=%u mps=%u just=%d\n", dev->slot, eff, just_created);
        return 0;
    }

    if (eptype_raw == 1u) {
        ne->used = 0;
        return 48;
    }
    if (eptype_raw != 2u && eptype_raw != 3u) {
        ne->used = 0;
        return 22;
    }
    {
        uint32_t mps = rd16(ED, ED_MPS) & 0x7ffu;
        uint32_t bInterval = rd8(ED, ED_INTERVAL);
        uint32_t interval = calc_interval(eptype_raw, bInterval, speed);
        int is_hub = (rd8(ddesc, DEV_CLASS) == 9);
        uint32_t nports = rd8(ddesc, DEV_NPORTS);
        if (!mps) mps = 8;
        memset(&q, 0, sizeof(q));
        q.op = OP_ADD_ENDPOINT;
        q.dev = dev->slot;
        q.dci = dci;
        q.ep_type = eptype_raw;
        q.mps = mps;
        q.interval = interval;
        q.is_hub = (uint32_t)is_hub;
        q.nports = nports;
        q.timeout_ms = 3000;
        rc = helper_req(&q, 3000, &r);
        hcd_dbg("add_ep slot=%u dci=%u type=%u mps=%u int=%u hub=%d nports=%u rc=%d st=%u ring=%u\n",
                dev->slot, dci, eptype_raw, mps, interval, is_hub, nports, rc, r.status, r.result0);
        if (rc < 0 || r.status != 0) {
            ne->used = 0;
            return (rc < 0) ? 5 : (r.status ? r.status : 5);
        }
        ne->mps = mps;
        ne->last_mps = mps;
        ne->valid = 1;
        dev->eps[dci] = ne;
        wr32(ED, ED_HCD, (uint32_t)(uintptr_t)ne);
        if (is_hub) {
            dev->is_hub = 1;
            if (nports) dev->nports = nports;
        }
    }
    return 0;
}

static uint32_t hc_endpoint_disable(st_USB_Hc *hc, void *ED)
{
    uint32_t p;
    ep_rec *ep;
    dev_rec *dev;
    uint32_t slot;
    uint32_t dci;
    usb_req q;
    usb_rsp r;
    int rc;
    int i;

    (void)hc;
    p = rd32(ED, ED_HCD);
    hcd_dbg("ep_disable ED=%08x hcd=%08x\n", (unsigned)(uintptr_t)ED, p);
    if (!p) return 2;
    ep = find_ep_ptr(ED);
    if (!ep) {
        wr32(ED, ED_HCD, 0);
        return 0;
    }
    dev = (dev_rec *)ep->dev;
    slot = ep->slot;
    dci = ep->dci;

    if (dci == 1u) {
        cancel_pending_slot(slot, 0, 1);
        memset(&q, 0, sizeof(q));
        q.op = OP_DISABLE_DEVICE;
        q.dev = slot;
        q.timeout_ms = 3000;
        rc = helper_req(&q, 3000, &r);
        (void)rc;
        if (dev) {
            for (i = 1; i < 32; i++) {
                if (dev->eps[i]) {
                    ep_rec *e = (ep_rec *)dev->eps[i];
                    e->valid = 0;
                    e->used = 0;
                }
            }
            free_dev(dev);
        }
    } else {
        cancel_pending_slot(slot, dci, 0);
        memset(&q, 0, sizeof(q));
        q.op = OP_DISABLE_ENDPOINT;
        q.dev = slot;
        q.dci = dci;
        q.timeout_ms = 3000;
        rc = helper_req(&q, 3000, &r);
        (void)rc;
        if (dev && dci < 32u) dev->eps[dci] = NULL;
    }
    wr32(ED, ED_HCD, 0);
    ep->valid = 0;
    ep->used = 0;
    return 0;
}

static uint32_t hc_transfer_data(st_USB_Hc *hc, void *urb, void *ED,
                                 uint8_t *buffer, uint32_t length, uint32_t flags)
{
    ep_rec *ep;
    (void)hc;

    ep = find_ep_ptr(ED);
    if (!ep) return 19;

    if (ep->ep_type == 0u) {
        if (flags & PIPE_FLAGS_TOKEN_SETUP) {
            uint32_t bm;
            uint32_t breq;
            uint32_t wlen;
            uint32_t wval;
            bm = (uint8_t)((rd32(urb, URB_TYPEBITS) * 32u) |
                           rd32(urb, URB_DIR) | rd32(urb, URB_BMTYPE_LO));
            breq = rd32(urb, URB_BREQ) & 0xffu;
            wlen = rd32(urb, URB_LENGTH) & 0xffffu;
            wval = (rd32(urb, URB_WVAL_LO) & 0xffu) |
                   ((rd32(urb, URB_WVAL_HI) & 0xffu) << 8);
            ep->bm = (uint8_t)bm;
            ep->breq = (uint8_t)breq;
            ep->wlen = (uint16_t)wlen;
            ep->setup_w0 = bm | (breq << 8) | (wval << 16);
            ep->setup_w1 = (rd32(urb, URB_WINDEX) & 0xffffu) | (wlen << 16);
            ep->have_setup = 1;
            ep->data_phys = 0;
            ep->data_len = 0;
            ep->data_in = 0;
            return 0;
        }
        if ((flags & 3u) == 0u) {
            ep->data_phys = (uint32_t)(uintptr_t)buffer;
            ep->data_len = length;
            ep->data_in = (flags & PIPE_FLAGS_TOKEN_IN) ? 1 : 0;
            return 0;
        }
        if (flags & PIPE_FLAGS_TOKEN_STATUS) {
            usb_req q;
            usb_rsp r;
            uint32_t timeout_ms;
            int rc;

            maybe_update_hub(ep);
            if (ep->breq == 5u && (ep->bm & 0x7fu) == 0u && ep->wlen == 0u) {
                wr32(urb, URB_STATUS, 0);
                wr32(urb, URB_ACTUAL, 0);
                ep->have_setup = 0;
                hcd_dbg("ctrl set_address slot=%u ok\n", ep->slot);
                return 0;
            }
            memset(&q, 0, sizeof(q));
            q.op = OP_SUBMIT_CTRL;
            q.dev = ep->slot;
            q.dci = 1;
            q.mps = ep->mps;
            q.setup_w0 = ep->setup_w0;
            q.setup_w1 = ep->setup_w1;
            q.data_phys = ep->data_phys;
            q.data_len = ep->data_len;
            q.flags = ep->data_in ? 1u : 0u;
            q.status_in = (flags & PIPE_FLAGS_TOKEN_IN) ? 1u : 0u;
            timeout_ms = rd32(urb, URB_TIMEOUT);
            if (!timeout_ms) timeout_ms = 2000;
            if (timeout_ms > 10000u) timeout_ms = 10000u;
            q.timeout_ms = timeout_ms;
            rc = helper_req(&q, timeout_ms + 3000u, &r);
            hcd_dbg("ctrl slot=%u w0=%08x w1=%08x len=%u in=%d stin=%u rc=%d st=%u act=%u\n",
                    ep->slot, q.setup_w0, q.setup_w1, q.data_len, q.flags,
                    q.status_in, rc, r.status, r.actual);
            if (rc < 0) {
                wr32(urb, URB_STATUS, 5);
                wr32(urb, URB_ACTUAL, 0);
                ep->have_setup = 0;
                return 5;
            }
            wr32(urb, URB_STATUS, r.status);
            wr32(urb, URB_ACTUAL, r.actual);
            ep->have_setup = 0;
            return r.status;
        }
        return 0;
    }

    if (flags & PIPE_FLAGS_MULTI_XFER) return 48;
    {
        usb_req q;
        usb_rsp r;
        uint32_t req_id;
        int pi = -1;
        int i;
        int rc;

        pthread_mutex_lock(&g_pending_lock);
        req_id = g_next_req_id++;
        if (g_next_req_id == 0) g_next_req_id = 1;
        for (i = 0; i < 128; i++) {
            if (!g_pending[i].used) {
                pi = i;
                break;
            }
        }
        if (pi < 0) {
            pthread_mutex_unlock(&g_pending_lock);
            return 12;
        }
        memset(&g_pending[pi], 0, sizeof(g_pending[pi]));
        g_pending[pi].used = 1;
        g_pending[pi].canceled = 0;
        g_pending[pi].req_id = req_id;
        g_pending[pi].urb = urb;
        g_pending[pi].ed = ED;
        g_pending[pi].slot = ep->slot;
        g_pending[pi].dci = ep->dci;
        pthread_mutex_unlock(&g_pending_lock);

        memset(&q, 0, sizeof(q));
        q.op = OP_SUBMIT_XFER;
        q.dev = ep->slot;
        q.dci = ep->dci;
        q.buf_phys = (uint32_t)(uintptr_t)buffer;
        q.len = length;
        q.flags = flags;
        q.req_id = req_id;
        q.timeout_ms = 3000;
        rc = helper_req(&q, 3000, &r);
        hcd_dbg("xfer slot=%u dci=%u len=%u flags=%08x req=%u rc=%d st=%u\n",
                ep->slot, ep->dci, length, flags, req_id, rc, r.status);
        if (rc < 0 || r.status != 0) {
            pthread_mutex_lock(&g_pending_lock);
            if (g_pending[pi].used && g_pending[pi].req_id == req_id) {
                g_pending[pi].used = 0;
            }
            pthread_mutex_unlock(&g_pending_lock);
            return (rc < 0) ? 5 : (r.status ? r.status : 5);
        }
        return 0;
    }
}

static uint32_t hc_transfer_abort(st_USB_Hc *hc, void *urb, void *ED)
{
    ep_rec *ep;
    usb_req q;
    usb_rsp r;
    int rc;
    (void)hc;
    (void)urb;
    ep = find_ep_ptr(ED);
    if (!ep) return 0;
    cancel_pending_slot(ep->slot, ep->dci, 0);
    memset(&q, 0, sizeof(q));
    q.op = OP_ABORT_ENDPOINT;
    q.dev = ep->slot;
    q.dci = ep->dci;
    q.timeout_ms = 3000;
    rc = helper_req(&q, 3000, &r);
    hcd_dbg("abort slot=%u dci=%u rc=%d st=%u\n", ep->slot, ep->dci, rc, r.status);
    if (rc < 0) return 5;
    return (uint32_t)rc;
}

static uint32_t iso_unsupported(void)
{
    return 48;
}

static uint32_t iso_enable(st_USB_Hc *hc, void *ddesc, void *ED)
{
    (void)hc; (void)ddesc; (void)ED;
    return iso_unsupported();
}

static uint32_t iso_disable(st_USB_Hc *hc, void *ED)
{
    (void)hc; (void)ED;
    return iso_unsupported();
}

static uint32_t iso_transfer(st_USB_Hc *hc, void *urb, void *ED,
                             uint8_t *buffer, uint32_t length, uint32_t flags)
{
    (void)hc; (void)urb; (void)ED; (void)buffer; (void)length; (void)flags;
    return iso_unsupported();
}

static uint32_t iso_abort(st_USB_Hc *hc, void *urb, void *ED)
{
    (void)hc; (void)urb; (void)ED;
    return iso_unsupported();
}

static uint32_t hc_init(st_USB_Hc *hc, uint32_t flags, char *args)
{
    usb_req q;
    usb_rsp r;
    int rc;
    (void)flags;
    (void)args;

    if (!g_inited) {
        memset(g_devs, 0, sizeof(g_devs));
        memset(g_eps, 0, sizeof(g_eps));
        memset(g_pending, 0, sizeof(g_pending));
        g_inited = 1;
    }
    hcd_dbg("hc_init start\n");
    rc = map_shared();
    if (rc) {
        hcd_dbg("hc_init map_shared rc=%d\n", rc);
        return (uint32_t)rc;
    }
    rc = map_gic();
    if (rc) {
        hcd_dbg("hc_init map_gic rc=%d\n", rc);
        return (uint32_t)rc;
    }

    g_hc = hc;
    hc->cname = "XHCI";
    hc->num_root_hubs = g_ctl->num_ports;
    hc->root_hub_status = 0;
    hc->AvailableBandwidth = 1000;
    hc->MaxTransferSize = 0x00FE0000;
    hc->MaxUnalignedTransferSize = 0x10000;
    hc->buff_alignment_mask = 0;
    hc->capabilities = HC_CAPS;
    hc->ctrl_retry = 3;
    hc->HFrameumber = 0;
    hc->hc_data = hc;

    memset(&q, 0, sizeof(q));
    q.op = OP_SET_BUS_STATE;
    q.feature = 5;
    q.timeout_ms = 3000;
    rc = helper_req(&q, 3000, &r);
    hcd_dbg("hc_init set_bus_state rc=%d status=%u\n", rc, r.status);
    if (rc < 0 || r.status != 0) return (rc < 0) ? 19u : (r.status ? r.status : 19u);

    g_running = 1;
    if (pthread_create(&g_comp_thread, NULL, completion_thread, NULL) != 0) {
        g_running = 0;
        return 12;
    }
    g_thread_started = 1;
    hcd_dbg("hc_init ok ports=%u\n", hc->num_root_hubs);
    return 0;
}

static uint32_t hc_shutdown(st_USB_Hc *hc)
{
    usb_req q;
    usb_rsp r;
    (void)hc;
    memset(&q, 0, sizeof(q));
    q.op = OP_SHUTDOWN;
    q.timeout_ms = 2000;
    (void)helper_req(&q, 2000, &r);
    g_running = 0;
    if (g_thread_started) {
        pthread_join(g_comp_thread, NULL);
        g_thread_started = 0;
    }
    return 0;
}

static uint32_t hc_set_bus_state(st_USB_Hc *hc, uint32_t bus_state)
{
    usb_req q;
    usb_rsp r;
    int rc;
    (void)hc;
    if (bus_state != USB_BUS_STATE_START && bus_state != USB_BUS_STATE_STOP) return 0;
    memset(&q, 0, sizeof(q));
    q.op = OP_SET_BUS_STATE;
    q.feature = bus_state;
    q.timeout_ms = 3000;
    rc = helper_req(&q, 3000, &r);
    if (rc < 0) return 5;
    return (uint32_t)rc;
}

static uint32_t hc_set_port_feature(st_USB_Hc *hc, uint32_t port, uint32_t feature)
{
    usb_req q;
    usb_rsp r;
    int rc;
    (void)hc;
    memset(&q, 0, sizeof(q));
    q.op = OP_SET_PORT_FEATURE;
    q.port = port + 1u;
    q.feature = feature;
    q.timeout_ms = 3000;
    rc = helper_req(&q, 3000, &r);
    if (rc < 0) return 5;
    return (uint32_t)rc;
}

static uint32_t hc_clear_port_feature(st_USB_Hc *hc, uint32_t port, uint32_t feature)
{
    usb_req q;
    usb_rsp r;
    int rc;
    (void)hc;
    memset(&q, 0, sizeof(q));
    q.op = OP_CLEAR_PORT_FEATURE;
    q.port = port + 1u;
    q.feature = feature;
    q.timeout_ms = 3000;
    rc = helper_req(&q, 3000, &r);
    if (rc < 0) return 5;
    return (uint32_t)rc;
}

static uint32_t hc_check_port_status(st_USB_Hc *hc, uint32_t *portno_status)
{
    uint32_t port;
    uint32_t n;
    uint32_t ps;
    uint32_t st = 0;
    (void)hc;
    if (!portno_status) return 22;
    port = *portno_status;
    n = g_ctl ? g_ctl->num_ports : 0;
    if (port >= n || port >= MAX_PORTS) {
        *portno_status = 0;
        return 22;
    }
    ps = g_ctl->portsc[port];
    if (ps & 1u) st |= 0x1u;
    if (ps & 2u) st |= 0x2u;
    if (ps & (1u << 4)) st |= 0x10u;
    if (ps & (1u << 9)) st |= 0x100u;
    if (ps & (1u << 17)) st |= 0x10000u;
    if (ps & (1u << 18)) st |= 0x20000u;
    if (ps & (1u << 22)) st |= 0x40000u;
    if (ps & (1u << 20)) st |= 0x80000u;
    if (ps & (1u << 21)) st |= 0x100000u;
    if ((ps & 3u) == 1u) st |= 0x10000u;
    *portno_status = st;
    return 0;
}

static uint32_t hc_check_device_connected(st_USB_Hc *hc, uint32_t port)
{
    uint32_t n;
    uint32_t ps;
    (void)hc;
    n = g_ctl ? g_ctl->num_ports : 0;
    if (port >= n || port >= MAX_PORTS) return (uint32_t)-1;
    ps = g_ctl->portsc[port];
    return (ps & 1u) ? 0u : (uint32_t)-1;
}

static uint32_t hc_get_root_device_speed(st_USB_Hc *hc, uint32_t port)
{
    uint32_t n;
    uint32_t ps;
    uint32_t raw;
    (void)hc;
    n = g_ctl ? g_ctl->num_ports : 0;
    if (port >= n || port >= MAX_PORTS) return 2;
    ps = g_ctl->portsc[port];
    raw = (ps >> 10) & 0xfu;
    if (raw >= 1u && raw <= 4u) return raw - 1u;
    return 2;
}

static uint32_t hc_get_current_frame(st_USB_Hc *hc)
{
    (void)hc;
    return g_ctl ? (g_ctl->mfindex & 0x3fffu) : 0u;
}

static hc_methods_t hc_methods = {
    .nentries = 12,
    .hc_init = hc_init,
    .hc_shutdown = hc_shutdown,
    .hc_set_bus_state = hc_set_bus_state,
    .hc_dma_memory_malloc = NULL,
    .hc_dma_memory_free = NULL,
    .hc_interrupt = NULL,
    .hc_set_port_feature = hc_set_port_feature,
    .hc_clear_port_feature = hc_clear_port_feature,
    .hc_check_port_status = hc_check_port_status,
    .hc_check_device_connected = hc_check_device_connected,
    .hc_get_root_device_speed = hc_get_root_device_speed,
    .hc_get_current_frame = hc_get_current_frame
};

static hc_pipe_methods_t ctrl_pipe_methods = {
    .hc_endpoint_enable = hc_endpoint_enable,
    .hc_endpoint_disable = hc_endpoint_disable,
    .hc_transfer_data = hc_transfer_data,
    .hc_transfer_abort = hc_transfer_abort,
    .reserved = NULL
};

static hc_pipe_methods_t int_pipe_methods = {
    .hc_endpoint_enable = hc_endpoint_enable,
    .hc_endpoint_disable = hc_endpoint_disable,
    .hc_transfer_data = hc_transfer_data,
    .hc_transfer_abort = hc_transfer_abort,
    .reserved = NULL
};

static hc_pipe_methods_t bulk_pipe_methods = {
    .hc_endpoint_enable = hc_endpoint_enable,
    .hc_endpoint_disable = hc_endpoint_disable,
    .hc_transfer_data = hc_transfer_data,
    .hc_transfer_abort = hc_transfer_abort,
    .reserved = NULL
};

static hc_pipe_methods_t isoch_pipe_methods = {
    .hc_endpoint_enable = iso_enable,
    .hc_endpoint_disable = iso_disable,
    .hc_transfer_data = iso_transfer,
    .hc_transfer_abort = iso_abort,
    .reserved = NULL
};

static int dll_init(void *dll_hdl, dispatch_t *dpp, io_usb_self_t *iousb, char *options)
{
    (void)dll_hdl; (void)dpp; (void)iousb; (void)options;
    return 0;
}

static int dll_shutdown(void *dll_hdl)
{
    (void)dll_hdl;
    return 0;
}

io_usb_dll_entry_t io_usb_dll_entry = {
    .name = "devu-xhci.so",
    .device_interest = 0x000C0330u,
    .init = dll_init,
    .shutdown = dll_shutdown,
    .hc_methods = &hc_methods,
    .ctrl_pipe_methods = &ctrl_pipe_methods,
    .int_pipe_methods = &int_pipe_methods,
    .bulk_pipe_methods = &bulk_pipe_methods,
    .isoch_pipe_methods = &isoch_pipe_methods
};

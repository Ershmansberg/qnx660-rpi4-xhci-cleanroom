#include "rpi4_usb_shared.h"

#define REG32(a) (*(volatile u32 *)(u32)(a))
#define REG8(a)  (*(volatile u8 *)(u32)(a))

#define BLK(off) ((void *)(HELPER_VA_BASE + (u32)(off)))

#define XHCI_USBCMD   0x00u
#define XHCI_USBSTS   0x04u
#define XHCI_CRCR     0x18u
#define XHCI_DCBAAP   0x30u
#define XHCI_CONFIG   0x38u
#define XHCI_PORTSC   0x400u

#define GICD_CTLR     0x000u
#define GICD_ISENABLER 0x100u
#define GICD_ICPENDR  0x280u
#define GICD_IPRIORITYR 0x400u
#define GICD_ITARGETSR 0x800u
#define GICD_ICFGR    0xC00u
#define GICD_SGIR     0xF00u
#define GICC_CTLR     0x000u
#define GICC_PMR      0x004u
#define GICC_BPR      0x008u
#define GICC_IAR      0x00Cu
#define GICC_EOIR     0x010u

#define IRQ_ID_LEGACY 175u
#define IRQ_ID_SGI15  15u

static struct usb_ctrl *ctl;

static u32 caplen;
static u32 db_off;
static u32 rt_off;
static u32 op_base;
static u32 rt_base;
static u32 db_base;
static u32 cmd_phys;
static u32 evt_phys;

static volatile u32 cmd_done;
static u32 cmd_evt[4];
static u32 cmd_enq;
static u32 cmd_cycle;
static u32 evt_idx;
static u32 evt_cycle;

struct hdev_ep {
    u32 used;
    u32 ring_id;
    u32 ep_type;
    u32 mps;
};

struct hdev {
    u32 used;
    u32 slot;
    u32 speed;
    u32 route;
    u32 root_port;
    u32 tt_slot;
    u32 tt_port;
    u32 mps0;
    u32 is_hub;
    u32 nports;
    struct hdev_ep ep[32];
};

static struct hdev g_devs[MAX_SLOTS];

struct hring {
    u32 used;
    u32 base;
    u32 enq;
    u32 cycle;
    u32 slot;
    u32 dci;
    u32 trb_used;
    u16 owner[64];
};

static struct hring g_rings[MAX_RINGS];

struct hpending {
    u32 used;
    u32 sync;
    u32 dir_in;
    u32 slot;
    u32 dci;
    u32 ring_id;
    u32 req_id;
    u32 total_len;
    u32 status;
    u32 actual;
    u32 code;
    u32 trb_count;
    volatile u32 done;
};

static struct hpending g_pending[128];

static void memzero(void *p, u32 n)
{
    u8 *q = (u8 *)p;
    while (n--) *q++ = 0;
}

void *memset(void *p, int c, unsigned int n)
{
    u8 *q = (u8 *)p;
    while (n--) *q++ = (u8)c;
    return p;
}

void *memcpy(void *d, const void *s, unsigned int n)
{
    u8 *dd = (u8 *)d;
    const u8 *ss = (const u8 *)s;
    while (n--) *dd++ = *ss++;
    return d;
}

static void memcopy(void *d, const void *s, u32 n)
{
    u8 *dd = (u8 *)d;
    const u8 *ss = (const u8 *)s;
    while (n--) *dd++ = *ss++;
}

static u32 udiv(u32 n, u32 d)
{
    u32 q = 0;
    u32 r = 0;
    int i;
    if (d == 0) return 0;
    for (i = 31; i >= 0; i--) {
        r = (r << 1) | ((n >> i) & 1u);
        if (r >= d) {
            r -= d;
            q |= (1u << i);
        }
    }
    return q;
}

static inline void barrier(void)
{
    __asm__ __volatile__("dmb sy" ::: "memory");
}

static inline void dsb(void)
{
    __asm__ __volatile__("dsb sy" ::: "memory");
}

static inline void isb(void)
{
    __asm__ __volatile__("isb sy" ::: "memory");
}

static inline void wfi(void)
{
    __asm__ __volatile__("wfi" ::: "memory");
}

static u32 rd_timer(void)
{
    u32 lo;
    u32 hi;
    __asm__ __volatile__("mrrc p15, 0, %0, %1, c14" : "=r"(lo), "=r"(hi));
    return lo;
}

static void delay_ms(u32 ms)
{
    u32 start = rd_timer();
    u32 limit = ms * TICKS_PER_MS;
    while ((u32)(rd_timer() - start) < limit) {
        __asm__ __volatile__("nop");
    }
}

static void log_putc(char c)
{
    u32 n = ctl->log_len;
    if (n < (u32)sizeof(ctl->log) - 1u) {
        ctl->log[n] = c;
        ctl->log_len = n + 1u;
    }
}

static void log_s(const char *s)
{
    while (*s) log_putc(*s++);
}

static void log_num(u32 v, u32 base, int upper)
{
    char buf[16];
    u32 i = 0;
    const char *digits = upper ? "0123456789ABCDEF" : "0123456789abcdef";
    if (v == 0) {
        log_putc('0');
        return;
    }
    while (v && i < sizeof(buf)) {
        buf[i++] = digits[v & (base - 1u)];
        v = udiv(v, base);
    }
    while (i) log_putc(buf[--i]);
}

typedef __builtin_va_list hva_list;

static void logf(const char *fmt, ...)
{
    hva_list ap;
    __builtin_va_start(ap, fmt);
    while (*fmt) {
        char c = *fmt++;
        if (c != '%') {
            log_putc(c);
            continue;
        }
        c = *fmt++;
        if (c == 's') {
            const char *s = __builtin_va_arg(ap, const char *);
            log_s(s ? s : "(null)");
        } else if (c == 'x') {
            log_num(__builtin_va_arg(ap, u32), 16, 0);
        } else if (c == 'X') {
            log_num(__builtin_va_arg(ap, u32), 16, 1);
        } else if (c == 'u') {
            log_num(__builtin_va_arg(ap, u32), 10, 0);
        } else if (c == 'd') {
            s32 v = __builtin_va_arg(ap, s32);
            if (v < 0) {
                log_putc('-');
                log_num((u32)(-v), 10, 0);
            } else {
                log_num((u32)v, 10, 0);
            }
        } else if (c == '%') {
            log_putc('%');
        } else {
            log_putc('%');
            log_putc(c);
        }
    }
    __builtin_va_end(ap);
}

static void *pa2va(u32 pa)
{
    return (void *)(HELPER_VA_BASE + (pa - ctl->block_phys));
}

static void trb_write(volatile u32 *t, u32 p0, u32 p1, u32 st, u32 ctrl)
{
    t[0] = p0;
    t[1] = p1;
    t[2] = st;
    t[3] = ctrl;
    barrier();
}

static u32 map_code(u32 code)
{
    if (code == 1u || code == 13u) return 0u;
    if (code == 6u) return 4u;
    if (code == 2u || code == 3u) return 12u;
    return 5u;
}

/* ---------------- GIC ---------------- */

static void gic_init(void)
{
    u32 v;
    REG32(GICD_VA + GICD_CTLR) = REG32(GICD_VA + GICD_CTLR) | 1u;
    barrier();

    v = REG32(GICD_VA + GICD_IPRIORITYR + (IRQ_ID_LEGACY & ~3u));
    v = (v & ~(0xffu << ((IRQ_ID_LEGACY & 3u) * 8u))) |
        (0x80u << ((IRQ_ID_LEGACY & 3u) * 8u));
    REG32(GICD_VA + GICD_IPRIORITYR + (IRQ_ID_LEGACY & ~3u)) = v;

    v = REG32(GICD_VA + GICD_ITARGETSR + (IRQ_ID_LEGACY & ~3u));
    v = (v & ~(0xffu << ((IRQ_ID_LEGACY & 3u) * 8u))) |
        (0x02u << ((IRQ_ID_LEGACY & 3u) * 8u));
    REG32(GICD_VA + GICD_ITARGETSR + (IRQ_ID_LEGACY & ~3u)) = v;

    v = REG32(GICD_VA + GICD_ICFGR + ((IRQ_ID_LEGACY / 16u) * 4u));
    v &= ~(3u << (((IRQ_ID_LEGACY & 15u) * 2u)));
    REG32(GICD_VA + GICD_ICFGR + ((IRQ_ID_LEGACY / 16u) * 4u)) = v;

    REG32(GICD_VA + 0x180u + ((IRQ_ID_LEGACY / 32u) * 4u)) =
        1u << (IRQ_ID_LEGACY & 31u);
    barrier();
    REG32(GICD_VA + GICD_ICPENDR + ((IRQ_ID_LEGACY / 32u) * 4u)) =
        1u << (IRQ_ID_LEGACY & 31u);
    dsb();
    REG32(GICD_VA + GICD_ISENABLER + ((IRQ_ID_LEGACY / 32u) * 4u)) =
        1u << (IRQ_ID_LEGACY & 31u);
    REG32(GICD_VA + GICD_ISENABLER) = 1u << IRQ_ID_SGI15;
    dsb();

    REG32(GICC_VA + GICC_PMR) = 0xF0u;
    REG32(GICC_VA + GICC_BPR) = 0u;
    REG32(GICC_VA + GICC_CTLR) = 1u;
    dsb();
    logf("gic ready id175 target cpu1 sgi15\n");
}

/* ---------------- forward decls ---------------- */

static void update_ports(void);
static u32 pump_events(void);
static u32 cmd_exec(u32 type, u32 p0, u32 p1, u32 slot, u32 dci,
                    u32 timeout_ms, u32 *evt_out);
static void push_completion(u32 req_id, u32 status, u32 actual, u32 code,
                            u32 slot, u32 dci);
static int pending_alloc(void);
static void discard_pending_ring(u32 rid);
static void ring_reset(u32 rid);
static int alloc_ring(void);

static void port_write(u32 idx, u32 val)
{
    REG32(op_base + XHCI_PORTSC + idx * 0x10u) = val;
    dsb();
}

static u32 port_read(u32 idx)
{
    return REG32(op_base + XHCI_PORTSC + idx * 0x10u);
}

static void update_ports(void)
{
    u32 i;
    u32 n = ctl->num_ports;
    if (n > MAX_PORTS) n = MAX_PORTS;
    for (i = 0; i < n; i++) {
        ctl->portsc[i] = port_read(i);
    }
    ctl->mfindex = REG32(XHCI_BASE_VA + rt_off) & 0x3fffu;
}

static u32 port_neutral(u32 ps)
{
    u32 keep = 0x00000001u | 0x00000008u | (0xfu << 10) | (1u << 30) |
               (0xfu << 5) | (1u << 9) | (3u << 14) | (7u << 25);
    return ps & keep;
}

static u32 port_reset(u32 port)
{
    u32 idx;
    u32 ps;
    u32 start;
    u32 limit;
    if (port == 0 || port > ctl->num_ports || port > MAX_PORTS) return 22u;
    idx = port - 1u;
    ps = port_read(idx);
    port_write(idx, port_neutral(ps) | (ps & 0x00fe0000u));
    delay_ms(2);
    ps = port_read(idx);
    port_write(idx, port_neutral(ps) | (1u << 4));
    start = rd_timer();
    limit = 500u * TICKS_PER_MS;
    while ((port_read(idx) & (1u << 4)) != 0) {
        pump_events();
        if ((u32)(rd_timer() - start) >= limit) break;
    }
    delay_ms(10);
    ps = port_read(idx);
    port_write(idx, port_neutral(ps) | 0x00fe0000u);
    delay_ms(2);
    update_ports();
    ps = port_read(idx);
    logf("port_reset port=%x ps=%x\n", port, ps);
    if ((ps & 3u) == 3u) return 0u;
    return 19u;
}

/* ---------------- completions / pending ---------------- */

static void push_completion(u32 req_id, u32 status, u32 actual, u32 code,
                            u32 slot, u32 dci)
{
    struct usb_completion *c;
    if ((ctl->comp_tail - ctl->comp_head) >= COMP_RING_SIZE) {
        ctl->comp_dropped++;
        return;
    }
    c = &ctl->comp[ctl->comp_tail & (COMP_RING_SIZE - 1u)];
    c->req_id = req_id;
    c->status = status;
    c->actual = actual;
    c->code = code;
    c->slot = slot;
    c->dci = dci;
    c->pad[0] = 0;
    c->pad[1] = 0;
    barrier();
    ctl->comp_tail = ctl->comp_tail + 1u;
    barrier();
}

static int pending_alloc(void)
{
    int i;
    for (i = 0; i < 128; i++) {
        if (!g_pending[i].used) {
            memzero(&g_pending[i], sizeof(g_pending[i]));
            g_pending[i].used = 1;
            return i;
        }
    }
    return -1;
}

static void discard_pending_ring(u32 rid)
{
    int i;
    struct hring *r = &g_rings[rid];
    for (i = 0; i < 128; i++) {
        struct hpending *p = &g_pending[i];
        if (p->used && p->ring_id == rid) {
            u16 tok = (u16)(i + 1);
            u32 k;
            for (k = 0; k < RING_TRBS; k++) {
                if (r->owner[k] == tok) r->owner[k] = 0;
            }
            if (p->sync) {
                p->status = 5;
                p->actual = 0;
                p->code = 0;
                p->done = 1;
            } else {
                u32 req_id = p->req_id;
                u32 slot = p->slot;
                u32 dci = p->dci;
                p->used = 0;
                push_completion(req_id, 5, 0, 0, slot, dci);
            }
        }
    }
}

/* ---------------- rings ---------------- */

static int alloc_ring(void)
{
    u32 i;
    for (i = 0; i < MAX_RINGS; i++) {
        if (!g_rings[i].used) {
            g_rings[i].used = 1;
            return (int)i;
        }
    }
    return -1;
}

static void free_ring(u32 rid)
{
    if (rid >= MAX_RINGS) return;
    memzero(&g_rings[rid], sizeof(g_rings[rid]));
}

static void ring_reset(u32 rid)
{
    struct hring *r = &g_rings[rid];
    volatile u32 *t = (volatile u32 *)pa2va(r->base);
    memzero((void *)t, RING_STRIDE);
    memzero(r->owner, sizeof(r->owner));
    r->enq = 0;
    r->cycle = 1;
    r->trb_used = 0;
    trb_write(t + 63 * 4, r->base, 0, 0, (6u << 10) | 2u | 1u);
    barrier();
}

static void ring_push_trb(u32 rid, u32 p0, u32 p1, u32 st, u32 ctrl, u16 owner)
{
    struct hring *r = &g_rings[rid];
    u32 idx = r->enq;
    volatile u32 *t = (volatile u32 *)pa2va(r->base + idx * 16u);
    r->owner[idx] = owner;
    trb_write(t, p0, p1, st, ctrl | (r->cycle & 1u));
    idx++;
    if (idx >= RING_USABLE) {
        volatile u32 *l = (volatile u32 *)pa2va(r->base + (RING_TRBS - 1u) * 16u);
        trb_write(l, r->base, 0, 0, (6u << 10) | 2u | (r->cycle & 1u));
        r->cycle ^= 1u;
        idx = 0;
    }
    r->enq = idx;
    r->trb_used++;
}

/* ---------------- events ---------------- */

static void handle_transfer_event(u32 *ev)
{
    u32 slot = (ev[3] >> 24) & 0xffu;
    u32 dci = (ev[3] >> 16) & 0x1fu;
    u32 code = (ev[2] >> 24) & 0xffu;
    u32 residual = ev[2] & 0xffffffu;
    u32 trb_lo = ev[0];
    struct hdev *d;
    struct hring *r;
    struct hpending *p;
    u32 rid;
    u32 off;
    u32 idx;
    u16 owner;
    u32 h;
    u32 st;
    u32 actual;
    u32 i;

    if (slot < 1u || slot >= MAX_SLOTS) return;
    if (dci < 1u || dci > 31u) return;
    d = &g_devs[slot];
    if (!d->used || !d->ep[dci].used) return;
    rid = d->ep[dci].ring_id;
    if (rid >= MAX_RINGS) return;
    r = &g_rings[rid];
    if (!r->used) return;
    if (trb_lo < r->base) return;
    off = trb_lo - r->base;
    if (off >= RING_TRBS * 16u) return;
    idx = off >> 4;
    owner = r->owner[idx];
    if (owner == 0) return;
    h = (u32)owner - 1u;
    if (h >= 128u) return;
    p = &g_pending[h];
    if (!p->used) return;

    for (i = 0; i < RING_TRBS; i++) {
        if (r->owner[i] == owner) r->owner[i] = 0;
    }
    if (r->trb_used >= p->trb_count) r->trb_used -= p->trb_count;
    else r->trb_used = 0;

    st = map_code(code);
    if (residual <= p->total_len) actual = p->total_len - residual;
    else actual = 0;
    p->status = st;
    p->actual = actual;
    p->code = code;
    if (p->sync) {
        p->done = 1;
    } else {
        u32 req_id = p->req_id;
        u32 pslot = p->slot;
        u32 pdci = p->dci;
        p->used = 0;
        push_completion(req_id, st, actual, code, pslot, pdci);
    }
}

static u32 pump_events(void)
{
    u32 work = 0;
    u32 n;
    for (n = 0; n < 256u; n++) {
        volatile u32 *e = (volatile u32 *)pa2va(evt_phys + evt_idx * 16u);
        u32 e3 = e[3];
        u32 ev[4];
        u32 type;
        u32 erdp;
        if ((e3 & 1u) != (evt_cycle & 1u)) break;
        ev[0] = e[0];
        ev[1] = e[1];
        ev[2] = e[2];
        ev[3] = e[3];
        evt_idx++;
        if (evt_idx >= 256u) {
            evt_idx = 0;
            evt_cycle ^= 1u;
        }
        erdp = evt_phys + evt_idx * 16u + 8u;
        REG32(rt_base + 0x38) = erdp;
        REG32(rt_base + 0x3c) = 0;
        dsb();
        type = (ev[3] >> 10) & 0x3fu;
        if (type == 33u) {
            cmd_evt[0] = ev[0];
            cmd_evt[1] = ev[1];
            cmd_evt[2] = ev[2];
            cmd_evt[3] = ev[3];
            cmd_done = 1;
            barrier();
            work++;
        } else if (type == 32u) {
            handle_transfer_event(ev);
            work++;
        } else if (type == 34u) {
            update_ports();
            work++;
        } else {
            work++;
        }
    }
    return work;
}

/* ---------------- command ring ---------------- */

static u32 cmd_exec(u32 type, u32 p0, u32 p1, u32 slot, u32 dci,
                    u32 timeout_ms, u32 *evt_out)
{
    volatile u32 *cr = (volatile u32 *)BLK(CMD_RING_OFF);
    u32 idx = cmd_enq;
    u32 ctrl = (type << 10) | (cmd_cycle & 1u);
    u32 c3 = ((slot & 0xffu) << 24) | ((dci & 0x1fu) << 16) | ctrl;
    u32 start;
    u32 limit;
    u32 code;

    trb_write(cr + idx * 4u, p0, p1, 0, c3);
    idx++;
    if (idx >= 255u) {
        volatile u32 *l = cr + 255u * 4u;
        trb_write(l, cmd_phys, 0, 0, (6u << 10) | 2u | (cmd_cycle & 1u));
        cmd_cycle ^= 1u;
        idx = 0;
    }
    cmd_enq = idx;
    cmd_done = 0;
    barrier();
    REG32(db_base) = 0;
    dsb();

    if (timeout_ms == 0) timeout_ms = 1000u;
    start = rd_timer();
    limit = timeout_ms * TICKS_PER_MS;
    while (!cmd_done) {
        pump_events();
        if ((u32)(rd_timer() - start) >= limit) {
            logf("cmd timeout type=%x slot=%x dci=%x\n", type, slot, dci);
            return 0xffffffffu;
        }
    }
    if (evt_out) {
        evt_out[0] = cmd_evt[0];
        evt_out[1] = cmd_evt[1];
        evt_out[2] = cmd_evt[2];
        evt_out[3] = cmd_evt[3];
    }
    code = (cmd_evt[2] >> 24) & 0xffu;
    if (code != 1u) {
        logf("cmd type=%x slot=%x dci=%x code=%x\n", type, slot, dci, code);
    }
    return code;
}

/* ---------------- requests ---------------- */

static u32 do_create_device(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 ev[4];
    u32 code;
    u32 slot;
    int rid;
    struct hring *rr;
    struct hdev *d;
    volatile u32 *dcbaa;
    u32 out_phys;
    u8 *in;
    volatile u32 *ic;
    volatile u32 *slotc;
    volatile u32 *ep0;
    u32 maxpkt;
    u32 hw_speed;
    u32 mps0;
    u32 tt;

    if (q->speed > 3u) {
        rsp->status = 22;
        return 22;
    }
    code = cmd_exec(9, 0, 0, 0, 0, 1000, ev);
    if (code != 1u) {
        rsp->status = 5;
        return 5;
    }
    slot = (ev[3] >> 24) & 0xffu;
    if (slot < 1u || slot > 32u) {
        rsp->status = 5;
        return 5;
    }
    rid = alloc_ring();
    if (rid < 0) {
        cmd_exec(10, 0, 0, slot, 0, 1000, 0);
        rsp->status = 5;
        return 5;
    }
    rr = &g_rings[(u32)rid];
    rr->base = ctl->block_phys + RINGS_OFF + (u32)rid * RING_STRIDE;
    ring_reset((u32)rid);
    rr->slot = slot;
    rr->dci = 1;

    d = &g_devs[slot];
    memzero(d, sizeof(*d));
    d->used = 1;
    d->slot = slot;
    d->speed = q->speed;
    d->route = q->route;
    d->root_port = q->root_port;
    d->tt_slot = q->tt_slot;
    d->tt_port = q->tt_port;
    mps0 = q->mps ? q->mps : 8u;
    d->mps0 = mps0;
    d->ep[1].used = 1;
    d->ep[1].ring_id = (u32)rid;
    d->ep[1].ep_type = 4;
    d->ep[1].mps = mps0;

    dcbaa = (volatile u32 *)BLK(DCBAA_OFF);
    out_phys = ctl->block_phys + OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE;
    dcbaa[slot * 2u] = out_phys;
    dcbaa[slot * 2u + 1u] = 0;
    memzero(BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE), OUT_STRIDE);
    dsb();

    in = (u8 *)BLK(INPUT_CTX_OFF);
    memzero(in, 0x440);
    ic = (volatile u32 *)in;
    ic[0] = 0;
    ic[1] = 0x3u;
    slotc = (volatile u32 *)(in + 32);
    hw_speed = (q->speed + 1u) & 0xfu;
    slotc[0] = (q->route & 0xfffffu) | (hw_speed << 20) | (1u << 27);
    slotc[1] = (q->root_port & 0xffu) << 16;
    tt = 0;
    if (q->tt_slot || q->tt_port) {
        tt = (q->tt_slot & 0xffu) | ((q->tt_port & 0xffu) << 8);
    }
    slotc[2] = tt;
    maxpkt = (q->speed >= 3u) ? 512u : ((q->speed == 2u) ? 64u : (q->mps ? q->mps : 8u));
    ep0 = (volatile u32 *)(in + 32 + 32);
    ep0[0] = 0;
    ep0[1] = (4u << 3) | (3u << 1) | ((maxpkt & 0x7ffu) << 16);
    ep0[2] = rr->base | 1u;
    ep0[4] = maxpkt & 0x7ffu;
    barrier();

    code = cmd_exec(11, ctl->block_phys + INPUT_CTX_OFF, 0, slot, 0, 1500, ev);
    if (code != 1u) {
        cmd_exec(10, 0, 0, slot, 0, 1000, 0);
        dcbaa[slot * 2u] = 0;
        dcbaa[slot * 2u + 1u] = 0;
        memzero(BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE), OUT_STRIDE);
        memzero(d, sizeof(*d));
        free_ring((u32)rid);
        rsp->status = 5;
        return 5;
    }
    rsp->status = 0;
    rsp->result0 = slot;
    rsp->result1 = 0;
    logf("create slot=%x speed=%x port=%x route=%x tt=%x/%x mps=%x\n",
         slot, q->speed, q->root_port, q->route, q->tt_slot, q->tt_port, mps0);
    return 0;
}

static u32 do_update_ep0_mps(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    u32 mps = q->mps & 0x7ffu;
    u8 *in;
    volatile u32 *ic;
    u8 *out;
    volatile u32 *ep0;
    u32 code;

    if (slot < 1u || slot >= MAX_SLOTS || !g_devs[slot].used) {
        rsp->status = 19;
        return 19;
    }
    if (mps == 0) mps = 8;
    in = (u8 *)BLK(INPUT_CTX_OFF);
    memzero(in, 0x440);
    ic = (volatile u32 *)in;
    ic[0] = 0;
    ic[1] = 0x2u;
    out = (u8 *)BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE);
    memcopy(in + 32, out, 32);
    memcopy(in + 64, out + 32, 32);
    ep0 = (volatile u32 *)(in + 64);
    ep0[0] &= ~7u;
    ep0[1] = (ep0[1] & ~(0x7ffu << 16)) | ((mps & 0x7ffu) << 16);
    barrier();
    code = cmd_exec(13, ctl->block_phys + INPUT_CTX_OFF, 0, slot, 0, 1000, 0);
    if (code != 1u) {
        rsp->status = 5;
        return 5;
    }
    g_devs[slot].mps0 = mps;
    g_devs[slot].ep[1].mps = mps;
    rsp->status = 0;
    logf("update_ep0 slot=%x mps=%x\n", slot, mps);
    return 0;
}

static u32 do_add_endpoint(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    u32 dci = q->dci;
    struct hdev *d;
    int rid;
    u8 *in;
    volatile u32 *ic;
    volatile u32 *slotc;
    u8 *out;
    volatile u32 *epc;
    u32 oldent;
    u32 hwtype;
    u32 code;

    if (slot < 1u || slot >= MAX_SLOTS || !g_devs[slot].used) {
        rsp->status = 19;
        return 19;
    }
    d = &g_devs[slot];
    if (dci < 2u || dci > 31u) {
        rsp->status = 22;
        return 22;
    }
    if (q->ep_type < 2u || q->ep_type > 3u) {
        rsp->status = 48;
        return 48;
    }
    if (d->ep[dci].used) {
        rsp->status = 0;
        rsp->result0 = d->ep[dci].ring_id;
        return 0;
    }
    rid = alloc_ring();
    if (rid < 0) {
        rsp->status = 12;
        return 12;
    }
    g_rings[(u32)rid].base = ctl->block_phys + RINGS_OFF + (u32)rid * RING_STRIDE;
    ring_reset((u32)rid);
    g_rings[(u32)rid].slot = slot;
    g_rings[(u32)rid].dci = dci;

    in = (u8 *)BLK(INPUT_CTX_OFF);
    memzero(in, 0x440);
    ic = (volatile u32 *)in;
    ic[0] = 0;
    ic[1] = 1u | (1u << dci);
    out = (u8 *)BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE);
    memcopy(in + 32, out, 32);
    slotc = (volatile u32 *)(in + 32);
    oldent = (slotc[0] >> 27) & 0x1fu;
    if (dci > oldent) oldent = dci;
    slotc[0] = (slotc[0] & ~(0x1fu << 27)) | ((oldent & 0x1fu) << 27);
    if (q->is_hub) {
        slotc[0] |= 1u << 26;
        slotc[1] = (slotc[1] & 0x00ffffffu) | ((q->nports & 0xffu) << 24);
        slotc[2] |= 3u << 16;
        d->is_hub = 1;
        if (q->nports) d->nports = q->nports;
    }
    hwtype = (q->ep_type & 7u) | ((dci & 1u) ? 4u : 0u);
    epc = (volatile u32 *)(in + 32 + 32u * dci);
    epc[0] = (q->interval & 0xffu) << 16;
    epc[1] = ((q->mps & 0x7ffu) << 16) | ((hwtype & 7u) << 3) | (3u << 1);
    epc[2] = g_rings[(u32)rid].base | 1u;
    epc[4] = q->mps & 0x7ffu;
    barrier();

    code = cmd_exec(12, ctl->block_phys + INPUT_CTX_OFF, 0, slot, 0, 1000, 0);
    if (code != 1u) {
        free_ring((u32)rid);
        rsp->status = 5;
        return 5;
    }
    d->ep[dci].used = 1;
    d->ep[dci].ring_id = (u32)rid;
    d->ep[dci].ep_type = q->ep_type;
    d->ep[dci].mps = q->mps ? q->mps : 8u;
    rsp->status = 0;
    rsp->result0 = (u32)rid;
    logf("add_ep slot=%x dci=%x type=%x mps=%x int=%x ring=%x\n",
         slot, dci, q->ep_type, q->mps, q->interval, rid);
    return 0;
}

static u32 do_update_hub(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    struct hdev *d;
    u8 *in;
    volatile u32 *ic;
    volatile u32 *slotc;
    u8 *out;
    u32 code;

    if (slot < 1u || slot >= MAX_SLOTS || !g_devs[slot].used) {
        rsp->status = 19;
        return 19;
    }
    d = &g_devs[slot];
    in = (u8 *)BLK(INPUT_CTX_OFF);
    memzero(in, 0x440);
    ic = (volatile u32 *)in;
    ic[0] = 0;
    ic[1] = 1u;
    out = (u8 *)BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE);
    memcopy(in + 32, out, 32);
    slotc = (volatile u32 *)(in + 32);
    slotc[0] |= 1u << 26;
    slotc[1] = (slotc[1] & 0x00ffffffu) | ((q->nports & 0xffu) << 24);
    slotc[2] |= 3u << 16;
    barrier();
    code = cmd_exec(12, ctl->block_phys + INPUT_CTX_OFF, 0, slot, 0, 1000, 0);
    if (code != 1u) {
        rsp->status = 5;
        return 5;
    }
    d->is_hub = 1;
    d->nports = q->nports;
    rsp->status = 0;
    logf("update_hub slot=%x nports=%x\n", slot, q->nports);
    return 0;
}

static u32 do_reset_endpoint(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    u32 dci = q->dci;
    struct hdev *d;
    u32 rid;
    u8 *out;
    u32 state;

    if (slot < 1u || slot >= MAX_SLOTS || !g_devs[slot].used ||
        dci < 2u || dci > 31u) {
        rsp->status = 19;
        return 19;
    }
    d = &g_devs[slot];
    if (!d->ep[dci].used) {
        rsp->status = 0;
        return 0;
    }
    rid = d->ep[dci].ring_id;
    out = (u8 *)BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE);
    state = (*(volatile u32 *)(out + 32u * dci)) & 7u;
    logf("reset_ep slot=%x dci=%x state=%x\n", slot, dci, state);
    if (state == 2u || state == 4u) {
        cmd_exec(14, 0, 0, slot, dci, 1000, 0);
        discard_pending_ring(rid);
        ring_reset(rid);
        g_rings[rid].slot = slot;
        g_rings[rid].dci = dci;
        cmd_exec(16, g_rings[rid].base | 1u, 0, slot, dci, 1000, 0);
    }
    rsp->status = 0;
    return 0;
}

static u32 do_abort_endpoint(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    u32 dci = q->dci;
    struct hdev *d;
    u32 rid;
    u8 *out;
    u32 state;

    if (slot < 1u || slot >= MAX_SLOTS || !g_devs[slot].used ||
        dci < 1u || dci > 31u) {
        rsp->status = 19;
        return 19;
    }
    d = &g_devs[slot];
    if (!d->ep[dci].used) {
        rsp->status = 0;
        return 0;
    }
    rid = d->ep[dci].ring_id;
    out = (u8 *)BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE);
    state = (*(volatile u32 *)(out + 32u * dci)) & 7u;
    if (state == 1u) {
        cmd_exec(15, 0, 0, slot, dci, 1000, 0);
    }
    discard_pending_ring(rid);
    ring_reset(rid);
    g_rings[rid].slot = slot;
    g_rings[rid].dci = dci;
    cmd_exec(16, g_rings[rid].base | 1u, 0, slot, dci, 1000, 0);
    rsp->status = 0;
    logf("abort_ep slot=%x dci=%x state=%x\n", slot, dci, state);
    return 0;
}

static u32 do_disable_endpoint(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    u32 dci = q->dci;
    struct hdev *d;
    u32 rid;
    u8 *out;
    u32 state;
    u8 *in;
    volatile u32 *ic;

    if (slot < 1u || slot >= MAX_SLOTS || !g_devs[slot].used ||
        dci < 2u || dci > 31u) {
        rsp->status = 19;
        return 19;
    }
    d = &g_devs[slot];
    if (!d->ep[dci].used) {
        rsp->status = 0;
        return 0;
    }
    rid = d->ep[dci].ring_id;
    out = (u8 *)BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE);
    state = (*(volatile u32 *)(out + 32u * dci)) & 7u;
    if (state == 1u) {
        cmd_exec(15, 0, 0, slot, dci, 1000, 0);
    }
    discard_pending_ring(rid);
    in = (u8 *)BLK(INPUT_CTX_OFF);
    memzero(in, 0x440);
    ic = (volatile u32 *)in;
    ic[0] = 1u << dci;
    ic[1] = 0;
    memcopy(in + 32, out, 32);
    barrier();
    cmd_exec(12, ctl->block_phys + INPUT_CTX_OFF, 0, slot, 0, 1000, 0);
    free_ring(rid);
    d->ep[dci].used = 0;
    d->ep[dci].ring_id = 0;
    rsp->status = 0;
    logf("disable_ep slot=%x dci=%x state=%x\n", slot, dci, state);
    return 0;
}

static u32 do_disable_device(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    struct hdev *d;
    u32 dci;
    volatile u32 *dcbaa;

    if (slot < 1u || slot >= MAX_SLOTS) {
        rsp->status = 22;
        return 22;
    }
    d = &g_devs[slot];
    if (d->used) {
        for (dci = 1; dci <= 31; dci++) {
            if (d->ep[dci].used) {
                u32 rid = d->ep[dci].ring_id;
                discard_pending_ring(rid);
                free_ring(rid);
                d->ep[dci].used = 0;
            }
        }
    }
    cmd_exec(10, 0, 0, slot, 0, 1000, 0);
    dcbaa = (volatile u32 *)BLK(DCBAA_OFF);
    dcbaa[slot * 2u] = 0;
    dcbaa[slot * 2u + 1u] = 0;
    memzero(BLK(OUT_CTX_OFF + (slot - 1u) * OUT_STRIDE), OUT_STRIDE);
    memzero(d, sizeof(*d));
    rsp->status = 0;
    logf("disable_dev slot=%x\n", slot);
    return 0;
}

static u32 do_submit_xfer(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    u32 dci = q->dci;
    struct hdev *d;
    u32 rid;
    u32 mps;
    u32 len = q->len;
    u32 addr = q->buf_phys;
    u32 need = 0;
    u32 rem;
    u32 cur;
    int pi;
    struct hpending *p;
    u16 tok;

    if (slot < 1u || slot >= MAX_SLOTS || !g_devs[slot].used ||
        dci < 1u || dci > 31u) {
        rsp->status = 19;
        return 19;
    }
    d = &g_devs[slot];
    if (!d->ep[dci].used) {
        rsp->status = 19;
        return 19;
    }
    rid = d->ep[dci].ring_id;
    if (rid >= MAX_RINGS || !g_rings[rid].used) {
        rsp->status = 19;
        return 19;
    }
    mps = d->ep[dci].mps ? d->ep[dci].mps : 8u;

    if (len == 0) {
        need = 1;
    } else {
        rem = len;
        cur = addr;
        while (rem) {
            u32 boundary = 0x10000u - (cur & 0xffffu);
            u32 chunk = (rem < boundary) ? rem : boundary;
            need++;
            rem -= chunk;
            cur += chunk;
        }
    }
    if (need > RING_USABLE || g_rings[rid].trb_used + need > RING_USABLE) {
        rsp->status = 12;
        return 12;
    }
    pi = pending_alloc();
    if (pi < 0) {
        rsp->status = 12;
        return 12;
    }
    p = &g_pending[pi];
    p->sync = 0;
    p->dir_in = (dci & 1u) ? 1u : 0u;
    p->slot = slot;
    p->dci = dci;
    p->ring_id = rid;
    p->req_id = q->req_id;
    p->total_len = len;
    p->trb_count = need;
    tok = (u16)(pi + 1);

    if (len == 0) {
        ring_push_trb(rid, addr, 0, 0, (1u << 10) | (1u << 5), tok);
    } else {
        rem = len;
        cur = addr;
        while (rem) {
            u32 boundary = 0x10000u - (cur & 0xffffu);
            u32 chunk = (rem < boundary) ? rem : boundary;
            u32 after = rem - chunk;
            u32 td = 0;
            u32 ctrl;
            if (after) {
                td = udiv(after + mps - 1u, mps);
                if (td > 31u) td = 31u;
            }
            ctrl = (1u << 10) | (after ? (1u << 4) : (1u << 5));
            ring_push_trb(rid, cur, 0,
                          (chunk & 0x1ffffu) | (td << 17), ctrl, tok);
            rem = after;
            cur += chunk;
        }
    }
    dsb();
    REG32(db_base + slot * 4u) = dci;
    dsb();
    rsp->status = 0;
    rsp->result0 = (u32)pi;
    return 0;
}

static u32 do_submit_ctrl(struct usb_req *q, struct usb_rsp *rsp)
{
    u32 slot = q->dev;
    u32 dci = 1;
    struct hdev *d;
    u32 rid;
    u32 mps;
    u32 data_len = q->data_len;
    u32 data_in = q->flags & 1u;
    u32 need;
    int pi;
    struct hpending *p;
    u16 tok;
    u32 trt;
    u32 rem;
    u32 cur;
    u32 timeout_ms;
    u32 start;
    u32 limit;

    if (slot < 1u || slot >= MAX_SLOTS || !g_devs[slot].used) {
        rsp->status = 19;
        return 19;
    }
    d = &g_devs[slot];
    if (!d->ep[dci].used) {
        rsp->status = 19;
        return 19;
    }
    rid = d->ep[dci].ring_id;
    if (rid >= MAX_RINGS || !g_rings[rid].used) {
        rsp->status = 19;
        return 19;
    }
    mps = q->mps ? q->mps : d->ep[dci].mps;
    if (!mps) mps = 8u;

    need = 2;
    if (data_len) {
        rem = data_len;
        cur = q->data_phys;
        while (rem) {
            u32 boundary = 0x10000u - (cur & 0xffffu);
            u32 chunk = (rem < boundary) ? rem : boundary;
            need++;
            rem -= chunk;
            cur += chunk;
        }
    }
    if (need > RING_USABLE || g_rings[rid].trb_used + need > RING_USABLE) {
        rsp->status = 12;
        return 12;
    }
    pi = pending_alloc();
    if (pi < 0) {
        rsp->status = 12;
        return 12;
    }
    p = &g_pending[pi];
    p->sync = 1;
    p->dir_in = data_in;
    p->slot = slot;
    p->dci = dci;
    p->ring_id = rid;
    p->req_id = q->req_id;
    p->total_len = data_len;
    p->trb_count = need;
    p->done = 0;
    tok = (u16)(pi + 1);

    trt = data_len ? (data_in ? 3u : 2u) : 0u;
    ring_push_trb(rid, q->setup_w0, q->setup_w1, 8u,
                  (2u << 10) | (1u << 6) | ((trt & 3u) << 16), tok);
    if (data_len) {
        rem = data_len;
        cur = q->data_phys;
        while (rem) {
            u32 boundary = 0x10000u - (cur & 0xffffu);
            u32 chunk = (rem < boundary) ? rem : boundary;
            u32 after = rem - chunk;
            u32 td = 0;
            u32 ctrl;
            if (after) {
                td = udiv(after + mps - 1u, mps);
                if (td > 31u) td = 31u;
            }
            ctrl = (3u << 10) | (data_in ? (1u << 16) : 0u);
            ring_push_trb(rid, cur, 0,
                          (chunk & 0x1ffffu) | (td << 17), ctrl, tok);
            rem = after;
            cur += chunk;
        }
    }
    ring_push_trb(rid, 0, 0, 0,
                  (4u << 10) | (1u << 5) | (q->status_in ? (1u << 16) : 0u),
                  tok);
    dsb();
    REG32(db_base + slot * 4u) = dci;
    dsb();

    timeout_ms = q->timeout_ms ? q->timeout_ms : 2000u;
    if (timeout_ms > 10000u) timeout_ms = 10000u;
    start = rd_timer();
    limit = timeout_ms * TICKS_PER_MS;
    while (!p->done) {
        pump_events();
        if ((u32)(rd_timer() - start) >= limit) break;
    }
    if (!p->done) {
        cmd_exec(15, 0, 0, slot, dci, 1000, 0);
        discard_pending_ring(rid);
        ring_reset(rid);
        g_rings[rid].slot = slot;
        g_rings[rid].dci = dci;
        cmd_exec(16, g_rings[rid].base | 1u, 0, slot, dci, 1000, 0);
        rsp->status = 4;
        rsp->actual = 0;
        g_pending[pi].used = 0;
        logf("ctrl timeout slot=%x len=%x\n", slot, data_len);
        return 4;
    }
    rsp->status = p->status;
    rsp->actual = p->actual;
    rsp->code = p->code;
    g_pending[pi].used = 0;
    logf("ctrl slot=%x w0=%x w1=%x len=%x st=%x act=%x code=%x\n",
         slot, q->setup_w0, q->setup_w1, data_len, rsp->status,
         rsp->actual, rsp->code);
    return rsp->status;
}

static void process_request(void)
{
    struct usb_req q;
    struct usb_rsp *rsp = &ctl->rsp;
    u32 cmd;

    memcopy(&q, (const void *)&ctl->req, sizeof(q));
    memzero(rsp, sizeof(*rsp));

    switch (q.op) {
    case OP_NOP:
        rsp->status = 0;
        break;
    case OP_SET_BUS_STATE:
        if (q.feature == 5u) {
            REG32(op_base + XHCI_USBCMD) |= 0x0du;
            dsb();
            delay_ms(5);
            rsp->status = 0;
        } else if (q.feature == 6u) {
            REG32(op_base + XHCI_USBCMD) &= ~1u;
            dsb();
            delay_ms(5);
            rsp->status = 0;
        } else {
            rsp->status = 0;
        }
        break;
    case OP_SET_PORT_FEATURE:
        if (q.port == 0 || q.port > ctl->num_ports || q.port > MAX_PORTS) {
            rsp->status = 22;
        } else if (q.feature == 2u) {
            u32 st = port_reset(q.port);
            u32 idx = q.port - 1u;
            rsp->result0 = (port_read(idx) >> 10) & 0xfu;
            rsp->status = (st == 0) ? 0u : 19u;
        } else {
            rsp->status = 0;
        }
        break;
    case OP_CLEAR_PORT_FEATURE: {
        u32 idx;
        u32 ps;
        u32 w;
        if (q.port == 0 || q.port > ctl->num_ports || q.port > MAX_PORTS) {
            rsp->status = 22;
            break;
        }
        idx = q.port - 1u;
        ps = port_read(idx);
        w = port_neutral(ps);
        if (q.feature == 5u) w |= 1u << 17;
        else if (q.feature == 6u) w |= 1u << 20;
        else if (q.feature == 7u) w |= 1u << 18;
        else if (q.feature == 1u) w |= 2u;
        else w |= (1u << 17) | (1u << 18) | (1u << 20) | (1u << 21);
        port_write(idx, w);
        if (q.feature == 1u) delay_ms(2);
        update_ports();
        rsp->status = 0;
        break;
    }
    case OP_GET_PORTS:
        update_ports();
        rsp->result0 = ctl->num_ports;
        rsp->status = 0;
        break;
    case OP_CREATE_DEVICE:
        do_create_device(&q, rsp);
        break;
    case OP_UPDATE_EP0_MPS:
        do_update_ep0_mps(&q, rsp);
        break;
    case OP_ADD_ENDPOINT:
        do_add_endpoint(&q, rsp);
        break;
    case OP_RESET_ENDPOINT:
        do_reset_endpoint(&q, rsp);
        break;
    case OP_DISABLE_ENDPOINT:
        do_disable_endpoint(&q, rsp);
        break;
    case OP_DISABLE_DEVICE:
        do_disable_device(&q, rsp);
        break;
    case OP_SUBMIT_XFER:
        do_submit_xfer(&q, rsp);
        break;
    case OP_SUBMIT_CTRL:
        do_submit_ctrl(&q, rsp);
        break;
    case OP_ABORT_ENDPOINT:
        do_abort_endpoint(&q, rsp);
        break;
    case OP_SHUTDOWN:
        REG32(op_base + XHCI_USBCMD) &= ~1u;
        dsb();
        delay_ms(5);
        rsp->status = 0;
        break;
    case OP_UPDATE_HUB:
        do_update_hub(&q, rsp);
        break;
    default:
        rsp->status = 48;
        break;
    }
    (void)cmd;
    barrier();
}

/* ---------------- GIC service / init ---------------- */

static u32 gic_service(void)
{
    u32 iar = REG32(GICC_VA + GICC_IAR);
    u32 id = iar & 0x3ffu;
    u32 work = 0;
    if (id == 1023u) return 0;
    if (id == IRQ_ID_LEGACY) {
        work += pump_events();
        REG32(rt_base + 0x20) = 3u;
        dsb();
        work += pump_events();
        REG32(GICC_VA + GICC_EOIR) = iar;
        dsb();
        return work ? work : 1u;
    }
    if (id == IRQ_ID_SGI15) {
        REG32(GICC_VA + GICC_EOIR) = iar;
        dsb();
        return 1u;
    }
    REG32(GICC_VA + GICC_EOIR) = iar;
    dsb();
    return 1u;
}

static void reset_local_state(void)
{
    memzero(g_devs, sizeof(g_devs));
    memzero(g_rings, sizeof(g_rings));
    memzero(g_pending, sizeof(g_pending));
    ctl->comp_head = 0;
    ctl->comp_tail = 0;
    ctl->comp_dropped = 0;
    ctl->num_devs = 0;
    memzero((void *)&ctl->devs[0], sizeof(ctl->devs));
    cmd_done = 0;
}

static void xhci_init(void)
{
    u32 hcs1;
    u32 hcs2;
    u32 maxports;
    u32 nscratch;
    u32 i;
    u32 start;
    u32 limit;
    volatile u32 *dcbaa;
    volatile u32 *sparr;
    volatile u32 *cr;
    volatile u32 *erst;
    u32 sparr_phys;
    u32 dcbaap;
    u32 erst_phys;
    u32 v;

    ctl->status = HELPER_STATUS_RUN;
    ctl->stage = 1;
    ctl->proto = USB_PROTO_VERSION;
    ctl->req_state = REQ_STATE_IDLE;
    ctl->log_len = 0;
    logf("helper start magic=%x proto=%x\n", ctl->magic, ctl->proto);

    gic_init();

    caplen = REG8(XHCI_BASE_VA) & 0xffu;
    v = REG32(XHCI_BASE_VA + 0x14);
    db_off = v & ~3u;
    v = REG32(XHCI_BASE_VA + 0x18);
    rt_off = v & ~0x1fu;
    if (caplen == 0) caplen = 0x20u;
    op_base = XHCI_BASE_VA + caplen;
    rt_base = XHCI_BASE_VA + rt_off;
    db_base = XHCI_BASE_VA + db_off;
    hcs1 = REG32(XHCI_BASE_VA + 4);
    hcs2 = REG32(XHCI_BASE_VA + 8);
    maxports = (hcs1 >> 24) & 0xffu;
    if (maxports > MAX_PORTS) maxports = MAX_PORTS;
    nscratch = ((hcs2 >> 21) & 0x1fu) * 32u + (hcs2 & 0x1fu);
    if (nscratch > 17u) nscratch = 17u;
    ctl->num_ports = maxports;
    logf("caps caplen=%x rt=%x db=%x ports=%x scratch=%x\n",
         caplen, rt_off, db_off, maxports, nscratch);
    ctl->stage = 2;

    REG32(op_base + XHCI_USBCMD) &= ~1u;
    dsb();
    start = rd_timer();
    limit = 100u * TICKS_PER_MS;
    while (!(REG32(op_base + XHCI_USBSTS) & 1u)) {
        if ((u32)(rd_timer() - start) >= limit) break;
        delay_ms(1);
    }
    start = rd_timer();
    limit = 200u * TICKS_PER_MS;
    while (REG32(op_base + XHCI_USBSTS) & (1u << 11)) {
        if ((u32)(rd_timer() - start) >= limit) break;
        delay_ms(1);
    }

    REG32(op_base + XHCI_USBCMD) |= 2u;
    dsb();
    start = rd_timer();
    limit = 200u * TICKS_PER_MS;
    while (REG32(op_base + XHCI_USBCMD) & 2u) {
        if ((u32)(rd_timer() - start) >= limit) break;
        delay_ms(1);
    }
    start = rd_timer();
    limit = 200u * TICKS_PER_MS;
    while (REG32(op_base + XHCI_USBSTS) & (1u << 11)) {
        if ((u32)(rd_timer() - start) >= limit) break;
        delay_ms(1);
    }

    memzero(BLK(DCBAA_OFF), 0x1000);
    memzero(BLK(SPARR_OFF), 0x1000);
    memzero(BLK(SCRATCH_OFF), 17u * 0x1000u);
    dcbaa = (volatile u32 *)BLK(DCBAA_OFF);
    sparr = (volatile u32 *)BLK(SPARR_OFF);
    sparr_phys = ctl->block_phys + SPARR_OFF;
    dcbaa[0] = sparr_phys;
    dcbaa[1] = 0;
    for (i = 0; i < nscratch; i++) {
        sparr[i * 2u] = ctl->block_phys + SCRATCH_OFF + i * 0x1000u;
        sparr[i * 2u + 1u] = 0;
    }
    v = REG32(op_base + XHCI_CONFIG);
    REG32(op_base + XHCI_CONFIG) = (v & ~0xffu) | 32u;
    dcbaap = ctl->block_phys + DCBAA_OFF;
    REG32(op_base + XHCI_DCBAAP) = dcbaap;
    REG32(op_base + XHCI_DCBAAP + 4) = 0;
    dsb();

    memzero(BLK(CMD_RING_OFF), 0x1000);
    cmd_phys = ctl->block_phys + CMD_RING_OFF;
    cr = (volatile u32 *)BLK(CMD_RING_OFF);
    trb_write(cr + 255u * 4u, cmd_phys, 0, 0, (6u << 10) | 2u | 1u);
    cmd_enq = 0;
    cmd_cycle = 1;
    REG32(op_base + XHCI_CRCR) = cmd_phys | 1u;
    REG32(op_base + XHCI_CRCR + 4) = 0;
    dsb();

    memzero(BLK(EVT_RING_OFF), 0x1000);
    memzero(BLK(ERST_OFF), 0x1000);
    evt_phys = ctl->block_phys + EVT_RING_OFF;
    erst = (volatile u32 *)BLK(ERST_OFF);
    erst[0] = evt_phys;
    erst[1] = 0;
    erst[2] = 256u;
    erst[3] = 0;
    evt_idx = 0;
    evt_cycle = 1;
    cmd_done = 0;
    erst_phys = ctl->block_phys + ERST_OFF;
    REG32(rt_base + 0x28) = 1u;
    REG32(rt_base + 0x30) = erst_phys;
    REG32(rt_base + 0x34) = 0;
    REG32(rt_base + 0x38) = evt_phys;
    REG32(rt_base + 0x3c) = 0;
    REG32(rt_base + 0x24) = 0;
    REG32(rt_base + 0x20) = 3u;
    barrier();
    ctl->stage = 3;

    REG32(op_base + XHCI_USBCMD) |= 0x0du;
    dsb();
    delay_ms(20);
    REG32(op_base + XHCI_USBSTS) = 0x10u;
    dsb();
    delay_ms(5);

    reset_local_state();
    update_ports();
    logf("xhci ready ports=%x portsc0=%x\n", ctl->num_ports, ctl->portsc[0]);
    ctl->stage = 4;
    ctl->status = HELPER_STATUS_READY;
    logf("helper READY ports=%x\n", ctl->num_ports);
    barrier();
    dsb();
}

void helper_entry(void)
{
    u32 last;

    ctl = (struct usb_ctrl *)HELPER_CTRL_VA;
    xhci_init();
    last = rd_timer();

    for (;;) {
        u32 work = 0;
        u32 now;
        work += pump_events();
        if (ctl->req_state == REQ_STATE_PENDING) {
            ctl->req_state = REQ_STATE_BUSY;
            barrier();
            dsb();
            process_request();
            barrier();
            ctl->req_state = REQ_STATE_DONE;
            dsb();
            barrier();
            work++;
        }
        work += gic_service();
        now = rd_timer();
        if ((u32)(now - last) >= (TICKS_PER_MS * 5u)) {
            last = now;
            update_ports();
        }
        if (work == 0) {
            wfi();
        }
    }
}

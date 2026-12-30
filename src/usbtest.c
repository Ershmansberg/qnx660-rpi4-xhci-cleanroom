#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <pthread.h>
#include <sys/types.h>
#include <sys/usbdi.h>

static struct usbd_pipe *g_abort_pipe;
static int g_abort_ready;

static void on_insert(struct usbd_connection *c, usbd_device_instance_t *i)
{
    (void)c;
    printf("usbtest: insert devno=%u ident=%04x:%04x\n",
           i ? i->devno : 0, i ? i->ident.vendor : 0, i ? i->ident.device : 0);
}

static void on_remove(struct usbd_connection *c, usbd_device_instance_t *i)
{
    (void)c;
    printf("usbtest: remove devno=%u\n", i ? i->devno : 0);
}

static void on_event(struct usbd_connection *c, usbd_device_instance_t *i, _Uint16t type)
{
    (void)c; (void)i;
    printf("usbtest: event type=%u\n", (unsigned)type);
}

static usbd_funcs_t g_funcs = {
    .nentries = _USBDI_NFUNCS,
    .insertion = on_insert,
    .removal = on_remove,
    .event = on_event
};

static void wait_urb(struct usbd_urb *urb, uint32_t timeout_ms,
                     uint32_t *out_status, uint32_t *out_len)
{
    uint32_t st = 0;
    uint32_t ulen = 0;
    uint32_t i;
    uint32_t loops = timeout_ms + 500u;
    for (i = 0; i < loops; i++) {
        usbd_urb_status(urb, &st, &ulen);
        if ((st & USBD_URB_STATUS_MASK) != USBD_STATUS_INPROG) break;
        usleep(1000);
    }
    if (out_status) *out_status = st;
    if (out_len) *out_len = ulen;
}

static int bulk_sync(struct usbd_pipe *pipe, int dir_in, void *buf, uint32_t len,
                     uint32_t timeout_ms, uint32_t flags,
                     uint32_t *out_status, uint32_t *out_len)
{
    struct usbd_urb *urb;
    int rc;

    urb = usbd_alloc_urb(NULL);
    if (!urb) {
        printf("usbtest: alloc_urb failed\n");
        return -1;
    }
    flags |= dir_in ? URB_DIR_IN : URB_DIR_OUT;
    rc = usbd_setup_bulk(urb, flags, buf, len);
    if (rc != 0) {
        printf("usbtest: setup_bulk rc=%d errno=%d\n", rc, errno);
        usbd_free_urb(urb);
        return -1;
    }
    rc = usbd_io(urb, pipe, NULL, NULL, timeout_ms);
    wait_urb(urb, timeout_ms, out_status, out_len);
    usbd_free_urb(urb);
    return rc;
}

static void *abort_thread(void *arg)
{
    (void)arg;
    usleep(150000);
    if (g_abort_pipe) {
        int rc = usbd_abort_pipe(g_abort_pipe);
        printf("usbtest: abort_pipe rc=%d errno=%d\n", rc, errno);
    }
    g_abort_ready = 1;
    return NULL;
}

int main(int argc, char **argv)
{
    const char *mode = (argc > 1) ? argv[1] : "all";
    usbd_connect_parm_t parm;
    struct usbd_connection *conn = NULL;
    struct usbd_device *dev = NULL;
    usbd_device_instance_t inst;
    usbd_device_descriptor_t *dd;
    struct usbd_desc_node *node = NULL;
    usbd_descriptors_t *out_desc = NULL;
    usbd_descriptors_t *in_desc = NULL;
    struct usbd_pipe *out_pipe = NULL;
    struct usbd_pipe *in_pipe = NULL;
    int rc;
    int devno;
    int start_devno = 2;
    int i;
    uint8_t *buf;
    uint8_t *inbuf;

    if (argc > 2) start_devno = atoi(argv[2]);
    memset(&parm, 0, sizeof(parm));
    parm.path = "/dev/io-usb/io-usb";
    parm.vusb = 0x0110;
    parm.vusbd = 0x0101;
    parm.connect_wait = USBD_CONNECT_WAIT;
    parm.funcs = &g_funcs;
    rc = usbd_connect(&parm, &conn);
    printf("usbtest: usbd_connect rc=%d errno=%d\n", rc, errno);
    if (rc != 0 || !conn) return 1;
    buf = (uint8_t *)usbd_alloc(512);
    if (!buf) buf = (uint8_t *)malloc(512);
    inbuf = (uint8_t *)usbd_alloc(512);
    if (!inbuf) inbuf = (uint8_t *)malloc(512);
    if (!buf || !inbuf) {
        printf("usbtest: buffer alloc failed\n");
        return 3;
    }

    for (devno = start_devno; devno <= 15 && !dev; devno++) {
        memset(&inst, 0xff, sizeof(inst));
        inst.path = 0;
        inst.devno = (uint8_t)devno;
        node = NULL;
        rc = usbd_attach(conn, &inst, 0, &dev);
        if (rc == 0 && dev) {
            dd = usbd_device_descriptor(dev, &node);
            if (dd && dd->idVendor == 0x1bc0 && dd->idProduct == 0x0055) {
                printf("usbtest: found key devno=%d ident=%04x:%04x\n",
                       devno, dd->idVendor, dd->idProduct);
                break;
            }
            usbd_detach(dev);
            dev = NULL;
        }
    }
    if (!dev) {
        printf("usbtest: key 1bc0:0055 not found\n");
        usbd_disconnect(conn);
        return 2;
    }

    rc = usbd_select_config(dev, 1);
    printf("usbtest: select_config rc=%d errno=%d\n", rc, errno);

    for (i = 0; i < 2; i++) {
        static const uint8_t addrs[2] = { 0x02, 0x81 };
        usbd_endpoint_descriptor_t *ep;
        node = NULL;
        ep = usbd_endpoint_descriptor(dev, 1, 0, 0, addrs[i], &node);
        if (!ep) continue;
        printf("usbtest: ep addr=%02x attr=%02x mps=%u interval=%u\n",
               ep->bEndpointAddress, ep->bmAttributes,
               (unsigned)ep->wMaxPacketSize, ep->bInterval);
        if (ep->bEndpointAddress == 0x02) out_desc = (usbd_descriptors_t *)ep;
        if (ep->bEndpointAddress == 0x81) in_desc = (usbd_descriptors_t *)ep;
    }

    if (out_desc) {
        rc = usbd_open_pipe(dev, out_desc, &out_pipe);
        printf("usbtest: open bulk OUT rc=%d errno=%d\n", rc, errno);
    }
    if (in_desc) {
        rc = usbd_open_pipe(dev, in_desc, &in_pipe);
        printf("usbtest: open bulk IN rc=%d errno=%d\n", rc, errno);
    }
    memset(buf, 0, 512);

    if (out_pipe && (strcmp(mode, "all") == 0 || strcmp(mode, "out") == 0 ||
                     strcmp(mode, "bulk") == 0)) {
        uint32_t st = 0, ulen = 0;
        memset(buf, 0, 64);
        rc = bulk_sync(out_pipe, 0, buf, 64, 1000, URB_SHORT_XFER_OK, &st, &ulen);
        printf("usbtest: bulk OUT64 rc=%d status=%08x len=%u\n", rc, st, ulen);
        usleep(20000);
    }

    if (in_pipe && (strcmp(mode, "all") == 0 || strcmp(mode, "in") == 0 ||
                    strcmp(mode, "bulk") == 0)) {
        uint32_t st = 0, ulen = 0;
        int j;
        memset(inbuf, 0xaa, 512);
        rc = bulk_sync(in_pipe, 1, inbuf, 64, 1500, URB_SHORT_XFER_OK, &st, &ulen);
        printf("usbtest: bulk IN64 rc=%d status=%08x len=%u\n", rc, st, ulen);
        printf("usbtest: IN data:");
        for (j = 0; j < (int)ulen && j < 32; j++) printf(" %02x", inbuf[j]);
        printf("\n");
    }

    if ((strcmp(mode, "all") == 0 || strcmp(mode, "abort") == 0 ||
         strcmp(mode, "timeout") == 0) && in_pipe) {
        struct usbd_urb *urb;
        uint32_t st = 0, ulen = 0;
        pthread_t th;
        int j;

        g_abort_pipe = in_pipe;
        g_abort_ready = 0;
        pthread_create(&th, NULL, abort_thread, NULL);

        memset(inbuf, 0x55, 512);
        urb = usbd_alloc_urb(NULL);
        if (urb) {
            rc = usbd_setup_bulk(urb, URB_DIR_IN | URB_SHORT_XFER_OK, inbuf, 64);
            printf("usbtest: setup pending bulk IN rc=%d\n", rc);
            rc = usbd_io(urb, in_pipe, NULL, NULL, 1200);
            wait_urb(urb, 1200, &st, &ulen);
            printf("usbtest: pending bulk IN rc=%d status=%08x len=%u\n",
                   rc, st, ulen);
            usbd_free_urb(urb);
        }
        pthread_join(th, NULL);
        printf("usbtest: abort_ready=%d\n", g_abort_ready);

        if (out_pipe) {
            uint32_t st2 = 0, ulen2 = 0;
            memset(buf, 0, 64);
            rc = bulk_sync(out_pipe, 0, buf, 64, 1000, URB_SHORT_XFER_OK,
                           &st2, &ulen2);
            printf("usbtest: recovery OUT64 rc=%d status=%08x len=%u\n",
                   rc, st2, ulen2);
        }
    }

    if (out_pipe) usbd_close_pipe(out_pipe);
    if (in_pipe) usbd_close_pipe(in_pipe);
    usbd_detach(dev);
    usbd_disconnect(conn);
    printf("usbtest: done\n");
    return 0;
}

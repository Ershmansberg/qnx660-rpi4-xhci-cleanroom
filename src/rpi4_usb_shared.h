#ifndef RPI4_USB_SHARED_H
#define RPI4_USB_SHARED_H

typedef unsigned char u8;
typedef unsigned short u16;
typedef unsigned int u32;
typedef unsigned long long u64;
typedef signed int s32;

#define USB_HELPER_MAGIC   0x55534237u
#define USB_BOOT_MAGIC     0x55534242u
#define USB_PROTO_VERSION  2u

#define HELPER_STATUS_WAIT  0u
#define HELPER_STATUS_RUN   1u
#define HELPER_STATUS_READY 2u
#define HELPER_STATUS_ERR   3u

#define REQ_STATE_IDLE    0u
#define REQ_STATE_PENDING 1u
#define REQ_STATE_BUSY    2u
#define REQ_STATE_DONE    3u

#define COMP_RING_SIZE 128u

#define OP_NOP                0u
#define OP_SET_BUS_STATE      1u
#define OP_SET_PORT_FEATURE   2u
#define OP_CLEAR_PORT_FEATURE 3u
#define OP_GET_PORTS          4u
#define OP_CREATE_DEVICE      5u
#define OP_UPDATE_EP0_MPS     6u
#define OP_ADD_ENDPOINT       7u
#define OP_RESET_ENDPOINT     8u
#define OP_DISABLE_ENDPOINT   9u
#define OP_DISABLE_DEVICE     10u
#define OP_SUBMIT_XFER        11u
#define OP_SUBMIT_CTRL        12u
#define OP_ABORT_ENDPOINT     13u
#define OP_SHUTDOWN           14u
#define OP_UPDATE_HUB         15u

#define BLOCK_SIZE 0x200000u

#define CTRL_OFF       0x100000u
#define DCBAA_OFF      0x120000u
#define SPARR_OFF      0x121000u
#define CMD_RING_OFF   0x122000u
#define EVT_RING_OFF   0x123000u
#define ERST_OFF       0x124000u
#define SCRATCH_OFF    0x130000u
#define INPUT_CTX_OFF  0x150000u
#define OUT_CTX_OFF    0x151000u
#define RINGS_OFF      0x161000u
#define BOUNCE_OFF     0x180000u
#define L1_OFF         0x1C0000u
#define L2_0_OFF       0x1C1000u
#define L2_1_OFF       0x1C2000u
#define L2_2_OFF       0x1C3000u
#define L2_HI_OFF      0x1C4000u

#define HELPER_VA_BASE 0xE0000000u
#define HELPER_CTRL_VA 0xE0100000u
#define STACK_TOP_VA   0xE01B0000u
#define XHCI_BASE_VA   0xF8000000u
#define GICD_VA        0xFF841000u
#define GICC_VA        0xFF842000u

#define MAX_PORTS  16u
#define MAX_SLOTS  33u
#define MAX_RINGS  96u
#define RING_TRBS  64u
#define RING_USABLE 63u
#define RING_STRIDE 0x400u
#define OUT_STRIDE  0x800u

#define TIMER_HZ 54000000u
#define TICKS_PER_MS (TIMER_HZ / 1000u)

struct usb_boot_info {
    u32 magic;
    u32 phys;
    u32 size;
    u32 proto;
};

struct usb_req {
    u32 op;
    u32 dev;
    u32 dci;
    u32 speed;
    u32 route;
    u32 root_port;
    u32 tt_slot;
    u32 tt_port;
    u32 mps;
    u32 interval;
    u32 ep_type;
    u32 is_hub;
    u32 nports;
    u32 buf_phys;
    u32 len;
    u32 flags;
    u32 data_phys;
    u32 data_len;
    u32 status_in;
    u32 timeout_ms;
    u32 req_id;
    u32 setup_w0;
    u32 setup_w1;
    u32 port;
    u32 feature;
    u32 pad[12];
};

struct usb_rsp {
    u32 status;
    u32 result0;
    u32 result1;
    u32 actual;
    u32 code;
    u32 pad[3];
};

struct usb_completion {
    u32 req_id;
    u32 status;
    u32 actual;
    u32 code;
    u32 slot;
    u32 dci;
    u32 pad[2];
};

struct usb_dev_info {
    u32 present;
    u32 port;
    u32 slot;
    u32 speed;
    u32 vid;
    u32 pid;
    u32 bcd;
    u32 cls;
    u32 subcls;
    u32 proto;
    char manuf[64];
    char product[64];
    char serial[64];
};

struct usb_ctrl {
    u32 magic;
    u32 status;
    u32 stage;
    u32 proto;
    u32 log_len;
    char log[32768];
    u32 block_phys;
    u32 num_ports;
    u32 portsc[16];
    u32 mfindex;
    u32 req_state;
    u32 req_seq;
    struct usb_req req;
    struct usb_rsp rsp;
    u32 comp_head;
    u32 comp_tail;
    struct usb_completion comp[128];
    u32 comp_dropped;
    u32 num_devs;
    struct usb_dev_info devs[16];
};

typedef struct usb_boot_info usb_boot_info;
typedef struct usb_req usb_req;
typedef struct usb_rsp usb_rsp;
typedef struct usb_completion usb_completion;
typedef struct usb_dev_info usb_dev_info;
typedef struct usb_ctrl usb_ctrl;

typedef char usb_req_size_check[(sizeof(struct usb_req) == 148) ? 1 : -1];
typedef char usb_rsp_size_check[(sizeof(struct usb_rsp) == 32) ? 1 : -1];
typedef char usb_completion_size_check[(sizeof(struct usb_completion) == 32) ? 1 : -1];
typedef char usb_ctrl_size_check[(sizeof(struct usb_ctrl) <= (DCBAA_OFF - CTRL_OFF)) ? 1 : -1];

#endif

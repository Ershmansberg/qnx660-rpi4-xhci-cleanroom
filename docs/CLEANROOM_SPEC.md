# Clean-Room Specification: QNX 6.6 ARM32 xHCI HCD + LPAE Helper for BCM2711/RP4

Purpose: provide enough functional/interface information to implement, from scratch, the USB HCD plugin and the bare-metal xHCI helper for QNX Neutrino 6.6 on Raspberry Pi 4 (BCM2711 + VL805 xHCI), without copying or reading any existing decompiled or derived implementation.

Allowed reference material for the implementer:
- this specification;
- QNX 6.6 SDK build headers needed to compile (do not redistribute them);
- public USB 2.0 / xHCI 1.0/1.1 specifications;
- public BCM2711/VL805 hardware information.

Target artifacts (new clean-room tree, suggested paths under `QNX660_RPI4\cleanroom\src\`):
- `rpi4_usb_shared.h` — shared ABI definitions;
- `usb_helper_start.S`, `usb_helper.ld`, `usb_helper.c` — freestanding ARM32 helper;
- `usbhost.c` — QNX process that allocates DMA memory, starts core1 helper, writes files;
- `devu-xhci.c` — QNX `io-usb` HCD DLL;
- `pcie66.c` — BCM2711 PCIe RC + VL805 bring-up utility;
- optional `usbtest.c` — libusbdi test client.

Do not include QNX SDK binaries/libraries/headers, Raspberry Pi firmware, third-party SDK code/data, SSH keys, dongle serials/certificates, or logs in the repository.

---

## 1. Boot/runtime integration

Board: RP4 QNX 6.6 `procnto` runs on core0; core1 is initially parked in the ARM stub local-mailbox `WFE` loop at physical `0xFF800000` region.

Startup sequence already provided by the project image:
1. `pcie66` initializes BCM2711 PCIe RC and VL805.
2. `usbhost /dev/shmem/app/usbhelper.bin 1 keep` starts helper on core1 and stays alive holding the typed DMA memory.
3. `usbhost` creates `/dev/shmem/usb_helper_ready` when helper reports READY.
4. `qstart` starts:
   `io-usb -d /dev/shmem/app/devu-xhci.so ioport=0xf8000000,irq=0 -v -v`
   with stdout/stderr redirected to `/dev/shmem/io-usb.out`.
5. `/dev/shmem` is flat (no subdirectory creation). IFS executables are copied by `qstart` to `/dev/shmem/app` before launching.

`usbhost` behavior:
- Arguments: `[blob_path] [cpu] [keep]`; defaults `blob=/dev/shmem/app/usbhelper.bin`, `cpu=1`; `cpu` range 1..3.
- Open `/memory/below4G` with `POSIX_TYPED_MEM_ALLOCATE_CONTIG`, map 4 MB `PROT_READ|PROT_WRITE|PROT_NOCACHE`, get physical address via `mem_offset`.
- Align physical base up to 2 MB: `P = (phys + 0x1fffff) & ~0x1fffff`; require `P + 2 MB <= phys + 4 MB`.
- Zero the 2 MB block `P`; read helper raw binary (up to 1 MB) into block start.
- Build the helper page tables inside block (section 2).
- Initialize `struct usb_ctrl` at block offset `CTRL_OFF`: `magic=0x55534237`, `proto=2`, `block_phys=P`, `status=WAIT`, `req_state=IDLE`.
- Unlink `/dev/shmem/usb_helper_info` and `/dev/shmem/usb_helper_ready`; then write info file containing `struct usb_boot_info { magic=0x55534242, phys=P, size=0x200000, proto=2 }`.
- Map local mailbox page physical `0xff800000`; for CPU `n`, write `P` into 32-bit word at byte offset `0x8c + 0x10*n` (for core1: offset `0x9c`), barrier, `dsb`, `sev`.
- Poll `ctl->status` every 25 ms up to 30 s for `READY` (2) or `ERR` (3). On READY write `/dev/shmem/usb_helper_ready` text `ready magic=%08x proto=%u phys=%08x ports=%u\n`; write `/dev/shmem/usb_devices.txt` status summary.
- Print/copy helper log; remain alive forever (holding typed memory). A loop may mirror `ctl->log[0..log_len)` to `/dev/shmem/helper_live.log` when `log_len` changes (1 s polling).

Helper wake/mailbox:
- HCD writes request fields, barrier, `ctl->req_state=REQ_PENDING`, barrier, then wakes core1 by writing `GICD_SGIR = (0x02 << 16) | 15` (target CPU1, SGI15).
- Helper changes `REQ_PENDING -> REQ_BUSY`, processes request, writes `rsp`, barrier, sets `REQ_DONE`.
- HCD waits for `REQ_DONE`, copies `rsp`, sets `REQ_IDLE`.

---

## 2. Physical block, page tables, helper startup

Helper block physical size: `BLOCK_SIZE = 0x200000` (2 MB).

Offsets inside block:
| Area | Offset |
|---|---|
| control block (`struct usb_ctrl`) | `0x100000` |
| DCBAA (256×u64, only slots 1..32 used) | `0x120000` |
| scratchpad pointer array | `0x121000` |
| command ring (256 TRBs = 4 KB) | `0x122000` |
| event ring (256 TRBs = 4 KB) | `0x123000` |
| ERST | `0x124000` |
| scratchpad pages (17 × 4 KB) | `0x130000` |
| input context | `0x150000` |
| device output contexts, slot 1..32, stride `0x800` | `0x151000` |
| transfer rings, 96 rings, stride `0x400` (each ring 64 TRBs) | `0x161000` |
| bounce/temp buffer area | `0x180000` (is not required by clean design) |
| L1 table (4 KB) | `0x1C0000` |
| L2 identity tables (3 × 4 KB) | `0x1C1000`, `0x1C2000`, `0x1C3000` |
| L2 high (TTBR1) table (4 KB) | `0x1C4000` |

Constants:
- `HELPER_VA_BASE = 0xE0000000`, `HELPER_CTRL_VA = 0xE0100000`
- `STACK_TOP_VA = 0xE01B0000`
- `MAX_PORTS = 16`, `MAX_SLOTS = 33`, `MAX_RINGS = 96`
- `XHCI_BASE_VA = 0xF8000000`
- `GICD_VA = 0xFF841000`, `GICC_VA = 0xFF842000`
- xHCI runtime/Doorbell register access is relative to `XHCI_BASE_VA`.

`usbhost.build_tables`:
- Zero L1 (4 KB), three L2 identity tables (3×4 KB), L2 high (4 KB).
- For `i=0..2`: `L1[i] = (P + L2_ID_i_OFF) | 3` (1 GB section pointing to L2 table). Each L2 entry `j=0..511` maps `PA = (i<<30)|(j<<21)` with block descriptor `0x705`.
- TTBR1/L2-high covers VA `0xC0000000..0xFFFFFFFF`; index = `(VA - 0xC0000000) >> 21`:
  - index `0x100`: VA `0xE0000000` -> PA=P, descriptor `(P & ~0x1fffff) | 0x705` (helper block identity alias);
  - index `0x1C0`: VA `0xF8000000` -> PA `0x600000000`, descriptor `0x600000000 | 0x609 | (3<<53)` (VL805 BAR0 CPU address);
  - index `0x1EA`: VA `0xFD400000` -> PA `0xFD400000`, same device attrs;
  - index `0x1FC`: VA `0xFF800000` -> PA `0xFF800000` (covers GICD/GICC).
- `barrier()` then start core1 at physical address P.

`usb_helper_start.S` (raw binary loaded at P, linked at VA 0xE0000000):
- At reset/resume from armstub7 mailbox: core may be in AArch32 HYP; if CPSR mode = HYP (0x1A), clear HCR so non-secure? Drop to SVC via SPSR/ELR_HYP/ERET sequence, clear HCR bits (program exactly the known-good sequence: HCR=0, SPSR=SVC with AIF masked, ERET). If already in SVC, mask AIF and set SVC mode.
- Determine physical base via PC-relative `adr r10,_start`.
- MAIR0=0x0004444f, MAIR1=0x00484c4b.
- TTBR0 = P+0x1C0000 (low 32 bits, upper 0); TTBR1 = P+0x1C4000; TTBCR=0xb1023100.
- Invalidate TLBs/icache, enable MMU (SCTLR.M=1), keep caches off (`C=0`, `I` bit cleared as in known setup), barrier.
- Set `sp=0xE01B0000`; branch to `helper_entry` (linked high VA).
- `usb_helper.ld`: entry `_start`, `. = 0xE0000000`; `.text.start` first, then `.text*`, `.rodata*`, `.data*`, `.bss*`; discard `.ARM.exidx*`, `.ARM.attributes*`, `.comment*`.
- Build: freestanding `-nostdinc -ffreestanding -fno-builtin -fno-pic -fno-pie -fno-stack-protector -O2 -march=armv7-a -marm`; link `-nostdlib -Wl,-T,usb_helper.ld -Wl,--build-id=none`; `objcopy -O binary` to `usbhelper.bin`.

---

## 3. Shared ABI (all integers little-endian, 32-bit unless noted)

Magic/versions:
- `USB_HELPER_MAGIC = 0x55534237`
- `USB_BOOT_MAGIC   = 0x55534242`
- `USB_PROTO_VERSION = 2`
- helper status: `WAIT=0`, `RUN=1`, `READY=2`, `ERR=3`
- req states: `IDLE=0`, `PENDING=1`, `BUSY=2`, `DONE=3`
- `COMP_RING_SIZE = 128`

Opcodes (`req.op`):
`NOP=0, SET_BUS_STATE=1, SET_PORT_FEATURE=2, CLEAR_PORT_FEATURE=3, GET_PORTS=4, CREATE_DEVICE=5, UPDATE_EP0_MPS=6, ADD_ENDPOINT=7, RESET_ENDPOINT=8, DISABLE_ENDPOINT=9, DISABLE_DEVICE=10, SUBMIT_XFER=11, SUBMIT_CTRL=12, ABORT_ENDPOINT=13, SHUTDOWN=14, UPDATE_HUB=15`.

`usb_boot_info` (16 bytes): `u32 magic; u32 phys; u32 size; u32 proto;`

`usb_req` (37 u32 = 148 bytes, fields in order):
`op, dev, dci, speed, route, root_port, tt_slot, tt_port, mps, interval, ep_type, is_hub, nports, buf_phys, len, flags, data_phys, data_len, status_in, timeout_ms, req_id, setup_w0, setup_w1, port, feature, pad[4]`.

`usb_rsp` (8 u32 = 32 bytes): `status, result0, result1, actual, code, pad[3]`.

`usb_completion` (8 u32 = 32 bytes): `req_id, status, actual, code, slot, dci, pad[2]`.

`usb_dev_info` (not required by helper; legacy info block is in `usb_ctrl.devs`): fields `present, port, slot, speed, vid, pid, bcd, cls, subcls, proto; char manuf[64], product[64], serial[64]`.

`usb_ctrl` layout (order matters; all fields 32-bit unless noted):
- `u32 magic`, `u32 status`, `u32 stage`, `u32 proto`, `u32 log_len`
- `char log[32768]`
- `u32 block_phys`, `u32 num_ports`
- `u32 portsc[16]`
- `u32 mfindex`
- `u32 req_state`, `u32 req_seq`
- `struct usb_req req`
- `struct usb_rsp rsp`
- `u32 comp_head`, `u32 comp_tail`
- `struct usb_completion comp[128]`
- `u32 comp_dropped`
- `u32 num_devs`
- `struct usb_dev_info devs[16]`
Compile-time check: `sizeof(struct usb_ctrl) <= DCBAA_OFF - CTRL_OFF` (128 KB).
- Helper writes log strings to `log[log_len]`, `log_len` increments while space remains; HCD mirrors it. Minimal formatter sufficient (`%s`, `%x`, `%X`, `%L` optional); do not use libc.
- Requirement: no dynamic allocation in helper; static arrays in block or helper BSS (BSS is mapped at high VA inside block and is part of helper binary; linker places at end of image; ensure BSS fits within 2 MB before stack/other offsets).

---

## 4. BCM2711 / VL805 / GIC hardware facts

BCM2711 PCIe RC physical base `0xFD500000`, map 0xA000. Relevant registers/values:
- Config access: root bus (bus0) via direct `in32/out32(rc + (reg & 0xffc))`; downstream bus via `RC_CFG_INDEX=0x9000` write `(bus<<20)|(dev<<15)|(fn<<12)|(reg&0xffc)`, data at `RC_CFG_DATA=0x8000+(reg&0xffc)`.
- `RC_INIT=0x9210`: write `|=3`, wait 125 µs, write `&=~2`, wait 125 µs.
- `RC_DEBUG=0x4204`: clear bit 27; later set bit1 after link up (`|=2`).
- `RC_MSI_CLEAR=0x4508` write 0xffffffff; `RC_MSIMASK_SET=0x4510` write 0xffffffff; `RC_MISC_CTRL=0x4008` write 0x3000.
- Zero all 4 outbound windows (`MEM_PCI_LO/HI`, `MEM_CPU_LO`, `MEM_CPU_HI_START/END`).
- `RC_ID=0x043c`: write `(read & 0xff000000) | 0x00060400`.
- `RC_INIT &= ~1`; wait link up: `RC_PCIE_STATUS=0x4068` both bits `0x20` (DL active) and `0x10` (PHYLINKUP), poll up to 500×1 ms.
- `RC_REG_188=0x0188`: clear bits 0x0c.
- Outbound window 0: PCI `0xf8000000`, size 64 MB, CPU `0x600000000`:
  `MEM_PCI_LO(0)=0xf8000000`, `MEM_PCI_HI(0)=0`, `MEM_CPU_LO(0) = ((limit & 0xfff00000) | ((base>>20)<<4))` where base=0x600000000, limit=base+0x4000000-1; `MEM_CPU_HI_START(0)=0`, `MEM_CPU_HI_END(0)=0`.
- Inbound RAM window: `MISC_CTRL = 0x3000 | (17<<27)`; `RC_BAR2_CFG_LO=0x4034=0 | 17` (encoding 17 => 4 GB size); `RC_BAR2_CFG_HI=0`.
- MSI window (program for compatibility, unused): `RC_MSI_BAR_CFG_LO=0x4044 = (u32)0xffffffffc | 1`, `HI=0x4048=0x0000000f`, `RC_MSI_DATA_CFG=0x404c=0xffe06540`.
- Root bridge: bus numbers secondary=1 subordinate=1 primary=0 (`0x00010100` masked), command `|=6` (MEM|MASTER); memory window base/limit `0xfb00f800`, prefetch same, I/O 0.
- VL805 at B1:D0:F0, VID:DID `0x34831106`; size BAR0 via mask; program BAR0=`0xf8000000`; command: clear bits 2:0, then set `cmd=(old & ~0x400) | 0x6` (memory decode + bus master + legacy INTx enabled, INTX_DISABLE bit10 clear).
- Firmware reset: read config `0x50` (`fw@0x50`). If zero, send VideoCore mailbox tag `0x00030058` with value `0x00100000` to MBOX1 (physical `0xFE00B880`, status `+0x38` full bit31, write `+0x20` value `(phys|0x8)`, wait status `+0x18` bit30 clear, read response `+0x00`), sleep 1 s, re-run bridge + VL805 setup; expect `fw@0x50 != 0`.
- USB BAR CPU address `0x600000000` -> mapped by helper at `0xF8000000`; BAR size 0x2000, use 0x10000 MMIO window.
- Legacy INTx from VL805 maps to BCM2711 GIC SPI 143 = GIC interrupt ID **175**, level-sensitive, targeted to CPU1 by helper.
- GICv2 (GIC-400): GICD `0xFF841000`, GICC `0xFF842000`.
  Registers: GICD_CTLR `0x000`, GICD_ISENABLER `0x100+4*(id/32)`, GICD_ICENABLER `0x180+...`, GICD_ICPENDR `0x280+...`, GICD_IPRIORITYR `0x400+(id&~3)`, GICD_ITARGETSR `0x800+(id&~3)`, GICD_ICFGR `0xC00+4*(id/16)`, GICD_SGIR `0xF00`; GICC_CTLR `0x000`, GICC_PMR `0x004`, GICC_BPR `0x008`, GICC_IAR `0x00C`, GICC_EOIR `0x010`.
  Init: enable distributor; ID175 priority 0x80; target CPU1 byte `0x02`; level trigger (clear 2-bit ICFGR field); clear pending then enable; enable SGI15 in ISENABLER0; core1 CPU interface `PMR=0xF0`, `BPR=0`, `CTLR=1`. Interrupt handling uses polled GIC (CPSR IRQ remains masked; `WFI` wakes on pending IRQ; read IAR, handle, write EOIR).
  HCD wake kick writes GICD_SGIR `(0x02<<16)|15`.

---

## 5. Helper behavior

Block accesses: control block at VA `HELPER_CTRL_VA`; DMA buffers/rings use physical addresses via `ctl->block_phys + offset`.

Initialization order:
1. `ctl=(struct usb_ctrl*)HELPER_CTRL_VA`; set `status=RUN`, `stage=1`, `proto=2`, `req_state=IDLE`, log start.
2. Configure GIC for ID175/SGI15/CPU1; log (implementation-defined message).
3. Parse xHCI capabilities: `caplen` = byte at XHCI base; `db_off=REG32(0x14)&~3`; `rt_off=REG32(0x18)&~0x1f`; `HCSPARAMS1` at `REG32(4)`; `MaxPorts=(hcs1>>24)&0xff` capped at 16; scratchpad count from HCSPARAMS2 (`((hcs2>>21)&0x1f)*32 + (hcs2&0x1f)`, use up to 17 pages); write `ctl->num_ports=maxports`.
4. Halt controller: `USBCMD=0`; wait `USBSTS.HCH` bit0 set (100 ms); wait `USBSTS.CNR` bit11 clear (200 ms).
5. Reset: `USBCMD |= 2`; wait HCRST bit1 self-clear (200 ms); wait CNR clear (200 ms).
6. DCBAA: zero 4 KB; `dcbaa[0]=phys(SPARR_OFF)`; `sparr[i]=phys(SCRATCH_OFF+i*0x1000)` for `i<nscratch && i<17`; `CONFIG(0x38) = (read & ~0xff) | 32`; write DCBAAP 64-bit.
7. Command ring: zero 4 KB; at TRB index 255 write Link TRB: param=`cmd_phys`, status=0, control=`(6<<10)|TC(2)|1`; write CRCR=`cmd_phys|1`.
8. Event ring: zero event ring + ERST 4 KB; `erst[0]=evt_phys`; ERST entry size fields: dword2=256 (segment size TRBs? write 256 at ERST+8), dword3=0; `ERSTSZ(rt+0x28)=1`; `ERSTBA(rt+0x30)=erst_phys`; `ERDP(rt+0x38)=evt_phys`; `IMOD(rt+0x24)=0`; `IMAN(rt+0x20)=3`; local event index=0, cycle=1.
9. `barrier`; `USBCMD |= 0x0d` (RS|INTE|HSEE as known-good); wait 20 ms; clear `USBSTS` bits `0x10` (write 0x10); wait 5 ms.
10. Reset local device/ring/pending tables; comp_head/tail/dropped=0; `update_ports()`.
11. `stage=4`, `status=READY`, log `helper READY ports=%x`, barrier.

Main loop (no exception vectors, CPSR IRQ masked):
- `work = pump_events()`.
- If `ctl->req_state==REQ_PENDING`: set BUSY; barrier; `process_request`; barrier; set DONE; `work++`.
- `work += gic_service()`:
  - read GICC_IAR; id=iar&0x3ff.
  - 1023 -> return 0.
  - 175: `work+=pump_events()`, write xHCI `IMAN(rt+0x20)=3` (clear IP, keep IE), barrier, `work+=pump_events()`, write `GICC_EOIR=iar`, return work or 1.
  - 15: write EOIR, return 1.
  - other id: write EOIR, return 1.
- Every `54000*5` generic timer ticks (~5 ms at 54 MHz): `update_ports()`.
- If `work==0`: execute `wfi`. WFI wakes on IRQ pending even with CPSR.I=1; loop then handles GIC/mailbox.
- Never busy-spin when idle.

Rings/pending:
- 96 transfer rings × 64 TRBs (63 usable + Link TRB at 63); Link TRB at last slot points to ring base with TC and current cycle.
- Ring write increments enqueue; if enq reaches 63, next enqueue wraps to 0 and toggles producer cycle bit; Link TRB cycle bit uses current producer cycle before toggle.
- Each ring tracks an `owner[64]` array mapping TRBs to pending handle+1 to resolve transfer events by TRB index.
- Pending table max 128 entries; fields: used, sync, dir_in, slot, dci, ring_id, req_id, total_len, status, actual, code, trb_count, done. Sync control waits inside request; async pushes completion.
- `pump_events`: up to 256 events; `evt_poll` checks event TRB cycle at `evt_idx`, copies 4 dwords, advances index/cycle, updates `ERDP(rt+0x38)=evt_phys + idx*16 + 8` (bit3 EHB) to acknowledge; barrier.
- Event type `(e[3]>>10)&0x3f`: 32 Transfer, 33 Command, 34 Port Status Change. Command event stores 4 dwords, sets `cmd_done=1`. Port event calls `update_ports`.
- Transfer event decode: slot=(e3>>24)&0xff, dci=(e3>>16)&0x1f, code=(e2>>24)&0xff, residual=e2&0xffffff, trb_phys=(e1<<32)|e0. Find endpoint/ring by slot/dci; find index in ring from trb_phys offset; owner entry -> pending index; if invalid/zero ignore. Map completion code to user status: code 1 (success) or 13 (short packet) -> 0; code 6 (STALL) -> 4; code 2/3 -> 12; otherwise 5. Actual = total_len - residual if residual<=total_len else 0. Clear owners and decrement ring used count. Sync pending stores status/actual/code/done; async pushes completion and frees pending slot.
- Completion ring: write at `comp[tail & 127]` fields (req_id,status,actual,code,slot,dci,pad zero), barrier, increment `comp_tail`; if `(tail-head)>=128` increment `comp_dropped` and drop.
- `update_ports`: for i<num_ports read xHCI PORTSC at `caplen+0x400+i*0x10` into `ctl->portsc[i]`; `ctl->mfindex=REG32(rt_off)&0x3fff`.

Command ring:
- 256 TRBs; write at cmd_enq with cycle; if cmd_enq reaches 255, write Link TRB at 255 (`param=cmd_phys|TC|cycle`, then toggle cycle, next enq=0), else increment. Doorbell 0 write 0. Poll command event with `pump_events` up to timeout (default 1000 ms), using generic timer ticks; success code=1 in completion event byte `(evt[2]>>24)&0xff`; slot from `(evt[3]>>24)&0xff`.

Port operations (request `port` is 1-based):
- `port_reset(port)`:
  - read PORTSC; write neutral preserving RO bits `(bit0|bit3|speed bits10-13|bit30)` and RWS bits `(bits5-8|bit9|bits14-15|bits25-27)` plus current change bits (RW1C); wait 2 ms; reread; write neutral | PR(bit4); poll PORTSC until PR clears, pumping events (500 ms timeout); wait 10 ms; reread; write neutral | change bits (CSC17,PEC18,WRC19,OCC20,RC21,PLC22,CEC23) to clear; wait 2 ms; update_ports; return speed=(PORTSC>>10)&0xf? (actual return requires CCS bit0 and PED bit1 set, else error).
- SET_PORT_FEATURE: reject port 0/out of range -> 22; feature 2 -> port_reset (status 0 or 19); other features -> 0.
- CLEAR_PORT_FEATURE: feature 5 -> clear CSC; 6 -> OCC; 7 -> PEC; 1 -> write PORTSC neutral with PED bit2 set (disable attempt) then update; else clear CSC|PEC|OCC|RC.
- GET_PORTS updates cache, status0.
- SET_BUS_STATE feature 5: `USBCMD |= 0x0d`, wait 5 ms; feature 6: `USBCMD &= ~1`, wait 5 ms; status0.
- SHUTDOWN: `USBCMD &= ~1`, wait 5 ms, status0.

Device/endpoint operations:
- `OP_CREATE_DEVICE` request fields: `speed` (0 FS,1 LS,2 HS,3 SS), `route`, `root_port`, `tt_slot`, `tt_port`, `mps` (ED0 max packet). Steps:
  - Enable Slot command -> slot 1..32; if fail status 5.
  - allocate transfer ring for EP0; init ring; device record zero; speed/route/root_port/tt_slot/tt_port; mps0 = q.mps or 8; set EP0 used/type=4/mps/ring.
  - zero output context slot; DCBAA[slot]=output context phys.
  - xHCI speed ID = q.speed+1 (1=FS,2=LS,3=HS,4=SS); maxpkt: if speed>=3 512, speed==2 64, else q.mps or 8.
  - Input context zero 0x440 bytes: add flags dword1=0x3 (slot+EP0); slot ctx dword0=`(route&0xfffff)|(hw_speed<<20)|(1<<27)`; dword1=`(root_port&0xff)<<16`; dword2=`(tt_slot&0xff)|((tt_port&0xff)<<8)`; EP0 ctx dword0=0; dword1=`(4<<3)|(3<<1)|(maxpkt<<16)`; dword2=`ring_phys|1`; dword4=`maxpkt`.
  - Address Device command (TRB type 11) with input ctx phys, slot; wait completion; on fail free ring/slot/disable slot status5; else rsp.result0=slot, status0; log.
- `OP_UPDATE_EP0_MPS`: slot=q.dev, mps=q.mps. Input ctx copy output slot ctx (8 dwords) and output EP0 ctx (8 dwords at input offset +16), add flags=0x2 (EP0 only), clear EP0 state bits (dword0 &= ~7), set EP0 ctx dword1 mps bits `(mps&0x7ff)<<16`; Evaluate Context (TRB type 13) with input phys? xHCI command parameter should input context phys; wait; update device mps/EP0 mps; status.
- `OP_ADD_ENDPOINT`: q.dev, q.dci (2..31), q.ep_type (2 bulk,3 interrupt; maybe 1 iso unsupported), q.mps, q.interval, q.is_hub, q.nports. Validate; if already enabled return 0. Allocate ring/init. EP direction from dci bit0 (1=IN); ring id. Input ctx add flags=`1 | (1<<dci)`; copy output slot ctx; max ctx entries = max(old, dci), update slot ctx dword0 bits27:31; if `is_hub`: set DEV_HUB bit26 dword0, NumberOfPorts bits31:24 in dword1, TT think time=3 bits17:16 dword2; device is_hub/nports. HW endpoint type: base q.ep_type 1..3; if IN (dci odd) add 4; EP ctx index at input ctx + 8*(1+dci): dword0=`(interval&0xff)<<16`; dword1=`((mps&0x7ff)<<16)|((hwtype&7)<<3)|(3<<1)` (CErr=3); dword2=`ring_phys|1`; dword4=`mps&0x7ff`. Configure Endpoint command (TRB type 12) with input ctx phys; on fail free ring/clear ep/status5; else rsp.result0=ring_id, status0.
- `OP_UPDATE_HUB`: q.dev/q.nports; input ctx add slot only flag=1, copy output slot ctx; set DEV_HUB bit26, NumberOfPorts bits31:24 dword1, TT think time=3 bits17:16 dword2; Configure Endpoint (type 12); update; status0.
- Endpoint reset (`OP_RESET_ENDPOINT`): find EP ring/output ctx; read EP ctx state bits0..2 from output context dword0 at `out + 8*dci`. If state==2 (Halted) or 4 (Error): Reset Endpoint command (TRB type 14, slot/dci extra field? command TRB dword3 slot bits27:24 and endpoint id bits20:16) then reinitialize ring and Set TR Dequeue Pointer command (TRB type 16) with `ring_phys|1`, slot, dci in extra field; discard pending on ring. status 0.
- Abort (`OP_ABORT_ENDPOINT`): if EP running (state==1) send Stop Endpoint (type 15, slot/dci); discard pending on ring; reinit ring; Set TR Dequeue Pointer (type16) `ring_phys|1`; status0.
- Disable endpoint (`OP_DISABLE_ENDPOINT`): if ring: if state==1 send Stop Endpoint; discard pending; input ctx add flags=0, drop flag dword0 bit `(1<<dci)`; Configure Endpoint to drop; free ring; clear ep; status0.
- Disable device (`OP_DISABLE_DEVICE`): for all eps discard pending/free rings; Disable Slot command (type 10); clear DCBAA[slot]; zero output ctx/device record; status0.
- Hub update from HCD uses `OP_UPDATE_HUB`.

Transfer submission:
- `OP_SUBMIT_XFER` (bulk/interrupt): validate slot/dci/ep/ring; compute normal TRBs split at 64 KB address boundaries (`max = 0x10000 - (cur_addr & 0xffff)`), each TRB param=buffer address, status=`(chunk_len&0x1ffff)|(td_size<<17)` where td_size is number of remaining packets after this chunk (ceil(remaining/mps) capped 31) for CHAIN TRBs, control=`(1<<10)|(CHAIN if more else IOC)`; zero length one normal TRB with IOC; ring capacity check <=63 usable and used+need<=63 else status12; allocate pending non-sync with req_id, total_len, ring, owner; write TRBs owner=h+1; doorbell slot index with dci; rsp status0; completion later.
- `OP_SUBMIT_CTRL`: request fields dev, mps (or EP0 mps), setup_w0/w1, data_phys/data_len, flags bit0=data_in, status_in, timeout_ms (default 2000). Build on EP0 ring (dci1):
  - Setup TRB (type 2): param 64-bit `(w1<<32)|w0`, status dword=8 (length 8), control=`(2<<10)|IDT(bit6)|((trt&3)<<16)` where trt = data_len ? (data_in?3:2) : 0. No CHAIN/IOC on setup.
  - Data TRBs (if len>0): split at 64KB boundaries; type 3; set DIR_IN bit16 if data_in; length/td fields as normal TD; control has NO CHAIN and NO IOC (known-good requirement; adding CHAIN/ISP can cause STALL on short packet).
  - Status TRB (type4): param 0; status 0; control=`(4<<10)|IOC|(DIR_IN if status_in)`.
  - One doorbell slot/dci1 after all TRBs; pending `sync=1`; wait `done` pumping events until timeout; on timeout send Stop Endpoint, discard pending on ring, reinit ring, Set TR Dequeue Pointer, set `rsp.status=4,actual=0`, return -1. On completion copy pending status/actual/code into rsp; rsp.status = mapped user status (0 success; 4 stall; etc); return 0 if status0 else -1. Log.
- Event completion code mapping as above.

Helper logging: newline-terminated messages with slot/dci/status/code useful for debugging; keep bounded by 32 KB ring.

---

## 6. HCD DLL (`devu-xhci.c`)

Use QNX 6.6 SDK header `<sys/io-usb.h>` for `io_usb_dll_entry_t`, `st_USB_Hc`, `hc_methods_t`, `hc_pipe_methods_t`, `PIPE_FLAGS_*`, `io_usb_self_t`; do not vendor the header. Export `io_usb_dll_entry` (name `"XHCI"`). `device_interest = 0x000C0330`. Tables:
- `hc_methods`: nentries=12: init, shutdown, set_bus_state, dma_malloc=NULL, dma_free=NULL, hc_interrupt=NULL, set_port_feature, clear_port_feature, check_port_status, check_device_connected, get_root_device_speed, get_current_frame.
- `ctrl/int/bulk` pipe tables each point to endpoint_enable, endpoint_disable, transfer_data, transfer_abort, reserved; `isoch` table uses unsupported functions returning 48 (or NULL; must return 48 for isoch URB/enable as contract).
- Capabilities: `CNTL|INTR|BULK|LOW_SPEED|FULL_SPEED|HIGH_SPEED|CHAIN_CTRL|IND_PORT_STATUS|HC_CAP_IND_PORT_STATUS` = observed `0x04002877`. No root-port-change-report cap (so io-usb polls root ports ~100 ms).

Observed HCD-level ABI layouts (32-bit ARM, little-endian; verify against SDK headers when available):
- `st_USB_Hc`: `hc_data` at +132, `hc_methods` at +136, `ctrl_pipe_methods` +140, `int_pipe_methods` +144, `bulk_pipe_methods` +148, `isoch_pipe_methods` +152. Other fields from header: cname, pci_inf, cindex, chid, coid, tid, pdev, Irq, usb_iid, rwlock, num_root_hubs, root_hub_status, AvailableBandwidth, MaxTransferSize, MaxUnalignedTransferSize, buff_alignment_mask, capabilities, ctrl_retry, HFrameumber, ArrayUsbDevices, UsbDevices, dll_hdl.
- `URB_TRANSFER` (100 bytes): +0 flags; +8 status (HCD writes; 0 success, 4 STALL, 12 buffer, 5 other); +28 timeout_ms; +44 buffer physical; +48 length (lower 16 bits used for wLength in setup capture); +52 actual (HCD writes); +56 direction (0x80=IN); +60 bRequest; +64 type bits (bmRequestType>>5); +68 bmRequestType low bits; +72 wValue high byte; +76 wValue low byte; +80 wIndex; +88 callback function pointer.
- `DeviceEntry` (152 bytes): +0 devaddr; +12 speed; +28 parent DeviceEntry*; +32 port (1-based); +44..61 device descriptor; +48 bDeviceClass; +64..119 ED0 (ED0+68 wMaxPacketSize, ED0+84 hcd_data); +136 Hc*; +148 depth; +149 hub nports. Verify signatures against SDK headers; needed constants must be compiled from observed/API contract.
- `ENDPOINT_DESCRIPTOR` (`ED`): +2 bEndpointAddress; +3 bmAttributes; +4 wMaxPacketSize; +6 bInterval; +20 hcd_data.

HCD-host shared support:
- `map_shared`: retry open `/dev/shmem/usb_helper_info` every 25 ms up to 5 s; validate `magic=0x55534242`, `proto=2`, `phys!=0`; `ThreadCtl(_NTO_TCTL_IO,0)`; `mmap_device_memory` size `max(bi.size,0x200000)` at `bi.phys` with `PROT_READ|PROT_WRITE|PROT_NOCACHE`; `g_ctl = g_blk+0x100000`; validate `magic=0x55534237`; wait status READY (2) up to 5 s (25 ms poll), fail on ERR.
- `map_gic`: `ThreadCtl(_NTO_TCTL_IO,0)`; map 0x1000 physical `0xff841000`; store pointer; `cpu_kick()` writes `(2<<16)|15` to GICD offset 0xF00 with barriers.
- `helper_req`: global mutex; wait until `req_state` is not BUSY/PENDING (poll 100 µs, 5 s max); if DONE set IDLE; copy request; barrier; set PENDING; barrier; `cpu_kick()`; poll `REQ_DONE` every 100 µs until `timeout_ms`; copy rsp; barrier; set IDLE; return `rsp.status` (or -1 on timeout). Op timeout values: start 3000 ms, create 5000 ms, others 3000/2000 ms.
- `hc_init`: init mutexes/tables if first call; map_shared; map_gic; set hc fields: cname `"XHCI"`, num_root_hubs=`ctl->num_ports`, root_hub_status=0, AvailableBandwidth=1000, MaxTransferSize=0x00FE0000, MaxUnalignedTransferSize=0x10000, buff_alignment_mask=0, capabilities=0x04002877, ctrl_retry=3, HFrameumber=0, hc_data=hc; send OP_SET_BUS_STATE feature=5 (START); create `completion_thread`; return 0 or 12/19.
- `hc_shutdown`: send OP_SHUTDOWN (2000 ms); stop/join completion thread; return 0.
- `hc_set_bus_state`: accept feature 5/6 else return 0; OP_SET_BUS_STATE.
- `hc_set_port_feature` / `hc_clear_port_feature`: `q.port = port + 1`, `q.feature=feature`; send op; timeout; return status or 5/19.
- `hc_check_port_status`: input/output `*portno_status` is port index (0-based). If invalid -> `*portno_status=0`, return 22. Read cached `CTRL.portsc[port]` and translate: CCS(bit0)->0x1, PED(bit1)->0x2, PR(bit4)->0x10, PP(bit9)->0x100, CSC(bit17)->0x10000, PEC(bit18)->0x20000, PLC(bit22)->0x40000, OCC(bit20)->0x80000, RC(bit21)->0x100000; extra if `(portsc & 3)==1` -> set 0x10000; write result to `*portno_status`; return 0.
- `hc_check_device_connected(hc,port)`: return 0 if CCS bit set else -1.
- `hc_get_root_device_speed(hc,port)`: speed raw `(portsc>>10)&0xf`; if raw 1..4 return raw-1; else 2.
- `hc_get_current_frame`: return `ctl->mfindex & 0x3fff`.

Device/endpoint model in HCD:
- Maintain device table keyed by `DeviceEntry* ddesc` (max 32), fields: used, ddesc, slot, speed, ep0_mps, is_hub, nports, EPS[32]. Maintain endpoint records (allocated per ED) with used/valid/slot/dci/ep_type/mps/last_mps/ed/dev/control state, pointer stored at `ED+20`. Max pending async 128, each with used/canceled/req_id/urb/ed/slot/dci.
- Device geometry helpers (using DeviceEntry offsets):
  - `dci = epnum==0 ? 1 : epnum*2 + (dir_in?1:0)` (EP addresses 0x02 -> DCI4, 0x81 -> DCI3, 0x83 -> DCI7).
  - `effective_ep0_mps(speed,mps)`: speed>=3 ->512; speed==2 ->64; else `mps ? mps : 8`.
  - route: walk from ddesc to root excluding root-port device: if parent==0 or parent's parent==0 stop; else `route=(route<<4)|(dev's port&0xf); route &= 0xfffff; v=parent`.
  - root_port: start v=ddesc; walk up while parent has parent; return `port(v)&0xff` (device under root port has parent=root DeviceEntry whose parent=0; return its port). For direct root device parent=0 ->0.
  - TT: if speed>=2 -> tt=0; else walk ancestors to find HS hub (speed==2) with a parent (i.e., external HS hub? `parent` exists and parent's parent exists); if found `tt_slot=hub_dev.slot`, `tt_port=port of child under hub & 0xff`. (For FS keys under HS hub slot1: tt_slot=1, tt_port=device's port.)
  - interval for endpoint enable: interrupt only (`eptype==3` and bInterval!=0): if speed>1 (HS/SS) -> bInterval-1; else FS/LS: `v=bInterval*8; e=0; while(v>1){v>>=1;e++;}` -> e.
- Endpoint enable:
  - if `ED+20` hcd_data points to existing valid endpoint: if EP0, compute effective mps from ddesc speed and ED wMaxPacketSize; if differs from ep->mps send OP_UPDATE_EP0_MPS and update; return 0. Else send OP_RESET_ENDPOINT; return 0/5. If invalid pointer return 19.
  - if new ddesc: find/alloc device; if new: read speed=rd8(ddesc,12), root_port, route, tt_slot/port; send OP_CREATE_DEVICE with speed/route/root_port/tt_slot/tt_port/mps=rd16(ddesc,68); on success `slot=r.result0`, store dev->speed, ep0_mps=effective(...), is_hub=(rd8(ddesc,48)==9), nports=rd8(ddesc,149). If existing use dev->speed.
  - allocate EP record; if epnum==0: dci=1, mps=effective(speed,mps); if not just created and mps != dev->ep0_mps send OP_UPDATE_EP0_MPS and update; store dev->eps[1], ED+20=ep; return.
  - else dci=dci_for; mps=(ED wMaxPacketSize & 0x7ff) or 8; send OP_ADD_ENDPOINT with dev slot, dci, ep_type=eptype (2 bulk,3 int), mps, interval=calc_interval, is_hub=(rd8(ddesc,48)==9), nports=rd8(ddesc,149); on success store dev->eps[dci], ED+20=ep; update hub info if applicable.
- Endpoint disable: if no hcd_data return 2; if record invalid/free just clear ED+20/free return 0. If dci==1: OP_DISABLE_DEVICE(dev slot), cancel all pending for slot, invalidate/free all dev eps, clear device entry. Else cancel pending slot/dci, OP_DISABLE_ENDPOINT, clear dev eps[dci]. Clear ED+20 and free record. Return 0.
- Control transfer (`ep_type==0`):
  - On `flags & PIPE_FLAGS_TOKEN_SETUP` (1): capture setup: `bm = ((rd32(urb,64)&0xff)*32) | (rd32(urb,56)&0x7f?) | (rd32(urb,68)&0x1f?)` — precise formula used: `bm = (uint8_t)((rd32(urb,64) * 32u) | rd32(urb,56) | rd32(urb,68)); breq = rd32(urb,60)&0xff; wlen = rd32(urb,48)&0xffff; setup_w0 = bm | (breq<<8) | ((rd32(urb,76)&0xff | (rd32(urb,72)&0xff)<<8)<<16); setup_w1 = (rd32(urb,80)&0xffff) | (wlen<<16)`. Store have_setup; reset data fields; return 0. (Verify field bit semantics against io-usb header; this is the known-working capture.)
  - On data stage — when `(flags & 3u)==0` (no setup/status token bits): store `data_phys=(u32)(uintptr_t)buffer`, `data_len=length`, `data_in=(flags&PIPE_FLAGS_TOKEN_IN)?1:0`; return 0.
  - On status stage (`flags & PIPE_FLAGS_TOKEN_STATUS`): call `maybe_update_hub(ep)` first; if `breq==5 && (bm&0x7f)==0 && wlen==0` (SET_ADDRESS): write `URB+8=0`, `URB+52=0`, clear setup state, return 0 (Address Device already assigned slot address). Else build OP_SUBMIT_CTRL q with op=12, dev=slot, dci=1, mps=ep->mps, setup_w0/w1 captured, data_phys/data_len/data_in=flags from data stage, status_in=(flags & PIPE_FLAGS_TOKEN_IN)?1:0, timeout_ms=rd32(urb,28) or 2000 clamp 10000; call helper_req with timeout+3000; on timeout rc<0 write URB status 5, actual 0, clear setup state, return 5; else write URB status=r.status, actual=r.actual, clear setup state, return r.status.
- Async bulk/interrupt:
  - reject if `flags & PIPE_FLAGS_MULTI_XFER` -> return 48.
  - allocate req_id (global increment starting 1, skip 0); add pending {req_id,urb,ED,slot,dci}; build q op=OP_SUBMIT_XFER (11), dev=slot,dci=dci,buf_phys=(u32)(uintptr_t)buffer,len=length,flags=flags,req_id=req_id; helper_req timeout 3000; if fail remove pending and return rc<0?5:r.status; else return 0.
  - Note: `buffer` value is passed as physical address to helper (io-usb provides physical for HCD buffer contract); ensure behavior matches io-usb SDK.
- Completion thread:
  - Loop while running: read `comp_head`, `comp_tail`; process entries; copy then barrier set `comp_head=head+1`; find pending by req_id; if found and not canceled clear used; write `URB+8=c.status`, `URB+52=c.actual`; get callback `cb=rd32(urb,88)`; if cb nonzero call `((void(*)(void*))cb)(urb)` outside pending lock. Every 500 iterations (~1ms each) check log_len; if changed and valid, write `/dev/shmem/helper_via_hcd.log` O_TRUNC; then `usleep(1000)`.
  - Never call callback if canceled/missing.
- `transfer_abort(hc,urb,ED)`: get ep from ED+20; if valid cancel pending slot/dci; send OP_ABORT_ENDPOINT dev slot/dci with 3000ms; return 5 on timeout else r.status.
- `maybe_update_hub(ep)`: if ep->dev is_hub and ddesc and `rd8(ddesc,149)` nonzero and differs from dev->nports: send OP_UPDATE_HUB slot/nports; on success update dev->nports.
- Optional debug: write HCD trace lines to `/dev/shmem/hcd.dbg` with open/append; bounded count (~4000 lines) to avoid unbounded file growth.

---

## 7. Compatibility observations / pitfalls (functional requirements)

- Connect `io-usb 6.6` HCD contract: `hc_interrupt` NULL + no root-change-report capability means io-usb polls root ports about every 100 ms; helper updates cached PORTSC every ~5 ms, so root status is fresh.
- `hc_check_port_status` must synthesize `0x10000` insert when `(PORTSC & 3)==1` (connected not enabled), otherwise io-usb may miss new root device.
- Endpoint context interval encoding: interval goes in Dword0 bits 23:16 (`(interval&0xff)<<16`), not 31:24; wrong placement causes xHCI `COMP_PARAMETER_ERROR (17)` on Configure Endpoint for interrupt endpoints.
- xHCI endpoint type in Dword1 bits5:3 is direction-aware: 1=isoc OUT,2=bulk OUT,3=int OUT,4=control,5=isoc IN,6=bulk IN,7=int IN; for IN add 4 to type.
- Hub slot context needs DEV_HUB bit26, NumberOfPorts bits31:24 dword1, TT think time=3 bits17:16 dword2; hub descriptor nports is not yet in `DeviceEntry+149` during initial endpoint enable; after it appears, send Configure Endpoint with add-slot-only (OP_UPDATE_HUB) before next control transfer.
- Control setup capture happens on TOKEN_SETUP because io-usb zeroes `URB[12]`/wLength before status stage; preserve wLength from URB+48 & 0xffff. Emulate SET_ADDRESS as success/no-op.
- Control TD known-good structure: Setup TRB type2 with IDT+TRT, no CHAIN/IOC; data TRB type3 (DIR_IN when IN), without CHAIN/ISP; status TRB type4 IOC + DIR_IN when status-in; one doorbell after all. Adding CHAIN/ISP on data stage caused STALL on short packet GET_DESCRIPTOR(18).
- FS/LS devices behind HS hub require TT fields (`tt_slot`, `tt_port`) in slot context; route string built from parent chain.
- GIC ID 175 legacy INTx route: configure CPU1 target and level; HCD wake SGI15 (`GICD_SGIR=(2<<16)|15`); helper must not rely on exception vectors; `WFI` with IRQ masked wakes on pending IRQ; clear xHCI interrupt by writing `IMAN=3` (IP RW1C + IE), drain event ring and EOI GIC.
- Avoid busy-spinning core1: main loop must sleep in WFI; time base for 5ms port refresh uses ARM generic timer `CNTVCT` (54 MHz tick).
- Completion/error mapping: xHCI completion code 1 and 13 are success/short; 6 -> STALL (4); 2/3 -> 12; all other errors -> 5.
- Bulk data transfers may complete with short packet; abort/timeout must Stop Endpoint + reinit ring + Set TR Dequeue Pointer and discard pending. Hub driver may send CLEAR_FEATURE(ENDPOINT_HALT) after abort; HCD endpoint_enable may be called again to reset endpoint.
- io-usb hub driver does not clear externally induced external hub `C_PORT_RESET` change bit; physical hotplug (`C_PORT_CONNECTION`) works normally. Do not depend on software `usbtest reset` for re-enumeration; clear feature 20 manually if tested.
- Test client (optional, compiled separately with libusbdi):
  - `usbd_connect_parm`: path `/dev/io-usb/io-usb`, `vusb=0x0110`, `vusbd=0x0101` for QNX 6.6 (0x0101 alone returns 275 EPROGMISMATCH).
  - Attach to devices: wildcard `usbd_device_instance_t` (memset 0xff, set path=0, devno) works for keys; hub attach needs connect flag `USBD_CONNECT_FLAG_USB_HUB_ATTACH=0x20000000`.
  - Keys are 1bc0:0055 with EP 0x02 bulk OUT, 0x81 bulk IN, 0x83 interrupt IN; hub 2109:3431 port1-4.
  - `libusbdi.so.2` required at runtime (`LD_LIBRARY_PATH`).
- On QNX 6.6 compilation of test/C++ helpers (not needed for HCD): GCC 4.7.3 needs `-std=gnu++11`, `-D_GTHREAD_USE_MUTEX_INIT_FUNC`, `std::make_unique`/`to_string`/`snprintf` compat; not part of clean HCD/helper sources.

---

## 8. Acceptance criteria

Built from clean-room sources only and tested on RP4 QNX 6.6 image:
1. Helper starts on core1, reports READY; `/dev/shmem/usb_helper_ready` contains `magic=55534237 proto=2 ... ports=5`.
2. `pidin` shows qstart, usbhost, io-usb; `/dev/shmem/io-usb.out` empty; `/dev/io-usb/io-usb` and `/dev/io-usb/devu-xhci.so` exist.
3. `usb -v` shows `USB 0 (XHCI)`, hub `2109:3431` (4 ports), four `1bc0:0055` Senseshield keys at addresses 2..5 on hub ports 1..4.
4. Control transfers complete (descriptor/string requests), bulk test: OUT 64 completes with actual 64; short IN packet returns actual 14; timeout/abort/recovery works without hanging.
5. Physical unplug/replug of a key produces hub interrupt completion, `ep_disable`, disable device, re-enumeration and device reappears in `usb -v`.
6. Helper sleeps in WFI when idle (no busy loop); xHCI IRQ on GIC ID175 and HCD SGI15 wake it.
7. No QNX SDK files, binaries, headers, third-party SDK/test data/keys/logs in clean repository; only clean-room source/spec/build scripts.

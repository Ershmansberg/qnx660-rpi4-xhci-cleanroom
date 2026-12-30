# QNX 6.6 Raspberry Pi 4 USB xHCI Clean-Room Stack

Clean-room USB stack for QNX Neutrino 6.6 on Raspberry Pi 4 (BCM2711 + VL805 xHCI):
a freestanding ARM32 xHCI helper running on core1 behind an LPAE MMU block, a QNX
`usbhost` loader/memory holder, a QNX `io-usb` HCD DLL (`devu-xhci.so`), a BCM2711
PCIe RC + VL805 bring-up utility (`pcie66`), and an optional `usbtest` client.

Implemented from scratch from `CLEANROOM_SPEC.md` using public USB 2.0 / xHCI and
BCM2711/VL805 documentation plus QNX 6.6 SDK headers and libraries for compilation.
No QNX SDK files, binaries, vendor firmware, keys, logs, or test data are included.

## Components

- `src/rpi4_usb_shared.h` — shared ABI between HCD and helper (control block, request/response, completion ring, device info).
- `src/usb_helper_start.S`, `src/usb_helper.ld`, `src/usb_helper.c` — freestanding ARM32 helper: HYP-to-SVC drop, LPAE page tables, GIC ID175/SGI15, WFI idle loop, xHCI command/event/transfer rings, control/bulk/interrupt transfers, abort/reset/disable, hub/TT support.
- `src/usbhost.c` — allocates 2 MB aligned DMA block from `/memory/below4G`, builds LPAE tables, loads `usbhelper.bin`, releases core1 through the ARM stub mailbox, publishes helper status/logs.
- `src/devu-xhci.c` — QNX 6.6 `io-usb` HCD DLL: control, bulk and interrupt pipes; port status translation; completion thread; abort/recovery; shared-memory mailbox to the core1 helper.
- `src/pcie66.c` — BCM2711 PCIe root complex bring-up, outbound/inbound/MSI windows, root bridge setup, VL805 BAR/command programming and VideoCore mailbox firmware reset.
- `src/usbtest.c` — libusbdi test client: control enumeration check, bulk OUT 64, short bulk IN 14, pending-IN abort and recovery.

## Build

Requirements:
- QNX SDP 6.6 with `armle-v7` target and `arm-unknown-nto-qnx6.6.0eabi-gcc`;
- PowerShell 5+.

```powershell
# Build usbhelper.bin, usbhost, pcie66, devu-xhci.so and usbtest
.\build-cleanroom.ps1 -SdkRoot C:\qnx660 -SkipIfs
```

To also build a local test IFS, provide a QNX 6.6 staging directory and IFS build
template (non-USB files prepared by your board image build):

```powershell
.\build-cleanroom.ps1 -SdkRoot C:\qnx660 -BaseStage <stage_dir> -IfsBuildFile <rpi4-66.build>
```

Build outputs go to `out/` (ignored by git): raw `usbhelper.bin`, static `usbhost`,
static `pcie66`, shared `devu-xhci.so` (ARM EABI, `/usr/lib/ldqnx.so.2`), `usbtest`,
and optional test IFS.

## Architecture

```text
QNX io-usb (core0)
  -> devu-xhci.so HCD DLL
       -> 2 MB shared block (non-cached) <-> usb_helper.c (core1)
            -> xHCI MMIO (VL805 BAR0) / GIC ID175 (INTx) / SGI15 (HCD kick)
            -> command/event/transfer rings, DCBAA, device contexts
       -> libusbdi clients (usb, usbtest, vendor apps)
```

- PCIe RC maps CPU `0x600000000` to PCI `0xf8000000` (64 MB) for VL805 BAR0.
- Helper runs on core1, uses GIC ID175 for VL805 legacy INTx and SGI15 for HCD requests.
- When idle the helper executes `WFI`; there is no busy polling.

## Verified on hardware

Tested on Raspberry Pi 4 running QNX Neutrino 6.6 (`armle-v7`):

- helper READY: `ready magic=55534237 proto=2 phys=... ports=5`;
- `usb -v`: `USB 0 (XHCI)` + hub `2109:3431` + four `1bc0:0055` keys (addresses 2–5);
- bulk OUT 64 bytes: actual 64; bulk IN short packet: actual 14 bytes;
- abort/timeout of pending bulk IN and recovery OUT 64;
- physical key unplug/replug: hub interrupt completion, endpoint disable, device disable/re-enumeration, all keys visible again;
- idle core1 in `WFI`, wakeups via xHCI interrupt and SGI15 confirmed by active requests/hotplug.

## Limitations

- Isochronous endpoints are not supported (`endpoint_enable` returns 48).
- `hc_interrupt` is not used; io-usb polls root port status and helper updates cached PORTSC on events.
- Fixed 32-bit QNX 6.6 `DeviceEntry` / `ED` / `USB` ABI offsets.
- Helper is single-threaded bare-metal code; `usbhost` must stay alive to hold DMA memory.

## License

TBD by repository owner.

---

# QNX 6.6 Raspberry Pi 4: USB xHCI clean-room стек

Clean-room реализация USB для QNX Neutrino 6.6 на Raspberry Pi 4 (BCM2711 + VL805 xHCI):
freestanding ARM32 xHCI helper на core1 за LPAE-MMU, QNX `usbhost` (держатель DMA-памяти),
HCD DLL `devu-xhci.so` для `io-usb` 6.6, утилита инициализации PCIe RC и VL805 `pcie66`
и опциональный тестовый клиент `usbtest`.

Код написан с нуля по `CLEANROOM_SPEC.md` с использованием публичных спецификаций
USB 2.0 / xHCI и документации BCM2711/VL805, а также заголовков/библиотек QNX 6.6 SDK
для сборки. В репозиторий не входят файлы QNX SDK, бинарники, прошивки, ключи,
логи и тестовые данные.

## Компоненты

- `src/rpi4_usb_shared.h` — общий ABI HCD и helper (управляющий блок, запрос/ответ, кольцо завершений, информация об устройствах).
- `src/usb_helper_start.S`, `src/usb_helper.ld`, `src/usb_helper.c` — freestanding ARM32 helper: переход HYP→SVC, LPAE-таблицы, GIC ID175/SGI15, WFI в простое, command/event/transfer rings xHCI, control/bulk/interrupt, abort/reset/disable, поддержка hub/TT.
- `src/usbhost.c` — выделяет выровненный 2 МБ DMA-блок из `/memory/below4G`, строит LPAE-таблицы, загружает `usbhelper.bin`, запускает core1 через mailbox ARM stub, публикует статус и логи helper.
- `src/devu-xhci.c` — HCD DLL для `io-usb` QNX 6.6: control/bulk/interrupt pipe, трансляция статуса портов, поток completions, abort/recovery, mailbox-обмен с helper на core1.
- `src/pcie66.c` — инициализация PCIe root complex BCM2711, outbound/inbound/MSI окна, root bridge, настройка BAR/command VL805 и сброс прошивки через VideoCore mailbox.
- `src/usbtest.c` — тестовый клиент libusbdi: control-перечисление, bulk OUT 64, short bulk IN 14, abort зависшего IN и recovery.

## Сборка

Требования:
- QNX SDP 6.6 с таргетом `armle-v7` и компилятором `arm-unknown-nto-qnx6.6.0eabi-gcc`;
- PowerShell 5+.

```powershell
# Собрать usbhelper.bin, usbhost, pcie66, devu-xhci.so и usbtest
.\build-cleanroom.ps1 -SdkRoot C:\qnx660 -SkipIfs
```

Для сборки локального тестового IFS нужно дополнительно указать staging-каталог
QNX 6.6 (не-USB файлы, подготовленные вашей сборкой образа) и шаблон IFS:

```powershell
.\build-cleanroom.ps1 -SdkRoot C:\qnx660 -BaseStage <stage_dir> -IfsBuildFile <rpi4-66.build>
```

Результаты сборки кладутся в `out/` (игнорируется git): raw `usbhelper.bin`, статический `usbhost`,
статический `pcie66`, разделяемый `devu-xhci.so` (ARM EABI, `/usr/lib/ldqnx.so.2`), `usbtest`
и опциональный тестовый IFS.

## Архитектура

```text
QNX io-usb (core0)
  -> devu-xhci.so HCD DLL
       -> общий 2 МБ блок (non-cached) <-> usb_helper.c (core1)
            -> xHCI MMIO (VL805 BAR0) / GIC ID175 (INTx) / SGI15 (kick от HCD)
            -> command/event/transfer rings, DCBAA, контексты устройств
       -> клиенты libusbdi (usb, usbtest, приложения)
```

- PCIe RC отображает CPU `0x600000000` на PCI `0xf8000000` (64 МБ) для BAR0 VL805.
- Helper работает на core1, использует GIC ID175 для legacy INTx VL805 и SGI15 для запросов HCD.
- В простое helper выполняет `WFI`; активного polling нет.

## Проверено на железе

Проверено на Raspberry Pi 4 под QNX Neutrino 6.6 (`armle-v7`):

- helper READY: `ready magic=55534237 proto=2 phys=... ports=5`;
- `usb -v`: `USB 0 (XHCI)` + хаб `2109:3431` + 4 ключа `1bc0:0055` (адреса 2–5);
- bulk OUT 64 байта: actual 64; bulk IN short packet: actual 14 байт;
- abort/timeout зависшего bulk IN и recovery OUT 64;
- физическое переподключение ключа: hub interrupt completion, disable endpoint, disable/enumerate device, все ключи снова видны;
- простой core1 в `WFI`, пробуждение по прерыванию xHCI и SGI15 подтверждено запросами/hotplug.

## Ограничения

- Isochronous endpoints не поддерживаются (`endpoint_enable` возвращает 48).
- `hc_interrupt` не используется; io-usb опрашивает статус корневых портов, helper обновляет кэш PORTSC по событиям.
- Фиксированные 32-битные смещения структур QNX 6.6 `DeviceEntry` / `ED` / `USB`.
- Helper — однопоточный bare-metal код; `usbhost` должен оставаться жив, удерживая DMA-память.

## Лицензия

Определяется владельцем репозитория.

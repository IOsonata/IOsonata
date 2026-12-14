# IOsonata Documentation

This directory contains the current IOsonata architecture, development workflow and implementation references.

## Documentation precedence

Use the following order when documents differ:

1. current source and public headers;
2. current architecture documents under [`architecture/`](architecture/);
3. current workflow and usage documents in this directory;
4. the December 2025 *Beyond Blinky* publication snapshot.

The book remains useful for the object-design model and historical background, but it is not the current setup or project-workflow guide.

## Start here

1. [Project README](../README.md): project scope, precompiled-library model, benchmarks and hardware references.
2. [Getting Started](getting-started.md): install IOcomposer, build an MCU library, open an example, flash and debug.
3. [Quick Reference](quick-reference.md): commands, project actions and common configuration examples.
4. [Buzzer User Guide](buzzer.md): continuous tones, note/tempo melodies, sound effects and PWM-backed audio output.
5. [USB User Guide](usb-user-guide.md): build, configure and test the supported USB device functions.
6. [FAQ](FAQ.md): concise answers about the architecture, target projects and build model.
7. [Supported Targets](supported-targets.md): MCU support, implementation limits, hardware-validation baselines and target-status rules.
8. [Dependencies](dependencies.md): tool, SDK and optional-library boundaries.
9. [RISC-V TaktOS integration](../RISCV/README.md): architecture/ISA selection, mandatory target data and validation status.

## User guides

| Topic | Guide |
|---|---|
| Firmware updates | [USB recovery and BLE OTA](dfu-user-guide.md) |
| Bluetooth | [Bluetooth](bluetooth-user-guide.md) |
| USB device classes | [USB](usb-user-guide.md), [nRF54LM20 USBHS](usb-nrf54lm20x.md) |
| Internal and serial memory | [NVM](nvm-user-guide.md) |
| Persistent settings and BLE bonds | [NVM records](nvm-user-guide.md#nvm-records) |
| SD cards over SPI or SD/MMC | [SD cards](sdcard-user-guide.md) |
| External SDRAM | [SDRAM](sdram-user-guide.md) |
| PWM sound | [Buzzer](buzzer.md) |
| I2S and codec audio | [nRF5340 Audio DK](nrf5340-audio-dk.md) |
| GPIO SPI master | [Software SPI](spi_soft.md) |
| TCP/UDP, TLS, MQTT and CoAP | [Networking](networking.md), [protocol examples](network-protocol-examples.md) |
| Power management | [nPM1300](npm1300.md) |
| Displays | [SSD1315](display/ssd1315.md), [touch](display/touch.md) |

Use matching library and application configurations. Public layout changes in
0.13 require rebuilding both, including applications using USB HID or MSC.

## Architecture

### [Architecture overview](architecture/README.md)

Defines:

- the MCU-centric precompiled-library model;
- application-owned board configuration;
- `Device` and `DeviceIntrf`;
- generic and target separation;
- linker-selected code;
- static-memory and real-time rules;
- bare-metal and RTOS independence.

### [IOcomposer workflow](architecture/iocomposer-workflow.md)

Describes how to build one MCU library, create or open an application, supply `board.h`, and link the selected Debug or Release library.

### [DeviceIntrf implementer notes](architecture/devintrf-implementer-notes.md)

Documents the C-level interface state, wrapper ownership, transfer sequencing, return values, events, enable reference counting and target-owned transfer limits.

### [Device inheritance and polymorphic composition](architecture/device-composition.md)

Documents behavioural inheritance, shared virtual `Device` state, multi-function devices, independent devices in one package, configuration-driven variation and object composition.

## NVM and storage

- [NVM User Guide](nvm-user-guide.md): geometry, linker regions, internal and
  external memory, deferred operations, block/filesystem integration and tests.
- [SD Card User Guide](sdcard-user-guide.md): SPI and SD/MMC setup, sector access
  and the supplied card test.
- [SDRAM User Guide](sdram-user-guide.md): controller setup, timing configuration
  and the external-memory test.
- [NVM architecture](architecture/nvm.md): device/transport ownership,
  completion state, controller ports and sector adaptation.
- [Record access](architecture/nvm.md#record-access) explains wear leveling
  and recovery. [Save a setting](nvm-user-guide.md#saving-an-application-setting)
  or run [NvmRecordDemo](nvm-user-guide.md#nvmrecord-hardware-test).

## Bluetooth

### [Bluetooth User Guide](bluetooth-user-guide.md)

Covers stack selection, initialization, advertising, scanning, connections,
GATT, BtIntrf, pairing, bond persistence, periodic advertising, static memory,
HCI transports, RTOS integration and testing.

### [Bluetooth architecture](architecture/bluetooth.md)

Explains application, host, controller and vendor-port boundaries, per-link
state, optional feature linking, storage ownership and event dispatch.

## Audio

### [Buzzer User Guide](buzzer.md)

Covers the PWM-backed buzzer audio device, application-owned pin configuration,
named musical notes and lengths, tempo-driven nonblocking melodies, named and
custom sound effects, service timing, silence behavior and BuzzerDemo
validation status. PWM itself remains a general-purpose core peripheral.

## USB

### [USB architecture](architecture/usb.md)

Documents the USB core, `UsbIntrf`, class/function allocation, FIFO and DMA ownership, endpoint lifecycle, and controller-port boundary.

### [USB User Guide](usb-user-guide.md)

Shows how to build, configure and test CDC ACM, custom Bulk, HID, Mass Storage,
Interrupt, Isochronous and composite stress examples, with HCI transport guidance. It includes the common initialization
lifecycle, static-storage rules, host-runner commands, reconnect behavior and
troubleshooting.

## Source references

Read architecture and implementation together:

- `include/device_intrf.h` and `src/device_intrf.cpp`;
- `include/device.h` and `src/device.cpp`;
- the complete generic subsystem;
- every affected target implementation;
- at least one working example and the relevant tests.

Reusable example source is under [`../exemples/`](../exemples/). Buildable target projects are under each MCU target and normally reference the shared source rather than copying it.

## Beyond Blinky

Human readers can [download the free edition or buy the complete book on Leanpub](https://leanpub.com/beyondblinky).

The repository keeps a [December 2025 publication notice](beyond_blinky_free_edition.md) and the [dated machine-readable extraction](beyond_blinky_free_edition_2025_raw.md) for search and RAG indexing.

Current architecture and workflow documents take precedence when procedures, tools or repository organization differ from the published edition.

## Documentation maintenance

- Do not create a second positioning document that repeats the root README.
- Keep tutorials, quick-reference material and architecture rules in separate files.
- Use real repository paths and current public APIs.
- IOcomposer is the official IDE. Current migrated IOsonata managed-build projects use `ioc/`; show an `Eclipse/` path only when it is still the actual repository path for an unmigrated target, an external dependency or dated historical material.
- Classify MCU support from implemented startup, GPIO, UART and timer drivers; record optional-peripheral limits separately.
- Update hardware-validation status only with a named board and recorded hardware result.
- Do not retain an implementation or validation matrix without clear ownership and current evidence.
- Do not embed proposed scripts, workflows or README fragments inside user documentation.
- Keep dated publications clearly separated from current repository instructions.

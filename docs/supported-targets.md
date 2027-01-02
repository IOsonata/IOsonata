# Supported MCUs

IOsonata provides MCU drivers, portable device drivers and application examples
for the targets below. Nordic is the most developed and most complete MCU
family in IOsonata, with extensive Bluetooth, peripheral, sensor, storage and
RTOS application support. STM32F0, STM32L4 and SAM4LC also have established
hardware use. Each family section describes what its ports actually provide.

The initial inventory at `c505b73` was updated for the prerelease work through
[`a0d9865f`](https://github.com/IOsonata/IOsonata/commit/a0d9865fe629e624c8c8c233503c3f18a77c6a7c).
The tables list implementations, example projects and test results.
Build results apply to the revisions and configurations listed below.

## Reading the tables

The tables distinguish implemented features, supplied examples and validation.
A peripheral can be implemented without a recorded board test; a project can
also need integration work even when its driver exists. Named examples show
how the code is used, rather than implying that every example was rebuilt in
this documentation review.

- **Supported**: startup, GPIO, UART and IOsonata timers are implemented.
  This is the entry requirement for a port, not a description of its full
  capabilities. Read the peripheral and example columns for those.
- **Project integration incomplete**: an implementation exists but required
  files are missing from the supplied project.
- **Partial or incomplete port**: the row identifies the implemented pieces
  and the work still required.
- **Hardware validated**: maintainer-confirmed use on hardware. The recorded
  results identify the functions exercised.
- **Build/model tested**: compiler, linker or host register tests; hardware
  validation is listed separately.

Portable sensor, display, storage, protocol and software crypto drivers can be
used through the interfaces available on each MCU. For example, the
[environmental sensor application](../exemples/sensor/env_tph_demo.cpp) selects
I2C or SPI for the same sensor object. A generic driver in a library project
does not imply that every MCU peripheral needed by that driver is implemented.

Board pin assignments belong in the application's `board.h`. Timer device
numbers are virtual indices, not hardware timer numbers; shared ARM SysTick
support is separate from the MCU-specific timers listed here.

The [LVGL library target table](lvgl-mcu-libraries.md) lists the MCUs with
room for the full benchmark and describes the application memory requirements.

## Nordic

The nRF52832, nRF52840, nRF54L15 and nRF54LM20 ports are actively developed
and used on hardware. Their libraries and examples cover substantially more
than startup and timing, including complete applications using Bluetooth,
serial interfaces, portable device drivers and schedulers. Capabilities differ
by MCU and selected radio stack.

| MCU / core | Implemented peripherals and services | Application examples | Status and validation |
|---|---|---|---|
| [nRF52832](../ARM/Nordic/nRF52/nRF52832/lib/ioc/) | GPIO, UART/UARTE, I2C, SPI, RTC/TIMER, PWM, SAADC, analog comparator, PDM microphone capture, NFC target frames, internal NVM, RNG and Bluetooth | [Examples](../ARM/Nordic/nRF52/nRF52832/exemples/): BLE advertising/scanning and UART bridges, I2C/SPI master/slave, ADC, PWM, environmental/motion sensors, [LVGL animation and dual-panel stress](nrf52-lvgl.md), displays, EEPROM/flash/filesystems, FreeRTOS and TaktOS | Mature, extensive port; established BLE, UART, sensor and low-power hardware use. |
| [nRF52840](../ARM/Nordic/nRF52/nRF52840/lib/ioc/) | GPIO, UART/UARTE, I2C, SPI/QSPI, RTC/TIMER, PWM, SAADC, comparator, PDM, NFC target frames, NVM, RNG, CC3xx crypto, Bluetooth and native full-speed USB device, signed firmware update | [Examples](../ARM/Nordic/nRF52/nRF52840/exemples/): BLE, sensors/displays, [LVGL benchmark and dual-panel stress](nrf52-lvgl.md), flash/filesystems, PDM capture, QSPI, UART/SLIP, CDC, HID, bulk, interrupt, ISO, MSC and composite USB; bare metal and RTOS; DfuBoot and BleOta | Mature, extensive port; recorded bare-metal and TaktOS composite USB endurance runs; native USB and BLE signed DFU validated on IBK-NRF52840. |
| [nRF54L15](../ARM/Nordic/nRF54/nRF54L15/lib/ioc/) | GPIO, UART/UARTE, I2C, SPI, GRTC/TIMER, PWM, NVM, RNG, CRACEN crypto, NFC target frames and Bluetooth | [Examples](../ARM/Nordic/nRF54/nRF54L15/exemples/): BLE advertising/scanning, periodic advertising/sync, UART BLE peripheral/central, UART/SLIP PRBS, PWM, timers and TaktOS | Mature, actively developed port; established UART/Bluetooth and TaktOS hardware use. I2C/SPI modes and validation are noted below. |
| [nRF54LM20A](../ARM/Nordic/nRF54/nRF54LM20A/lib/ioc/), [nRF54LM20B](../ARM/Nordic/nRF54/nRF54LM20B/lib/ioc/) | Shared nRF54L GPIO, UART, I2C, SPI, timers, PWM, NVM, crypto, NFC and Bluetooth support, plus native high-speed USB device | Examples for [A](../ARM/Nordic/nRF54/nRF54LM20A/exemples/) and [B](../ARM/Nordic/nRF54/nRF54LM20B/exemples/): nRF54L serial/BLE applications, USB/BLE bridges, CDC, HID, bulk, interrupt, ISO, MSC and composite USB, including TaktOS | Extensive port; recorded bare-metal and TaktOS high-speed USB composite runs. Use the target of the chip on the board. |
| [nRF5340 application core](../ARM/Nordic/nRF53/nRF5340_App/lib/ioc/) | GPIO, UART, I2C, SPI/QSPI, RTC/TIMER, PWM and PDM; application-core startup and shared-peripheral interrupt dispatch. The Audio DK library also includes CS47L63, nPM1100 and INA230/INA231-compatible device drivers; SD uses the generic SDCard layer. | [Examples](../ARM/Nordic/nRF53/nRF5340_App/exemples/): I2C/SPI master/slave, UART TX/RX PRBS, SLIP, retargeting and timers | Supported MCU port. Audio DK Release playback, microphone capture and I2S restart recovery are hardware validated; codec access exercises SPIM4. SD probing and other SPIM4 modes remain unverified. See [Audio DK devices](nrf5340-audio-dk.md). |
| [nRF5340 network core](../ARM/Nordic/nRF53/nRF5340_Net/lib/ioc/) | GPIO, UART, I2C, SPI, RTC/TIMER and RNG; separate network-core startup and dispatch | [Examples](../ARM/Nordic/nRF53/nRF5340_Net/exemples/): UART PRBS, timers and BLE projects | Supported MCU drivers. BLE example presence does not establish a validated inter-core radio application. |
| [nRF9160](../ARM/Nordic/nRF91/nRF9160/lib/ioc/) | GPIO, UART, I2C, SPI, RTC/TIMER, PWM, SAADC, watchdog, NVM, RNG/CC3xx, modem IPC, LTE, sockets and GNSS | [Examples](../ARM/Nordic/nRF91/nRF9160/exemples/): modem information, LTE UDP with bare metal/TaktOS, GNSS fixes, ADC, NVM, watchdog and crypto | Hardware tested: `LteModemInfo` modem initialization/AT replies and `LteUdpTaktOS` LTE-M registration with a successful UDP echo. GNSS needs modem firmware 1.3.4 or newer (revision 2 silicon); revision 1, limited to firmware 1.2.8, has no GNSS. |
| [nRF91x1](../ARM/Nordic/nRF91/nRF91x1/lib/ioc/) | Shared nRF91 peripheral, LTE/socket and GNSS implementations | [Examples](../ARM/Nordic/nRF91/nRF91x1/exemples/): LTE/GNSS, ADC, NVM, watchdog, crypto, I2C/SPI, EEPROM, environmental sensors, PWM, UART/SLIP and timers | Hardware tested on nRF9161: `LteUdpTaktOS` LTE-M registration and UDP echo confirmed by the maintainer. Debug/Release currently select `NRF9120_XXAA`. Select and verify the intended part and modem firmware. |
| [nRF52805](../ARM/Nordic/nRF52/nRF52805/lib/ioc/), [nRF52810](../ARM/Nordic/nRF52/nRF52810/lib/ioc/) | Shared nRF52 startup, GPIO, UART, I2C, SPI, RTC/TIMER, RNG and Bluetooth sources | Blinky and DFU projects in each target directory | RTC/TIMER drivers included in both library projects. Timer compile/link checks pass for both MCUs; hardware validation is pending. |
| nRF54H20 [application](../ARM/Nordic/nRF54/nRF54H20/nRF54H20_App/lib/ioc/), [network](../ARM/Nordic/nRF54/nRF54H20/nRF54H20_Net/lib/ioc/) and [RISC-V](../RISCV/Nordic/nRF54/nRF54H20/lib/ioc/) | Application and network libraries: startup, GPIO (application core) and software crypto; RISC-V: skeleton project | See [H20 development notes](../ARM/Nordic/nRF54/nRF54H20/README.md) | Deferred until the chip is available. The application and network libraries build against nrfx v4; not run on hardware. Incomplete ports: UART and timer drivers, peripheral pin routing, secure domain entropy, NRFS USB, MPSL and inter-core HCI work remains. The RISC-V project has no MCU sources and the installer library build skips it. |
| [nRF7120 and nRF7120E](../ARM/Nordic/nRF71/nRF7120x/lib/ioc/) | Startup, GPIO, UART/UARTE, I2C and SPI master/slave, GRTC and TIMER, HF and LF clock requests, Standby, System OFF, pin wake, GPREGRET and RAM retention, MRAM through NvmMcuIntrf, SAADC, PWM20 through PWM22, WDT30 and WDT31, PDM20 and PDM21, CRACEN Lite RNG, AES and P-256 ECDH, BLE with the IOsonata HCI host and Nordic SDC, USBHS device, [Wi-Fi station](networking.md#nrf71-wi-fi), soft SPI and LVGL display drivers | [Examples](../ARM/Nordic/nRF71/nRF7120x/exemples/) include Blinky, CoreClockTest, CorePowerTest, TimerTest, UartPrbsTxTest, UartLoopbackTest, I2CScan, I2CMasterSlave, SPIMasterSlave, NvmDemo, NvmRecordDemo, [AdcDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/AdcDemo/), [PwmDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/PwmDemo/), [WdtDemo](../ARM/Nordic/nRF71/nRF7120x/exemples/WdtDemo/), [PdmMicLevel](../ARM/Nordic/nRF71/nRF7120x/exemples/PdmMicLevel/), [CryptoTest](../ARM/Nordic/nRF71/nRF7120x/exemples/CryptoTest/) and LvglDisplay | nRF7120E managed builds and core register tests passed. Bus, [MRAM](nvm-user-guide.md#nrf7120-dk-mram), SAADC, PWM, watchdog, PDM and CRACEN Lite register tests passed on nRF7120 and nRF7120E. [BLE examples and DK checks](../ARM/Nordic/nRF71/nRF7120x/exemples/BleAdvertiser/) cover advertising, scanning, UART with and without TaktOS, periodic advertising, synchronization, security, BleTestDut and [signed updates](../ARM/Nordic/nRF71/nRF7120x/exemples/BleOta/). All ten BLE examples and DfuBoot passed startup checks on the register model for both parts. Hardware checks and delay measurements are pending. See the [power and clock notes](architecture/core-power-clock-ports.md#nrf7120-power-and-clock-port-014). |

### Nordic implementation details

The shared [UART](../ARM/Nordic/src/uart_nrfx.cpp),
[I2C](../ARM/Nordic/src/i2c_nrfx.cpp) and
[SPI](../ARM/Nordic/src/spi_nrfx.cpp) drivers provide actual transfer paths,
including UART FIFO/DMA operation and bus master/slave support where the
selected MCU has those controllers. I2C and SPI masters return the byte count
when the transfer finishes. With `bIntEn` set, the master waits for the
interrupt. Otherwise it polls the peripheral events.

The [PWM driver](../ARM/Nordic/src/pwm_nrfx.cpp) keeps the duty percentage
when the frequency changes. Edge and center modes use the same compare
calculation. The nRF54L and nRF71 EasyDMA registers count bytes. On nRF52,
nRF53 and nRF91 the sequence count is in 16-bit values. See the
[nRF7120 DK pin assignments and board check](../ARM/Nordic/nRF71/nRF7120x/exemples/PwmDemo/).

The [watchdog driver](../ARM/Nordic/src/wdt_nrfx.cpp) supports two independent
watchdogs on nRF71 and one per application on nRF52, nRF53 and nRF91. Each
has eight hardware reload channels. When taking over a running watchdog,
the driver maps logical channels to its enabled reload registers in order.
See the [nRF7120 DK watchdog check](../ARM/Nordic/nRF71/nRF7120x/exemples/WdtDemo/).

The [nRF71 USBHS driver](../ARM/Nordic/nRF71/src/usb_nrf71.cpp) controls
VREGUSB and the 24 MHz PHY clock. It shares the endpoint and DMA code with
nRF54LM20x. The [nRF7120 DK USB examples](../ARM/Nordic/nRF71/nRF7120x/exemples/UsbCdcLoopback/)
build for nRF7120 and nRF7120E. Full-speed and high-speed CDC loopback
passed in the register model. Board tests are pending.

The [nRF71 Wi-Fi examples](networking.md#nrf71-wi-fi) passed scan, WPA2,
frame transfer, DHCP and reconnect checks with simulated firmware and
network peers on nRF7120 and nRF7120E. HTTP, CoAP and MQTT over TCP and
TLS 1.3 resumed after an address change. Wi-Fi board checks are pending.

The [nRF71 PDM driver](../ARM/Nordic/nRF71/src/pdm_nrf71.cpp) assigns PDM20
and PDM21 in order. Each uses its own pins and FIFO. EasyDMA counts bytes
and the driver reports completed blocks in 16-bit samples. The
[nRF7120 DK microphone example](../ARM/Nordic/nRF71/nRF7120x/exemples/PdmMicLevel/)
uses an external microphone on P1.04 and P1.05.

The [nRF52, nRF53 and nRF91 PDM driver](../ARM/Nordic/src/pdm_nrfx.cpp)
captures microphone blocks into a FIFO. The [NFC driver](../ARM/Nordic/src/nfct_nrfx.cpp) handles target-mode
frames. These are distinct from the unfinished
[I2S transfer implementation](../ARM/Nordic/src/i2s_nrfx.cpp), which is not
included in the supported features above.

The nRF52805/52810 library projects include the shared timer dispatcher,
RTC driver and TIMER driver. On both MCUs, timer devices 0 and 1 select RTC0
and RTC1; devices 2, 3 and 4 select TIMER0, TIMER1 and TIMER2. RTC0 provides
three triggers and RTC1 four. Each TIMER provides three triggers, with its
fourth compare register reserved for reading the counter. Avoid peripherals
reserved by the selected SoftDevice or SDK `app_timer` configuration.
The timer sources compile and link at `-O0` and `-Os` with Arm GNU 14.3.1
for both MCUs. These are timer-only checks, not full IOC application builds.
No hardware board is available for validation.

The nRF54L and nRF71 libraries use EasyDMA for I2C and SPI. Masters support
polling and interrupts. Slaves require interrupts and use the clock supplied by
the external master. I2C uses 7-bit addresses and supports 100, 250 and 400 kbit/s
on both families. nRF54L also supports 1000 kbit/s. SPI uses 8-bit words.
Both drivers select the closest supported master rate.

Device numbers 0 through 6 follow UART numbering where available. Device 7
on nRF71 is reserved for SPI.

| DevNo | Serial instance | I2C | SPI | MCU |
|---|---|---|---|---|
| 0 | SERIAL30 | TWIM/TWIS30 | SPIM/SPIS30 | L15, LM20A/B, nRF7120/E |
| 1 | SERIAL20 | TWIM/TWIS20 | SPIM/SPIS20 | L15, LM20A/B, nRF7120/E |
| 2 | SERIAL21 | TWIM/TWIS21 | SPIM/SPIS21 | L15, LM20A/B, nRF7120/E |
| 3 | SERIAL22 | TWIM/TWIS22 | SPIM/SPIS22 | L15, LM20A/B, nRF7120/E |
| 4 | SERIAL00 | Not available | SPIM/SPIS00 | L15, LM20A/B, nRF7120/E |
| 5 | SERIAL23 | TWIM/TWIS23 | SPIM/SPIS23 | LM20A/B, nRF7120/E |
| 6 | SERIAL24 | TWIM/TWIS24 | SPIM/SPIS24 | LM20A/B, nRF7120/E |
| 7 | SERIAL01 | Not available | SPIM/SPIS01 | nRF7120/E |

Do not use the same serial instance for UART, I2C and SPI at the same time.
Choose pins supported by the selected instance in the application's `board.h`.
Arm compilation and register tests passed for L15, LM20A, LM20B, nRF7120
and nRF7120E. Physical I2C and SPI checks remain pending. See the
[bus test instructions and loopback wiring](../tests/nrf54_buses/README.md).

The nRF52832 has no native USB controller, and LM20 USB support does not apply
to nRF54L15.

The nRF91 implementation includes
[LTE](../ARM/Nordic/nRF91/src/lte_nrf91.cpp),
[sockets](../ARM/Nordic/nRF91/src/sock_intrf_nrf91.cpp) and
[GNSS](../ARM/Nordic/nRF91/src/gnss_nrf91.cpp), with corresponding applications.
LTE requires a suitable modem firmware, SIM and network; GNSS features depend
on the selected part and modem firmware. On nRF9160 the modem library takes
GNSS requests from modem firmware 1.3.4 on, which needs revision 2 silicon.
Revision 1 runs at most firmware 1.2.8: LTE works there, GNSS does not, and
`GnssNrf91::Init` refuses the older firmware. Bluetooth on nRF91 uses an
external controller, not an on-chip BLE radio.

Radio-stack selections and their capabilities are documented in the
[Bluetooth guide](bluetooth-user-guide.md) and [dependencies](dependencies.md).
The library build configuration selects the relevant stack sources; a feature
available in one stack is not automatically available in another. Existing
SDK-specific examples remain useful, but their presence is not a claim that
all SDK integrations were rebuilt for 0.13.

## Renesas

| MCU | Implemented peripherals | Application examples | Status and validation |
|---|---|---|---|
| [RA4M1](../ARM/Renesas/RA4/RA4M1/README.md) | Startup, GPIO, ICU interrupt routing, SCI UART polling/interrupt and TX DMAC, AGT0/1 and GPT0-7 timers, IIC master/slave, RSPI0/1 master and slave, data flash NVM and full-speed USB device | [Examples](../ARM/Renesas/RA4/RA4M1/exemples/): Blinky, TimerDemo, UART loopback/PRBS, I2CMasterSlave, SPIMasterSlave and NvmDemo | Supported; EK-RA4M1 startup/GPIO, timer callbacks and SCI UART have maintainer-confirmed hardware results. IIC fixes and hardware validation are deferred beyond 0.13; IIC is excluded from validated release functionality. RSPI and data flash NVM are not yet confirmed on hardware. USB enumeration, CDC PRBS/loopback, CDC plus ISO stress, interrupt loopback and MSC mounting have maintainer-confirmed hardware results; see [USB validation](../ARM/Renesas/RA4/RA4M1/README.md#usbfs-supply-and-validation). IIC DMA/DTC is not implemented; UART TX DMAC is separate. |
| [RE01 1500 KB](../ARM/Renesas/RE01/RE01_1500KB/lib/ioc/) | Startup, GPIO, ICU, SCI UART, AGT0/1, cascaded TMR0/1, GPT0-5, polling RIIC0/1 and SPI0/1 masters, S14AD, QSPI and full-speed USB device | UART/SLIP, TaktOS UART, timers, pulse trains, I2C, SPI, MIP LCD, potentiometer, external flash, energy harvesting and USB CDC. [Examples and kit setup](../ARM/Renesas/RE01/RE01_1500KB/exemples/README.md) | EK-RE01 hardware passed clock, timer, power and LCD pattern tests. RV1, QSPI flash, solar startup, USB CDC, external I2C and SPI readback await board testing. [Clock and power results](architecture/core-clock-power-validation.md#re01-board-results) |
| [R9A02G021](../RISCV/Renesas/R9A02/README.md) | Startup, GPIO, CLIC/ICU interrupts, UART, SPI and I2C master and slave, ADC, DAC8, comparators, DTC, ELC, timers, RTC, low power and DFU | [Examples](../RISCV/Renesas/R9A02/R9A02G021/exemples/README.md): Blinky, timers, UART, SPI, I2C, ADC, analog, RTC, Snooze, self-test and DFU boot | Supported; GCC and clang builds, DFU boot emulated. FPB-R9A02G021 hardware validates UART0, IICA master/slave and SAU SPI master/slave in the configurations documented by the port. The mixed SPI master-DMA/slave-CPU configuration remains a documented timing limitation. Machine timer, TAU0 and TAU7 continuous 100 ms callbacks and ADC12 polling/interrupt single-round conversions are hardware validated; RTC SOSC calendar, Sleep and Software Standby wake-up and repeated alarms are also hardware validated; other timer/ADC/RTC modes and optional peripherals remain pending. |

RE01's [I2C](../ARM/Renesas/RE01/src/i2c_re01.cpp) and
[SPI](../ARM/Renesas/RE01/src/spi_re01.cpp) implementations perform polling
master transfers. They do not implement slave, interrupt or DMA transfers.
The library project includes both target drivers and the generic bus wrappers
for DBN, CFB and CFP, in Debug and Release configurations.
See [RE01 tests](../tests/re01/README.md) and
[RA4M1 timer details](../ARM/Renesas/RA4/RA4M1/TIMER.md).

## Microchip SAM

| MCU | Implemented peripherals | Application examples | Status and validation |
|---|---|---|---|
| [SAM4LCxC](../ARM/Microchip/SAM4L/SAM4LCxC/lib/ioc/) | GPIO, UART, I2C, SPI, AST and six TC timer channels, native USB device | [Examples](../ARM/Microchip/SAM4L/SAM4LCxC/exemples/): UART PRBS/retargeting, I2C master/slave, SPI master/slave/loopback, timers, CDC, HID, bulk, interrupt, ISO, MSC and dual CDC; CDC with TaktOS | Supported; SAM4LC8C hardware validated on SAM4L8 Xplained Pro for startup, GPIO, UART, timers, I2C, SPI and USB. |
| [SAM4LSxC](../ARM/Microchip/SAM4L/SAM4LSxC/README.md) | Same shared SAM4L GPIO, UART, I2C, SPI, AST/TC and USB device drivers | [Examples](../ARM/Microchip/SAM4L/SAM4LSxC/exemples/): matching serial, bus, timer and USB applications, including CDC with TaktOS | Supported; build-tested shared implementation and supplied IOcomposer projects. Not hardware validated; users can build and try the port. |
| [SAM4E16E](../ARM/Microchip/SAM4E/SAM4E16E/lib/ioc/) | Startup, GPIO, UART and polling I2C master implementation | [Examples](../ARM/Microchip/SAM4E/SAM4E16E/exemples/): Blinky, UART PRBS, UART retargeting and DFU project | Partial port. No target IOsonata Timer implementation. I2C slave/interrupt/DMA paths are unfinished; native SPI is not implemented. |
| [SAMD21J18A](../ARM/Microchip/SAMD/SAMD21/lib/ioc/) | GPIO with EIC pin interrupts, SERCOM UART (TX by DMA), I2C and SPI master/slave (master DMA), DMAC, RTC, five TC and three TCC timers (RTC tick interrupt, TC and TCC external trigger capture through the event system), full speed USB device, ADC, DAC | [Examples](../ARM/Microchip/SAMD/SAMD21/exemples/): Blinky, pulse train, timers, UART PRBS TX/RX, loopback, SLIP PRBS TX/RX, retargeting, PRBS TX with TaktOS, I2C scan, master, slave and master/slave, SPI loopback, master, slave and master/slave, USB CDC, dual CDC, vendor bulk, interrupt and isochronous loopbacks, HID, mass storage, UART to USB bridge, ADC, DAC | Supported. Startup at 48 MHz and UART PRBS TX at the 1 Mbaud line rate validated on SAM D21 Xplained Pro; timers, I2C, SPI, DMA, USB, ADC and DAC run on a peripheral model only. No UART RX or slave DMA, USB host, PWM or crypto. |
| [SAMD11D14AM](../ARM/Microchip/SAMD/SAMD11/lib/ioc/) | Same shared GPIO/EIC, UART, I2C, SPI, timer, USB device, ADC and DAC drivers: RTC, two TC and one TCC | [Examples](../ARM/Microchip/SAMD/SAMD11/exemples/): Blinky, pulse train, timers (no console), UART PRBS TX/RX, loopback, SLIP PRBS TX, PRBS TX with TaktOS. The examples that print with `printf`, I2C, SPI, ADC and DAC, and the USB examples exceed the 16 KB flash. | Supported. Startup at 48 MHz and UART PRBS TX at the 1 Mbaud line rate validated on SAM D11 Xplained Pro; timers run on a peripheral model only. |

The SAM4L [UART](../ARM/Microchip/SAM4L/src/uart_sam4l.cpp),
[I2C](../ARM/Microchip/SAM4L/src/i2c_sam4l.cpp),
[SPI](../ARM/Microchip/SAM4L/src/spi_sam4l.cpp) and
[USB](../ARM/Microchip/SAM4L/src/usb_ctrlr_sam4l.cpp) drivers are shared by LC
and LS. Application pin maps and selected flash/RAM sizes distinguish projects.
SAM4E has its own [I2C implementation](../ARM/Microchip/SAM4E/src/i2c_sam4e.cpp);
its current transfer and interrupt code does not supply the same modes as SAM4L.

The SAM D11 and SAM D21 drivers in [`ARM/Microchip/SAMD/src`](../ARM/Microchip/SAMD/src/)
are shared by both MCUs. DevNo of the UART, I2C and SPI is the SERCOM number;
timer device 0 is the RTC, then the TC (TC1 and TC2 on SAM D11, TC3 to TC7
on SAM D21), then the TCC (TCC0 on SAM D11, TCC0 to TCC2 on SAM D21). The
USB device port is [`usb_ctrlr_samd.cpp`](../ARM/Microchip/SAMD/src/usb_ctrlr_samd.cpp).
The ADC driver is `AdcSamd` of [`adc_samd.h`](../ARM/Microchip/SAMD/include/adc_samd.h), the DAC driver
`DacSamd` of [`dac_samd.h`](../ARM/Microchip/SAMD/include/dac_samd.h).
The examples ran on a register model of the two devices; on the boards, the
startup and the UART transmit test. See the
[port notes](../ARM/Microchip/SAMD/README.md).

SAM4L is hardware validated, confirmed by the maintainer on 2026-10-08.
The [AST driver](../ARM/Microchip/SAM4L/src/timer_sam4l_ast.cpp) provides
virtual device 0 with one trigger. The
[TC driver](../ARM/Microchip/SAM4L/src/timer_sam4l_tc.cpp) provides devices
1 through 6 with three triggers each. Both SAM4LCxC and SAM4LSxC library
projects include the timer sources.

TimerDemo logs cover AST and TC devices 1, 3 and 6. TC triggers run at 100,
1000 and 250 ms. AST reports 99.609 ms at its default rate, 4000 ms at 1 Hz,
and 500 ms when a 10 Hz request selects 8 Hz. These longer periods follow
the four-tick minimum. The maintainer also confirmed LED0 on PC07.
See [timer tests and limits](../tests/sam4l/README.md).

SAM4L USB provides EP0 and seven physical data endpoints; each data direction
uses a physical endpoint. The complete composite stress configuration exceeds
that endpoint budget. USB host mode is unsupported. See the
[USB guide](usb-user-guide.md#sam4l) for supported individual examples.

## STM32 MCU support

The table describes the current source. L4 review results is recorded at
[b2eea8c](https://github.com/IOsonata/IOsonata/commit/b2eea8c4450b371eefffab77ce92aa70f4dc7ea4).
The STM32 timer driver in `ARM/ST/src` (`timer_stm32.cpp`,
`timer_lptim_stm32.cpp`, `timer_tim_stm32.cpp`) serves F030x8, F401xC, the L4
parts, G474 and WBA65 since 2026-10-14; it replaced the F030x8, L4, G4 and WBA
timer sources. The [STM32 PWM driver](../ARM/ST/PWM.md),
`ARM/ST/src/pwm_stm32.cpp`, implements the generic PWM API on the TIM output
channels; the F030x8, F401xC, L152RE, L432, L476, L496, L4S9, G474, H753 and
WBA65 libraries build it (2026-10-22). It is tested in an emulator against a
TIM register model, not on hardware yet. The [STM32 watchdog driver](../ARM/ST/WDT.md),
`ARM/ST/src/wdt_stm32.cpp`, implements the generic watchdog API on the IWDG
for the same ten libraries (2026-10-22), with the timeout event on the WBA
only; tested in an emulator against an IWDG model, not on hardware yet. The
[STM32 RTC driver](../ARM/ST/RTC.md), `RtcStm32` in `ARM/ST/src/rtc_stm32.cpp`,
implements the generic RTC device of `include/miscdev/rtc.h` (calendar,
alarms, wakeup timer, backup registers; the same interface serves RTC chips on
I2C or SPI) for the same ten libraries (2026-10-22); tested in an emulator
against an RTC model, not on hardware yet.
Only the named MCUs are covered; support does not extend automatically to their
entire series.

| MCU | Implemented peripherals | Application examples | Status and validation |
|---|---|---|---|
| [STM32L476](../ARM/ST/STM32L4xx/STM32L476/lib/ioc/) | GPIO/EXTI, UART (polling, interrupt, DMA), I2C and SPI master and slave with DMA, QSPI, LPTIM1/2 and TIM, TIM PWM, IWDG, RTC, OTG FS USB device, RNG, ADC1 | [Examples](../ARM/ST/STM32L4xx/STM32L476/exemples/): Blinky, ADC, PWM, watchdog, RTC, crypto test, EEPROM, flash memory, Nvm demo, I2C scan, motion, magnetometer, distance and environmental sensors, NFC tag, SPI master/slave, UART PRBS/SLIP, timers and USB CDC | Supported; hardware validated and used in existing projects. Shared drivers on the B-L475E-IOT01A2 (2026-10-19): Blinky, UART PRBS TX in all modes and loopback with DMA, I2C scan, NvmDemo and FlashMemoryDemo on the QUADSPI MX25R6435F (single line and quad). USB CDC PRBS TX and 60 s loopback pass (2026-10-20). Shared SPI and timer drivers not yet tested on this MCU. |
| [STM32L496](../ARM/ST/STM32L4xx/STM32L496/lib/ioc/) | GPIO/EXTI, UART (polling, interrupt, DMA), I2C and SPI master and slave with DMA, QSPI, LPTIM1/2 and TIM, TIM PWM, IWDG, RTC, ADC1 | [Examples](../ARM/ST/STM32L4xx/STM32L496/exemples/): flash memory, motion sensors, SPI master/slave, UART PRBS/SLIP and timers | Supported; hardware validated and used in existing projects. The shared timer, UART, I2C and SPI drivers are not yet tested on this MCU. |
| [STM32L4S9](../ARM/ST/STM32L4xx/STM32L4S9/lib/ioc/) | GPIO/EXTI, UART (polling, interrupt, DMA), I2C and SPI master and slave with DMA, OSPI, LPTIM1/2 and TIM, TIM PWM, IWDG, RTC, ADC1 | [Examples](../ARM/ST/STM32L4xx/STM32L4S9/exemples/): EEPROM, flash memory, SPI master/slave, UART PRBS/SLIP and timers | Supported; hardware validated and used in existing projects. The shared timer, UART, I2C and SPI drivers are not yet tested on this MCU. |
| [STM32L432](../ARM/ST/STM32L4xx/STM32L432/lib/ioc/) | GPIO/EXTI, UART (polling, interrupt, DMA), I2C1/I2C3 and SPI1/SPI3 master and slave with DMA, QSPI, LPTIM1/2 and TIM, TIM PWM, IWDG, RTC, ADC1 | [Examples](../ARM/ST/STM32L4xx/STM32L432/exemples/): Blinky, UART loopback, PRBS, TimerDemo, I2C and SPI master/slave for the NUCLEO-L432KC | NUCLEO-L432KC hardware tests pass (2026-10-19): Blinky, TimerDemo, UART PRBS TX on the ST-LINK VCP with interrupts and DMA, I2C and SPI master/slave in 8 combinations each (master polling, interrupt, DMA, DMA with interrupt against the interrupt and DMA slave). QUADSPI not tested on hardware. |
| [STM32G474](../ARM/ST/STM32G4xx/STM32G474/lib/ioc/) | Startup at 170 MHz, GPIO/EXTI, UART (polling, interrupt, DMA through DMAMUX1), LPTIM1 and TIM, TIM PWM, IWDG, RTC, ADC1 | [Examples](../ARM/ST/STM32G4xx/STM32G474/exemples/): Blinky, ADC, PWM, watchdog, RTC, UART loopback, PRBS and TimerDemo for the NUCLEO-G474RE | NUCLEO-G474RE hardware tests pass (2026-10-19): Blinky with the B1 interrupt, UART PRBS TX and loopback on the LPUART1 virtual COM port at 1 Mbaud in polling, interrupt and DMA modes, LPTIM1, TIM7 and TIM1 with four triggers. No I2C or SPI driver; see the [G4 port notes](../ARM/ST/STM32G4xx/README.md). |
| [STM32H753](../ARM/ST/STM32H7xx/STM32H753/lib/ioc/) | Startup at 400 MHz, GPIO/EXTI, polling/interrupt/DMA UART, LPTIM1, 14 TIM instances, TIM PWM, IWDG1, RTC, USB2 full-speed device and Ethernet MAC with LAN8742A RMII PHY support, hardware RNG, CRYP AES and HASH SHA-256/HMAC | [Examples](../ARM/ST/STM32H7xx/STM32H753/exemples/): Blinky, TimerDemo, UartPrbsTxTest, UartLoopback, UsbCdcLoopback, UsbCdcPrbsTx, EthernetDemo, EthernetHttpServer, EthernetUdpDemo, EthernetTcpDemo and CryptoTest; supplied board mappings target NUCLEO-H753ZI | STM32H753 MCU port shared across boards; NUCLEO-H753ZI is the hardware-validation board. Library and examples compile/link in Debug/Release with and without hard-float, with modeled register tests. NUCLEO-H753ZI hardware tests pass for startup/LED GPIO, USART3 interrupt TX/RX with DMA off and on at 1 Mbaud and TIM2 (DevNo 8 in the tested image, now 9) with four triggers. USB uses the shared STM32 OTG driver; USB CDC enumeration and Release transfers are hardware validated; additional USB examples, other instances and EXTI remain pending. Ethernet hardware tests confirm DHCP, 20/20 ping replies, 6000-message UDP/TCP integrity runs, public DNS/HTTP (200 OK), TCP server restart and cable recovery. Maximum throughput, burst load and D-cache-enabled traffic remain untested; the earlier UDP text startup gap has no established cause. DMA1/2 stream management is implemented; USART3 DMA PRBS TX averages 100380.37 B/s and a 60-second DMA loopback passes with 5892096 bytes each way, zero errors and zero pending. CryptoTest passes 92 checks with zero failures or skips (2026-10-21): hardware RNG, AES-128/256 ECB/CBC/CTR, AES-128 CMAC/CCM/GCM, SHA-256/HMAC and software P-256. Streaming SHA-256 remains software; AES-256 CMAC/CCM/GCM and AES-192 are not offered by this engine. NUCLEO-H753ZI passed six automatic LPTIM1 Stop wakes across two boots. I2C/SPI DMA and LPTIM2 through LPTIM5 remain unimplemented; see [H7 port notes](../ARM/ST/STM32H7xx/README.md). |
| [STM32F030x8](../ARM/ST/STM32F0xx/STM32F030x8/lib/ioc/) | GPIO/EXTI, UART with interrupt/FIFO and TX DMA, TIM6/14/16/17/15/3/1, TIM PWM, IWDG, RTC | [Examples](../ARM/ST/STM32F0xx/STM32F030x8/exemples/README.md): UART loopback/PRBS/SLIP, TaktOS UART, timer triggers, pulse trains, software crypto and DFU image verification | Supported; hardware validated. Native I2C/SPI/ADC drivers are not supplied by this port. |
| [STM32F401xC](../ARM/ST/STM32F4xx/STM32F401/lib/ioc/) | Startup, vector/linker files, shared STM32 GPIO/EXTI, UART and timer (TIM9/10/11/2/3/4/5/1), TIM PWM, IWDG, RTC | Library project links the shared GPIO, UART and timer drivers; no example project | Partial port: library builds; host tests of the UART and timer drivers. Hardware validation remains outstanding. |
| [STM32F302x8](../ARM/ST/STM32F3xx/STM32F302x8/lib/ioc/), [STM32F301x8](../ARM/ST/STM32F3xx/STM32F301x8/lib/ioc/) | Startup at up to 72 MHz (64 MHz from the HSI), vector and linker files, GPIO/EXTI, UART (polling and interrupt, no DMA), TIM1/2/6/15/16/17, TIM PWM, IWDG, RTC | CoreClockTest, CorePowerTest and TimerTest for each part, with the pin map of the NUCLEO-F302R8 | Port written from the NUCLEO-F302R8 documents. Debug and Release builds and host tests (clock, power, timer, RTC, watchdog and UART models) pass. Not run on hardware: no board is available. The F301x8 has no ST devkit, its projects are build only. No I2C, SPI, USB or DFU target. Delay loop factors are estimates until CoreClockTest runs on a board. [F3 port notes](../ARM/ST/STM32F3xx/README.md) |
| [STM32WBA65](../ARM/ST/STM32WBAxx/STM32WBA65/lib/ioc/) | Startup with 100 MHz PLL1 clock, GPIO/EXTI, UART with GPDMA, I2C/SPI master and slave, LPTIM1/2 and TIM, TIM PWM, IWDG with timeout event, RTC, ADC4, SAI/I2S, PDM, SSD1315 display, BLE, RNG/AES/PKA crypto and OTG USB device | [Examples](../ARM/ST/STM32WBAxx/STM32WBA65/exemples/): GPIO, UART, timers, watchdog, RTC, I2C/SPI master/slave, display, joystick, audio, BLE peripheral/central/security, crypto and USB CDC | Hardware validated on STM32WBA65I-DK1: GPIO/EXTI, UART TX/RX, LPTIM/TIM callbacks, I2C and SPI master/slave (8 mode combinations each), advertising, Numeric Comparison and bonded reconnect after reset, crypto (51 passed, 0 failed), and USB CDC. Release CDC loopback: 60 seconds, 1.20 MB/s each direction, 0 errors and 0 pending. BLE central scan/connect/discovery/notification/reconnect are hardware validated. Explicit characteristic reads, USB reconnect/suspend/FS fallback and SPILoopback remain untested. |
| [STM32L152RE](../ARM/ST/STM32L1xx/STM32L152RE/lib/ioc/) | Cortex-M3 at 32 or 16 MHz in the tested configurations, GPIO/EXTI, polling/interrupt UART, nine HF timers, TIM PWM, IWDG and RTC | [NUCLEO-L152RE examples](../ARM/ST/STM32L1xx/STM32L152RE/exemples/) include CoreClockTest, TimerTest, CorePowerTest, Blinky, TimerDemo, UartPrbsTxTest, UartLoopback and EepromDemo | Blinky, UART TX and all three core validation projects passed on hardware. Debug/Release builds and modeled register tests passed. UART DMA is unsupported. EepromDemo hardware verification is pending. [L1 port notes](../ARM/ST/STM32L1xx/README.md) |

The L4 libraries build the shared STM32 [I2C](../ARM/ST/src/i2c_stm32v2.cpp)
and [SPI](../ARM/ST/src/spi_stm32.cpp) drivers: master in polling, interrupt
and DMA mode, slave in interrupt and DMA mode, DMA through the
[DMA channel manager](../ARM/ST/src/dma_stm32.cpp).
[QUADSPI](../ARM/ST/src/quadspi_stm32.cpp) on L432/L476/L496 and
[OCTOSPI](../ARM/ST/src/octospi_stm32.cpp) on L4S9 support polling master
configurations. These interfaces allow applications to use the portable
memory and sensor drivers already shown in the examples.

L4 UART virtual devices 0-5 support seven/eight payload bits, none/even/odd
parity and one/two stop bits. LPUART1 cannot use seven payload bits without
parity; nine-bit payloads are unsupported. Timers use LPTIM1/2 at virtual
indices 0/1, then the TIM, from TIM6 to TIM8. See the
[L4 port notes](../ARM/ST/STM32L4xx/README.md) for mappings and mode restrictions.

### STM32 validation

The maintainer confirms STM32F0 and STM32L4 hardware validation. The listed
STM32L476, STM32L496 and STM32L4S9 ports are also used in existing projects
(confirmation recorded 2026-10-08). They are not host-only or awaiting initial
board validation. The detailed tests below describe additional review coverage
and do not replace that established hardware use.

For the L4 fixes above, 12 focused host regression executions passed with
UBSan, including clock-source decoding, UART framing and receive overflow,
LPTIM disable/enable, and virtual-device dispatch. Twenty additional ARM
translation-unit builds passed using Arm GNU 14.3.1 at `-O0` and `-Os`:
startup, UART and LPTIM for all three MCUs, plus the alternative L4+ startup
source for L4S9. These are compilation and host-model results, not complete
IOC library/application links or hardware tests. The L4 LPTIM source of that
review was replaced by the shared STM32 timer driver on 2026-10-14.

F030x8 has existing maintainer-reported use in TaktOS benchmarks. Those runs
are separate from the peripheral timer tests: the benchmark uses
SysTick for kernel timing and TIM17 as an IRQ probe. The shared timer driver
passes host register tests (`tests/stm32/run_timer.py`) and Cortex-M0
archive-link checks, including application SysTick and TIM handlers. See the [F030x8 port notes](../ARM/ST/STM32F0xx/README.md)
for virtual ordering, capabilities and remaining board checks. The
[F030x8 example index](../ARM/ST/STM32F0xx/STM32F030x8/exemples/README.md)
lists the target projects and separates peripheral examples from software-only
crypto tests.

On 2026-10-08, the maintainer confirmed STM32F0308-DISCO startup, LED GPIO,
USART1 TX/stdio retargeting, TIM6 (virtual device 0) and TIM16 (virtual device 2).
TIM6's UART log contains 115 consecutive 100000 us intervals over 11.5 seconds.
The previous timing variation came from `rdimon` semihosting; a missing
level-shifter supply explained the temporary loss of UART output.

The implementation was merged in [PR 75](https://github.com/IOsonata/IOsonata/pull/75).
The exact flashed revision, successful build profile and complete tool versions
were not recorded with those runs. The later 0.14 run on the STM32F0308-DISCO
verified all seven timers using the shared driver, including TIM6 and TIM16.
[STM32F0308-DISCO hardware results](architecture/core-clock-power-validation.md#stm32f0308-disco-hardware-results)

On the NUCLEO-L152RE, the STM32L152RET6 passed CoreClockTest at 32 and
16 MHz. At 32 MHz, all nine HF timers passed TimerTest with compensated
one-second errors from -16 to +14 us. CorePowerTest verified three B1 wakes
and 12 external PA0 wakes from Stop. Four PA0 wakes from System OFF
verified reset-on-wake and backup-register retention.
[NUCLEO-L152RE hardware results](architecture/core-clock-power-validation.md#nucleo-l152re-hardware-results)

## NXP, Espressif and Raspberry Pi

| MCU | Available implementation | Examples and remaining work |
|---|---|---|
| [LPC11U35](../ARM/NXP/LPC11xx/LPC11U35/lib/ioc/) | Startup, GPIO/pin interrupts, UART polling/interrupt, polling I2C and SSP/SPI masters, CT16B0/1 and CT32B0/1 timers, IAP and native full-speed USB device | [Examples](../ARM/NXP/LPC11xx/LPC11U35/exemples/): Blinky, TimerDemo, UART loopback/PRBS, I2CScan, SpiLoopback, USB CDC loopback/PRBS, HID, custom bulk and CDC/HID/bulk composite. Supported; host-model and selected ARM firmware links pass. Board validation pending. Uses ROM DFU; software DfuBoot was removed. |
| [LPC1769](../ARM/NXP/LPC17xx/LPC1769/lib/ioc/) | Startup, GPIO/interrupts, UART polling/interrupt, polling I2C and SSP/SPI masters, TIMER0-3, IAP and native full-speed USB device | [Examples](../ARM/NXP/LPC17xx/LPC1769/exemples/): TimerDemo, UART loopback/PRBS, I2CScan, SpiLoopback, USB EP0, CDC loopback/PRBS, HID, custom bulk and composite; existing DfuBoot. Supported; host models and selected Debug/Release links pass. Hardware validation pending. USB needs VBUS present at startup; reset after cable reattachment. |
| [LPC54605](../ARM/NXP/LPC546xx/LPC54605/lib/ioc/) | Startup, vector, linker and IAP/DFU code | Incomplete GPIO, UART and Timer integration; shared LPC files do not provide a complete LPC54605 port. |
| [LPC54628](../ARM/NXP/LPC546xx/LPC54628/lib/ioc/) | Startup with boot ROM vector checksum, 220 MHz system PLL/core voltage setup, GPIO/pin interrupts, DMA channels, Flexcomm USART polling/interrupt and TX DMA, Flexcomm I2C and SPI masters polling/interrupt/DMA and slaves interrupt/DMA, five CTIMERs with three triggers each, WWDT watchdog, RTC (calendar, alarm, wakeup, backup registers), ADC0 polling (12 inputs and the temperature sensor), PWM on SCT0 (8 channels, edge mode), internal flash Nvm through the IAP ROM, SPIFI quad SPI flash, SDRAM on the EMC, SD/MMC host (SDIF) for the generic SD card driver, I2S on Flexcomm 6 and 7 with MCLK from the audio PLL (polling, interrupt, DMA, full duplex), LCD controller (TFT panel from an RGB565 frame buffer, GT911 or FT5406 touch panel), Ethernet MAC on RMII (LAN8720A or LAN8742A PHY) with the shared lwIP IP service, ROM RNG, SHA block for SHA-256/HMAC (software when its known-answer test fails), IAP and USB0 full-speed device | [Examples](../ARM/NXP/LPC546xx/LPC54628/exemples/): Blinky, TimerDemo, UART loopback/PRBS, I2CScan, I2CMasterSlave, SpiLoopback, SPIMasterSlave, WdtDemo, RtcDemo, AdcDemo, PwmDemo, NvmDemo, SpifiFlashDemo, SdramTest, SdCardTest, AudioToneDemo and AudioLineLoopback (WM8904 codec), LcdDemo, EthernetDemo, EthernetHttpServer, CryptoTest, USB CDC loopback/PRBS, HID, custom bulk and CDC/HID/bulk composite. Supported; [LPC tests](../tests/lpc/README.md) record host models and selected firmware links. UART RX has no DMA (the USART has no RX idle or timeout). LPCXpresso54628 hardware results: UART TX at 1 Mbaud in polling mode at the line rate, CTIMER triggers at their exact periods and CryptoTest 101 passed ([results](../ARM/NXP/README.md#lpc54628-hardware-results)); other peripherals and modes pending. |
| [ESP32-C3](../RISCV/Espressif/ESP32C/ESP32C3/lib/ioc/) | RISC-V startup, GPIO, UART, two Timer Group counters, clock control, interrupt routing, I2C master and slave, SPI master and slave, LVGL display drivers, AES/SHA acceleration, SAR-entropy-backed hardware RNG and software P-256 | [Examples](../RISCV/Espressif/ESP32C/ESP32C3/exemples/): Blinky, UART loopback, PRBS, SLIP and retarget, I2C and SPI master and slave, TimerTest, TimerIrqTest, CryptoTest, CoreClockTest, CorePowerTest, LedDemo, PulseTrain, LvglDisplay, BleAdvertiser, UartBleDemo, UartBleCentralDemo, WifiStationDemo, WifiHttpServer and WifiMacPacketTest. **CryptoTest hardware PASS: 101 passed, 0 failed, 0 skipped (November 8, 2026)**, including RNG, AES/SHA/HMAC, P-256 ECDH/ECDSA. **TimerIrqTest hardware PASS: 0 failed (November 8, 2026)**: concurrent TG0/T0 100 ms and TG1/T0 250 ms callbacks, 30 and 12 callbacks at 3 seconds, independent stop, and TG1 single-shot exactly once. Timer test covers C++ and C APIs at 1 MHz; detailed jitter, other clocks and more elaborate timer modes are not yet measured. UART0 interrupt-mode loopback integrity PASS: 997,376 bytes echoed with 0 mismatches over 30 s at 1 Mbaud using a temporary stop-and-wait host tester; its 33,245 B/s figure is not a streaming throughput measurement, which is pending validation with the shared Python/uartprbs_lb.py harness. I2C, SPI and other peripheral paths need dedicated validation. [Crypto evidence](../RISCV/Espressif/ESP32C/ESP32C3/CRYPTO_RNG.md), [Timer evidence](../RISCV/Espressif/ESP32C/ESP32C3/exemples/TimerIrqTest/README.md), [UART evidence](../RISCV/Espressif/ESP32C/ESP32C3/exemples/UartLoopback/README.md). BleAdvertiser uses the C3 controller startup and PHY calibration path. Cold boot and advertising await board validation. |
| [ESP32-C6](../RISCV/Espressif/ESP32C/ESP32C6/lib/ioc/) | RISC-V startup, GPIO, UART, Timer Group counters, peripheral clock/reset and interrupt routing, I2C master and slave, SPI master and slave, LVGL display drivers; PMU Light-sleep and Deep-sleep, [NVM](../RISCV/Espressif/ESP32C/ESP32C6/exemples/NvmDemo/); Bluetooth LE peripheral, central and observer roles with up to two links, using IOsonata's HCI host over Espressif's controller library without ESP-IDF | [Examples](../RISCV/Espressif/ESP32C/ESP32C6/exemples/). **NvmDemo passed on hardware.** It erased two NVM1 sectors and verified a 128-byte write across the sector boundary at `0x421FB000`. After a power cycle, it read all 128 bytes correctly before erasing either sector. Repeated GPIO9 Light-sleep resume with static/stack SRAM samples and seven GPIO3 Deep-sleep wake/restart cycles passed with UART output drained. CoreClockTest passed three cycles of calibrated XTAL/RC_FAST selection, APB changes, LF calibration and timer interrupts. Combined clock/sleep checks passed all nine wakes with zero failures. UART clock gating passed nine Light-sleep wakes; UART PowerOff passed three consecutive Deep-sleep wake/restart cycles. Current measurements remain pending. Deep-sleep RAM retention is unsupported. [Power and clock status](architecture/core-power-clock-ports.md#esp32-c3c6-rtc-and-pmu-sleep-status). Bluetooth LE: BleAdvertiser stayed discoverable after a power cycle; UartBleDemo served two centrals at once with notifications, writes and reconnection of either one; UartBleCentralDemo received device names and RSSI. Central connection, discovery and reconnection passed with the nRF54L15. Numeric comparison acceptance and rejection, re-bonding, encrypted reconnection after reset and two bonded peers passed. Selective deletion passed by connected handle and offline slot. The deletion survived a power cycle and the retained peer reconnected securely. Advertising restarted on the first attempt after four stale-key disconnects. Controller sleep awaits board validation. [Bluetooth setup and tests](../tests/esp32/BleRadioTest.md). |
| [ESP32-C5](../RISCV/Espressif/ESP32C/ESP32C5/README.md), [ESP32-C61](../RISCV/Espressif/ESP32C/ESP32C61/README.md) | RISC-V startup, GPIO, UART, two Timer Group counters, peripheral clock/reset and interrupt routing, the shared Espressif power code, I2C master and slave, SPI master and slave, and the LVGL display drivers; both also Bluetooth LE through the C6 controller glue and the Wi-Fi station of the C6 (C5 on 2.4 GHz only) | Examples for [C5](../RISCV/Espressif/ESP32C/ESP32C5/exemples/) and [C61](../RISCV/Espressif/ESP32C/ESP32C61/exemples/): UART loopback, PRBS, SLIP and retarget, I2C scan, master and slave, SPI master, slave and loopback, TimerTest, TimerIrqTest, CoreClockTest, CorePowerTest and LvglDisplay; both also BleAdvertiser, UartBleDemo, UartBleCentralDemo, WifiStationDemo, WifiHttpServer and WifiMacPacketTest. Build, host MMIO, emulated controller archive and emulated MAC model tests only; no hardware results recorded. |
| [RP2040 / Pico](../ARM/RPI/RP20/RP2040/) | Arm core 0, clocks, sleep, timer alarms, SysTick, delays, UART and native full-speed USB device | CoreClockTest passed on hardware at 125 and 62.5 MHz. TimerTest passed on all five devices. CorePowerTest passed 32 checks. UART TX and loopback passed at 1 Mbaud. Blinky passed on GP25. |
| [RP235xA Arm](../ARM/RPI/RP23/RP235xA/) (RP2350A, RP2354A) | Secure Arm core 0, same API | Pico 2 (RP2350A) CoreClockTest passed at 150 and 75 MHz, TimerTest on all nine devices, and CorePowerTest on all 32 checks. UART TX and loopback passed at 1 Mbaud. Blinky passed on GP25. |
| [RP235xA RISC-V](../RISCV/RPI/RP23/RP235xA/) (RP2350A, RP2354A) | Hazard3 core 0, clocks, timer and GPIO wake, delays, UART and native full-speed USB device; CLINT data and weak machine IRQ entries for TaktOS | Pico 2 (RP2350A) CoreClockTest passed at both CPU speeds, TimerTest on all eight alarms, and CorePowerTest on all 32 checks. UART TX and loopback passed at 1 Mbaud. Blinky passed on GP25. TaktOS KVB passed all 12 tests with USB CDC logging at 150 MHz. |
| RP235xB [Arm](../ARM/RPI/RP23/RP235xB/) and [RISC-V](../RISCV/RPI/RP23/RP235xB/) (RP2350B, RP2354B) | Shared RP23 drivers with 48 GPIOs. GP32-GP47 use port 1. | GPIO and UART routes checked on the host. Board validation pending. |

[RP2 NvmDemo](../ARM/RPI/README.md#flash-storage) uses the shared core 0
flash interface. [Pico 2 hardware tests](../ARM/RPI/README.md#pico-2-nvm-hardware-results)
passed on Cortex-M33 and Hazard3 with USB CDC output. Both recovered all
128 bytes after a power cycle. RP2040, RP2354 and RP235xB NVM hardware
tests remain pending.

[RP23 library and flash selection](../ARM/RPI/README.md#rp23-targets). RP2354A and RP2354B use the 2 MiB linker scripts. RP2354 hardware validation is pending.

RP2040 and both RP235x cores also have a native full-speed USB device port
for control, bulk and interrupt transfers, with suspend and resume events and
remote wakeup. The RP2 libraries include the CDC ACM, HID, MSC, custom bulk
and interrupt device classes, which combine into composite devices.
Isochronous transfers, low-power suspend and USB host are not part of this
port. UsbCdcLoopback and TimerTest with
USB CDC SysLog are available for all these targets. Pico 2 USB CDC loopback passed 26 PRBS reporting intervals on hardware.
The Pico 2 USB CDC packet boundary test passed all 800 cases before and after
USB reconnection on both Cortex-M33 and Hazard3.
On Pico 2, TimerTest sent complete reports through USB CDC SysLog with zero failures on both Cortex-M33 (nine timers) and Hazard3 (eight timers). See the [USB test instructions](../ARM/RPI/README.md#usb-cdc-on-pico-and-pico-2).

See the [RP2 hardware results](architecture/core-clock-power-validation.md#rp2-hardware-results) for clock calibration, timer accuracy and Standby wake coverage.

The [NXP port notes](../ARM/NXP/README.md) describe the supported baseline.
LPC11U35 and LPC1769 share UART, polling I2C/SSP transfer code and timer
implementation where the hardware matches; family files supply clocks, pins
and interrupt mappings. LPC54628 uses its Flexcomm drivers.

LPC11U35 and LPC54628 share the IP3511 USB EP0 and data endpoint engines.
The full-speed controllers provide four non-control IN/OUT endpoint pairs for
bulk and interrupt transfers, with family-specific clocking, VBUS and IRQ
handling. LPC54628 USB1 is DevNo 1, a high-speed device controller with five
pairs and 512-byte bulk packets; USB0 and USB1 run one at a time. Remote wakeup
supports clock-on suspend; ISO, low-power suspend and USB host mode are not
implemented.
See [USB tests and limits](../tests/lpc/usb/README.md) for generic-core/class
models, Debug/Release links, memory measurements and remaining board checks.

LPC1769 uses a separate SIE/CPU USB driver. Its fixed endpoint types are
honored by the shared class allocator. CDC, HID, vendor bulk and their composite
example are integrated; USB DMA, ISO, remote wake and automatic cable
reattachment are unsupported. All three MCUs have composite loopback projects.
The recorded completion pass covers 11 LPC host suites and 58 selected-source
firmware links (34 USB, 18 UART/SPI/I2C and six TimerDemo), not every optional
library source. Debug uses rdimon semihosting; Release uses nosys.

Remaining NXP work includes physical serial/bus/timer/USB validation, the
listed missing transfer modes and completing LPC54605 integration.
LPC54628 results do not establish support for LPC54605.
ESP32-C3 uses a native [UART driver](../RISCV/Espressif/src/uart_esp32.cpp)
with separate clock and interrupt modules. Bluetooth LE is supplied on ESP32-C6. ESP32-C3 has the same roles in code,
not yet run on a board. ESP32-C6 has a bare-metal WPA2-Personal station implementation,
portable `Wifi : NetIntrf` API and a managed
[WifiStationDemo](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiStationDemo/README.md).
On an ESP32-C6-DevKitC-1-N8 it has scanned, associated and obtained an address
through DHCP (2026-12-21). The same day the
[WifiHttpServer](../RISCV/Espressif/ESP32C/ESP32C6/exemples/WifiHttpServer/README.md)
example served its page and answered pings, 1400-byte payloads included,
and on 2026-12-22 it associated with 802.11n and WMM and answered 100 of 100
1400-byte pings; reconnection has not been run. The same station builds for
the [ESP32-C61](../RISCV/Espressif/ESP32C/ESP32C61/exemples/WifiStationDemo/README.md)
and the [ESP32-C5](../RISCV/Espressif/ESP32C/ESP32C5/exemples/WifiStationDemo/README.md)
(2.4 GHz) and the [ESP32-C3](../RISCV/Espressif/ESP32C/ESP32C3/exemples/WifiStationDemo/README.md),
with their MAC registers; none has run on a board.

## RV32 TaktOS integration

The scheduler is a separate architecture library; IOsonata remains the
same MCU library for bare-metal and TaktOS applications. The HAL supplies
target-specific addresses, clock frequency and vector defaults, not the
scheduler tick implementation.

| MCU | TaktOS architecture | Release configuration | Integration status |
| --- | --- | --- | --- |
| ESP32-C3 | INTMTX / SYSTIMER | Release_imc | Debug/Release compile and link PASS; Release hardware KVB PASS, 12/12; UART PRBS TX with TaktOS operational (2026-12-07) |
| ESP32-C6 | INTMTX / SYSTIMER | Release_imac | Debug/Release compile and link PASS; Release hardware KVB PASS, 12/12; UART PRBS TX with TaktOS operational (2026-12-07) |
| R9A02G021 | CLIC / MTIMER | Release_imac | Debug/Release compile and link PASS; hardware validation deferred (defective board) |

See the [RV32 build and target-data guide](../RISCV/README.md). The previous
C6 KVB hardware pass used the preceding timer integration and is retained
as historical evidence. These scheduler integration results do not change
the MCU peripheral validation status in the preceding tables.

## Hardware validation

This table records the scope of maintainer results, independently of the
implementation descriptions. It is not a claim that every row was tested at
the review commit or that every project passed both IOC build profiles.

| MCU | Hardware / configuration recorded | Exercised functions | Results and limitations |
|---|---|---|---|
| nRF52832 | IDK-BLYST-NANO, BLUEIO-TAG-EVIM, Nordic nRF52 DK | BLE, UART, sensors and low-power applications | Established application and peripheral development platform. |
| nRF54L15 | BLYSTL15, Nordic nRF54L15 DK, IBK-NRF54L15 | UART, Bluetooth, LE Secure Connections and TaktOS benchmarks | Established Bluetooth and RTOS development platform. In December 2026 on the IBK-NRF54L15, BleSecurityDemo with S145 and with SDC passed Numeric Comparison, two-way UART data and encrypted reconnection after power cycles against the ESP32-C6 secure central; SDC also passed selective bond deletion. See [BleSecurityDemo](../ARM/Nordic/nRF54/nRF54L15/exemples/BleSecurityDemo/README.md). |
| nRF52840 | Composite USB, bare metal and TaktOS | CDC loopback/PRBS, HID, interrupt and ISO endurance | 2000-second maintainer results; exact firmware SHA/toolchain not supplied with those reports. |
| nRF52840 | IBK-NRF52840, S140, DfuBoot and BleOta | Signed USB recovery, BLE OTA, image integrity, persistent rollback record and recovery after interrupted installation (previous format) | Maintainer hardware results on 2026-12-06 passed. Native USB DFU was rerun successfully with the restored performance-tuned USB driver at main ad7fcd7c; upload, image verification and application startup passed. [IODfu USB](iodfu.md) automatic selection, signed image installation, verification and restart also passed with BleOta 1.3.0. IODfu native BLE selection, signed BleOta 1.4.0 installation, restart and running-image verification passed on the iMac. The interruption result covers one observed case, not exhaustive fault coverage. On 2026-12-07 the revised boot and application installed 1.9.2 over USB and 1.9.2+1 over BLE with restart and running-image verification; GDB readback confirmed the complete version and build were persisted. The integrated IODfu desktop USB update and live progress display also passed; BLE desktop OTA had passed previously. See [firmware update guide](dfu-user-guide.md). |
| nRF54LM20 | Composite USB, bare metal and TaktOS | High-speed composite USB endurance | 2000-second maintainer results; exact board/variant and firmware revision must accompany future runs. |
| nRF9160 | `LteModemInfo`, modem library `3.5.0-cellular-44ef973ed31b`, firmware `mfw_nrf9160_1.2.8` | Modem initialization and AT communication | Maintainer output on 2026-10-08: firmware, identity, hardware-version and functional-mode queries returned `OK`; `CFUN` was 0. This run did not exercise network registration, data transfer or GNSS. |
| nRF9160 | `LteUdpTaktOS`, firmware `mfw_nrf9160_1.2.8` | LTE-M registration and UDP transfer with TaktOS | Maintainer output on 2026-10-08: RRC connected, roaming registration, 32-byte send and matching 32-byte echo; reported RSRP -94 dBm. GNSS and network endurance were not tested in this log. |
| nRF9160 revision 1 | GNSS probe, modem library `3.5.0-cellular-44ef973ed31b`, firmware `mfw_nrf9160_1.2.8` | GNSS | Maintainer output on 2026-10-09: every GNSS setting refused with `EOPNOTSUPP`; the modem library reports that firmware 1.3.4 or newer is needed; the start returns but no position data arrives. GNSS is not available on revision 1. |
| nRF9161 (nRF91x1 port) | `LteUdpTaktOS` | LTE-M registration and UDP transfer with TaktOS | Maintainer confirmed the same successful registration and UDP echo on 2026-10-08. Modem firmware version was not supplied; GNSS and network endurance were not reported. |
| SAM4LC8C | SAM4L8 Xplained Pro | Startup, LED GPIO, UART, AST/TC timers, I2C, SPI, CDC loopback, ISO and manual suspend/wake | Hardware validated, confirmed 2026-10-08. See [timer results](../tests/sam4l/README.md). |
| STM32F030x8 | STM32F0308-DISCO | Hardware validated: startup, GPIO, UART and timers; later UART TX DMA PRBS | Maintainer-confirmed validation. Detailed recorded timer runs cover TIM6/TIM16 with the F030x8 timer source replaced on 2026-10-14; coverage of additional modes is tracked separately. |
| STM32L476, STM32L496, STM32L4S9 | Maintainer's existing projects | Hardware validated and used in projects | Confirmed by the maintainer on 2026-10-08, with the L4 timer source replaced on 2026-10-14; board names and per-project configurations were not supplied in this confirmation. |
| STM32WBA65 | STM32WBA65I-DK1 | GPIO/EXTI, UART, LPTIM/TIM, I2C/SPI, BLE advertising/security and crypto | Hardware validated. Crypto: 51 passed, 0 failed on 2026-10-18; P-256 scalar multiplication 31072 us versus 188099 us in software, mean of 8. See [WBA results](../ARM/ST/STM32WBAxx/STM32WBA65/README.md#crypto-hardware-validation). USB CDC is hardware validated: Release 60-second loopback, 72094720 bytes TX/RX, 0 errors and 0 pending. BLE bond reuse after reset passes. BLE central scan/connect/discovery/notification/reconnect pass. Explicit characteristic reads and additional USB modes remain pending. |
| RA4M1 | EK-RA4M1 | Blinky, TimerDemo callbacks, SCI UART and USB | Maintainer-confirmed board results, including CDC PRBS/loopback, CDC plus ISO stress, interrupt loopback, MSC mounting and USB unplug/replug without board reset. Semihosting affected timer timestamps. IIC and USB suspend/remote wakeup are not covered. |
| ESP32-C3 | ESP32-C3 board, direct boot, UART0 at 1 Mbaud | Crypto, Timer Group interrupts and UART0 loopback | CryptoTest passed 101 of 101 and TimerIrqTest had 0 failures on November 8, 2026. UART0 interrupt loopback echoed 997,376 bytes with 0 mismatches. Streaming throughput, I2C and SPI are pending. See the [C3 row](#nxp-espressif-and-raspberry-pi). |
| ESP32-C6 | ESP32-C6 board, direct boot, UART0 at 1 Mbaud | Bluetooth LE advertising, a peripheral serving two centrals at once, scanning; PMU sleep and clocks, NVM erase, cross-sector write, readback and power-cycle retention | Maintainer results in December 2026. Central connection and reconnection, numeric comparison acceptance and rejection, re-bonding and encrypted reconnection with two bonded peers passed. Controller sleep and current measurements remain pending. See [C6 Bluetooth tests](../tests/esp32/BleRadioTest.md). |
| RP2040, RP2350 | Raspberry Pi Pico and Pico 2 (Cortex-M33 and Hazard3) | Clocks, timers, light-sleep wake, UART; USB CDC and [NVM power-cycle retention](../ARM/RPI/README.md#pico-2-nvm-hardware-results) on Pico 2 | Pico 2 USB CDC loopback reported zero errors over 26 intervals and the packet boundary test passed 800/800 on both cores. RP2354 and RP235xB board validation is pending. See [RP2 hardware results](architecture/core-clock-power-validation.md#rp2-hardware-results). |

RA4M1 has separate maintainer-confirmed startup/GPIO, timer, UART and USB hardware
results; IIC remains unvalidated and is deferred beyond 0.13 by maintainer
decision on October 18, 2026. For RE01, retain the model/compiler/linker
results in its port notes without relabeling them as physical tests. STM32L4 has separate
maintainer-confirmed hardware validation and project use. An unrecorded hardware
result is unknown, not proof that the port fails.

## Release build and example status

At `05e00ed`, clean USB and Bluetooth host builds/tests passed with
GCC 13.3, ASan/UBSan and leak detection disabled. The SAM4LC8C bare-metal CDC
example and its required sources compiled and linked with Arm GNU 14.3.1 in Debug and Release;
the existing RWX LOAD-segment warning remains. That script builds the sources required by the CDC example. It does not build
the complete IOC MCU library or the SAM4L timer sources.
The separate TimerDemo build check compiles and links all seven timer device
selections in Debug and Release with Arm GNU 14.3.1.

Full IOC library/application builds and final hardware checks are required
before release. Earlier measurements do not certify later changes.

The legacy `UartSdkLoopbackTest` and `UartLoopbackSdk5` target projects were
removed in [PR 79](https://github.com/IOsonata/IOsonata/pull/79).
The shared SDK UART source remains. The nRF52840
[BuzzerDemo](../ARM/Nordic/nRF52/nRF52840/exemples/BuzzerDemo/README.md)
uses the shared audio-layer buzzer player in
`exemples/audio/buzzer_demo.cpp` with application-owned `board.h` pin
selection. Host playback tests and selected-source Debug/Release ARM builds
have passed; Nordic PWM register tests cover stop/restart and inactive-pin
handling. These are not full IOC library builds. The latest player, named
effects and sweep quality have not yet been listening-tested on hardware.

## Desktop targets

macOS, Linux and Windows source is for host interfaces, tools and tests.
These are not MCU ports and are not included in the MCU tables.
Host tests cannot establish peripheral timing or electrical behavior.

## Updating this inventory

For implementation changes, describe the usable peripherals and applications,
link their drivers and projects, and record mode or integration limits beside
them. Update all affected MCU rows, including shared implementations. Keep
port maturity separate from the scope of an individual hardware test.

For build or hardware results, record the MCU and board, IOsonata commit,
IOcomposer/compiler versions, SDK or binary-component revisions, Debug/Release
build result, applications exercised and remaining limitations. Preserve
older maintainer results with their original scope when some metadata is
missing; do not silently promote them to a test of the current tree.

## Reporting a target issue

Include the MCU/core and board, project path, Debug/Release profile, IOsonata
revision, compiler/SDK versions, relevant `board.h` configuration, complete
build log and flash/runtime output.

## Related documentation

- [Documentation index](README.md)
- [Getting Started](getting-started.md)
- [IOcomposer workflow](architecture/iocomposer-workflow.md)

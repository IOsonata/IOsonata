# ESP32-C6 packet-engine investigation

The [startup probe](README.md) has a passing maintainer hardware result for
independent PHY calibration and the MAC-ready request. This document records
the packet-engine facts checked so far. It is not a working packet driver or
a complete initialization sequence.

The subsequent [WifiMacPacketTest](../WifiMacPacketTest/README.md) implements the
combined packet initialization/RX/TX acceptance block. Its
[register notes](../WifiMacPacketTest/register-notes.md) record the additional
descriptor, metadata and TX evidence. The open questions below are retained as
the historical startup-stage assessment. The subsequent maintainer run after
`ecbc3f58` reports `PACKET BLOCK PASS`; its complete evidence and scope are
recorded in the packet-test README.

## Reference and evidence limits

Register operations and descriptor initialization below were checked in the
C6 `libpp.a` from Espressif commit
[`c1f74dcf9151ae21b7a3850b90952796a2806358`](https://github.com/espressif/esp32-wifi-lib/tree/c1f74dcf9151ae21b7a3850b90952796a2806358/esp32c6).
Its SHA-256 is
`bab079bb63fa65e3b54e95ad4dce608daca0d55cc198fc7ef95716847687ab02`.
The archive is inspected as a hardware reference; the startup probe does not
link it or call its functions.

These are observations of the pinned C6 implementation as recorded at the
startup stage. Later independent hardware validation and corrections belong
to the linked packet-test records; this historical layout is not a substitute
for the current implementation. Register names below follow the reference
function names and do not imply a published C6 MAC register API.

## Receive registers

| Address | Observed operation | Reference function |
| --- | --- | --- |
| `0x600A4080` | Set or clear bit 31 to enable or disable RX | `hal_mac_rx_enable`, `hal_mac_rx_disable` |
| `0x600A4080` | Set bit 0 for descriptor reload; read bit 0 for reload status | `hal_mac_rx_set_dscr_reload`, `hal_mac_rx_is_dscr_reload` |
| `0x600A4084` | Write the full descriptor pointer | `hal_mac_rx_set_base`, `mac_rxbuf_init` |
| `0x600A4088` | Read raw next-descriptor value | `hal_mac_rx_read_rxdscrnext` |
| `0x600A408C` | Read raw last-descriptor value | `hal_mac_rx_read_rxdscrlast` |
| `0x600A4C70` | Supply the upper address bits when reconstructing the last descriptor | `hal_mac_rx_get_last_dscr` |
| `0x600A40A8` | Read bits 31:16 as RX end state | `hal_mac_rx_get_end_state` |

The last-descriptor helper combines the two registers as:

```c
(RX_LAST & 0x000FFFFFU) | (ADDRESS_HIGH & 0xFFF00000U)
```

Therefore the raw `RX_LAST` value must not be treated as a complete pointer.
Likewise, the startup probe's reset `RX_BASE=0x00800000` is not an application
buffer address.

The maintainer's reset snapshot has RX bit 31 set. A new receive test must clear
that bit before binding a descriptor list, establish the required idle/reload
sequence, and finish initialization before enabling reception. It must use a
bounded reload wait with a diagnostic on failure. Clearing the enable bit alone
has not yet been shown to drain in-flight DMA, so live buffer replacement must
not rely on that assumption.

## Receive descriptor initialization

`wDev_Rxbuf_Init` in `wdev.o` allocates 12 bytes per descriptor and initializes
the following layout:

| Byte offset | Observed content |
| --- | --- |
| `0` | Control word: size in bits 13:0; length in bits 27:14; bit 31 set when submitted; bits 30 and 29 cleared |
| `4` | Full buffer pointer |
| `8` | Full next-descriptor pointer; the final link is zero |

The allocator zeroes the descriptor storage. For a buffer capacity `N`, the
final initial control word is `0x80000000U | (N << 14) | N`. The function
allocates an additional four bytes beyond `N`, excludes them from the size and
length fields, and writes a guard word there. It also writes a marker at the
beginning of the receive buffer.

This establishes the initialization layout, not the complete completion or
recycling rules. Before implementing buffer reuse, check the receive-completion
path for ownership changes, frame boundaries, partial descriptors, list
exhaustion and the ordering of DMA writes. The older ESP32/S2 descriptor layout
must not be substituted for this C6 layout.

The vendor initialization log refers to a 92-byte RX header. That constant
alone does not establish a fixed frame offset: metadata, optional CSI data,
length and FCS handling still need to be checked against this pinned C6
implementation and actual received frames. Do not parse a frame at offset 92
solely from that log string or from another chip's driver.

## Initialization still to establish

The ready handshake is the start of the vendor `hal_init`, not its completion.
The checked call sequence also includes the following work:

| Work | Reference functions | Remaining evidence for an independent implementation |
| --- | --- | --- |
| TX/RX timing and common controls | `mac_txrx_init`, `hal_he_set_mac_delay`, `hal_he_set_bbrxhung_time` | Determine required settings and the chip-dependent timing choice |
| Receive policy and descriptor base | `hal_mac_rx_set_policy`, `mac_rxbuf_init` | Establish filters, idle state and bounded descriptor reload |
| HE state | `hal_he_init` and its callees | Determine which initialization is required even for legacy beacon RX |
| Last-buffer handling | `mac_last_rxbuf_init` | Establish the filter settings and buffer-exhaustion behavior |
| Response rates and antenna selection | `hal_mac_rate_autoack_init`, `hal_attenna_init` | Verify rates, antenna routing and automatic responses |
| Channel selection and PHY receive state | PHY `chip_v7_set_chan`, `phy_wifi_enable_set` and their callers | Verify the C6 calling sequence and arguments with the retained PHY version |
| MAC interrupt routing and completion | MAC event functions and existing IOsonata interrupt services | Identify required event bits, clear order and descriptor ownership transfer |
| Transmit queues | `hal_mac_txq_enable` and TX queue helpers | Establish descriptor/PMD layout, rates, submission and completion/error states |
| Coexistence and radio release | `hal_coex_pti_init` and radio-control callers | Establish the single-radio setup and a clean stop with DMA quiescent |

The retained PHY archive exports channel-selection and Wi-Fi-enable functions,
but symbol availability alone does not prove their calling convention or the
required MAC/PHY ordering. The public C6 ROM maps do not document the missing
packet-engine setup.

## Next hardware acceptance block

The next diagnostic should cover packet initialization, beacon reception and
frame transmission together. Its hardware acceptance requires:

1. Correct descriptor placement and guard checks before and after RX, including
   list exhaustion and a bounded stop with no DMA writes into released buffers.
2. Beacon reception on a known 2.4 GHz AP channel, with valid frame bounds and
   the expected BSSID. If no frame is received, report that explicitly; never
   mark RX PASS based only on register reads.
3. A transmitted frame observed by a receiver, plus the corresponding hardware
   completion/error state. Queue acceptance is not evidence of over-the-air TX.
4. Hardware acknowledgement tested separately with a suitable unicast exchange;
   broadcast probe requests cannot establish ACK behavior.
5. MAC interrupt delivery and cleanup, with CPU interrupt state preserved and
   no new global masking or timer callback dependency.

Keep this work in the dedicated hardware diagnostic until its behavior is
understood. Use the existing IOsonata clock, shared PHY, interrupt, UART and
application services. The passing startup program and validated production
drivers remain the baseline. No validated library change is justified by these
unresolved packet-engine details.

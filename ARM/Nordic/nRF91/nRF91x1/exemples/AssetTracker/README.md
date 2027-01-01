# AssetTracker

GNSS position reports over LTE-M and MQTT/TLS on WildThing51 or Thingy:91 X.
This is a bare-metal IOsonata example: `GnssNrf91` on `ModemIpcIntrf`, `Lte`,
`SockIntrf`, the existing MQTT 3.1.1 client, and `AppRun`. It uses static
storage and the application event queue. It does not require Zephyr or a
particular cloud service.

Application startup, reporting and recovery are in
[asset_tracker.cpp](../../../../../../exemples/asset_tracker/asset_tracker.cpp).
Configuration is in [src/board.h](src/board.h), which selects WildThing51 by
default. For Thingy, select `BOARD=THINGY91X` in both compiler settings and
follow the [Thingy bring-up guide](../../../../../../docs/thingy91x-bringup.md)
for antenna provisioning and the stock nRF5340 USB bridge. There is no shared
example startup helper.

## Configure before building

The broker host is deliberately empty. Set these values in `board.h` before
starting the modem:

| Setting | Purpose |
| --- | --- |
| `TRACKER_HOST`, `TRACKER_PORT` | Your MQTT broker DNS name and TLS port; default port 8883. |
| `TRACKER_CLIENT_ID` | A different MQTT client ID for each board. |
| `TRACKER_TOPIC` | Your publish topic, without `+` or `#`; maximum 192 bytes. |
| `TRACKER_USERNAME`, `TRACKER_PASSWORD` | Optional broker credentials; both default to `nullptr`. |
| `TRACKER_TLS_SEC_TAG` | Modem credential tag reserved for this broker; default 42421. |
| `TRACKER_TLS_CA_CERT` | Broker CA PEM, or `nullptr` to use a CA already in that tag. |
| `TRACKER_TLS_REPLACE_CA` | Set to 1 to replace an existing CA with the supplied PEM, then restore 0. |
| `TRACKER_APN`, `TRACKER_LTE_RAT`, `TRACKER_LTE_RAT_PREF` | SIM/network settings; default APN and LTE-M. |
| `TRACKER_REPORT_MS` | Report period; default 60000 ms. |
| `TRACKER_FIX_MAX_AGE_MS` | Oldest position included as valid; default 120000 ms. |
| `TRACKER_REPORT_MAX_AGE_MS` | Maximum time to retain an unacknowledged report for retry; default 120000 ms. |

Use a broker you control or a private account: the payload contains real
coordinates. The device publishes under the configured topic; it does not
publish its IMEI. Keep actual credentials and private keys out of commits.

For the CA, replace the `nullptr` definition with the complete PEM supplied
by your broker's CA, using adjacent strings ending in `\n`:

```cpp
#define TRACKER_TLS_CA_CERT \
	"-----BEGIN CERTIFICATE-----\n" \
	"...complete base64 certificate...\n" \
	"-----END CERTIFICATE-----\n"
```

The abbreviated text above is not a usable certificate. With
`TRACKER_TLS_CA_CERT=nullptr`, a missing CA stops startup. The example checks
whether a CA exists, not whether an existing CA matches a supplied PEM; use
the replacement option when changing it. A broker requiring mutual TLS also
needs its client certificate and private key provisioned under the same
security tag before running this example. The example provisions only the CA.

TLS peer verification remains enabled and uses the configured host name.
A failed TLS connection is retried; there is no insecure transport fallback.

## Startup and power

1. Initialize the UART and local nPM1300 setup selected by `board.h`.
2. Start the timer and call `LteInit` with GNSS enabled in the modem system mode.
3. Put the radio in flight mode, check/provision the CA, and resume LTE.
4. Initialize the GNSS IPC interface and receiver, then run the application
   event queue. Open MQTT/TLS after LTE registration.

`PMIC_ENABLE=1` is the default. The example initializes I2C2 on SDA P0.11 /
SCL P0.12 for WildThing51, or SDA P0.09 / SCL P0.08 for Thingy:91 X,
probes/configures the nPM1300, and applies a 500 mA input limit
before starting the modem. Bus, PMIC or input-current failure stops startup.
`PMIC_ENABLE=0` omits this setup; `PMIC_INPUT_CURRENT_MA=0` preserves the
existing current limit. The default leaves regulator voltages unchanged and
disables charging. The companion MCU must not also configure the shared PMIC.

The default receiver mode is continuous, one fix per second, with no search
timeout. This allows an unassisted cold start to keep searching. LTE is
configured without PSM/eDRX requests for this first bring-up example. This is
not a battery-life measurement or a low-power tracking profile.
`TRACKER_FIX_INTERVAL` and `TRACKER_FIX_TIMEOUT` select the existing receiver's
periodic mode when required. GNSS shares the radio with LTE and can be held
off while LTE is active; the console reports these transitions.

Thingy:91 X selects its COEX0 GNSS LNA command in `board.h`.
No DK-specific antenna/LNA command is assumed for WildThing51. If the fitted
GNSS antenna circuit requires modem control, define `GNSS_CMD_LIST` in
`board.h` using its confirmed wiring. Check antenna supply and RF routing
before judging GNSS acquisition from the absence of a fix.

## Build and bench test

1. Import `ARM/Nordic/nRF91/nRF91x1/lib/ioc` and this example's `ioc` into
   IOcomposer. Build both with the same Debug or Release configuration.
   The existing `NRF9120_XXAA`, linker script and cellular nRF9120 hard-float
   Modem library selection are retained, as in MqttTlsDemo and GnssDemo.
   The projects expect `external/sdk-nrfxlib` alongside the IOsonata checkout.
2. Flash AssetTracker on the nRF9151. For its console, run the existing
   nRF52840 `UartUsbBridge` with `BOARD=WILDTHING51` and open it at 115200,
   8-N-1, no flow control. An already-installed HciController can instead
   provide its CDC 1 console bridge. This application does not require BLE.
3. Keep the working supply, SIM and LTE antenna from LteUdp. Attach the
   appropriate GNSS antenna and give it a clear view of the sky.
4. Subscribe to `TRACKER_TOPIC` with your broker client using its TLS and
   authentication settings. Confirm the `AssetTracker` banner and
   `PMIC ready; input-current limit 500 mA` before modem activity, followed by
   `GNSS searching`, LTE registration and `Report 1 acknowledged`.
5. Check the received JSON. Until a fix is acquired, expect `fix_valid:false`
   and null coordinates. After acquisition, confirm location, UTC and
   increasing sequence numbers across at least three reports. Without
   assistance, the first fix can take several minutes.
6. Obstruct GNSS reception. After the configured maximum fix age, coordinates
   must become null. Restore sky view and confirm fresh coordinates resume.
7. Stop broker access and restore it. Expect bounded reconnect attempts and
   resumed acknowledgements. A retry can repeat a sequence number. Check
   signal-unavailable reporting if the modem returns no measurement.

Record firmware/library revisions, build configuration, broker TLS result,
time to first fix and the three received reports. Modem-fault recovery and
extended simultaneous LTE/GNSS operation need separate hardware observation.

## Payload and delivery

Example synthetic payload:

```json
{"seq":1,"uptime_ms":60000,"fix_valid":true,"fix_age_ms":1000,"utc":"2026-12-29T12:34:56Z","latitude":45.1234567,"longitude":-73.7654321,"accuracy_m":4.3,"rsrp_dbm":-120,"gnss":"running"}
```

| Field | Meaning |
| --- | --- |
| `seq` | Report sequence within this application boot; retries retain it. |
| `uptime_ms` | Report creation time on the 32-bit millisecond timer; wraps after about 49.7 days. |
| `fix_valid` | A finite, in-range position whose acquisition age is within the limit. |
| `fix_age_ms` | Age of the last valid measurement at report creation, or null if none. |
| `utc` | Measurement UTC, or null when position/time is unavailable. |
| `latitude`, `longitude` | Degrees, or null without a fresh fix. Zero is a valid coordinate. |
| `accuracy_m` | Horizontal accuracy, or null when unavailable. |
| `rsrp_dbm` | Current LTE RSRP reading, or null when `LteGetSignal` fails. |
| `gnss` | `running`, `blocked` by LTE, or `unavailable`. This is not a fix-valid flag. |

The acquisition timestamp comes from the GNSS driver, so a delayed callback
does not make an old fix fresh. A later no-fix update retains the last good
measurement only until its age limit. Retried payloads remain unchanged;
`uptime_ms` and `fix_age_ms` describe their creation time, not arrival time.

Reports use MQTT QoS 1, retain=false, with a clean session. The console says
`acknowledged` only after PUBACK, which confirms broker acceptance, not that
a subscriber processed the report. One pending report is kept in RAM across
reconnects until its age limit; a later attempt replaces an expired report.
Offline time is not accumulated into a history. Power loss discards pending
data. QoS 1 can produce duplicates, and sequence numbers restart each boot.

Reconnect delays increase from 5 to 60 seconds and reset after an acknowledged
report. Socket events schedule MQTT processing; a one-second timer serves
keepalive, deadlines and retries. Modem operations stay outside interrupts.
After a modem fault, the LTE subsystem restarts the modem. The example waits
until `AT+CFUN?` reports active LTE, then reinitializes the GNSS interface and
receiver, even if the network has not registered yet.

## Host validation

Run from the IOsonata checkout:

```sh
python3 tests/nordic/run_asset_tracker.py
```

Set `NRFXLIB_ROOT` if sdk-nrfxlib is not at `../external/sdk-nrfxlib`. The test
uses its real public modem headers, the production MQTT client, generic LTE
logic, GNSS core and nRF91 receiver driver, timer conversion, DeviceIntrf and
application queue. Hardware interfaces and the network are simulated.

Checks cover startup ordering/failures, optional PMIC, CA provisioning,
fragmented MQTT traffic, QoS 1 acknowledgement, reconnect/backoff and report
expiry, missing/stale/invalid fixes, timer wrap, missing RSRP, full queues
and LTE-owned modem recovery. O0/O2 runs use AddressSanitizer and
UndefinedBehaviorSanitizer; syntax checks include the real nPM1300 header.
Managed source links and Debug/Release library selections are checked too.

These host checks do not perform a TLS handshake, an Arm firmware link or a
board test. Separate Debug and Release managed firmware builds passed for
WildThing51 and Thingy:91 X at IOsonata `78068b7`, with a build-only broker
setting to retain the complete GNSS/MQTT/TLS path. See the
[software completion record](../../../../../../docs/wildthing51-bringup.md#software-completion-checks-2027-01-02).
Actual broker connectivity and CA/hostname rejection, GNSS acquisition,
LTE/GNSS coexistence and power behavior remain to be verified on hardware.

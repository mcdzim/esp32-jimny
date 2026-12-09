# ESP32 Jimny

An open CAN/OBD logger and live-data gateway for the **Suzuki Jimny (JB74)**,
built on a **LilyGO T-CAN485** and a basic GPS module.

The Jimny's ECU answers almost nothing on standard OBD-II: no RPM, speed,
coolant or fuel PIDs. The data is there, but behind proprietary **KWP2000
service `0x21`** blocks. This project documents those blocks and ships
firmware that polls them read-only, logs the raw evidence and serves decoded
values on a local web page.

[![CI](https://github.com/mcdzim/esp32-jimny/actions/workflows/ci.yml/badge.svg)](https://github.com/mcdzim/esp32-jimny/actions/workflows/ci.yml)

> **Use at your own risk.** This is hobby firmware on a development board. It
> transmits diagnostic requests on your vehicle's CAN bus. It is not
> automotive-qualified, may affect your warranty and comes with no guarantee
> of any kind. Do not interact with it while driving.

## What has been decoded

From one automatic JB74, 500 kbit/s, 11-bit IDs, engine ECU at
`0x7E0`/`0x7E8` and a secondary ECU with correlated gearbox-related values at
`0x7E1`/`0x7E9`:

| Signal | Location | Scale | Status |
|---|---|---|---|
| Engine RPM | `7E1:7F[2:3]` | `/ 4` | Correlated |
| Vehicle speed | `7E1:7F[4]`, duplicate `7E0:00[0x28]` | km/h | Correlated |
| Coolant temperature | `7E1:7F[0x07]` | `- 40` °C | Correlated against dash |
| 12 V supply | `7E1:7F[0:1]` | `/ 1000` V | Confirmed against PID `0x42` |
| Fuel level | `7E0:00[0x63]` | raw, full = 241 | Preliminary; empty point uncalibrated |
| ATF temperature | `7E1:05[0x39]` | `- 40` °C | Preliminary |
| Gear | `7E1:05[0x52]` | 1–4 forward, 8 = R?, 9 = P/N | Candidate for 8/9 |
| Odometer | `7E0:34[0x0E..0x10]` | km | Candidate |

Notation is `ECU:block[byte offset]`. The full 88-identifier inventory, the
method and the disproved mappings are in
**[docs/jimny-kwp-scan.md](docs/jimny-kwp-scan.md)**. Results from other model
years, markets, manual gearboxes and diesels are very welcome; see
[CONTRIBUTING.md](CONTRIBUTING.md).

## What the firmware does

- Polls a fixed, compiled set of read-only OBD Mode 01 and KWP `0x21`
  requests, with ISO-TP reassembly. It can also run true listen-only.
- Logs `candump -L` compatible records to microSD (LittleFS fallback stores
  summaries only).
- Serves a live dashboard, raw block viewer, log downloads, Wi-Fi setup and
  OTA update over Wi-Fi.
- Reads a GPS module for position and offline UTC.
- Optional outbound-only telemetry: MQTT, Teltonika Codec8 over TCP (works
  with Traccar and similar), and a WireGuard tunnel. All default off.
- Deep-sleeps when the vehicle is parked and wakes every 15 minutes to check
  for ignition.
- Offers a one-shot 679-request read-only probe to inventory the diagnostic
  identifiers on *your* vehicle.

It deliberately has **no** write path: no UDS/KWP writes, security access,
DTC clearing, actuator tests, body-control or lock commands, and no way to
supply a CAN ID or payload from the browser, MQTT or serial.

## Hardware

- LilyGO T-CAN485 (classic ESP32)
- 9600-baud TTL GPS module (optional)
- OBD-II plug: pin 6 CAN-H, pin 14 CAN-L, pin 5 ground
- microSD card (optional, needed for raw capture)

Wiring, pin map, power and GPS caveats: **[docs/hardware.md](docs/hardware.md)**.

**Before connecting to the car**, remove the board's fixed 120 Ω CAN
terminator (`RY2`) and do not power the board directly from OBD pin 16. Both
are explained in the hardware guide.

## Build and flash

Install [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html), then:

```sh
pio run
```

With the board on USB and **disconnected from the vehicle**:

```sh
pio run -t upload
```

```sh
pio device monitor
```

Serial commands (115200 baud): `status`, `start`, `stop`, `files`, `wifi`,
`obd on`, `obd off`, `obd probe`, `help`.

Host-side unit tests need only a C++17 compiler:

```sh
sh hosttest/run.sh
```

## First use

1. Follow **[docs/first-capture.md](docs/first-capture.md)** for the bench
   check and first in-vehicle capture.
2. With no saved Wi-Fi the board starts an access point `jimny-can-XXXXXX`.
   Its random per-device password is generated once, stored in NVS and printed
   on USB serial at boot. Connect and open `http://192.168.4.1/`.
3. The home page shows live data. `/diagnostics` has CAN health and OBD
   controls, `/logs` downloads captures, `/integrations` configures telemetry
   and `/update` is OTA.
4. Every page, API, log download and control asks for HTTP Basic credentials:
   user `admin`, password shown on USB serial.

Logs replay with standard SocketCAN tooling (`canplayer`, `candump`,
SavvyCAN's candump import).

## Configuration

Build flags in `platformio.ini`:

| Flag | Default | Meaning |
|---|---|---|
| `JIMNY_CAN_BITRATE` | `500000` | 125000, 250000, 500000 or 1000000 |
| `JIMNY_OBD_POLL_DEFAULT` | `1` | First-boot polling state; the saved setting wins afterwards |
| `JIMNY_SERIAL_FRAME_OUTPUT` | `0` | `1` prints every frame; bench use only, causes overruns on a busy bus |
| `JIMNY_ADMIN_AUTH` | `1` | `0` disables HTTP authentication; trusted bench networks only |

## Known limitations

- **Tested on one vehicle.** Block layouts may differ on other years, markets
  and powertrains. Run the probe and compare before trusting a decode.
- **Plain HTTP.** Authentication prevents anonymous access but does not encrypt
  credentials or data on the local network. Do not port-forward the device;
  use a trusted LAN or WireGuard for remote access.
- **Up to 15 minutes ignition-detect latency** after parking in the current
  firmware. GPIO26 can be used as an ESP32 EXT0 wake source, but CAN-activity
  wake still needs bench validation before it replaces the timer policy.
- `src/main.cpp` is still a large monolith that includes the web UI. The
  unrelated demo, NMEA 2000, CANopen and LV-BMS experiments have been removed
  from this repository; future transports belong behind explicit interfaces.

## Documentation

| Doc | Contents |
|---|---|
| [docs/hardware.md](docs/hardware.md) | Parts, wiring, pin map, power, GPS |
| [docs/first-capture.md](docs/first-capture.md) | Termination check and first capture procedure |
| [docs/jimny-kwp-scan.md](docs/jimny-kwp-scan.md) | KWP2000 identifier inventory and decode evidence |
| [docs/firmware-reference.md](docs/firmware-reference.md) | Detailed firmware behaviour, telemetry, storage, power states |
| [docs/gps.md](docs/gps.md) | Fix qualification and UTC handling |
| [docs/architecture.md](docs/architecture.md) | Data path and control boundaries |
| [docs/product.md](docs/product.md), [docs/product-roadmap.md](docs/product-roadmap.md) | Scope and longer-term plan |

Security and privacy guidance is in [SECURITY.md](SECURITY.md).

## Licence

[MIT](LICENSE). Note that the firmware links
[ElegantOTA](https://github.com/ayushsharma82/ElegantOTA), which is
AGPL-3.0; compiled binaries you distribute are subject to its terms.

Not affiliated with or endorsed by Suzuki, LilyGO or Adafruit.

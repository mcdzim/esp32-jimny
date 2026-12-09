# Jimny vehicle gateway — product roadmap

**Status:** architecture baseline, 2026-10-02
**Current prototype:** LilyGO T-CAN485 / ESP32, USB-powered bench unit
**Target:** a fieldable vehicle gateway that acquires Jimny data, records it reliably, publishes it over IP, accepts an RS485 sensor, and exposes selected values to Venus OS and NMEA 2000.

## 1. Product definition

The finished product is not an OBD dongle with features bolted onto one loop. It is a small gateway with one normalized signal model and several deliberately isolated transports.

```text
                              +---------------- Web UI / diagnostics
                              |
Vehicle CAN / OBD ---------->+-- normalized signal store --+--> local event/log store
                              |                              +--> MQTT
RS485 raw / Modbus / GNSS --->+                              +--> Influx outbox
Demo generator / log replay ->+                              +--> Venus adapter
                                                             +--> NMEA 2000 publisher
```

Every input produces typed, timestamped signals such as `vehicle.speed_kmh`, `engine.rpm`, `engine.coolant_c`, `position.latitude_deg`, and `body.locked`. Outputs consume those signals; they do not read protocol globals directly. Raw evidence remains available so decoders can be corrected later.

### Product modes

| Mode | Vehicle CAN TX | Purpose |
|---|---:|---|
| Passive capture | Never | Discover broadcast traffic and prove wiring/bitrate |
| OBD diagnostics | Fixed, bounded requests only | Read supported emissions PIDs and collect ECU evidence |
| Demo / replay | Never on vehicle CAN | Exercise the complete data pipeline without a car |
| NMEA 2000 gateway | Second CAN interface only | Publish selected normalized signals at 250 kbit/s |
| Vehicle control | Separate signed/gated build | Future auto-lock after signal and command proof |

The current firmware remains a logger/diagnostic build. Door control is not part of the same safety boundary as telemetry.

## 2. Hardware boundary

### Development mule: existing T-CAN485

- ESP32 with Wi-Fi, 4 MB flash and one native TWAI controller.
- Vehicle CAN on GPIO27/26 at the Jimny bus bitrate.
- RS485 transceiver on GPIO22/21 with enable/direction GPIO17/19.
- microSD where fitted; LittleFS fallback when absent.
- USB power for bench work; protected vehicle power must be added before unattended installation.
- The board's fixed CAN termination must not load an already terminated vehicle bus.

This mule can develop vehicle acquisition, RS485, the signal store, logging, web UI, MQTT, Influx, WireGuard and demo/replay. It **cannot simultaneously** sit on 500 kbit/s Jimny CAN and a 250 kbit/s NMEA 2000 network because it has only one CAN controller/transceiver.

### Production hardware target

| Block | Requirement | Reason |
|---|---|---|
| CAN A | Protected high-impedance vehicle CAN, selectable 125/250/500/1000 kbit/s | Jimny broadcast and bounded diagnostics |
| CAN B | Independent controller plus galvanically isolated NMEA 2000 physical layer at 250 kbit/s | Simultaneous vehicle and marine networks |
| RS485 | Protected half-duplex interface with independently controlled receiver/driver | Raw serial, Modbus RTU or GNSS/NMEA 0183 |
| Power | Automotive 9–36 V input, reverse/load-dump/transient protection, ignition sense, controlled shutdown reserve | Safe permanent OBD/vehicle installation |
| Compute | ESP32-class MCU with watchdog and at least 8 MB flash; assess PSRAM only after measurements | Dual OTA images plus useful offline storage |
| Storage | Endurance-rated removable storage or larger managed flash; power-loss-safe journal | Raw captures and offline outbox |
| Service | USB and physical recovery input; per-unit label/credentials | Manufacture and field recovery |

For CAN B, an SPI classic-CAN controller is sufficient at 250 kbit/s, but the exact controller/transceiver pair is an EVT decision. The design must preserve galvanic isolation between the NMEA 2000 network and vehicle/USB domains and follow NMEA 2000 drop, shielding and termination rules. A development board is not evidence of that electrical compliance.

### Recommended variants

1. **Gateway Lite — current board:** vehicle CAN + RS485 + Wi-Fi. Venus integration over MQTT/IP. No direct NMEA 2000 connector.
2. **Gateway Dual-CAN — product target:** vehicle CAN + isolated NMEA 2000 CAN + RS485 + protected vehicle power.

Build the shared firmware once; select capabilities from a board profile. Do not fork two application codebases.

## 3. Reuse from an earlier RS485 logger

A separately fielded ESP32 RS485 logger by the same author is the reference implementation, not a file-copy donor. Extract stable components behind Jimny-specific interfaces so fixes do not diverge.

| Capability | Reuse | Required correction for this product |
|---|---|---|
| Web shell | Dark orange responsive header, status strip, cards, navigation, common footer | Move CSS/templates out of monolithic `String` concatenation; stream pages or store constants in flash |
| Configuration | NVS namespaces, save/read-back verification, import/export, provisioned marker | Add schema migration, atomic secret handling, redacted export and per-unit credentials |
| Wi-Fi | Multiple saved SSIDs, non-blocking scan/connect/reconnect state machine, AP fallback | Captive DNS, time-boxed AP option, explicit AP re-arm and per-SSID failure state |
| WireGuard | Parsed `wg0.conf`, lifecycle tied to Wi-Fi, route remains non-default | Move DNS/netif operations to correct lwIP context; make retries non-blocking |
| InfluxDB | Timestamped line protocol, bounded RAM queue, HTTP error policy, offline republish | Move HTTP work off the acquisition loop and batch writes |
| Storage | One-time safe filesystem format, append-only outbox, bounded flash spool | Use LittleFS, CRC journal, retention/free-space policy and separate evidence logs from telemetry outbox |
| Health | Reset/crash counters, safe mode, task watchdog, delayed OTA validity | Add per-module heartbeats, core-dump summary and brownout/power-loss counters |
| RS485/Modbus | Async result handoff, register-map format, traffic counters | Add bus settings, block reads, retry policy, raw and GNSS modes; one mode owns the UART at a time |
| MQTT | **No module exists in the earlier logger** | Keep Jimny's publish-only design; add bounded outbox, QoS/retain policy and stable topic contract |

ElegantOTA's licence must be resolved before selling units: buy the commercial licence, comply with AGPL, or replace it with a small authenticated `Update.h` endpoint.

## 4. Firmware architecture

### Stable core

```text
BoardProfile
  pin map, power enables, CAN/RS485 capabilities

ConfigStore
  versioned NVS schema, verified saves, redacted export/import

SignalStore
  typed value + unit + source + quality + monotonic/UTC timestamps

EventBus
  bounded queues; no network I/O in CAN/RS485 receive paths

HealthSupervisor
  module heartbeat, queue high-water marks, watchdog, reset history, safe mode
```

### Input adapters

- `VehicleCanSource`: passive frames, bounded OBD Mode 01 poller, later decoded broadcast signals.
- `Rs485Source`: one of `disabled`, `raw`, `modbus_master`, or `nmea0183_gnss`.
- `DemoSource`: deterministic static and drive-cycle scenarios.
- `ReplaySource`: reads a closed raw capture or normalized JSONL fixture with controllable speed.

### Output adapters

- `EvidenceLogger`: raw CAN/RS485 and diagnostic events.
- `TelemetryJournal`: compact normalized samples and offline delivery state.
- `MqttPublisher`: outbound-only data/status/availability.
- `InfluxPublisher`: batched line protocol with persistent retry cursor.
- `N2kPublisher`: selected PGNs on CAN B only.
- `WebDiagnostics`: read-only live state plus authenticated configuration/actions.

During prototype development, `N2kPublisher` also has two explicitly non-production sinks: `codec_log`, which writes encoded extended frames without opening a CAN transmitter, and `same_bus_500`, which sends a compiled PGN allowlist at the Jimny bus's 500 kbit/s rate. The latter proves payload layout and scheduler behaviour with the existing controller and may coexist with OBD polling during supervised prototype testing. It is not standards-compliant NMEA 2000 and must expose its own enable state, counters and immediate disable control.

### Concurrency rule

CAN/RS485 receive and decoding must remain bounded and non-blocking. DNS, HTTP, Influx, MQTT reconnects, WireGuard setup, filesystem cleanup and web rendering may not run in those receive callbacks. Queue saturation drops the least valuable telemetry with a counter; it never blocks vehicle-bus servicing or broadens transmit permissions.

## 5. RS485 modes

Only one RS485 mode is active at a time because the board has one UART/transceiver.

| Mode | Configuration | Records / signals |
|---|---|---|
| Disabled | none | Transceiver driver disabled |
| Raw | baud, data/parity/stop, line/idle-time framing, RX-only default | Timestamped hex and optional ASCII frames |
| Modbus RTU master | bus format, slave profiles, intervals, retry/backoff | Typed registers with quality and poll statistics |
| NMEA 0183 GNSS | usually 4800/9600 8N1, sentence allowlist, checksum required | UTC, fix, lat/lon, altitude, HDOP, COG/SOG |

Raw transmission is an authenticated bench diagnostic, disabled by default and unavailable while installed in vehicle-control mode. Modbus register maps remain data files. Consecutive registers should be grouped into block reads rather than one transaction per value.

## 6. Demo and replay

Demo mode is a first-class input adapter, not fake counters in the web page.

### Built-in scenarios

- `idle`: ignition on, 0 km/h, stable 800 rpm.
- `urban_drive`: ignition, speed ramp 0→60→0, gear/reverse events, coolant warm-up, fuel and battery changes.
- `gps_route`: paired position, COG/SOG and time updates.
- `faults`: stale source, invalid checksum, queue saturation, Wi-Fi/Influx outage and reboot recovery.
- `replay`: consume a checked-in fixture or uploaded closed log at 0.25×–10× speed.

All demo values carry `source=demo` and a visible banner. Demo mode times out or remains explicitly latched after reboot according to configuration. It can publish MQTT/Influx and, on a bench-only second CAN interface, NMEA 2000. It never transmits demo frames onto vehicle CAN.

The current single-CAN mule may additionally encode the same PGNs to a log or transmit them on the **same 500 kbit/s prototype bus**. Those are NMEA-2000-shaped test frames, not an NMEA 2000 network, and the UI/API must label them `N2K codec test` rather than `NMEA 2000 active`. This mode is an explicit prototype compromise; the product target remains independent CAN A/CAN B interfaces.

### Acceptance test

A single scripted urban drive must prove:

1. expected values on the live dashboard;
2. compact local log plus raw event evidence;
3. MQTT payload/topic contract;
4. offline Influx queue, reboot persistence and later drain without duplicates;
5. NMEA 2000 PGNs visible in a CAN analyzer or Venus test adapter;
6. zero receive overruns and bounded queue/heap high-water marks.

## 7. MQTT, Influx and flash policy

### MQTT

- Base topic: configurable, stable, default `jimny/<device-id>`.
- Retained: `availability`, slow `status`, and configuration-independent identity only.
- Non-retained: `signals`, event and diagnostic samples.
- No subscribe callback in telemetry firmware. Future commands require a separate allowlisted command service and explicit acknowledgements.
- Payloads include schema version, device ID, timestamp, source and quality.

### InfluxDB

- Normalize field names and units before line-protocol generation.
- Batch samples and preserve original timestamps.
- 400/422: quarantine malformed rows; 401/403/404: long backoff; 429: server-directed/long backoff; transport failures: persistent retry.
- Report queue depth, oldest age, published/dropped/quarantined totals and last HTTP status.

### Flash efficiency and endurance

- NVS stores small configuration only; writes occur only on changed values and are read-back verified.
- LittleFS holds immutable configuration artifacts, compact event logs and a bounded append-only outbox.
- Raw CAN capture is a temporary diagnostic mode, not a permanent all-frame flash workload.
- Normal operation records changed decoded signals plus periodic snapshots; unchanged high-rate values are coalesced.
- Rotate by size, close files atomically, preserve a free-space floor, and delete oldest closed logs before touching the active file.
- Store a delivery cursor rather than rewriting a queue file after each publish; checkpoint it in batches.
- Every record family has written/dropped/CRC/recovery counters visible in diagnostics.

## 8. NMEA 2000 output

NMEA 2000 is a separate 250 kbit/s CAN network, not an alternate encoding sent onto the Jimny bus. The Dual-CAN variant must implement address claim and device identity before sending application data. A 500 kbit/s bench mode is useful for codec development, but it is not standards-compliant NMEA 2000 and no NMEA 2000 device will communicate with it at that bitrate.

### Minimum network behaviour

- ISO address claim (PGN 60928) with a stable unique NAME.
- Product information (126996), configuration information (126998) and heartbeat (126993).
- Source address conflict handling and persisted device instance.
- Correct single-frame/fast-packet handling, priorities and transmit intervals.
- NMEA 2000 CAN B only; bus-off or address-claim failure stops N2K output without affecting acquisition/logging.

### Candidate signal mapping

| Normalized signal | Candidate PGN | Gate |
|---|---:|---|
| engine RPM | 127488 Engine Parameters, Rapid Update | Verify engine instance and units |
| coolant temperature, alternator voltage, fuel rate | 127489 Engine Parameters, Dynamic | Publish only supported/valid fields |
| fuel tank level/capacity | 127505 Fluid Level | Tank instance and capacity must be configured |
| position | 129025 Position, Rapid Update | Valid GNSS fix only |
| COG/SOG | 129026 COG & SOG, Rapid Update | Valid fix and reference |
| full GNSS/time | 129029 GNSS Position Data; 126992 System Time | Correct date/time source and fix method |

Vehicle speed has no universally correct engine-PGN slot. Do not mislabel it just to make a display move; either use a defensible standardized mapping supported by the target Venus/N2K consumer or expose it through the Venus IP adapter instead.

Development starts with the open-source NMEA2000 library and a SocketCAN/CAN analyzer test fixture. Product claims remain “NMEA 2000 compatible design target” until conformance, electrical and interoperability tests are complete; certification is a separate programme.

### CANopen E-drive prototype path

Venus OS 3.70~45+ also provides an official 250/500 kbit/s
`dbus-canopen-motordrive` path. Unlike NMEA 2000, this is a CANopen SDO
client/master: Venus scans node IDs and polls a supported controller object
dictionary. A future isolated bench adapter could emulate a fixed read-only
Sevcon Gen4 node from normalized values without pretending the bus is NMEA
2000. The earlier same-bus experiment was removed from this logger.

The proposed object dictionary is intentionally narrow: identity/name,
serial, voltage, RPM, temperature proxy, and explicit zero values for current
and torque until those signals are genuinely measured. It responds only to SDO
upload requests and accepts no control/write object. This is a useful Venus UI
interoperability path, but on the single-CAN mule Venus scan/poll traffic also
lands on the vehicle bus. Production still moves the Venus/marine-facing
protocol to isolated CAN B or the IP adapter.

### LV BMS physical-link test path

An isolated bench branch may use a Pylontech-compatible LV BMS emulator at 500
kbit/s. Its purpose is narrow: prove the T-CAN485 transceiver,
wiring, termination and Venus CAN interface independently of vehicle decoding
or request/response discovery. It broadcasts the recognition set on standard
IDs `0x351`, `0x355`, `0x356`, `0x359`, `0x35C`, and `0x35E` with fixed,
clearly synthetic battery values. Enabling it excludes the other CAN producers
and exposes queue, transmit-success, transmit-failure and Venus `0x305`
heartbeat evidence. This code is not part of the logger repository. It is not a
real BMS and its limits must never be used to
control a physical charger or battery.

## 9. Roadmap and evidence gates

### Phase 0 — architecture baseline (now)

**Deliver:** this source of truth, module boundaries, risk register and test fixtures.
**Exit:** Lite and Dual-CAN boundaries approved; no claim that the current board can do simultaneous dual-bus CAN.

### Phase 1 — firmware platform on the T-CAN485

**Deliver:** modular board/config/health/network/storage/web services; UI shell from the earlier logger; multi-SSID/AP recovery; verified config persistence; safe-mode/rollback diagnostics.
**Exit:** 100 reboot/power-cycle config test, Wi-Fi loss/recovery test, OTA rollback test, no acquisition starvation during network faults.

### Phase 2 — normalized data and demo pipeline

**Deliver:** SignalStore, demo scenarios, replay fixtures, compact journal, MQTT and Influx outboxes, downloadable support bundle, and an N2K codec-log sink. Optionally exercise the compiled PGN allowlist on the shared 500 kbit/s prototype bus.
**Exit:** scripted demo passes the six acceptance checks above and survives a power cut with bounded loss; codec fixtures match expected 29-bit identifiers/payload bytes; shared-bus testing records TX/failure/bus-off counters and proves immediate disable/recovery.

### Phase 3 — RS485

**Deliver:** configurable raw RX, Modbus master and NMEA 0183 GNSS modes with traffic/error diagnostics.
**Exit:** loopback/raw soak, Modbus simulator matrix, GNSS checksum/fix tests, no bus-driver activity while disabled.

### Phase 4 — vehicle discovery

**Deliver:** labelled passive captures, bounded OBD discovery, decoder definitions, source-quality metrics.
**Exit:** speed/RPM/ignition/locks and desired engine values repeat across several drives; raw evidence and decoder tests are committed. No control TX.

### Phase 5 — Venus and NMEA 2000

**Deliver A first:** bounded 500 kbit/s CANopen E-drive emulator on the current
mule plus a Venus service consuming MQTT/IP and publishing values locally.
**Deliver B:** second-CAN bench mule, N2K identity/address claim and candidate PGNs.
**Exit:** CANopen scan/poll proof, cold-start/address-conflict tests, analyzer
validation, Venus interoperability and 24-hour bus soak with no bus-off/queue loss.

### Phase 6 — auto-lock control, separate gate

**Deliver:** replay-tested, fixed allowlisted command with freshness, plausibility, hysteresis, one-shot-per-drive, rate limit and physical/build disable.
**Exit:** bench-HIL evidence, stationary vehicle test, rollback plan, then supervised closed-course test. Any stale/invalid/reset/network/storage state leaves control output off.

### Phase 7 — EVT → DVT → PVT

- **EVT:** protected power, dual CAN isolation, RS485 electrical validation, thermal/current/transient measurements.
- **DVT:** enclosure/harness, EMC pre-scan, environmental/power-cycle soak, filesystem endurance, security and recovery tests.
- **PVT:** per-unit keys/labels, manufacturing test fixture, calibration/programming record, traceable firmware and rollback image.

## 10. Decisions and risks

| Decision / risk | Current position |
|---|---|
| Direct N2K or Venus IP first | Venus IP first for speed; dual-CAN remains the finished hardware target |
| Current T-CAN485 as final hardware | No; it is the development mule |
| Raw CAN retained forever in flash | No; diagnostic sessions only, compact signals in normal operation |
| Remote MQTT commands | No in telemetry firmware |
| Auto-lock in general logger build | No; separate gated capability after vehicle evidence |
| ElegantOTA licensing | Resolve before commercial release or replace |
| HTTP credentials / plaintext NVS | Acceptable only for prototype LAN/VPN; production requires documented trust boundary or encrypted design |
| NMEA 2000 certification | Not claimed; conformance/certification is a later commercial decision |

## 11. Immediate implementation order

1. Refactor current single-file firmware around `BoardProfile`, `ConfigStore`, `SignalStore`, `HealthSupervisor` and source/output adapters without changing observed CAN behaviour.
2. Port the earlier logger’s multi-network/AP recovery, verified persistence and UI shell; fix the known blocking/race items as part of the port.
3. Add deterministic demo + replay, an N2K codec-log sink, and optional shared-bus 500 kbit/s prototype output; use them to finish MQTT, Influx and flash retention before the car returns.
4. Add RS485 raw mode, then NMEA 0183 GNSS, then profile-driven Modbus RTU.
5. Build the Venus IP adapter.
6. Resume vehicle acquisition and decoder work when the car is available.
7. Build the isolated CAN-B bench mule and NMEA 2000 publisher.

This order maximizes what can be proved on USB today and defers vehicle transmission and custom hardware until the evidence justifies them.

## Evidence basis

Reviewed 2026-10-02:

- the Jimny firmware and docs in this repository as of that date;
- the fielded RS485 logger implementation (config, Wi-Fi, WireGuard, InfluxDB, storage, Modbus and web modules) and its unresolved production-hardening findings;
- LilyGO T-CAN485 board profile already verified in this repository: switched 5 V peripheral enable GPIO16, CAN mode GPIO23, TWAI GPIO27/26, RS485 GPIO22/21 with GPIO17/19 controls, WS2812 GPIO4. The CAN transceiver itself is supplied from 3.3 V.

This is an architecture and test roadmap, not evidence that the proposed production hardware has passed automotive, EMC or NMEA 2000 conformance testing.

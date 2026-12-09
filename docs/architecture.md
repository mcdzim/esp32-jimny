# Architecture and staged scope

## Current prototype

```text
Jimny OBD CAN / ISO 15765-4 (500 kbit/s)
        |
        v
T-CAN485 transceiver <-> ESP32 TWAI passive or bounded OBD Mode 01 polling
                                  -> microSD or LittleFS candump log
                                  -> USB status/commands
                                  -> Wi-Fi diagnostics/ElegantOTA
                                  -> optional publish-only MQTT
                                  -> optional WireGuard transport

UART1 GNSS -----------------> normalized signal store -> telemetry adapters
RS485 (parked scope) --------^                         -> local evidence log
```

The fitted Adafruit Ultimate GPS is a separate TTL source on UART1
(RX GPIO34, TX GPIO18, 9600 baud). It does not consume the onboard RS485
transceiver on UART2. Only checksum-valid, active fixes younger than ten
seconds are marked position-valid; stale coordinates remain observable for
diagnostics but are excluded from Codec8 telemetry.

If microSD is absent, logging falls back to the onboard LittleFS partition.
Loss of both storage backends does not change CAN behaviour: capture continues
to the receive counters, logging stops, and the error is reported over serial. Loss of
power stops all CAN output. Passive mode is true TWAI listen-only. OBD mode has
one hard-coded transmit helper used by the low-rate functional `0x7DF` poller
and the fixed one-shot address probe; it accepts no external identifier,
service, PID, or payload. The board must have its factory 120-ohm termination
removed before use as a vehicle-bus stub.

## Diagnostic polling boundary

The initial passive test returned no frames, which is consistent with a
diagnostic connector that only exposes request/response traffic. OBD mode first
requests PID pages `00`, `20`, and onward while each response advertises a next
page. It then cycles a curated set of advertised PIDs at 750 ms intervals and
accepts replies from `0x7E8–0x7EF`. It exposes per-ECU counts, supported-page
bitmaps, latency, negative responses, and decoded engine values. It does not
implement ISO-TP multi-frame requests, UDS, security access, ECU coding, or
body-control commands.

An authenticated one-shot address probe can pause normal polling for roughly
15 seconds. Its sequence is compiled into firmware: Mode 01 PIDs `00`, `0C`,
and `0D` to 11-bit functional `0x7DF`, each 11-bit physical request ID
`0x7E0–0x7E7`, and 29-bit functional `0x18DB33F1`, at 500 ms intervals. The web
request supplies no CAN fields. Response and negative-response step masks plus
raw `probe-tx`/RX records provide the evidence; normal polling resumes
automatically.

## Flash retention policy

MicroSD stores complete RX and poll-TX evidence. LittleFS stores all received
frames, filters the repetitive locally generated poll frames, and appends a
one-minute summary containing counters and current decoded values. Files rotate
at 256 KiB; oldest closed files are deleted only when needed to retain 384 KiB
free. Logging failure never broadens the CAN transmit policy.

## Network control boundary

MQTT is outbound-only and publishes health/status JSON. The firmware defines no
MQTT callback or subscription, so broker input cannot reach CAN. WireGuard is a
transport only; enabling it does not enable MQTT or change CAN behaviour.
Wi-Fi, MQTT, and WireGuard configuration live in NVS and survive OTA. Loss of
station Wi-Fi stops MQTT and WireGuard; the fallback AP remains locally
available and station reconnect brings enabled integrations back up.
WireGuard retries failed endpoint DNS/start attempts every 30 seconds while
station Wi-Fi is available instead of remaining down after a transient boot
resolver failure.

MQTT also publishes normalized signal JSON to `<base-topic>/signals`. Live
OBD/GNSS adapters feed the shared signal store.

The optional Teltonika client is a separate outbound adapter over raw TCP. It
stores each normalized snapshot as a fixed 44-byte, CRC-protected record in a
bounded 768 KiB append-only outbox, then encodes the oldest point as a one-record
Codec8 packet using the same IO IDs as the deployed FMC003 fleet. The durable
delivery cursor advances only after a packet-count ACK of one; reconnect and
reboot replay an uncertain point instead of dropping it. Atomic metadata and
queue compaction prefer duplicate replay over data loss during a power cut.
New points require trusted UTC from a validated GPS sentence or NTP, stale
fields are omitted, and GPS fields require a genuine qualified fix. NTP takes
precedence when connected; GPS makes cold/offline boots immediately usable.
Codec12 commands are not
implemented, leaving no Teltonika-to-CAN control path. Ignition-off reporting
is rate-limited to one minute.

## Development-mule parked power policy

The current T-CAN485 has no independent ignition-sense input. GPIO26 is ESP32
RTC IO 7 and can support EXT0 wake, while the onboard SN65HVD231 remains powered
from the 3.3 V rail. CAN-activity wake is therefore possible, but is not enabled
in this firmware until exact-board current, wake reliability and first-frame
loss are validated. Firmware currently uses the proved diagnostic-bus timeout
as a conservative parked-state signal, then uses a 15-minute timer wake plus
one bounded PID `0x42` probe. Parked entry closes
the active evidence log, places the fitted MTK GPS in standby, disconnects
MQTT/Teltonika/WireGuard, disables Wi-Fi, turns off the WS2812 and drops the
switched 5 V peripheral rail before deep sleep; the CAN transceiver remains on
the board's 3.3 V rail. On timer wake the rail and TWAI controller start first.
A valid ECU reply continues the normal active
boot. With no reply, a bounded parked-heartbeat path mounts the durable outbox,
waits for a fresh GPS fix when available, queues an ignition-off record, and
tries station-only Wi-Fi delivery. It never starts the fallback AP and returns
to deep sleep with the ordered queue intact after the delivery window or
immediately when Wi-Fi is unavailable. This deliberately trades instant wake
for much lower parked draw, with a maximum nominal ignition-detection delay of
about 15 minutes. RS485, OTA, probe and CAN-recovery modes inhibit parked entry
because those services require their normal timing or interfaces.

The electrical-awake decision is separate from proprietary-data freshness. A
positive OBD response holds `vehicle_awake` for 75 seconds during active
operation, so genuine PID42 replies prevent parked entry and keep ignition true
even if the rotating KWP
service-21 poller encounters three unsupported/time-out blocks. Standard PID
responses update their own diagnostic fields only; they never refresh the
normalized multi-signal snapshot. RPM, coolant, speed, fuel and voltage are
published only from a fresh KWP aggregate snapshot. During reacquisition the
API/UI report `awake` / `Reacquiring`, not off and not stale numeric values.

Parked entry has a persisted delay after the diagnostic-bus sleep transition:
five minutes by default, adjustable from zero to 120 minutes on the integrations
page. This leaves telemetry and logging active long enough for final delivery,
and permits a 30-minute development window without rebuilding firmware. Live
status exposes the configured delay, pending/remaining state, queue evidence,
and whether a post-sleep ignition-off Codec8 record was queued or ACKed. Parked
entry is blocked until the off record is durably queued, but neither an offline
backlog nor a missing server ACK can keep the vehicle awake.

This is a bounded firmware saving, not an automotive quiescent-current claim.
The timer probe briefly powers the switched peripheral rail once per 15 minutes,
then powers the GPS and Wi-Fi for a bounded heartbeat attempt when the engine
remains off. The development board has no load-dump-rated supply or switched
storage rail.
The production target still requires protected power, a hardware ignition
input, controlled shutdown energy and measured sleep/wake current.

OTA start quiesces CAN acquisition, GPS, logging and publishers while retaining
the upload transport. Progress is observed per received upload chunk. A
30-second no-progress watchdog aborts the inactive-slot write and reboots the
unchanged active image, preventing a disconnected uploader from leaving those
services stopped indefinitely.

## Planned data path

```text
raw CAN + optional RS485 GNSS
        -> timestamped local files
        -> decoder/derived signals
        -> Wi-Fi outbox
        -> InfluxDB
        -> Venus OS adapter
```

Raw capture remains the evidence source. Decoded values are derived records so
that signal definitions can be corrected without losing the original traffic.

## Control boundary

Door locking is intentionally absent from the passive logger. A future control
build must be explicitly enabled and must not transmit until all of these are
true:

- speed and lock state have been identified from multiple labelled captures;
- the lock command has been observed or derived and replay-tested on a bench;
- speed input is fresh, plausible, and above the threshold with hysteresis;
- the command is one-shot per ignition/drive cycle and rate-limited;
- stale/missing CAN, reset, storage failure, or network loss leaves outputs off;
- a physical or build-time disable path exists;
- vehicle testing starts stationary with an analyzer and rollback plan.

## NMEA 2000 constraint

NMEA 2000 is CAN at 250 kbit/s with its own electrical/network requirements.
The T-CAN485 has one TWAI controller and one CAN transceiver, so it cannot be on
the 500 kbit/s Jimny bus and a 250 kbit/s NMEA 2000 network simultaneously.
Options are:

1. send decoded data over Wi-Fi/MQTT to a Venus OS service that publishes it;
2. add a second SPI CAN controller plus an isolated NMEA 2000 transceiver; or
3. use a separate NMEA 2000 gateway device.

Option 1 is the lowest-risk next step after signal decoding.

NMEA 2000 and Venus/CANopen experiments were removed from this logger so its
vehicle-bus boundary stays narrow. Any future implementation needs a separate
CAN interface and its own test evidence.

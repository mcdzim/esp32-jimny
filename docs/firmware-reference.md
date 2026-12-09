# Firmware reference

Detailed behaviour of the current firmware. Start with the
[README](../README.md) and [hardware guide](hardware.md) first.

## Behaviour profile (v0.21)

- Classic CAN at **500 kbit/s**, accepting standard and extended frames.
- OBD poll mode sends one functional request to standard ID `0x7DF` every 750
  ms. It recursively discovers supported Mode 01 PID pages, then polls only a
  curated subset that the vehicle advertises. Responses are expected on
  `0x7E8–0x7EF`, tracked separately per ECU with response latency and negative
  response counters.
- A completed 679-request read-only scan identified 88 proprietary KWP2000
  identifiers across the engine and secondary ECUs. The firmware continuously
  polls a bounded 26-block dynamic subset using service `0x21`, one request at
  a time, with ISO-TP assembly and per-block timeout/change counters. `/live`
  and `/api/live` expose decoded standard values, ECU identities, the complete
  identifier inventory, and indexed raw bytes without inventing unverified
  signal labels. See [the scan report](jimny-kwp-scan.md).
- When three consecutive diagnostic reads time out, the live poller enters a
  parked power state after the final ignition-off point is durably queued. It
  closes the log, places the fitted MTK GPS in
  standby, disconnects MQTT, Teltonika and WireGuard, disables Wi-Fi and the
  switched 5 V peripheral rail, then enters deep sleep. A 15-minute timer briefly
  wakes the ESP32 and sends one proven
  functional PID `0x42` voltage check before networking or storage starts. A
  valid reply restores the normal boot, full KWP/OBD polling, logging and
  networking. With no reply, it mounts the durable outbox, obtains a fresh GPS
  fix when available, queues an ignition-off heartbeat, and makes one bounded
  station-only Wi-Fi delivery attempt. GPS acquisition uses a 20-second base
  window and extends to at most 45 seconds only when valid NMEA is arriving and
  satellites show a partial lock; a disconnected receiver or covered vehicle
  does not waste the extension. It sleeps again with unsent records
  intact when Wi-Fi or the server is unavailable. The current T-CAN485 has no
  independent ignition input. GPIO26 can act as an EXT0 wake source, but that
  path is not enabled until exact-board current, wake reliability and first-frame
  loss are validated. The deployed timer policy therefore has up to about 15
  minutes of ignition-detection latency.
- A genuine positive OBD reply is retained as authoritative electrical-awake
  evidence for 75 seconds during active operation. That reply
  inhibits parked entry and publishes ignition on even if three proprietary
  service-21 requests time out. It does not make cached RPM, coolant, speed or
  fuel values valid: those require a fresh proved KWP aggregate snapshot. The
  API/UI therefore distinguish `awake` / `Reacquiring` from both `off` and
  `live`, measured vehicle data.
- Parked entry is delayed for five minutes by default after diagnostic sleep,
  leaving telemetry and logging active for final delivery. The integrations
  page persists any value from zero to 120 minutes; 30 minutes is useful for
  development without rebuilding firmware. Entry additionally requires the
  final ignition-off point to be durably stored. Queue depth and server
  availability do not block sleep. Status reports the remaining delay, queue
  depth, confirmed-delivery total, and both queued and ACK evidence.
- Deep-sleep timer probes do not write the NVS boot counter. RTC memory exposes
  sleep-entry, timer-probe, heartbeat, offline/no-fix and successful
  vehicle-wake counts after the next active boot. Remote HTTP/OTA access is
  intentionally unavailable between parked heartbeats; turn the ignition on
  and allow one wake interval.
- OTA writes only the inactive application slot and records byte progress in
  status. If an upload makes no progress for 30 seconds, the firmware aborts
  the inactive-slot write and reboots the unchanged active image so CAN, GPS,
  logging and telemetry cannot remain quiesced after an abandoned transfer.
- Preliminary drive/refill decoding feeds normalized RPM, vehicle speed and
  coolant values from the proprietary KWP blocks while retaining every raw
  byte and an explicit quality label. Fuel remains available in local
  engineering diagnostics and outbound Codec8 telemetry, but v0.21 omits the
  repeatable `0%` acquisition placeholder seen at the start of a drive.
  Positive readings continue to publish. Automatic gear
  codes 1-4 are exposed from `7E1:05[0x52]`; codes 8 and 9 remain visibly
  labelled reverse and Park/Neutral candidates until a controlled selector
  sweep distinguishes them.
- The dashboard or `obd off` serial command returns the controller to true
  `TWAI_MODE_LISTEN_ONLY`; the selected mode is retained across reboots.
- No UDS, body-control, door-lock, arbitrary-ID, or web-supplied transmit path
  exists.
- Starts a new `/jimny-NNNN.log` automatically on every boot. It prefers
  microSD and falls back to onboard LittleFS when no card is present.
- Writes `candump -L` compatible records using monotonic uptime timestamps.
- Continues receiving and reports status over USB serial if both storage
  backends fail.
- Reports receive-queue overflow, bus errors, dropped records, heap minima,
  reboot count/reason, per-ECU OBD counts, storage state, MQTT, and WireGuard.
- Starts as a password-protected Wi-Fi access point when no saved network is
  available, and reconnects to saved Wi-Fi automatically.
- Serves a live vehicle-data home page, secondary engineering diagnostics,
  Wi-Fi setup, JSON status endpoints,
  and ElegantOTA update page. Protected actions and OTA use HTTP Basic
  authentication (`admin` / the device password) unless the firmware is built
  with `-D JIMNY_ADMIN_AUTH=0`.
- Supports optional outbound-only MQTT status publishing and an optional
  WireGuard tunnel imported from a standard `wg0.conf`. Both default disabled.
- Provides a one-shot, read-only 679-step diagnostic probe covering standard
  OBD discovery, physical `0x7E0–0x7E7`, standard UDS identity/DTC reads,
  KWP2000 ECU identification and all service `0x21` local identifiers, plus
  29-bit functional addressing. It cannot accept an identifier, service, PID,
  or payload from the browser and automatically returns to normal polling when
  complete.
- The product profile is a logger and outbound telemetry device. Unrelated
  demo, NMEA 2000, CANopen E-drive and LV-BMS emulation experiments are not
  part of this repository.
- MQTT now publishes non-retained normalized signal JSON to
  `<base-topic>/signals` as well as retained status/availability.
- Adds persisted RS485 modes: disabled, raw 8N1 capture, or NMEA 0183 GNSS.
  GNSS mode validates checksums and parses active RMC fixes. Modbus RTU remains
  the next RS485 increment and is not claimed as implemented in v0.8.
- Reads the fitted Adafruit Ultimate GPS independently on UART1 at 9600 baud
  (GPS TX to GPIO34, GPS RX from GPIO18), continuously drains a 2 KiB receive
  buffer, rejects stale/invalid fixes, and exposes byte, checksum, satellite,
  HDOP and fix-quality diagnostics. Qualified fixes feed the normalized signal
  store and the durable Teltonika Codec8 position stream; UART2 remains
  available to the onboard RS485 transceiver.
- Uses the onboard WS2812B as a received-CAN indicator: off for the first 10
  seconds after boot, green while frames have arrived in the last 10 seconds,
  and red after 10 seconds without a received frame. Its own OBD requests do
  not turn the LED green.

Example record:

```text
(12.345678) can0 123#0102030405060708
```

## Wi-Fi, diagnostics, and OTA

With no saved station credentials, the device starts an AP named
`jimny-can-XXXXXX`. A random per-device password is generated once, stored in
NVS and printed on USB serial at boot.

Connect to that AP and open `http://192.168.4.1/`. Use **Wi-Fi setup** to save a
network; the device then reboots and joins it. The same dashboard is available
at the printed address or `http://jimny-can-XXXXXX.local/`. Every web page,
API, log download and action uses HTTP Basic user `admin` with the per-device
password. ElegantOTA is at `/update`. OTA stops and
flushes the active log before writing firmware.

Wi-Fi credentials are stored in NVS and survive OTA. Leaving the password blank
while saving the same SSID preserves the existing password. If the station is
unavailable at boot, the fallback AP starts after the 12-second connection
attempt; if a live connection is lost, it starts after 30 seconds. **Forget
network / use AP** (or serial `wifi forget`) removes only the saved Wi-Fi keys
and reboots into the fallback AP.

The home page presents live vehicle and GPS data first. `/diagnostics` contains
CAN/system health and bounded OBD controls; `/logs` lists and downloads logs
from the active backend. `/api/status` and `/api/live` expose machine-readable
state. On microSD, transmitted requests are recorded as `can0-tx`; received
frames remain `can0`. On LittleFS, raw frames are counted but not written;
one-minute decoded/counter summaries remain in the log. This avoids CAN FIFO
loss while the ESP32 flash cache is unavailable during program/erase. Fit a
microSD card for full raw capture.

The OTA-compatible partition layout provides roughly 1.4 MiB for LittleFS.
Flash logs rotate at 256 KiB. On either backend, retention starts at 80% used
and removes the oldest closed logs until usage falls below 75%; the active log
is never selected for deletion. This hysteresis avoids continuously deleting a
file at the threshold. Onboard flash is a summary/telemetry fallback rather
than a replacement for microSD; summary lines are RAM-batched to minimize CAN
receive starvation during LittleFS program/erase operations.

The storage page shows total, used, and available capacity, a usage bar, and an
explicit download button for each log. Log time is always monotonic uptime, so
it remains ordered without Wi-Fi, GPS or an SD card and resets on a power
cycle. The telemetry wall clock accepts validated GPS UTC after a cold boot and
lets NTP take precedence when Wi-Fi is available. `/api/status` reports
`clock_quality` as `gps`, `ntp` or `uptime-only`, exposes GPS UTC freshness, and
keeps `log_timestamp_basis` explicit as `monotonic-uptime`.

For weak remote links, append `tail_bytes=N` to the download URL to stream only
the newest bytes of a log (bounded to 2 MiB), for example:

```text
/api/log/download?name=/jimny-0020.log&tail_bytes=524288
```

## MQTT and WireGuard

Open `/integrations` (HTTP Basic authentication, same credentials as
ElegantOTA). MQTT
publishes retained JSON status to `<base-topic>/status` every 30 seconds and a
retained online/offline marker to `<base-topic>/availability`. It deliberately
has no callback, subscriptions, command topic, or path to CAN transmission.

WireGuard accepts the usual `[Interface]` and `[Peer]` fields from a pasted
`wg0.conf`. Private and preshared keys are stored in NVS and are never returned
by the status API or settings page. The tunnel stops when station Wi-Fi is lost
and restarts after reconnection. A tunnel cannot be tested until a client
address/key and reachable peer endpoint are supplied.

## Teltonika Codec8 compatibility

The firmware can act as a telemetry-only Teltonika TCP client for any
Codec8-compatible ingest server (Traccar, flespi, or your own). Configure the
host and port under `/integrations`; it defaults disabled with no host set.
The default 15-digit synthetic
identity is deterministic from the ESP hardware MAC and can be overridden.

The client performs the normal Teltonika IMEI handshake and sends one Codec8
AVL record per packet. Each timestamped sample is first appended as a compact,
CRC-protected record to a bounded 768 KiB outbox on the active storage backend.
The oldest point is replayed first and its durable cursor advances only after
the server's four-byte record-count acknowledgement equals one. Reconnect or
power loss therefore replays rather than loses an uncertain point; the server
can deduplicate an ACK lost in flight. Backoff is bounded from five seconds to
five minutes. It never parses or executes Codec12 commands; any unexpected
server bytes reset the session and are counted in diagnostics.

Published AVL IO IDs:

- `239`: ignition;
- `66` and `51`: 12 V/control-module voltage in millivolts;
- `36`: engine RPM;
- `32`: coolant temperature;
- `37`: OBD/vehicle speed;
- `48`: provisional fuel level percentage.

New records require trusted UTC from either GPS or NTP; queued records retain
their original UTC timestamps and can replay before a later clock
synchronization. Stale vehicle values are omitted, and
when the diagnostic bus enters sleep the client sends only ignition-off at a
maximum rate of once per minute. GPS is omitted until the gateway has a real
quality-qualified GNSS fix; it never publishes `0,0` as a position.
`/api/status` exposes handshake, send, acknowledgement, failure, pending-byte,
queue depth/bytes/oldest timestamp, confirmed-delivery, dropped-point, recovery,
storage-failure and unexpected receive-byte counters. It also exposes `power_mode`, CPU clock,
parked-time/entry counters, Wi-Fi suspension and logging suspension so the
low-power transition is observable rather than inferred.

## Full read-only diagnostic probe

The dashboard's **Run full read-only probe** button requires admin
authentication. OBD polling must already be enabled. The
fixed 679-step sequence takes about 70 seconds and includes:

- functional Mode 01 supported-PID pages and Mode 09 vehicle-information reads;
- stored, pending, and permanent emission-DTC reads (never clearing them);
- physical discovery on request IDs `0x7E0–0x7E7`;
- standard read-only UDS identification DIDs such as VIN, serial, hardware,
  software, supplier, and manufacturing identity on `0x7E0` and `0x7E1`;
- every standard KWP identification selector `0x80–0x9F` and every read-only
  local-data identifier `0x00–0xFF` on those two known ECUs;
- four 29-bit functional discovery requests on `0x18DB33F1`.

The probe supplies bounded ISO-TP flow control when a matching ECU begins a
multi-frame response. TX records use `probe-tx`, flow-control frames use
`probe-fc`; all responses are retained when microSD raw capture is active, and
LittleFS retains the resulting decoded/counter summary. There is no
browser-supplied CAN ID or payload. The sequence deliberately excludes session
changes, security access, ECU reset, DTC clear, writes, routines, I/O control,
body-control commands, and lock commands.

**Hardware gate:** LilyGO's official schematic shows a fixed 120-ohm CAN
termination resistor (`RY2`). Verify the unpowered board with a meter and remove
that termination before attaching it as a logger stub to the Jimny bus. Details
are in the [first-capture guide](first-capture.md).

## Configuration

Build flags live in `platformio.ini`:

- `JIMNY_CAN_BITRATE=500000` — supported values are 125000, 250000, 500000,
  and 1000000.
- `JIMNY_SERIAL_FRAME_OUTPUT=0` — set to `1` only for short bench captures;
  printing every frame at 115200 baud can cause receive overruns on a busy bus.
- `JIMNY_OBD_POLL_DEFAULT=1` — first-boot default. The dashboard/serial setting
  stored in NVS takes precedence after it has been changed once.

## T-CAN485 hardware profile

GPIO16 HIGH enables the switched 5 V peripheral rail, GPIO23 LOW selects
high-speed CAN, TWAI TX/RX are GPIO27/GPIO26, and the WS2812 is GPIO4. The
SN65HVD231 CAN transceiver is supplied from the board's 3.3 V rail.
RS485 remains shut down with GPIO19 LOW until raw or GNSS mode is enabled;
receive uses GPIO21, transmit GPIO22, and GPIO17 remains low for RX direction.
Boot output prints these states.
LilyGO's example configuration header reverses the TX/RX labels, but its actual
CAN demo hard-codes the same GPIO27/GPIO26 routing used here.

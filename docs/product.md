# Jimny gateway product

The Jimny gateway is an installed vehicle logger and outbound telemetry device
for the LilyGO T-CAN485. Its job is deliberately narrow:

1. poll a bounded, compiled set of read-only OBD/KWP identifiers;
2. retain raw CAN evidence on microSD, falling back to LittleFS;
3. normalize only evidence-backed vehicle and GNSS signals;
4. publish timestamped points through a durable Teltonika Codec8 outbox;
5. expose live data, health and configuration on the local web interface.

The home page is the live vehicle view. Engineering counters and raw blocks are
secondary. MQTT and WireGuard are outbound/network transports; they cannot
inject a CAN identifier or payload. RS485 remains implemented but outside the
current commissioned scope.

## Installed product boundary

The vehicle CAN producer is limited to the fixed diagnostic poller and its
ISO-TP flow-control frames. Demo generation, NMEA 2000 transmission, CANopen
E-drive and LV-BMS emulation are not part of this repository. Door locking, ECU
writes, security access, DTC clear, remote commands and arbitrary diagnostic
requests do not exist.

## Signal quality

Every decoded field must keep a source and quality claim. Confirmed, correlated
and candidate values are not interchangeable. Raw logs remain the evidence so
decoders can be corrected later without rewriting history. In particular:

- engine-off is explicit ignition state, not a set of zero measurements. When
  diagnostic replies stop, the UI shows `Vehicle off`; Codec8 retains valid
  GPS and `ignition=false` while omitting RPM, coolant, speed, fuel and voltage
  IO fields. The durable outbox preserves these validity flags across reboot;

- coolant is `7E1:7F[0x07] - 40`; cold raw 68 matched 28 C against a 30 C dash
  ambient reference, and raw 122 produced a plausible warmed 82 C;
- `7E0:34[0x0E..0x10]` matched the dash odometer once at 8229 km and remains a
  candidate until a known-distance increment agrees;
- PID 0x31 / `7E0:30` is distance since DTC clear, not odometer;
- selector code 9 is a shared Park/Neutral state;
- engine load has no valid source yet and must display as unavailable.

## Storage and offline operation

MicroSD is preferred when present. LittleFS is an automatic bounded fallback,
with rotation and retention on both backends. Because the installed Arduino
TWAI driver cannot service the CAN FIFO during internal-flash program/erase,
LittleFS records one-minute decoded/counter summaries and counts—but does not
write—raw frames. Summary lines are RAM-batched; stop, rotation and active-log
download flush the pending batch first. MicroSD remains the full raw-capture
backend. Evidence-log time is monotonic uptime. Telemetry UTC is independent:
validated GPS UTC works after a cold boot without Wi-Fi and NTP takes
precedence when available.

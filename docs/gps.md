# GPS and UTC

## Hardware

The fitted Adafruit Ultimate GPS uses dedicated ESP32 UART1 at 9600 baud:

- GPS TX -> ESP32 GPIO34 (RX);
- GPS RX <- ESP32 GPIO18 (TX);
- common ground is mandatory.

UART2 remains reserved for the onboard RS485 transceiver. The GPS service uses
a 2 KiB receive buffer and continuously drains TinyGPSPlus; it does not depend
on storage or network availability.

## Fix qualification

Only checksum-valid, finite coordinates within geographic bounds are accepted.
A position becomes stale after ten seconds. Telemetry requires a fresh fix and
at least one satellite, and never substitutes `0,0`. Status exposes received
characters, checksum counts, satellites, HDOP, fix quality, fix age and source.

## Offline UTC

RMC date plus GNSS time are validated for calendar range and converted to Unix
milliseconds without relying on the process timezone. Fresh GPS UTC disciplines
the ESP32 wall clock after a cold/offline boot. An SNTP callback promotes NTP to
the authoritative source whenever Wi-Fi time succeeds. Status reports
`clock_quality` as `gps`, `ntp` or `uptime-only`, plus GPS UTC age/value.

Teltonika points are created only with trusted UTC and retain their original
timestamp in the durable outbox. Local CAN logs deliberately keep monotonic
uptime so SD presence, a missing fix or a later NTP correction cannot reorder
raw evidence.

Host tests cover field validation, Unix epoch conversion, leap days and
millisecond precision. A field acceptance test still needs one genuine cold
boot outside Wi-Fi coverage, followed by later reconnect and server replay.

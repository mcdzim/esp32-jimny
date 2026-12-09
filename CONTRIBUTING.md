# Contributing

The most valuable contributions are **evidence about other Jimnys**: different
model years, markets, engines and gearboxes (the mappings here come from one
automatic JB74).

## Reporting a decode

Open an issue or pull request with:

- model year, market, engine and gearbox;
- the block and byte offset, e.g. `7E1:7F[2:3] / 4`;
- how you correlated it (dash reading, scan tool, controlled test) and the
  observed raw range;
- a short `candump -L` excerpt if you can share one.

**Redact your VIN**, GPS positions, SSIDs, server names and device identifiers
before posting logs. Block `0x1A` identification responses and Mode 09 replies
can contain the VIN in ASCII. See [SECURITY.md](SECURITY.md).

Label claims honestly: *confirmed* (matched an independent reference),
*correlated* (plausible trace) or *candidate* (a byte that changes). See
[docs/jimny-kwp-scan.md](docs/jimny-kwp-scan.md) for the standard used.

## Code changes

- `sh hosttest/run.sh` and `pio run` must pass; CI runs both.
- Keep the transmit boundary: fixed, compiled, read-only diagnostic requests
  only. Pull requests adding writes, security access, DTC clearing, actuator
  tests or browser-supplied CAN payloads will not be merged.
- Never commit Wi-Fi, MQTT or WireGuard credentials; they belong in NVS on the
  device.

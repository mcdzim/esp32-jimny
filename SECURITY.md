# Security

## Deployment boundary

This is hobby firmware for a local vehicle gateway, not an Internet-facing
service. Keep it on a trusted LAN or behind WireGuard. Do not port-forward its
HTTP server.

The web interface uses HTTP Basic authentication with a random per-device
password generated on first boot, stored in NVS and printed on USB serial. All
pages, APIs, log downloads, settings, controls and OTA require that password by
default. HTTP does not encrypt traffic, so anyone able to observe the local
network can still capture credentials and vehicle data.

The fallback access point uses the same random password. Treat USB serial
output and an NVS backup as credentials.

## Vehicle and location privacy

Diagnostic probes can capture VIN and ECU identity records. GPS logs can reveal
home, work and travel locations. Redact VIN, coordinates, SSIDs, server names,
device identities and credentials before opening an issue or pull request.

## Vehicle-bus boundary

The normal firmware transmits only fixed, compiled, read-only diagnostic
requests and matching ISO-TP flow-control frames. It has no browser-, MQTT- or
server-supplied CAN payload path. Security access, writes, DTC clearing,
actuator tests and body-control commands are out of scope.

## Reporting a vulnerability

Use GitHub's private security-advisory flow for the repository. Do not include
live credentials, a full VIN or unredacted location logs in a public issue.

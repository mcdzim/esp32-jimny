# Jimny KWP2000 diagnostic inventory

Verified on the target Suzuki Jimny at 500 kbit/s on 2026-10-03. The scan sent
679 fixed, read-only requests and completed with 97 positive responses, 544
negative responses, 76 multi-frame responses, 76 flow-control frames, and zero
CAN/TX errors.

## Addressing and protocol

- Engine ECU: request `0x7E0`, response `0x7E8`
- Secondary ECU: request `0x7E1`, response `0x7E9`
- Protocol: KWP2000 over ISO-TP; service `0x21` ReadDataByLocalIdentifier and
  service `0x1A` ReadECUIdentification
- UDS service `0x22` is rejected with NRC `0x11`
- No 29-bit diagnostic responder was found

## ECU identities

Engine ECU:

- VIN (17 characters, WMI `MA3`; redacted)
- `33920-80T7*`
- `33980-78R6`
- `10SW097245`
- Description block contains `Hattori`, `Bosch`, `GS_248_0187`, `SwitchOver`,
  `MEDC17`, `V001`, and `APPL`

Secondary ECU:

- `3E130-80T0*`
- `3E130-77R0`
- `YWD_23_EXP_W-257_22-09-30-00`
- `89503TWA210`

## Complete positive identifier set

| ECU | Service | Positive identifiers |
|---|---|---|
| Engine `0x7E0` | `0x21` | `00 27 28 30 31 32 33 34 35 36 3A 3C 3D 3E 40 41 42 43 44 45 46 47 48 49 A2 D0` |
| Engine `0x7E0` | `0x1A` | `80 81 89 8A 8B 8C 8D 8E 90 91 92 95 97 98 99 9A 9E 9F` |
| Secondary `0x7E1` | `0x21` | `05 20 21 38 39 3A 3B 3C 3D 3E 3F 40 41 42 43 44 45 46 47 48 49 4A 4B 60 61 62 7F 80` |
| Secondary `0x7E1` | `0x1A` | `80 81 89 8A 8B 8C 8D 8E 91 92 95 97 98 99 9A 9F` |

The unique total is **88 identifiers**: 54 local-data identifiers and 34 ECU
identification identifiers.

## Continuous polling set

Firmware v0.11 polls only the blocks that changed during the running-engine
capture or are plausible live aggregates:

- Engine: `00 27 28 30 31 32 33 34 35 36 3A 3C 3D 3E 40 A2`
- Secondary: `05 20 21 38 39 3A 3B 60 62 7F`

One block is requested every 300 ms, so each of the 26 blocks refreshes about
every 7.8 seconds. Only one ISO-TP transaction is outstanding at a time.
Standard OBD polling pauses around KWP transactions, and the exhaustive probe
preempts the live poller.

The remaining service `0x21` blocks were static identity/calibration content,
all zero, or all `FF` in the observed capture. Service `0x1A` is static by
definition. Those blocks remain documented and can be requested by the fixed
scanner, but are not repeatedly polled.

## Decoding boundary

The standard OBD responder exposes MIL/DTC state, distance since DTC clear and
control-module voltage. It does not advertise standard RPM, road speed,
coolant, throttle, or fuel-level PIDs.

The proprietary local-data blocks are preserved byte-for-byte on `/live` and
`/api/live`, including byte offsets, age, length, response count, change count,
timeout count, and source address. Their byte meanings remain explicitly raw
until controlled idle/rev/drive/gear tests correlate values. A changing byte
is evidence of a signal candidate, not enough evidence to name or scale it.

### Running-engine versus ignition-on correlation

The first controlled comparison found:

| Field | Engine running | Ignition on, engine stopped | Assessment |
|---|---:|---:|---|
| `7E1:7F[0:1] / 1000` | 13.779 V | 12.101 V | Confirmed control-voltage field; standard PID 42 read 12.096 V in the same ignition-on state |
| `7E1:05[0:1] / 4` | 729.0 rpm | 0 rpm | RPM candidate A |
| `7E1:05[0x30:0x31] / 4` | 762.0 rpm | 0 rpm | RPM candidate B |
| `7E1:7F[2:3] / 4` | 785.5 rpm | 0 rpm | RPM candidate C |

By operator decision, `7E1:7F[2:3] / 4` is provisionally treated as engine RPM
and `7E1:7F[0:1] / 1000` as the 12 V control/auxiliary voltage. Both feed the
normalized telemetry pipeline from v0.11.2. The other two RPM-like fields stay
visible for diagnosis, and a controlled rev sweep remains the validation test.
The 12 V value is not traction-bus voltage and must not be used to infer motor
power without a real current/torque measurement.

### Drive and full-tank correlation

Two six-minute drives separated by a complete refill produced 2,244 assembled
KWP responses across all 26 live blocks:

| Field | Before fill / outbound | After fill / return | Preliminary assessment |
|---|---:|---:|---|
| `7E1:7F[2:3] / 4` | 707–2,412.5 rpm | 686.5–2,487.5 rpm | Engine RPM; plausible idle and acceleration trace |
| `7E1:7F[4]` | 0–60 | 0–63 | Vehicle speed in km/h candidate |
| `7E0:00[0x28]` | 0–60 | 0–63 | Independent speed duplicate; matched the preceding field within +/-1 count |
| `7E0:00[0x63]` | 45–88, median 63 | 235–242, median 241 | Fuel-level raw value; full reference 241, empty point not calibrated |
| `7E1:7F[0x07]` | 62–87 | 87–104 on the later shop run | Coolant in degrees C; duplicated at `7E1:05[0x04]` and follows warm-up/cool-down across three captures |
| `7E1:05[0x39] - 40` | 27–85 | 78–86 on the later shop run | Preliminary ATF temperature; rises and plateaus plausibly across the same captures |
| `7E0:34[0x14]` | 42–56 | 75–88 | Disproved temperature mapping: a linear elapsed counter/timer |
| `7E1:05[0x05]` | 49–53 | 49–53 | Temperature-like but not ATF; fluctuates instead of warming |
| `7E1:05[0x52]` | codes 0–4 and 8 | codes 0–4 and 9 | Gear-state field: 1–4 follow forward gears, 0 occurs during transitions, 8/9 are R and P/N candidates |

The fuel percentage published by v0.11.4 is a preliminary estimate using the
observed full-tank value 241 as 100%. It must not be treated as calibrated near
empty until a reserve/empty observation supplies the second endpoint. Gear
codes 8 and 9 likewise remain candidate labels; hold P, R, N and D for at least
ten seconds each in a controlled stationary test before assigning them.

### 2026-10-07 shop-run thermal audit

The later 18 minute 52 second shop run supplied 2,697 reconstructed KWP
responses. Speed integration gave approximately 2.63 km, with 7 minutes 41
seconds moving, a 53 km/h peak and a 2,250 rpm peak. Coolant rose smoothly
87→104 °C. The preliminary ATF field rose 78→84 °C and peaked at 86 °C.
`7E0:34[0x14]` instead advanced mechanically 149→194 at roughly one count per
16 seconds, including while stationary, proving it is a timer/counter rather
than coolant. Gear code 8 appeared once at 3 km/h immediately after the shop
stop, strengthening—but not yet completing—the reverse interpretation.

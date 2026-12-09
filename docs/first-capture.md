# First CAN capture

## Hardware assumptions

- Target: LilyGO T-CAN485, classic ESP32 version.
- Jimny: Gen 4 / JB74-style diagnostic connector.
- Expected bus: ISO 15765-4, 11-bit identifiers, 500 kbit/s.
- OBD-II CAN pins: pin 6 CAN-H, pin 14 CAN-L, pins 4/5 ground.

The Jimny pinout and bitrate must still be confirmed on the actual vehicle.
Passive mode is listen-only. OBD mode transmits standard emissions-diagnostic
requests, and incorrect power or CAN wiring can still damage the board or
vehicle.

## Wiring

| OBD-II pin | Signal | T-CAN485 |
|---|---|---|
| 6 | CAN-H | CAN-H |
| 14 | CAN-L | CAN-L |
| 5 | Signal ground | GND |

Do **not** fit another 120-ohm terminator: the logger is a short stub on an
already terminated vehicle bus.

LilyGO's official `project/T-CAN485.pdf` schematic (repository branch
`arduino-esp32-libs_v3.0.1`, checked 2026-10-01) shows a fixed **RY2 120R**
resistor across CAN-H and CAN-L. There is no termination switch shown.

Before connecting the logger:

1. With the board unpowered and disconnected, measure between its CAN-H and
   CAN-L terminals.
2. If it measures approximately 120 ohms, do not connect it to the Jimny. Remove
   `RY2` (or have it removed), then verify the measurement is high impedance.
3. With the vehicle asleep and the logger disconnected, approximately 60 ohms
   between OBD pins 6 and 14 is a useful vehicle-termination sanity check.
4. With the modified, unpowered logger attached, the OBD measurement should
   remain close to 60 ohms, not fall to about 40 ohms.

Do not use resistance mode on an energised circuit. Confirm the component and
board revision visually before desoldering anything.

### Power

For the first capture, power the board from a floating USB power bank and
connect only CAN-H, CAN-L, and signal ground to OBD. Leave vehicle 12 V off the
board until the capture works: LilyGO specifies a 5–12 V board input, while a
running vehicle and automotive transients exceed that range. Permanent
installation options are in the [hardware guide](hardware.md#power).

Avoid simultaneously connecting vehicle ground, a non-isolated laptop, and
other grounded equipment. Use a USB isolator for a stationary in-vehicle live
serial session. Do not operate a laptop or serial console while driving; the SD
card is the recorder.

## SD card

1. Format a microSD card as FAT32.
2. Insert it before power-up.
3. Every boot creates the next available `/jimny-NNNN.log` file.
4. Use `stop` before removing the card or power when practical.

An SD card is optional for a short capture. Without one, firmware automatically
uses about 1.4 MiB of onboard LittleFS storage. Browse and download those logs at
`http://<device-ip>/logs`; onboard flash fills quickly on a busy CAN bus.

## Test sequence

1. Confirm the board identity and remove/verify the onboard termination as
   described above.
2. Flash the board while it is disconnected from the vehicle.
3. Open the 115200-baud serial monitor on the bench and confirm:
   - `HW: 5V_EN GPIO16=HIGH CAN_SE GPIO23=LOW TX GPIO27 RX GPIO26`
   - `CAN: obd-poll, 500000 bit/s` (or `CAN: passive` after `obd off`)
   - `STORAGE: SD mounted` or `STORAGE: LittleFS mounted`
   - `LOG: recording to /jimny-NNNN.log on sd|flash`
   - a `WiFi AP:` or `WiFi: connected` line and the diagnostic URL
   - the status LED remains off for 10 seconds, then turns red while there is
     no CAN traffic
4. Disconnect the laptop and power the board from a USB power bank.
5. Connect ground, then CAN-L and CAN-H with ignition off.
6. Turn ignition on without starting. OBD polling is enabled on first boot; use
   the dashboard or `obd off` to return to passive capture. A stationary serial check requires an
   isolated USB connection; otherwise rely on the SD log. The status LED should
   turn green within one received frame and return to red if traffic stops for
   10 seconds.
7. Start the engine, operate one control at a time, then make a short drive.
8. Include clear event markers in a separate note with elapsed times, for
   example: ignition on, engine start, each door lock/unlock, indicators,
   brake, reverse, and steady speeds of 10/20/30/40 km/h.
9. Stop, power down, and copy the `.log` file from the card. If using an
   isolated stationary console, type `stop` before power-down.

Expected OBD evidence is increasing `tx` plus `obd_rx`, with responses on IDs
`0x7E8–0x7EF` and zero `rx_missed`, `rx_overrun`, and `dropped`. If `tx`
increases but `obd_rx` stays zero, stop and recheck ground, CAN-H/CAN-L polarity,
ignition state, 500 kbit/s support, termination, and the actual connector
population. Reversing CAN-H/L is not a useful diagnostic test.

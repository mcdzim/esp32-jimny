# Hardware: LilyGO T-CAN485 + a basic GPS module

Everything in this project runs on two off-the-shelf parts. No custom PCB is
needed.

Board reference: LilyGO's [T-CAN485 repository](https://github.com/Xinyuan-LilyGO/T-CAN485)
has the schematic, pin-map image and examples.

## Bill of materials

| Part | Notes |
|---|---|
| **LilyGO T-CAN485** (classic ESP32 version) | ESP32 with onboard CAN transceiver, RS485 transceiver, microSD slot, WS2812 LED, USB-C and a 5–12 V screw-terminal input |
| **TTL GPS module**, 9600 baud NMEA 0183 | Developed with the Adafruit Ultimate GPS (MTK3339). Other 3.3 V-logic NMEA modules (e.g. u-blox NEO-6M/NEO-M8N breakouts) should work; see [GPS caveats](#gps-module) |
| OBD-II (J1962) male plug or pigtail | Only pins 5, 6 and 14 are used for data |
| microSD card, FAT32 | Optional but required for full raw-frame capture |
| Power | Vehicle 12 V into the board's `5~12V POWER DC` screw terminal, with an inline fuse. USB power bank for bench work |
| 4 jumper wires | GPS to the T-CAN485 header |

The GPS is optional. Without it the firmware still polls, logs and serves the
dashboard; only position, GPS UTC and Codec8 position telemetry are missing.

## Block diagram

```text
   Jimny OBD-II socket                              Vehicle 12 V (fused)
 pin 6     pin 5    pin 14                            +12 V      GND
 CAN-H      GND     CAN-L                               |         |
   |         |        |                                 |         |
+--+---------+--------+--+                          +---+---------+---+
| CAN screw terminal (3) |                          | 5~12V POWER DC  |
|                        +--------------------------+ screw terminal  |
|                    LilyGO T-CAN485                                  |
|        ESP32 · CAN transceiver · microSD (underside)                |
|                                                                     |
|   2x6 header:   VDD      GND      IO34      IO18                    |
+------------------+--------+---------+---------+---------------------+
                   |        |         |         |
                  VIN      GND       TX        RX
               +-----------------------------------+
               |      GPS module (9600 8N1)        |
               +-----------------------------------+
```

## T-CAN485 pin map

Pins are fixed by the board and defined in
[`include/board_pins.h`](../include/board_pins.h).

| Function | GPIO | Note |
|---|---|---|
| CAN TX / RX (TWAI) | 27 / 26 | LilyGO's example header swaps these labels; its working demo uses 27/26 |
| CAN transceiver mode | 23 | LOW = high-speed mode |
| 5 V peripheral rail enable | 16 | HIGH powers the switched 5 V peripherals, including RS485; CAN uses the board's 3.3 V rail |
| WS2812 status LED | 4 | Green = CAN frames received in the last 10 s, red = none |
| GPS UART1 RX / TX | 34 / 18 | From/to the GPS module |
| RS485 TX / RX | 22 / 21 | UART2; unused by the Jimny logger |
| RS485 enable / RX enable | 19 / 17 | LilyGO's pin map labels these `RS485_SE` (IO19) and `RS485_EN` (IO17) |
| microSD MISO / MOSI / SCK / CS | 2 / 15 / 14 / 13 | SPI at 10 MHz |

## CAN wiring

The CAN bus lands on the three-way **CAN screw terminal** (top-left when the
USB-C port faces up). Ground is the centre terminal.

| OBD-II pin | Signal | CAN screw terminal |
|---|---|---|
| 6 | CAN-H | CAN-H (outer terminal; confirm against the silkscreen) |
| 5 | Signal ground | GND (centre) |
| 14 | CAN-L | CAN-L (other outer terminal) |

Swapped H/L does no damage but gives zero replies and a red LED.

**Remove the onboard termination first.** LilyGO's schematic shows a fixed
120 Ω resistor (`RY2`) across CAN-H/CAN-L with no switch. The logger is a
short stub on an already terminated vehicle bus, so a third terminator pulls
the bus to ~40 Ω. Measure the unpowered board: if you read ~120 Ω between
CAN-H and CAN-L, remove `RY2` and confirm it then reads open. The full
procedure, including the 60 Ω vehicle sanity check, is in
[first-capture.md](first-capture.md).

## GPS module

| GPS pin | T-CAN485 | Note |
|---|---|---|
| VIN / VCC | VDD | The Adafruit board accepts 3.3–5 V on VIN; check your module |
| GND | GND | Common ground is mandatory |
| TX | GPIO34 | GPIO34 is input-only on the ESP32, which suits a receive line |
| RX | GPIO18 | Used only for the standby/wake command |

The GPS connects to the unpopulated **2x6 header** next to the power
terminal. Solder a pin header or wires. Per LilyGO's pin map (board
`XY_32_CAN+RS485 V1.0`), viewed from the underside as silkscreened:

| Left column | Right column |
|---|---|
| GND | IO25 |
| IO32 | IO33 |
| IO05 | IO12 |
| **IO34** (GPS TX in) | IO35 |
| **IO18** (GPS RX out) | **VDD** |
| **GND** | **VDD** |

Check the silkscreen on your own board before soldering; revisions may
differ. Measure `VDD` with a meter before powering a module that is not
5 V tolerant on its supply pin.

The firmware uses UART1 at 9600 baud 8N1 and parses standard NMEA sentences
with TinyGPSPlus, so nothing vendor-specific is needed for a fix. Caveats:

- **Logic level must be 3.3 V.** Do not connect a 5 V-logic TX to GPIO34.
- **Parked standby is MediaTek-specific.** Before deep sleep the firmware
  sends `$PMTK161,0` to put an MTK module into standby and wakes it with a UART
  byte. A u-blox module ignores this and simply stays powered, drawing its
  normal ~30–50 mA while the vehicle is parked. Switch its supply externally
  if that matters to your battery.
- **Baud rate.** Modules that default to another rate must be reconfigured to
  9600, or change `kBaud` in `include/gps_service.h`.
- Give the antenna a view of the sky. Under the dash against a metal panel
  will not get a fix; a patch antenna on top of the dashboard does.

At boot the serial console prints `GPS: UART1 RX GPIO34 TX GPIO18 baud=9600`.
The dashboard and `/api/status` then show received characters, checksum
passes/failures, satellites, HDOP and fix age. Rising characters with zero
checksum passes means wrong baud rate; zero characters means wiring or power.
More detail on fix qualification and UTC handling is in [gps.md](gps.md).

## Power

The installed unit is powered from vehicle 12 V wired to the
**`5~12V POWER DC` two-way screw terminal** (top-right), alongside the CAN
terminal. Observe the polarity marked on the silkscreen.

- **Fuse it.** Put a 1 A inline fuse close to the 12 V source.
- **Source.** OBD pin 16 is permanent battery positive and pin 4 is chassis
  ground, so a single OBD plug can carry power and CAN. A permanent feed is
  what lets the parked deep-sleep/heartbeat cycle run; an ignition-switched
  feed simply turns the logger off with the key.
- **Know the margin.** LilyGO rates the input at 5–12 V. A running Jimny sits
  at 13.5–14.5 V and cranking or load-dump transients go well beyond that, so
  direct connection is outside the stated rating even though it works on the
  author's unit. For a conservative install, feed the terminal (or USB-C)
  from an automotive-rated 12 V→5 V converter with transient protection.
- **Bench and first capture:** use a USB power bank on USB-C and leave the
  power terminal disconnected. Do not power from USB and the terminal at the
  same time unless you have checked the schematic for back-feed.
- **Parked drain:** the firmware deep-sleeps and wakes every 15 minutes to
  check for ignition (see the [firmware reference](firmware-reference.md)).
  The regulator's quiescent current still applies and the board has not been
  characterised for multi-week parking. Measure your own unit before leaving
  a vehicle standing.
- Avoid connecting vehicle ground and a mains-powered laptop at the same time;
  use a USB isolator for in-vehicle serial sessions.

## What this hardware cannot do

- **No instant CAN wake in the current firmware.** GPIO26 is ESP32 RTC IO 7 and
  can be used for EXT0 wake. The onboard SN65HVD231 CAN transceiver is powered
  from 3.3 V, so CAN-activity wake is electrically possible, but it still needs
  exact-board current, wake-reliability and first-frame-loss testing. Until
  then the firmware uses a 15-minute timer and a bounded diagnostic probe.
- **One CAN interface.** It cannot sit on the 500 kbit/s vehicle bus and a
  second bus (e.g. 250 kbit/s NMEA 2000) at once.
- **Not automotive qualified.** This is a development board in a car: no
  EMC, temperature or vibration qualification.

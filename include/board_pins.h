#pragma once

#include <Arduino.h>

namespace board {

// LilyGO T-CAN485 (classic ESP32), verified on the bench. LilyGO's example
// config header swaps TX/RX labels, but its executable CAN demo hard-codes
// TX=27 and RX=26. The board README's "RS485 EN IO9" is a typo for IO19.
constexpr gpio_num_t kCanTx = GPIO_NUM_27;
constexpr gpio_num_t kCanRx = GPIO_NUM_26;
constexpr uint8_t kCanSpeedMode = 23;  // LOW selects high-speed CAN mode.
constexpr uint8_t kPeripheral5VEnable = 16;
constexpr uint8_t kStatusLed = 4;  // Onboard WS2812B data input.

// Dedicated TTL GNSS UART. Proven live with the Adafruit Ultimate GPS on the
// Jimny: GPS TX -> GPIO34, GPS RX <- GPIO18 at 9600 baud. UART1 keeps the
// independent RS485 transceiver on UART2 available.
constexpr int8_t kGpsRx = 34;
constexpr int8_t kGpsTx = 18;

constexpr uint8_t kRs485Enable = 19;
constexpr uint8_t kRs485ReceiveEnable = 17;
constexpr int8_t kRs485Tx = 22;
constexpr int8_t kRs485Rx = 21;

constexpr uint8_t kSdMiso = 2;
constexpr uint8_t kSdMosi = 15;
constexpr uint8_t kSdClock = 14;
constexpr uint8_t kSdChipSelect = 13;

}  // namespace board

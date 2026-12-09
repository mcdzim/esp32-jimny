#pragma once

#include <stddef.h>
#include <stdint.h>

// One truthful Teltonika-shaped sample. Flags distinguish a measured zero
// from a field the gateway does not currently know.
struct TeltonikaSample {
  uint64_t timestamp_ms = 0;

  bool position_valid = false;
  double latitude_deg = 0.0;
  double longitude_deg = 0.0;
  int16_t altitude_m = 0;
  uint16_t heading_deg = 0;
  uint8_t satellites = 0;
  uint16_t gps_speed_kmh = 0;

  bool ignition_valid = false;
  bool ignition_on = false;
  bool aux_voltage_valid = false;
  uint16_t aux_voltage_mv = 0;
  bool rpm_valid = false;
  uint16_t rpm = 0;
  bool coolant_valid = false;
  int16_t coolant_c = 0;
  bool obd_speed_valid = false;
  uint16_t obd_speed_kmh = 0;
  bool fuel_valid = false;
  uint8_t fuel_pct = 0;
};

class TeltonikaCodec8 {
 public:
  static constexpr size_t kMaxPacketBytes = 192;

  // Encodes exactly one Codec8 AVL record, including preamble, data length,
  // repeated record count, and CRC-16/IBM in the low half of the final u32.
  // Returns zero when the output buffer is too small or the sample is invalid.
  static size_t encode(const TeltonikaSample& sample, uint8_t* out,
                       size_t capacity);
  static uint16_t crc16(const uint8_t* data, size_t length);
  static bool selfTest();
};

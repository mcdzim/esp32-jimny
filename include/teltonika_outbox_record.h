#pragma once

#include <stddef.h>
#include <stdint.h>

#include "teltonika_codec8.h"

namespace teltonika_outbox_record {

constexpr uint32_t kMagic = 0x544F4258UL;  // "TOBX"
constexpr uint8_t kVersion = 1;

enum Flag : uint8_t {
  kPositionValid = 1U << 0,
  kIgnitionValid = 1U << 1,
  kIgnitionOn = 1U << 2,
  kAuxVoltageValid = 1U << 3,
  kRpmValid = 1U << 4,
  kCoolantValid = 1U << 5,
  kObdSpeedValid = 1U << 6,
  kFuelValid = 1U << 7,
};

#pragma pack(push, 1)
struct Record {
  uint32_t magic = kMagic;
  uint8_t version = kVersion;
  uint8_t flags = 0;
  uint16_t reserved = 0;
  uint64_t timestamp_ms = 0;
  int32_t latitude_e7 = 0;
  int32_t longitude_e7 = 0;
  int16_t altitude_m = 0;
  uint16_t heading_deg = 0;
  uint8_t satellites = 0;
  uint8_t fuel_pct = 0;
  uint16_t gps_speed_kmh = 0;
  uint16_t aux_voltage_mv = 0;
  uint16_t rpm = 0;
  int16_t coolant_c = 0;
  uint16_t obd_speed_kmh = 0;
  uint32_t crc32 = 0;
};
#pragma pack(pop)

static_assert(sizeof(Record) == 44, "Outbox record layout changed");

uint32_t crc32(const uint8_t* data, size_t length);
Record encode(const TeltonikaSample& sample);
bool valid(const Record& record);
bool decode(const Record& record, TeltonikaSample& sample);

}  // namespace teltonika_outbox_record

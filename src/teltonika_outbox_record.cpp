#include "teltonika_outbox_record.h"

#include <cmath>
#include <cstring>

namespace teltonika_outbox_record {

uint32_t crc32(const uint8_t* data, size_t length) {
  uint32_t crc = 0xFFFFFFFFUL;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0);
    }
  }
  return ~crc;
}

Record encode(const TeltonikaSample& sample) {
  Record record;
  record.flags =
      (sample.position_valid ? kPositionValid : 0) |
      (sample.ignition_valid ? kIgnitionValid : 0) |
      (sample.ignition_on ? kIgnitionOn : 0) |
      (sample.aux_voltage_valid ? kAuxVoltageValid : 0) |
      (sample.rpm_valid ? kRpmValid : 0) |
      (sample.coolant_valid ? kCoolantValid : 0) |
      (sample.obd_speed_valid ? kObdSpeedValid : 0) |
      (sample.fuel_valid ? kFuelValid : 0);
  record.timestamp_ms = sample.timestamp_ms;
  record.latitude_e7 = static_cast<int32_t>(
      llround(sample.latitude_deg * 1.0e7));
  record.longitude_e7 = static_cast<int32_t>(
      llround(sample.longitude_deg * 1.0e7));
  record.altitude_m = sample.altitude_m;
  record.heading_deg = sample.heading_deg;
  record.satellites = sample.satellites;
  record.fuel_pct = sample.fuel_pct;
  record.gps_speed_kmh = sample.gps_speed_kmh;
  record.aux_voltage_mv = sample.aux_voltage_mv;
  record.rpm = sample.rpm;
  record.coolant_c = sample.coolant_c;
  record.obd_speed_kmh = sample.obd_speed_kmh;
  record.crc32 = crc32(reinterpret_cast<const uint8_t*>(&record),
                       offsetof(Record, crc32));
  return record;
}

bool valid(const Record& record) {
  if (record.magic != kMagic || record.version != kVersion ||
      record.timestamp_ms == 0 || record.reserved != 0) {
    return false;
  }
  if ((record.flags & kIgnitionOn) != 0 &&
      (record.flags & kIgnitionValid) == 0) {
    return false;
  }
  if ((record.flags & kPositionValid) != 0 &&
      (record.latitude_e7 < -900000000 || record.latitude_e7 > 900000000 ||
       record.longitude_e7 < -1800000000 ||
       record.longitude_e7 > 1800000000 || record.satellites == 0)) {
    return false;
  }
  return record.crc32 ==
      crc32(reinterpret_cast<const uint8_t*>(&record),
            offsetof(Record, crc32));
}

bool decode(const Record& record, TeltonikaSample& sample) {
  if (!valid(record)) return false;
  sample = TeltonikaSample{};
  sample.timestamp_ms = record.timestamp_ms;
  sample.position_valid = (record.flags & kPositionValid) != 0;
  sample.latitude_deg = static_cast<double>(record.latitude_e7) / 1.0e7;
  sample.longitude_deg = static_cast<double>(record.longitude_e7) / 1.0e7;
  sample.altitude_m = record.altitude_m;
  sample.heading_deg = record.heading_deg;
  sample.satellites = record.satellites;
  sample.gps_speed_kmh = record.gps_speed_kmh;
  sample.ignition_valid = (record.flags & kIgnitionValid) != 0;
  sample.ignition_on = (record.flags & kIgnitionOn) != 0;
  sample.aux_voltage_valid = (record.flags & kAuxVoltageValid) != 0;
  sample.aux_voltage_mv = record.aux_voltage_mv;
  sample.rpm_valid = (record.flags & kRpmValid) != 0;
  sample.rpm = record.rpm;
  sample.coolant_valid = (record.flags & kCoolantValid) != 0;
  sample.coolant_c = record.coolant_c;
  sample.obd_speed_valid = (record.flags & kObdSpeedValid) != 0;
  sample.obd_speed_kmh = record.obd_speed_kmh;
  sample.fuel_valid = (record.flags & kFuelValid) != 0;
  sample.fuel_pct = record.fuel_pct;
  return true;
}

}  // namespace teltonika_outbox_record

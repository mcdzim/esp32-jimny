#include "teltonika_codec8.h"

#include <cmath>
#include <cstring>

namespace {

bool putU8(uint8_t* out, size_t capacity, size_t& offset, uint8_t value) {
  if (offset + 1 > capacity) return false;
  out[offset++] = value;
  return true;
}

bool putU16(uint8_t* out, size_t capacity, size_t& offset, uint16_t value) {
  if (offset + 2 > capacity) return false;
  out[offset++] = static_cast<uint8_t>(value >> 8);
  out[offset++] = static_cast<uint8_t>(value);
  return true;
}

bool putU32(uint8_t* out, size_t capacity, size_t& offset, uint32_t value) {
  if (offset + 4 > capacity) return false;
  out[offset++] = static_cast<uint8_t>(value >> 24);
  out[offset++] = static_cast<uint8_t>(value >> 16);
  out[offset++] = static_cast<uint8_t>(value >> 8);
  out[offset++] = static_cast<uint8_t>(value);
  return true;
}

bool putU64(uint8_t* out, size_t capacity, size_t& offset, uint64_t value) {
  if (offset + 8 > capacity) return false;
  for (int shift = 56; shift >= 0; shift -= 8) {
    out[offset++] = static_cast<uint8_t>(value >> shift);
  }
  return true;
}

uint8_t clampU8(int value) {
  if (value < 0) return 0;
  if (value > 255) return 255;
  return static_cast<uint8_t>(value);
}

}  // namespace

uint16_t TeltonikaCodec8::crc16(const uint8_t* data, size_t length) {
  uint16_t crc = 0;
  for (size_t i = 0; i < length; ++i) {
    crc ^= data[i];
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 1U) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001U)
                       : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

size_t TeltonikaCodec8::encode(const TeltonikaSample& sample, uint8_t* out,
                               size_t capacity) {
  if (!out || capacity < 32 || sample.timestamp_ms == 0) return 0;
  if (sample.position_valid &&
      (sample.latitude_deg < -90.0 || sample.latitude_deg > 90.0 ||
       sample.longitude_deg < -180.0 || sample.longitude_deg > 180.0 ||
       sample.satellites == 0)) {
    return 0;
  }

  memset(out, 0, capacity);
  size_t offset = 8;  // Four-byte preamble and four-byte data length.
  if (!putU8(out, capacity, offset, 0x08) ||
      !putU8(out, capacity, offset, 0x01) ||
      !putU64(out, capacity, offset, sample.timestamp_ms) ||
      !putU8(out, capacity, offset, 0x00)) {
    return 0;
  }

  const int32_t lon = sample.position_valid
                          ? static_cast<int32_t>(llround(sample.longitude_deg * 1.0e7))
                          : 0;
  const int32_t lat = sample.position_valid
                          ? static_cast<int32_t>(llround(sample.latitude_deg * 1.0e7))
                          : 0;
  if (!putU32(out, capacity, offset, static_cast<uint32_t>(lon)) ||
      !putU32(out, capacity, offset, static_cast<uint32_t>(lat)) ||
      !putU16(out, capacity, offset,
              sample.position_valid ? static_cast<uint16_t>(sample.altitude_m) : 0) ||
      !putU16(out, capacity, offset,
              sample.position_valid ? static_cast<uint16_t>(sample.heading_deg % 360U) : 0) ||
      !putU8(out, capacity, offset, sample.position_valid ? sample.satellites : 0) ||
      !putU16(out, capacity, offset,
              sample.position_valid ? sample.gps_speed_kmh : 0)) {
    return 0;
  }

  // Event IO id zero means a periodic record rather than an alarm/event.
  if (!putU8(out, capacity, offset, 0)) return 0;
  const uint8_t n1 = static_cast<uint8_t>(
      (sample.ignition_valid ? 1 : 0) + (sample.coolant_valid ? 1 : 0) +
      (sample.obd_speed_valid ? 1 : 0) + (sample.fuel_valid ? 1 : 0) +
      (sample.position_valid ? 1 : 0));
  const uint8_t n2 = static_cast<uint8_t>(
      (sample.rpm_valid ? 1 : 0) + (sample.aux_voltage_valid ? 2 : 0));
  const uint8_t total = static_cast<uint8_t>(n1 + n2);
  if (!putU8(out, capacity, offset, total) ||
      !putU8(out, capacity, offset, n1)) {
    return 0;
  }

  if (sample.ignition_valid &&
      (!putU8(out, capacity, offset, 239) ||
       !putU8(out, capacity, offset, sample.ignition_on ? 1 : 0))) return 0;
  if (sample.coolant_valid &&
      (!putU8(out, capacity, offset, 32) ||
       !putU8(out, capacity, offset, clampU8(sample.coolant_c)))) return 0;
  if (sample.obd_speed_valid &&
      (!putU8(out, capacity, offset, 37) ||
       !putU8(out, capacity, offset, clampU8(sample.obd_speed_kmh)))) return 0;
  if (sample.fuel_valid &&
      (!putU8(out, capacity, offset, 48) ||
       !putU8(out, capacity, offset, clampU8(sample.fuel_pct)))) return 0;
  if (sample.position_valid &&
      (!putU8(out, capacity, offset, 69) ||
       !putU8(out, capacity, offset, 2))) return 0;

  if (!putU8(out, capacity, offset, n2)) return 0;
  if (sample.rpm_valid &&
      (!putU8(out, capacity, offset, 36) ||
       !putU16(out, capacity, offset, sample.rpm))) return 0;
  if (sample.aux_voltage_valid) {
    if (!putU8(out, capacity, offset, 51) ||
        !putU16(out, capacity, offset, sample.aux_voltage_mv) ||
        !putU8(out, capacity, offset, 66) ||
        !putU16(out, capacity, offset, sample.aux_voltage_mv)) return 0;
  }

  // No four-byte or eight-byte IO values in the current gateway contract.
  if (!putU8(out, capacity, offset, 0) ||
      !putU8(out, capacity, offset, 0) ||
      !putU8(out, capacity, offset, 1)) {
    return 0;
  }

  const size_t data_length = offset - 8;
  if (offset + 4 > capacity) return 0;
  size_t header_offset = 4;
  if (!putU32(out, capacity, header_offset, static_cast<uint32_t>(data_length))) return 0;
  const uint16_t crc = crc16(out + 8, data_length);
  if (!putU32(out, capacity, offset, crc)) return 0;
  return offset;
}

bool TeltonikaCodec8::selfTest() {
  // CRC from Teltonika's published Codec8 fixture (data section only).
  static const uint8_t documented[] = {
      0x08,0x01,0x00,0x00,0x01,0x6B,0x40,0xD8,0xEA,0x30,0x01,0x00,0x00,0x00,
      0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01,0x05,
      0x02,0x15,0x03,0x01,0x01,0x01,0x42,0x5E,0x0F,0x01,0xF1,0x00,0x00,0x60,
      0x1A,0x01,0x4E,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x01};
  if (crc16(documented, sizeof(documented)) != 0xC7CF) return false;

  TeltonikaSample sample;
  sample.timestamp_ms = 1710000000123ULL;
  sample.ignition_valid = true;
  sample.ignition_on = true;
  sample.aux_voltage_valid = true;
  sample.aux_voltage_mv = 14250;
  sample.rpm_valid = true;
  sample.rpm = 875;
  sample.coolant_valid = true;
  sample.coolant_c = 88;
  sample.obd_speed_valid = true;
  sample.obd_speed_kmh = 42;
  sample.fuel_valid = true;
  sample.fuel_pct = 75;
  uint8_t packet[kMaxPacketBytes] = {};
  const size_t size = encode(sample, packet, sizeof(packet));
  if (size < 40 || packet[8] != 0x08 || packet[9] != 0x01 ||
      packet[size - 5] != 0x01) return false;
  const uint32_t data_length = (static_cast<uint32_t>(packet[4]) << 24) |
                               (static_cast<uint32_t>(packet[5]) << 16) |
                               (static_cast<uint32_t>(packet[6]) << 8) |
                               packet[7];
  const uint16_t encoded_crc =
      (static_cast<uint16_t>(packet[size - 2]) << 8) | packet[size - 1];
  return data_length + 12 == size &&
         crc16(packet + 8, data_length) == encoded_crc;
}

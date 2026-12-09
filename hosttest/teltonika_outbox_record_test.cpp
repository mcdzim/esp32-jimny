#include "teltonika_outbox_record.h"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>

int main() {
  TeltonikaSample source;
  source.timestamp_ms = 1791273600123ULL;
  source.position_valid = true;
  source.latitude_deg = -26.1075678;
  source.longitude_deg = 28.0567012;
  source.altitude_m = 1620;
  source.heading_deg = 123;
  source.satellites = 11;
  source.gps_speed_kmh = 42;
  source.ignition_valid = true;
  source.ignition_on = true;
  source.aux_voltage_valid = true;
  source.aux_voltage_mv = 14250;
  source.rpm_valid = true;
  source.rpm = 875;
  source.coolant_valid = true;
  source.coolant_c = 88;
  source.obd_speed_valid = true;
  source.obd_speed_kmh = 41;
  source.fuel_valid = true;
  source.fuel_pct = 75;

  auto record = teltonika_outbox_record::encode(source);
  assert(teltonika_outbox_record::valid(record));
  TeltonikaSample decoded;
  assert(teltonika_outbox_record::decode(record, decoded));
  assert(decoded.timestamp_ms == source.timestamp_ms);
  assert(std::abs(decoded.latitude_deg - source.latitude_deg) < 0.0000001);
  assert(std::abs(decoded.longitude_deg - source.longitude_deg) < 0.0000001);
  assert(decoded.ignition_valid && decoded.ignition_on);
  assert(decoded.aux_voltage_mv == 14250);
  assert(decoded.rpm == 875);
  assert(decoded.coolant_c == 88);
  assert(decoded.obd_speed_kmh == 41);
  assert(decoded.fuel_pct == 75);

  record.rpm ^= 1;
  assert(!teltonika_outbox_record::valid(record));
  assert(!teltonika_outbox_record::decode(record, decoded));

  // Engine-off is an explicit ignition state, not a set of measured zeroes.
  TeltonikaSample off;
  off.timestamp_ms = source.timestamp_ms + 60000;
  off.position_valid = true;
  off.latitude_deg = source.latitude_deg;
  off.longitude_deg = source.longitude_deg;
  off.satellites = 8;
  off.ignition_valid = true;
  off.ignition_on = false;
  const auto off_record = teltonika_outbox_record::encode(off);
  assert(teltonika_outbox_record::valid(off_record));
  assert(teltonika_outbox_record::decode(off_record, decoded));
  assert(decoded.ignition_valid && !decoded.ignition_on);
  assert(decoded.position_valid);
  assert(!decoded.aux_voltage_valid);
  assert(!decoded.rpm_valid);
  assert(!decoded.coolant_valid);
  assert(!decoded.obd_speed_valid);
  assert(!decoded.fuel_valid);

  TeltonikaSample invalid_position = source;
  invalid_position.satellites = 0;
  assert(!teltonika_outbox_record::valid(
      teltonika_outbox_record::encode(invalid_position)));

  std::cout << "teltonika outbox record tests passed\n";
  return 0;
}

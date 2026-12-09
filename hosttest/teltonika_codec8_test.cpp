#include "teltonika_codec8.h"

#include <cassert>
#include <cstdio>

int main() {
  assert(TeltonikaCodec8::selfTest());

  TeltonikaSample sample;
  sample.timestamp_ms = 1791273600123ULL;
  sample.position_valid = true;
  sample.latitude_deg = -26.1075678;
  sample.longitude_deg = 28.0567012;
  sample.altitude_m = 1620;
  sample.heading_deg = 123;
  sample.satellites = 11;
  sample.gps_speed_kmh = 42;
  sample.ignition_valid = true;
  sample.ignition_on = true;
  sample.aux_voltage_valid = true;
  sample.aux_voltage_mv = 14250;
  sample.rpm_valid = true;
  sample.rpm = 875;
  sample.coolant_valid = true;
  sample.coolant_c = 88;
  sample.obd_speed_valid = true;
  sample.obd_speed_kmh = 41;
  sample.fuel_valid = true;
  sample.fuel_pct = 75;

  uint8_t packet[TeltonikaCodec8::kMaxPacketBytes] = {};
  const size_t size = TeltonikaCodec8::encode(sample, packet, sizeof(packet));
  assert(size > 0);
  for (size_t i = 0; i < size; ++i) std::printf("%02X", packet[i]);
  std::printf("\n");
  return 0;
}

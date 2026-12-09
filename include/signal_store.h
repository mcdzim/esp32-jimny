#pragma once

#include <Arduino.h>

enum class SignalSource : uint8_t {
  None = 0,
  Obd,
  Rs485Gnss,
  UartGnss,
};

struct VehicleSignals {
  uint32_t sequence = 0;
  bool vehicle_valid = false;
  bool position_valid = false;
  SignalSource vehicle_source = SignalSource::None;
  SignalSource position_source = SignalSource::None;
  uint32_t vehicle_updated_ms = 0;
  uint32_t position_updated_ms = 0;

  bool ignition_on = false;
  bool reverse = false;
  bool locked = false;
  float speed_kmh = 0.0f;
  float engine_rpm = 0.0f;
  float coolant_c = 0.0f;
  float fuel_pct = 0.0f;
  float control_voltage_v = 0.0f;

  double latitude_deg = 0.0;
  double longitude_deg = 0.0;
  float sog_kmh = 0.0f;
  float cog_deg = 0.0f;
  float altitude_m = 0.0f;
  float hdop = 0.0f;
  uint8_t satellites = 0;
  uint8_t fix_quality = 0;
};

class SignalStore {
 public:
  void updateObd(float speedKmh, float rpm, float coolantC, float fuelPct,
                 float controlVoltageV, uint32_t now);
  void updateGnss(double latitudeDeg, double longitudeDeg, float sogKmh,
                  float cogDeg, uint32_t now,
                  SignalSource source = SignalSource::Rs485Gnss,
                  float altitudeM = 0.0f, float hdop = 0.0f,
                  uint8_t satellites = 0, uint8_t fixQuality = 0);
  void invalidateGnss(SignalSource source);
  const VehicleSignals& current() const { return live_; }
  const VehicleSignals& live() const { return live_; }
  static const char* sourceName(SignalSource source);

 private:
  VehicleSignals live_;
};

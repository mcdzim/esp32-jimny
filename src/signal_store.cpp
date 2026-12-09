#include "signal_store.h"

void SignalStore::updateObd(float speedKmh, float rpm, float coolantC,
                            float fuelPct, float controlVoltageV,
                            uint32_t now) {
  live_.sequence++;
  live_.vehicle_valid = true;
  live_.vehicle_source = SignalSource::Obd;
  live_.vehicle_updated_ms = now;
  live_.ignition_on = true;
  live_.speed_kmh = speedKmh;
  live_.engine_rpm = rpm;
  live_.coolant_c = coolantC;
  live_.fuel_pct = fuelPct;
  live_.control_voltage_v = controlVoltageV;
}

void SignalStore::updateGnss(double latitudeDeg, double longitudeDeg,
                             float sogKmh, float cogDeg, uint32_t now,
                             SignalSource source, float altitudeM, float hdop,
                             uint8_t satellites, uint8_t fixQuality) {
  live_.sequence++;
  live_.position_valid = true;
  live_.position_source = source;
  live_.position_updated_ms = now;
  live_.latitude_deg = latitudeDeg;
  live_.longitude_deg = longitudeDeg;
  live_.sog_kmh = sogKmh;
  live_.cog_deg = cogDeg;
  live_.altitude_m = altitudeM;
  live_.hdop = hdop;
  live_.satellites = satellites;
  live_.fix_quality = fixQuality;
}

void SignalStore::invalidateGnss(SignalSource source) {
  if (live_.position_source != source || !live_.position_valid) return;
  live_.sequence++;
  live_.position_valid = false;
  live_.fix_quality = 0;
  live_.satellites = 0;
}

const char* SignalStore::sourceName(SignalSource source) {
  switch (source) {
    case SignalSource::Obd: return "obd";
    case SignalSource::Rs485Gnss: return "rs485-gnss";
    case SignalSource::UartGnss: return "uart-gnss";
    default: return "none";
  }
}

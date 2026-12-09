#include "gps_service.h"

#include <cmath>
#include <cstdlib>

#include "board_pins.h"
#include "utc_time.h"

GpsService::GpsService()
    : gp_fix_quality_(gps_, "GPGGA", 6),
      gn_fix_quality_(gps_, "GNGGA", 6),
      serial_(1) {}

void GpsService::begin(SignalStore* signals) {
  stop();
  signals_ = signals;
  serial_.setRxBufferSize(2048);
  serial_.begin(kBaud, SERIAL_8N1, board::kGpsRx, board::kGpsTx);
  // Adafruit Ultimate GPS/MTK modules leave standby on any UART byte. A CR is
  // harmless when the receiver was already awake.
  serial_.write('\r');
  serial_.flush();
  running_ = true;
  Serial.printf("GPS: UART1 RX GPIO%d TX GPIO%d baud=%u buffer=2048\n",
                board::kGpsRx, board::kGpsTx, kBaud);
}

void GpsService::enterStandby() {
  if (!running_) return;
  // MTK standby command used by the fitted Adafruit Ultimate GPS. The module
  // remains powered but drops to its standby current until begin() sends a
  // wake byte after a real vehicle reply.
  serial_.print("$PMTK161,0*28\r\n");
  serial_.flush();
  delay(100);
  stop();
}

void GpsService::stop() {
  if (running_) serial_.end();
  running_ = false;
}

uint8_t GpsService::parsedFixQuality() {
  const char* value = nullptr;
  if (gn_fix_quality_.isValid()) value = gn_fix_quality_.value();
  if (gp_fix_quality_.isValid()) value = gp_fix_quality_.value();
  if (value == nullptr || *value == '\0') return 0;
  return static_cast<uint8_t>(constrain(std::atoi(value), 0, 255));
}

uint8_t GpsService::satellites() {
  return gps_.satellites.isValid()
             ? static_cast<uint8_t>(min(gps_.satellites.value(),
                                        static_cast<uint32_t>(255)))
             : 0;
}

float GpsService::hdop() {
  return gps_.hdop.isValid() ? gps_.hdop.hdop() : 0.0f;
}

uint32_t GpsService::fixAgeMs(uint32_t now) const {
  return last_fix_ms_ == 0 ? 0 : now - last_fix_ms_;
}

bool GpsService::utcValid(uint32_t now) const {
  return utc_unix_ms_ != 0 && last_utc_ms_ != 0 &&
         now - last_utc_ms_ <= kUtcStaleMs;
}

uint32_t GpsService::utcAgeMs(uint32_t now) const {
  return last_utc_ms_ == 0 ? 0 : now - last_utc_ms_;
}

void GpsService::publishUtc(uint32_t now) {
  if (!gps_.date.isValid() || !gps_.time.isValid()) return;
  const uint64_t candidate = unixMillisFromUtc(
      gps_.date.year(), gps_.date.month(), gps_.date.day(), gps_.time.hour(),
      gps_.time.minute(), gps_.time.second(), gps_.time.centisecond());
  if (candidate == 0) return;
  utc_unix_ms_ = candidate;
  last_utc_ms_ = now;
}

void GpsService::publishFix(uint32_t now) {
  if (!gps_.location.isValid()) {
    fix_valid_ = false;
    fix_quality_ = 0;
    if (signals_ != nullptr) signals_->invalidateGnss(SignalSource::UartGnss);
    return;
  }

  const double latitude = gps_.location.lat();
  const double longitude = gps_.location.lng();
  if (!std::isfinite(latitude) || !std::isfinite(longitude) ||
      latitude < -90.0 || latitude > 90.0 || longitude < -180.0 ||
      longitude > 180.0) {
    return;
  }

  fix_quality_ = parsedFixQuality();
  if (fix_quality_ == 0) fix_quality_ = 1;  // RMC active fix, GGA not seen yet.
  fix_valid_ = true;
  last_fix_ms_ = now;
  if (signals_ != nullptr) {
    signals_->updateGnss(
        latitude, longitude,
        gps_.speed.isValid() ? gps_.speed.kmph() : 0.0f,
        gps_.course.isValid() ? gps_.course.deg() : 0.0f, now,
        SignalSource::UartGnss,
        gps_.altitude.isValid() ? gps_.altitude.meters() : 0.0f, hdop(),
        satellites(), fix_quality_);
  }
}

void GpsService::loop(uint32_t now) {
  if (!running_) return;
  while (serial_.available() > 0) gps_.encode(serial_.read());

  if (gps_.time.isUpdated()) publishUtc(now);
  if (gps_.location.isUpdated()) publishFix(now);
  if (fix_valid_ && last_fix_ms_ != 0 && now - last_fix_ms_ > kFixStaleMs) {
    fix_valid_ = false;
    fix_quality_ = 0;
    if (signals_ != nullptr) signals_->invalidateGnss(SignalSource::UartGnss);
  }
}

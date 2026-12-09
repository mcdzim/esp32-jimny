#pragma once

#include <Arduino.h>
#include <TinyGPSPlus.h>

#include "signal_store.h"

class GpsService {
 public:
  GpsService();

  void begin(SignalStore* signals);
  void enterStandby();
  void stop();
  void loop(uint32_t now);

  bool running() const { return running_; }
  bool fixValid() const { return fix_valid_; }
  uint32_t fixAgeMs(uint32_t now) const;
  uint64_t charsProcessed() const { return gps_.charsProcessed(); }
  uint32_t passedChecksums() const { return gps_.passedChecksum(); }
  uint32_t failedChecksums() const { return gps_.failedChecksum(); }
  uint8_t satellites();
  float hdop();
  uint8_t fixQuality() const { return fix_quality_; }
  bool utcValid(uint32_t now) const;
  uint32_t utcAgeMs(uint32_t now) const;
  uint64_t utcUnixMs() const { return utc_unix_ms_; }

 private:
  static constexpr uint32_t kBaud = 9600;
  static constexpr uint32_t kFixStaleMs = 10000;
  static constexpr uint32_t kUtcStaleMs = 10000;

  uint8_t parsedFixQuality();
  void publishFix(uint32_t now);
  void publishUtc(uint32_t now);

  TinyGPSPlus gps_;
  TinyGPSCustom gp_fix_quality_;
  TinyGPSCustom gn_fix_quality_;
  HardwareSerial serial_;
  SignalStore* signals_ = nullptr;
  bool running_ = false;
  bool fix_valid_ = false;
  uint32_t last_fix_ms_ = 0;
  uint8_t fix_quality_ = 0;
  uint64_t utc_unix_ms_ = 0;
  uint32_t last_utc_ms_ = 0;
};

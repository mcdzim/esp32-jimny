#include "rs485_service.h"

#include <stdlib.h>
#include <string.h>

#include "board_pins.h"

namespace {
constexpr uint32_t kRawFrameIdleMs = 20;
}

const char* Rs485Service::modeName() const {
  switch (mode_) {
    case Rs485Mode::Raw: return "raw";
    case Rs485Mode::GnssNmea0183: return "gnss";
    case Rs485Mode::ModbusMaster: return "modbus";
    default: return "disabled";
  }
}

Rs485Mode Rs485Service::parseMode(const String& value) {
  if (value == "raw") return Rs485Mode::Raw;
  if (value == "gnss") return Rs485Mode::GnssNmea0183;
  if (value == "modbus") return Rs485Mode::ModbusMaster;
  return Rs485Mode::Disabled;
}

void Rs485Service::begin(Rs485Mode mode, uint32_t baud, SignalStore* signals) {
  stop();
  mode_ = mode;
  baud_ = constrain(baud, 1200UL, 1000000UL);
  signals_ = signals;
  if (mode_ == Rs485Mode::Disabled || mode_ == Rs485Mode::ModbusMaster) {
    return;
  }

  digitalWrite(board::kRs485Enable, HIGH);         // /SHDN HIGH: active.
  digitalWrite(board::kRs485ReceiveEnable, LOW);  // DE/RE LOW: receive.
  Serial2.begin(baud_, SERIAL_8N1, board::kRs485Rx, board::kRs485Tx);
  Serial.printf("RS485: mode=%s baud=%u RX GPIO%d TX GPIO%d /SHDN GPIO%d=HIGH DIR GPIO%d=LOW\n",
                modeName(), baud_, board::kRs485Rx, board::kRs485Tx,
                board::kRs485Enable, board::kRs485ReceiveEnable);
}

void Rs485Service::stop() {
  Serial2.end();
  digitalWrite(board::kRs485ReceiveEnable, LOW);
  digitalWrite(board::kRs485Enable, LOW);
  frame_length_ = 0;
}

bool Rs485Service::validateNmeaChecksum(const char* sentence) {
  if (sentence == nullptr || sentence[0] != '$') return false;
  const char* star = strchr(sentence, '*');
  if (star == nullptr || strlen(star) < 3) return false;
  uint8_t checksum = 0;
  for (const char* p = sentence + 1; p < star; ++p) checksum ^= *p;
  char expected[3] = {star[1], star[2], '\0'};
  return checksum == static_cast<uint8_t>(strtoul(expected, nullptr, 16));
}

double Rs485Service::parseCoordinate(const char* value, const char* hemisphere) {
  if (value == nullptr || hemisphere == nullptr || *value == '\0') return 0.0;
  const double raw = strtod(value, nullptr);
  const int degrees = static_cast<int>(raw / 100.0);
  double result = degrees + (raw - degrees * 100.0) / 60.0;
  if (*hemisphere == 'S' || *hemisphere == 'W') result = -result;
  return result;
}

bool Rs485Service::processNmeaSentence(char* sentence, uint32_t now) {
  if (!validateNmeaChecksum(sentence)) return false;
  char copy[128];
  strlcpy(copy, sentence, sizeof(copy));
  char* star = strchr(copy, '*');
  if (star) *star = '\0';

  char* save = nullptr;
  char* fields[16] = {};
  size_t count = 0;
  for (char* token = strtok_r(copy, ",", &save);
       token != nullptr && count < 16;
       token = strtok_r(nullptr, ",", &save)) {
    fields[count++] = token;
  }
  if (count < 9 || (strcmp(fields[0], "$GPRMC") != 0 &&
                    strcmp(fields[0], "$GNRMC") != 0) ||
      strcmp(fields[2], "A") != 0) {
    return true;  // Valid checksum, but not an active RMC fix.
  }
  const double latitude = parseCoordinate(fields[3], fields[4]);
  const double longitude = parseCoordinate(fields[5], fields[6]);
  const float sog_kmh = strtof(fields[7], nullptr) * 1.852f;
  const float cog_deg = strtof(fields[8], nullptr);
  if (signals_ != nullptr) {
    signals_->updateGnss(latitude, longitude, sog_kmh, cog_deg, now);
  }
  return true;
}

void Rs485Service::finalizeFrame(uint32_t now) {
  if (frame_length_ == 0) return;
  size_t used = 0;
  for (size_t i = 0; i < frame_length_ && used + 2 < sizeof(last_frame_); ++i) {
    used += snprintf(last_frame_ + used, sizeof(last_frame_) - used,
                     "%02X", frame_[i]);
  }
  last_frame_[used] = '\0';
  ++received_frames_;

  if (mode_ == Rs485Mode::GnssNmea0183) {
    char sentence[129];
    const size_t length = min(frame_length_, sizeof(sentence) - 1);
    memcpy(sentence, frame_, length);
    sentence[length] = '\0';
    size_t trimmed_length = strlen(sentence);
    while (trimmed_length > 0 &&
           (sentence[trimmed_length - 1] == '\r' ||
            sentence[trimmed_length - 1] == '\n')) {
      sentence[--trimmed_length] = '\0';
    }
    if (processNmeaSentence(sentence, now)) ++valid_sentences_;
    else ++invalid_sentences_;
  }
  frame_length_ = 0;
}

void Rs485Service::loop(uint32_t now) {
  if (mode_ == Rs485Mode::Disabled || mode_ == Rs485Mode::ModbusMaster) return;
  while (Serial2.available() > 0) {
    const uint8_t value = Serial2.read();
    ++received_bytes_;
    last_byte_ms_ = now;
    if (frame_length_ < sizeof(frame_)) frame_[frame_length_++] = value;
    if ((mode_ == Rs485Mode::GnssNmea0183 && value == '\n') ||
        frame_length_ == sizeof(frame_)) {
      finalizeFrame(now);
    }
  }
  if (frame_length_ > 0 && now - last_byte_ms_ >= kRawFrameIdleMs) {
    finalizeFrame(now);
  }
}

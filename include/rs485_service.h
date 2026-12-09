#pragma once

#include <Arduino.h>

#include "signal_store.h"

enum class Rs485Mode : uint8_t {
  Disabled = 0,
  Raw = 1,
  GnssNmea0183 = 2,
  ModbusMaster = 3,
};

class Rs485Service {
 public:
  void begin(Rs485Mode mode, uint32_t baud, SignalStore* signals);
  void stop();
  void loop(uint32_t now);

  Rs485Mode mode() const { return mode_; }
  uint32_t baud() const { return baud_; }
  uint64_t receivedBytes() const { return received_bytes_; }
  uint32_t receivedFrames() const { return received_frames_; }
  uint32_t validSentences() const { return valid_sentences_; }
  uint32_t invalidSentences() const { return invalid_sentences_; }
  const char* lastFrame() const { return last_frame_; }
  const char* modeName() const;
  static Rs485Mode parseMode(const String& value);

 private:
  void finalizeFrame(uint32_t now);
  bool processNmeaSentence(char* sentence, uint32_t now);
  static bool validateNmeaChecksum(const char* sentence);
  static double parseCoordinate(const char* value, const char* hemisphere);

  Rs485Mode mode_ = Rs485Mode::Disabled;
  uint32_t baud_ = 9600;
  SignalStore* signals_ = nullptr;
  uint64_t received_bytes_ = 0;
  uint32_t received_frames_ = 0;
  uint32_t valid_sentences_ = 0;
  uint32_t invalid_sentences_ = 0;
  uint32_t last_byte_ms_ = 0;
  size_t frame_length_ = 0;
  uint8_t frame_[128] = {};
  char last_frame_[257] = {};
};

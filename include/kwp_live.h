#pragma once

#include <Arduino.h>
#include <driver/twai.h>

struct KwpLiveBlockDefinition {
  uint16_t request_id;
  uint8_t local_id;
  const char* label;
};

struct KwpLiveBlockState {
  static constexpr size_t kMaxDataLength = 260;

  uint8_t data[kMaxDataLength] = {};
  uint16_t length = 0;
  uint32_t updated_ms = 0;
  uint32_t response_count = 0;
  uint32_t change_count = 0;
  uint32_t timeout_count = 0;
  uint32_t negative_count = 0;
  uint16_t last_latency_ms = 0;
  uint8_t last_nrc = 0;
  bool valid = false;
};

class KwpLiveService {
 public:
  static constexpr size_t kBlockCount = 26;

  void reset(uint32_t now_ms);
  bool nextRequest(uint32_t now_ms, bool enabled, bool probe_active,
                   uint32_t last_standard_obd_tx_ms,
                   twai_message_t& request);
  bool observe(const twai_message_t& frame, uint32_t now_ms,
               twai_message_t& flow_control, bool& flow_control_required);

  bool waiting() const { return waiting_; }
  bool sleeping() const { return sleeping_; }
  uint32_t lastTxMs() const { return last_tx_ms_; }
  uint32_t sleepEnteredMs() const { return sleep_entered_ms_; }
  uint32_t wakeCount() const { return wake_count_; }
  uint8_t consecutiveTimeouts() const { return consecutive_timeouts_; }
  uint32_t requests() const { return requests_; }
  uint32_t responses() const { return responses_; }
  uint32_t timeouts() const { return timeouts_; }
  uint32_t flowControls() const { return flow_controls_; }
  size_t currentIndex() const { return current_index_; }
  void wake(uint32_t now_ms);

  const KwpLiveBlockDefinition& definition(size_t index) const;
  const KwpLiveBlockState& state(size_t index) const;

 private:
  static constexpr uint32_t kPollIntervalMs = 300;
  static constexpr uint32_t kResponseTimeoutMs = 500;
  static constexpr uint32_t kStandardObdQuietMs = 100;
  static constexpr uint8_t kSleepAfterConsecutiveTimeouts = 3;
  static constexpr size_t kApplicationMaxLength =
      KwpLiveBlockState::kMaxDataLength + 2;

  void finishResponse(uint32_t now_ms);
  void clearAssembly();

  KwpLiveBlockState states_[kBlockCount] = {};
  uint8_t application_[kApplicationMaxLength] = {};
  uint16_t application_length_ = 0;
  uint16_t application_received_ = 0;
  size_t current_index_ = 0;
  size_t next_index_ = 0;
  uint8_t next_sequence_ = 1;
  uint32_t last_tx_ms_ = 0;
  uint32_t requests_ = 0;
  uint32_t responses_ = 0;
  uint32_t timeouts_ = 0;
  uint32_t flow_controls_ = 0;
  uint32_t sleep_entered_ms_ = 0;
  uint32_t wake_count_ = 0;
  uint8_t consecutive_timeouts_ = 0;
  bool waiting_ = false;
  bool assembling_ = false;
  bool sleeping_ = false;
};

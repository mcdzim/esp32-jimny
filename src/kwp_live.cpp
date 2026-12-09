#include "kwp_live.h"

#include <algorithm>
#include <cstring>

namespace {

constexpr KwpLiveBlockDefinition kBlocks[KwpLiveService::kBlockCount] = {
    {0x7E0, 0x00, "Engine live-data aggregate"},
    {0x7E0, 0x27, "Engine dynamic block 27"},
    {0x7E0, 0x28, "Engine dynamic block 28"},
    {0x7E0, 0x30, "Engine dynamic block 30"},
    {0x7E0, 0x31, "Engine dynamic block 31"},
    {0x7E0, 0x32, "Engine dynamic block 32"},
    {0x7E0, 0x33, "Engine dynamic block 33"},
    {0x7E0, 0x34, "Engine dynamic block 34"},
    {0x7E0, 0x35, "Engine dynamic block 35"},
    {0x7E0, 0x36, "Engine dynamic block 36"},
    {0x7E0, 0x3A, "Engine dynamic block 3A"},
    {0x7E0, 0x3C, "Engine dynamic block 3C"},
    {0x7E0, 0x3D, "Engine dynamic block 3D"},
    {0x7E0, 0x3E, "Engine dynamic block 3E"},
    {0x7E0, 0x40, "Engine dynamic block 40"},
    {0x7E0, 0xA2, "Engine dynamic block A2"},
    {0x7E1, 0x05, "Secondary dynamic block 05"},
    {0x7E1, 0x20, "Secondary dynamic block 20"},
    {0x7E1, 0x21, "Secondary dynamic block 21"},
    {0x7E1, 0x38, "Secondary dynamic block 38"},
    {0x7E1, 0x39, "Secondary dynamic block 39"},
    {0x7E1, 0x3A, "Secondary dynamic block 3A"},
    {0x7E1, 0x3B, "Secondary dynamic block 3B"},
    {0x7E1, 0x60, "Secondary dynamic block 60"},
    {0x7E1, 0x62, "Secondary dynamic block 62"},
    {0x7E1, 0x7F, "Secondary dynamic block 7F"},
};

}  // namespace

void KwpLiveService::reset(uint32_t now_ms) {
  waiting_ = false;
  assembling_ = false;
  application_length_ = 0;
  application_received_ = 0;
  next_sequence_ = 1;
  next_index_ = 0;
  current_index_ = 0;
  last_tx_ms_ = now_ms - kPollIntervalMs;
  consecutive_timeouts_ = 0;
  sleeping_ = false;
  sleep_entered_ms_ = 0;
}

void KwpLiveService::wake(uint32_t now_ms) {
  waiting_ = false;
  clearAssembly();
  consecutive_timeouts_ = 0;
  sleeping_ = false;
  sleep_entered_ms_ = 0;
  next_index_ = 0;
  last_tx_ms_ = now_ms - kPollIntervalMs;
  ++wake_count_;
}

const KwpLiveBlockDefinition& KwpLiveService::definition(size_t index) const {
  return kBlocks[index < kBlockCount ? index : 0];
}

const KwpLiveBlockState& KwpLiveService::state(size_t index) const {
  return states_[index < kBlockCount ? index : 0];
}

void KwpLiveService::clearAssembly() {
  assembling_ = false;
  application_length_ = 0;
  application_received_ = 0;
  next_sequence_ = 1;
}

bool KwpLiveService::nextRequest(uint32_t now_ms, bool enabled,
                                 bool probe_active,
                                 uint32_t last_standard_obd_tx_ms,
                                 twai_message_t& request) {
  if (waiting_ && now_ms - last_tx_ms_ >= kResponseTimeoutMs) {
    ++states_[current_index_].timeout_count;
    ++timeouts_;
    if (++consecutive_timeouts_ >= kSleepAfterConsecutiveTimeouts) {
      sleeping_ = true;
      sleep_entered_ms_ = now_ms;
    }
    waiting_ = false;
    clearAssembly();
  }
  if (!enabled || probe_active || sleeping_ || waiting_ ||
      now_ms - last_tx_ms_ < kPollIntervalMs ||
      now_ms - last_standard_obd_tx_ms < kStandardObdQuietMs) {
    return false;
  }

  current_index_ = next_index_;
  next_index_ = (next_index_ + 1) % kBlockCount;
  const KwpLiveBlockDefinition& block = kBlocks[current_index_];
  request = {};
  request.identifier = block.request_id;
  request.data_length_code = 8;
  request.data[0] = 0x02;
  request.data[1] = 0x21;
  request.data[2] = block.local_id;
  waiting_ = true;
  clearAssembly();
  last_tx_ms_ = now_ms;
  ++requests_;
  return true;
}

void KwpLiveService::finishResponse(uint32_t now_ms) {
  if (application_received_ < 2 || application_[0] != 0x61 ||
      application_[1] != kBlocks[current_index_].local_id) {
    waiting_ = false;
    clearAssembly();
    return;
  }

  KwpLiveBlockState& block = states_[current_index_];
  const uint16_t data_length = std::min<uint16_t>(
      application_received_ - 2, KwpLiveBlockState::kMaxDataLength);
  const bool changed = block.valid &&
      (block.length != data_length ||
       memcmp(block.data, application_ + 2, data_length) != 0);
  memcpy(block.data, application_ + 2, data_length);
  block.length = data_length;
  block.updated_ms = now_ms;
  block.last_latency_ms =
      static_cast<uint16_t>(std::min<uint32_t>(UINT16_MAX, now_ms - last_tx_ms_));
  block.valid = true;
  ++block.response_count;
  if (changed) ++block.change_count;
  ++responses_;
  consecutive_timeouts_ = 0;
  waiting_ = false;
  clearAssembly();
}

bool KwpLiveService::observe(const twai_message_t& frame, uint32_t now_ms,
                             twai_message_t& flow_control,
                             bool& flow_control_required) {
  flow_control_required = false;
  if (!waiting_ || frame.extd || frame.rtr || frame.data_length_code < 3) {
    return false;
  }
  const KwpLiveBlockDefinition& expected = kBlocks[current_index_];
  if (frame.identifier != expected.request_id + 8) return false;

  const uint8_t pci_type = frame.data[0] >> 4;
  if (pci_type == 0) {
    const uint8_t length = frame.data[0] & 0x0F;
    if (length > frame.data_length_code - 1 || length < 2) return true;
    if (length >= 3 && frame.data[1] == 0x7F && frame.data[2] == 0x21) {
      KwpLiveBlockState& block = states_[current_index_];
      block.last_nrc = frame.data[3];
      ++block.negative_count;
      waiting_ = false;
      clearAssembly();
      return true;
    }
    memcpy(application_, frame.data + 1, length);
    application_received_ = length;
    application_length_ = length;
    finishResponse(now_ms);
    return true;
  }

  if (pci_type == 1) {
    const uint16_t length =
        (static_cast<uint16_t>(frame.data[0] & 0x0F) << 8) | frame.data[1];
    if (length < 2 || length > kApplicationMaxLength) {
      ++states_[current_index_].timeout_count;
      ++timeouts_;
      waiting_ = false;
      clearAssembly();
      return true;
    }
    application_length_ = length;
    application_received_ = std::min<uint16_t>(6, application_length_);
    memcpy(application_, frame.data + 2, application_received_);
    assembling_ = true;
    next_sequence_ = 1;
    flow_control = {};
    flow_control.identifier = expected.request_id;
    flow_control.data_length_code = 8;
    flow_control.data[0] = 0x30;
    flow_control.data[1] = 0x00;
    flow_control.data[2] = 0x00;
    flow_control_required = true;
    ++flow_controls_;
    return true;
  }

  if (pci_type == 2 && assembling_) {
    const uint8_t sequence = frame.data[0] & 0x0F;
    if (sequence != (next_sequence_ & 0x0F)) {
      ++states_[current_index_].timeout_count;
      ++timeouts_;
      waiting_ = false;
      clearAssembly();
      return true;
    }
    ++next_sequence_;
    const uint16_t remaining = application_length_ - application_received_;
    const uint8_t available = frame.data_length_code - 1;
    const uint8_t take = std::min<uint16_t>(remaining, available);
    memcpy(application_ + application_received_, frame.data + 1, take);
    application_received_ += take;
    if (application_received_ >= application_length_) finishResponse(now_ms);
    return true;
  }

  return true;
}

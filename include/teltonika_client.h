#pragma once

#include <Arduino.h>
#include <WiFi.h>

#include "teltonika_codec8.h"
#include "teltonika_outbox.h"

struct TeltonikaConfig {
  bool enabled = false;
  String host;
  uint16_t port = 5027;
  String imei;
  uint32_t interval_ms = 15000;
};

class TeltonikaClient {
 public:
  void configure(const TeltonikaConfig& config);
  bool beginOutbox(fs::FS* filesystem);
  void stop();
  void loop(uint32_t now, const TeltonikaSample& sample, bool network_ready,
            bool time_ready, bool paused);

  bool enabled() const { return config_.enabled; }
  bool connected() const { return state_ == State::Ready || state_ == State::WaitPacketAck; }
  const char* stateName() const;
  uint64_t connectAttempts() const { return connect_attempts_; }
  uint64_t handshakes() const { return handshakes_; }
  uint64_t packetsSent() const { return packets_sent_; }
  uint64_t packetsAcked() const { return packets_acked_; }
  uint64_t failures() const { return failures_; }
  uint64_t unsupportedRxBytes() const { return unsupported_rx_bytes_; }
  uint32_t lastAckMs() const { return last_ack_ms_; }
  bool lastAckWasIgnitionOff() const {
    return last_ack_ignition_valid_ && !last_ack_ignition_on_;
  }
  uint32_t lastEnqueueMs() const { return last_enqueue_ms_; }
  bool lastEnqueueWasIgnitionOff() const {
    return last_enqueue_ignition_valid_ && !last_enqueue_ignition_on_;
  }
  uint32_t pendingBytes() const { return pending_ ? pending_length_ : 0; }
  bool deliveryInProgress() const {
    return state_ == State::WaitPacketAck && pending_;
  }
  bool outboxReady() const { return outbox_.ready(); }
  bool queueDrained() const { return outbox_.empty() && !pending_; }
  uint32_t queuedPoints() const { return outbox_.depth(); }
  size_t queuedBytes() const { return outbox_.queuedBytes(); }
  uint64_t oldestQueuedTimestampMs() const {
    return outbox_.oldestTimestampMs();
  }
  uint64_t pointsQueuedSession() const { return outbox_.enqueuedSession(); }
  uint64_t pointsDeliveredTotal() const { return outbox_.deliveredTotal(); }
  uint64_t lastDeliveredTimestampMs() const {
    return outbox_.lastDeliveredTimestampMs();
  }
  uint64_t pointsDroppedSession() const { return outbox_.droppedSession(); }
  uint32_t outboxRecoveries() const { return outbox_.recoveries(); }
  uint32_t outboxStorageFailures() const {
    return outbox_.storageFailures();
  }

 private:
  enum class State : uint8_t { Disconnected, WaitImeiAck, Ready, WaitPacketAck };
  void disconnect(uint32_t now, bool failure);
  bool connectAndHandshake(uint32_t now);
  bool sendPending(uint32_t now);
  bool loadAndSendFront(uint32_t now);
  bool serviceSampling(uint32_t now, const TeltonikaSample& sample,
                       bool time_ready, bool paused);
  uint32_t activeInterval(const TeltonikaSample& sample) const;

  TeltonikaConfig config_;
  TeltonikaOutbox outbox_;
  WiFiClient client_;
  State state_ = State::Disconnected;
  uint32_t state_deadline_ms_ = 0;
  uint32_t next_connect_ms_ = 0;
  uint32_t reconnect_delay_ms_ = 5000;
  uint32_t last_ack_ms_ = 0;
  uint32_t last_sample_ms_ = 0;
  uint8_t ack_[4] = {};
  uint8_t ack_length_ = 0;
  uint8_t pending_packet_[TeltonikaCodec8::kMaxPacketBytes] = {};
  size_t pending_length_ = 0;
  bool pending_ = false;
  bool pending_ignition_valid_ = false;
  bool pending_ignition_on_ = false;
  bool last_ack_ignition_valid_ = false;
  bool last_ack_ignition_on_ = false;
  bool last_sample_ignition_valid_ = false;
  bool last_sample_ignition_on_ = false;
  uint32_t last_enqueue_ms_ = 0;
  bool last_enqueue_ignition_valid_ = false;
  bool last_enqueue_ignition_on_ = false;
  uint64_t connect_attempts_ = 0;
  uint64_t handshakes_ = 0;
  uint64_t packets_sent_ = 0;
  uint64_t packets_acked_ = 0;
  uint64_t failures_ = 0;
  uint64_t unsupported_rx_bytes_ = 0;
};

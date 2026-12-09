#include "teltonika_client.h"

#include <cstring>
#include <time.h>

namespace {
constexpr uint32_t kHandshakeTimeoutMs = 10000;
constexpr uint32_t kPacketAckTimeoutMs = 15000;
constexpr uint32_t kReconnectMaxMs = 300000;
constexpr uint32_t kOffIntervalMs = 60000;

bool deadlinePassed(uint32_t now, uint32_t deadline) {
  return static_cast<int32_t>(now - deadline) >= 0;
}
}  // namespace

void TeltonikaClient::configure(const TeltonikaConfig& config) {
  const bool imei_changed = config_.imei != config.imei;
  const bool endpoint_changed = config_.host != config.host ||
      config_.port != config.port;
  const bool changed = config_.enabled != config.enabled || imei_changed ||
      endpoint_changed || config_.interval_ms != config.interval_ms;
  config_ = config;
  config_.port = config_.port ? config_.port : 5027;
  config_.interval_ms = constrain(config_.interval_ms, 5000UL, 3600000UL);
  if (changed) {
    // A settings/identity change is deliberate, unlike a transport reconnect;
    // do not carry an old identity's pending sample into the new session.
    pending_ = false;
    pending_length_ = 0;
    pending_ignition_valid_ = false;
    pending_ignition_on_ = false;
    last_ack_ms_ = 0;
    last_ack_ignition_valid_ = false;
    last_ack_ignition_on_ = false;
    last_sample_ms_ = 0;
    last_sample_ignition_valid_ = false;
    last_sample_ignition_on_ = false;
    last_enqueue_ms_ = 0;
    last_enqueue_ignition_valid_ = false;
    last_enqueue_ignition_on_ = false;
  }
  if (imei_changed && outbox_.ready()) outbox_.clear(true);
  if (changed || !config_.enabled) stop();
}

bool TeltonikaClient::beginOutbox(fs::FS* filesystem) {
  pending_ = false;
  pending_length_ = 0;
  pending_ignition_valid_ = false;
  pending_ignition_on_ = false;
  last_enqueue_ms_ = 0;
  last_enqueue_ignition_valid_ = false;
  last_enqueue_ignition_on_ = false;
  return outbox_.begin(filesystem);
}

void TeltonikaClient::stop() {
  client_.stop();
  state_ = State::Disconnected;
  ack_length_ = 0;
  state_deadline_ms_ = 0;
  next_connect_ms_ = 0;
  reconnect_delay_ms_ = 5000;
  // Keep a packet awaiting acknowledgement. Sending the identical bytes after
  // reconnect lets the server's packet hash deduplicate an ACK lost in flight.
}

const char* TeltonikaClient::stateName() const {
  switch (state_) {
    case State::WaitImeiAck: return "imei-handshake";
    case State::Ready: return "ready";
    case State::WaitPacketAck: return "packet-ack";
    default: return "disconnected";
  }
}

void TeltonikaClient::disconnect(uint32_t now, bool failure) {
  client_.stop();
  state_ = State::Disconnected;
  ack_length_ = 0;
  if (failure) {
    ++failures_;
    next_connect_ms_ = now + reconnect_delay_ms_;
    reconnect_delay_ms_ = min(reconnect_delay_ms_ * 2U, kReconnectMaxMs);
  } else {
    next_connect_ms_ = now + 1000;
  }
}

bool TeltonikaClient::connectAndHandshake(uint32_t now) {
  ++connect_attempts_;
  if (!client_.connect(config_.host.c_str(), config_.port, 500)) {
    disconnect(now, true);
    return false;
  }
  const size_t n = config_.imei.length();
  if (n < 8 || n > 17) {
    disconnect(now, true);
    return false;
  }
  uint8_t handshake[19] = {};
  handshake[0] = static_cast<uint8_t>(n >> 8);
  handshake[1] = static_cast<uint8_t>(n);
  memcpy(handshake + 2, config_.imei.c_str(), n);
  if (client_.write(handshake, n + 2) != n + 2) {
    disconnect(now, true);
    return false;
  }
  state_ = State::WaitImeiAck;
  state_deadline_ms_ = now + kHandshakeTimeoutMs;
  return true;
}

bool TeltonikaClient::sendPending(uint32_t now) {
  if (!pending_ || pending_length_ == 0 || !client_.connected()) return false;
  if (client_.write(pending_packet_, pending_length_) != pending_length_) {
    disconnect(now, true);
    return false;
  }
  ++packets_sent_;
  ack_length_ = 0;
  state_ = State::WaitPacketAck;
  state_deadline_ms_ = now + kPacketAckTimeoutMs;
  return true;
}

bool TeltonikaClient::loadAndSendFront(uint32_t now) {
  TeltonikaSample sample;
  if (!outbox_.peek(sample)) return false;
  pending_length_ = TeltonikaCodec8::encode(
      sample, pending_packet_, sizeof(pending_packet_));
  if (pending_length_ == 0) {
    ++failures_;
    return false;
  }
  pending_ = true;
  pending_ignition_valid_ = sample.ignition_valid;
  pending_ignition_on_ = sample.ignition_on;
  return sendPending(now);
}

uint32_t TeltonikaClient::activeInterval(const TeltonikaSample& sample) const {
  if (sample.ignition_valid && !sample.ignition_on) {
    return max(config_.interval_ms, kOffIntervalMs);
  }
  return config_.interval_ms;
}

bool TeltonikaClient::serviceSampling(uint32_t now,
                                      const TeltonikaSample& sample,
                                      bool time_ready, bool paused) {
  if (!config_.enabled || !time_ready || paused || !outbox_.ready()) return false;
  const bool has_measurement = sample.position_valid || sample.ignition_valid ||
      sample.aux_voltage_valid || sample.rpm_valid || sample.coolant_valid ||
      sample.obd_speed_valid || sample.fuel_valid;
  if (!has_measurement) return false;
  const bool ignition_changed = sample.ignition_valid &&
      (!last_sample_ignition_valid_ ||
       sample.ignition_on != last_sample_ignition_on_);
  if (!ignition_changed && last_sample_ms_ != 0 &&
      now - last_sample_ms_ < activeInterval(sample)) {
    return false;
  }
  if (!outbox_.enqueue(sample)) return false;
  last_sample_ms_ = now;
  last_sample_ignition_valid_ = sample.ignition_valid;
  last_sample_ignition_on_ = sample.ignition_on;
  last_enqueue_ms_ = now;
  last_enqueue_ignition_valid_ = sample.ignition_valid;
  last_enqueue_ignition_on_ = sample.ignition_on;
  return true;
}

void TeltonikaClient::loop(uint32_t now, const TeltonikaSample& sample,
                           bool network_ready, bool time_ready, bool paused) {
  serviceSampling(now, sample, time_ready, paused);
  if (!config_.enabled || config_.host.isEmpty() || config_.imei.isEmpty() ||
      !network_ready || paused || !outbox_.ready()) {
    if (client_.connected()) disconnect(now, false);
    return;
  }

  if (state_ != State::Disconnected && !client_.connected()) {
    disconnect(now, true);
  }
  if (state_ == State::Disconnected) {
    if (!deadlinePassed(now, next_connect_ms_)) return;
    connectAndHandshake(now);
    return;
  }

  if (state_ == State::WaitImeiAck) {
    if (client_.available() > 0) {
      const int value = client_.read();
      if (value != 1) {
        disconnect(now, true);
        return;
      }
      ++handshakes_;
      reconnect_delay_ms_ = 5000;
      state_ = State::Ready;
      if (pending_) {
        sendPending(now);
      } else {
        loadAndSendFront(now);
      }
    } else if (deadlinePassed(now, state_deadline_ms_)) {
      disconnect(now, true);
    }
    return;
  }

  if (state_ == State::WaitPacketAck) {
    while (client_.available() > 0 && ack_length_ < sizeof(ack_)) {
      ack_[ack_length_++] = static_cast<uint8_t>(client_.read());
    }
    if (ack_length_ == sizeof(ack_)) {
      const uint32_t count = (static_cast<uint32_t>(ack_[0]) << 24) |
                             (static_cast<uint32_t>(ack_[1]) << 16) |
                             (static_cast<uint32_t>(ack_[2]) << 8) | ack_[3];
      if (count != 1) {
        disconnect(now, true);
        return;
      }
      if (!outbox_.acknowledgeFront()) {
        disconnect(now, true);
        return;
      }
      ++packets_acked_;
      last_ack_ignition_valid_ = pending_ignition_valid_;
      last_ack_ignition_on_ = pending_ignition_on_;
      pending_ = false;
      pending_length_ = 0;
      pending_ignition_valid_ = false;
      pending_ignition_on_ = false;
      last_ack_ms_ = now;
      state_ = State::Ready;
    } else if (deadlinePassed(now, state_deadline_ms_)) {
      disconnect(now, true);
    }
    return;
  }

  // No remote command surface: any bytes outside the two defined ACKs are
  // counted and the session is reset without parsing or executing Codec12.
  if (client_.available() > 0) {
    while (client_.available() > 0) {
      client_.read();
      ++unsupported_rx_bytes_;
    }
    disconnect(now, false);
    return;
  }

  if (!pending_ && outbox_.depth() > 0) loadAndSendFront(now);
}

#pragma once

#include <stdint.h>

namespace power_save_policy {

enum class ParkedWakeDecision {
  Wait,
  ResumeActive,
  SleepAgain,
};

enum class ParkedGpsDecision {
  Wait,
  Ready,
  GiveUp,
};

inline bool atOrAfter(uint32_t value, uint32_t reference) {
  return static_cast<int32_t>(value - reference) >= 0;
}

inline bool activityRecent(uint32_t last_activity_ms, uint32_t now_ms,
                           uint32_t hold_ms) {
  return last_activity_ms != 0 && now_ms - last_activity_ms <= hold_ms;
}

inline bool ignitionOffAckObserved(uint32_t sleep_entered_ms,
                                   uint32_t last_ack_ms,
                                   bool last_ack_was_ignition_off) {
  return sleep_entered_ms != 0 && last_ack_ms != 0 &&
      last_ack_was_ignition_off && atOrAfter(last_ack_ms, sleep_entered_ms);
}

inline bool ignitionOffQueuedObserved(uint32_t sleep_entered_ms,
                                      uint32_t last_enqueue_ms,
                                      bool last_enqueue_was_ignition_off) {
  return sleep_entered_ms != 0 && last_enqueue_ms != 0 &&
      last_enqueue_was_ignition_off &&
      atOrAfter(last_enqueue_ms, sleep_entered_ms);
}

inline bool delayPending(bool power_save_eligible, uint32_t sleep_entered_ms,
                         uint32_t now_ms, uint32_t delay_ms) {
  return power_save_eligible && sleep_entered_ms != 0 &&
      now_ms - sleep_entered_ms < delay_ms;
}

inline uint32_t delayRemainingMs(bool delay_pending,
                                 uint32_t sleep_entered_ms,
                                 uint32_t now_ms, uint32_t delay_ms) {
  if (!delay_pending) return 0;
  const uint32_t elapsed = now_ms - sleep_entered_ms;
  return elapsed < delay_ms ? delay_ms - elapsed : 0;
}

inline bool telemetryReadyForPark(bool telemetry_enabled,
                                  bool outbox_ready,
                                  bool ignition_off_queued_observed) {
  return !telemetry_enabled ||
      (outbox_ready && ignition_off_queued_observed);
}

inline bool telemetryReadyWhileParked(bool telemetry_enabled,
                                      bool outbox_ready,
                                      bool ignition_off_queued_observed) {
  return !telemetry_enabled ||
      (outbox_ready && ignition_off_queued_observed);
}

inline bool parkedHeartbeatCanSleep(bool telemetry_enabled,
                                    bool outbox_ready,
                                    bool heartbeat_persisted) {
  return !telemetry_enabled || (outbox_ready && heartbeat_persisted);
}

inline ParkedWakeDecision parkedWakeDecision(bool vehicle_reply_observed,
                                             uint32_t probe_started_ms,
                                             uint32_t now_ms,
                                             uint32_t probe_timeout_ms) {
  if (vehicle_reply_observed) return ParkedWakeDecision::ResumeActive;
  if (now_ms - probe_started_ms >= probe_timeout_ms) {
    return ParkedWakeDecision::SleepAgain;
  }
  return ParkedWakeDecision::Wait;
}

inline ParkedGpsDecision parkedGpsDecision(bool fresh_fix,
                                           bool wall_clock_synchronized,
                                           bool receiver_active,
                                           uint8_t satellites,
                                           uint32_t acquisition_started_ms,
                                           uint32_t now_ms,
                                           uint32_t base_timeout_ms,
                                           uint32_t max_timeout_ms) {
  if (fresh_fix && wall_clock_synchronized) return ParkedGpsDecision::Ready;
  const uint32_t elapsed_ms = now_ms - acquisition_started_ms;
  if (elapsed_ms < base_timeout_ms) return ParkedGpsDecision::Wait;
  if (elapsed_ms >= max_timeout_ms) return ParkedGpsDecision::GiveUp;
  return receiver_active && satellites > 0 ? ParkedGpsDecision::Wait
                                           : ParkedGpsDecision::GiveUp;
}

}  // namespace power_save_policy

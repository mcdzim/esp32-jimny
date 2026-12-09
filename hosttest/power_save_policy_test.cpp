#include <cassert>
#include <cstdint>
#include <iostream>

#include "power_save_policy.h"

int main() {
  constexpr uint32_t delay = 300000;

  assert(!power_save_policy::delayPending(false, 1000, 2000, delay));
  assert(power_save_policy::delayPending(true, 1000, 2000, delay));
  assert(!power_save_policy::delayPending(true, 1000, 301000, delay));
  assert(!power_save_policy::delayPending(true, 1000, 1001, 0));

  assert(!power_save_policy::activityRecent(0, 1000, 75000));
  assert(power_save_policy::activityRecent(1000, 76000, 75000));
  assert(!power_save_policy::activityRecent(1000, 76001, 75000));
  assert(power_save_policy::activityRecent(UINT32_MAX - 100, 50, 1000));

  assert(power_save_policy::delayRemainingMs(true, 1000, 2000, delay) ==
         299000);
  assert(power_save_policy::delayRemainingMs(false, 1000, 2000, delay) == 0);

  // ACK classification stays strict even though the timer controls entry.
  assert(!power_save_policy::ignitionOffAckObserved(1000, 2000, false));
  assert(power_save_policy::ignitionOffAckObserved(1000, 2000, true));
  assert(!power_save_policy::ignitionOffAckObserved(2000, 1000, true));

  assert(!power_save_policy::ignitionOffQueuedObserved(1000, 2000, false));
  assert(power_save_policy::ignitionOffQueuedObserved(1000, 2000, true));
  assert(!power_save_policy::ignitionOffQueuedObserved(2000, 1000, true));

  assert(power_save_policy::telemetryReadyForPark(false, false, false));
  assert(!power_save_policy::telemetryReadyForPark(true, false, true));
  assert(!power_save_policy::telemetryReadyForPark(true, true, false));
  assert(power_save_policy::telemetryReadyForPark(true, true, true));

  // A durable ignition-off point permits sleep even while the queue is
  // offline or still draining. Queue depth is deliberately not an input.
  assert(power_save_policy::telemetryReadyWhileParked(
      false, false, false));
  assert(!power_save_policy::telemetryReadyWhileParked(
      true, false, true));
  assert(!power_save_policy::telemetryReadyWhileParked(
      true, true, false));
  assert(power_save_policy::telemetryReadyWhileParked(
      true, true, true));

  assert(power_save_policy::parkedHeartbeatCanSleep(false, false, false));
  assert(!power_save_policy::parkedHeartbeatCanSleep(true, false, true));
  assert(!power_save_policy::parkedHeartbeatCanSleep(true, true, false));
  assert(power_save_policy::parkedHeartbeatCanSleep(true, true, true));

  using power_save_policy::ParkedWakeDecision;
  assert(power_save_policy::parkedWakeDecision(false, 1000, 1500, 1200) ==
         ParkedWakeDecision::Wait);
  assert(power_save_policy::parkedWakeDecision(true, 1000, 1001, 1200) ==
         ParkedWakeDecision::ResumeActive);
  assert(power_save_policy::parkedWakeDecision(false, 1000, 2200, 1200) ==
         ParkedWakeDecision::SleepAgain);
  assert(power_save_policy::parkedWakeDecision(
             false, UINT32_MAX - 500, 700, 1200) ==
         ParkedWakeDecision::SleepAgain);

  using power_save_policy::ParkedGpsDecision;
  assert(power_save_policy::parkedGpsDecision(
             true, true, true, 7, 1000, 1001, 20000, 45000) ==
         ParkedGpsDecision::Ready);
  assert(power_save_policy::parkedGpsDecision(
             true, false, true, 7, 1000, 1001, 20000, 45000) ==
         ParkedGpsDecision::Wait);
  assert(power_save_policy::parkedGpsDecision(
             false, true, false, 0, 1000, 20999, 20000, 45000) ==
         ParkedGpsDecision::Wait);
  assert(power_save_policy::parkedGpsDecision(
             false, true, false, 0, 1000, 21000, 20000, 45000) ==
         ParkedGpsDecision::GiveUp);
  assert(power_save_policy::parkedGpsDecision(
             false, true, true, 4, 1000, 21000, 20000, 45000) ==
         ParkedGpsDecision::Wait);
  assert(power_save_policy::parkedGpsDecision(
             false, true, true, 4, 1000, 46000, 20000, 45000) ==
         ParkedGpsDecision::GiveUp);
  assert(power_save_policy::parkedGpsDecision(
             false, true, true, 4, UINT32_MAX - 500, 700, 1000, 2000) ==
         ParkedGpsDecision::Wait);

  // Millisecond wrap-around remains ordered for bounded intervals.
  const uint32_t sleep = UINT32_MAX - 100;
  const uint32_t ack = 50;
  assert(power_save_policy::ignitionOffAckObserved(sleep, ack, true));
  assert(power_save_policy::ignitionOffQueuedObserved(sleep, ack, true));

  std::cout << "power-save policy tests passed\n";
  return 0;
}

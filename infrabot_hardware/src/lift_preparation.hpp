// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Yaolin Dong
#pragma once

#include <atomic>
#include <cstdint>
#include <string>

#include "joint_support.hpp"

namespace infrabot_hardware
{
// One transfer per activation of the opt-in H7C test. The client renews a
// short lease. Only the control thread can change support or evaluate motion.
class LiftPreparation
{
public:
  using Positions = JointSupport::Positions;
  enum class Phase { Waiting, Arming, Loading, Settling, Loaded, Lifting, Done, Failed };

  LiftPreparation(
    const std::string & offsets, const infrabot::JointState & feedback,
    const infrabot::JointCommand & hold, const Positions & entry_gravity);

  // Called from the non-RT service. A single request cannot move a setpoint.
  bool heartbeat(bool enable, int64_t now_us, std::string & status);
  void cancel();
  // Control thread only: latch a stream fault without overwriting a guard trip.
  void abort(const char * reason);

  // Called from write() only. Times are from the host steady clock.
  const char * update(
    int64_t now_us, const Positions & desired, const infrabot::JointState & feedback);
  const Positions & extra_support() const { return extra_; }
  Phase phase() const { return phase_.load(); }

private:
  const char * fail(const char * format, ...) __attribute__((format(printf, 2, 3)));
  std::atomic<int64_t> heartbeat_us_{0};
  std::atomic<Phase> phase_{Phase::Waiting};
  Positions start_{}, gravity_{}, correction_{}, extra_{}, loaded_{}, kp_{}, existing_{};
  int64_t started_ = 0, last_tick_ = 0, settled_since_ = 0, moving_since_ = 0;
  int64_t ramp_us_ = 0, paused_since_ = 0, quiet_since_ = 0, fast_since_ = 0, phase_since_ = 0;
  double progress_ = 0;
  // Written once before phase_ becomes Failed, read by heartbeat afterwards.
  char failure_[192] = {};
};
}  // namespace infrabot_hardware

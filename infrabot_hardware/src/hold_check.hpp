// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Yaolin Dong
#pragma once

#include <cmath>
#include <cstdint>

#include "infrabot/robot.hpp"

namespace infrabot_hardware
{
inline bool valid_feedback(const infrabot::RobotState & s, uint32_t timeout_ms)
{
  if (s.telemetry_age_ms > timeout_ms || !s.joints.has_command || !s.zero_valid ||
    !s.profile_ready || s.profile != infrabot::MotorProfile::Mit ||
    (s.enabled_mask & INFRABOT_ARM_MASK) != INFRABOT_ARM_MASK) return false;
  const auto & j = s.joints;
  for (std::size_t i = 0; i < INFRABOT_ARM_AXES; ++i) {
    if (j.drive_state[i] != INFRABOT_DRIVE_ENABLED || j.drive_mode[i] != INFRABOT_DRIVE_MODE_MIT ||
      j.feedback_age_ms[i] > timeout_ms || !(j.motor_flags[i] & INFRABOT_MOTOR_ENABLED) ||
      (j.motor_flags[i] & (INFRABOT_MOTOR_FEEDBACK_STALE | INFRABOT_MOTOR_TORQUE_LIMIT)) ||
      !std::isfinite(j.position[i]) || !std::isfinite(j.velocity[i]) ||
      !std::isfinite(j.torque[i])) return false;
  }
  return true;
}

// A new Ethernet packet alone does not prove that each CAN drive replied.
inline bool all_drives_updated(const infrabot::JointState & first, const infrabot::JointState & last)
{
  for (std::size_t i = 0; i < INFRABOT_ARM_AXES; ++i) {
    if (last.feedback_count[i] == first.feedback_count[i]) return false;
  }
  return true;
}

// SDK stop(wait=true) can also return success for disabled drives. Require
// fresh feedback from every arm drive after the SDK returns.
inline bool confirmed_stop_hold(
  const infrabot::RobotState & stopped, const infrabot::RobotState & after, uint32_t timeout_ms)
{
  if (stopped.telemetry_epoch != after.telemetry_epoch ||
    after.joints.timestamp_us <= stopped.joints.timestamp_us ||
    !after.enabled || !after.safety.valid || after.safety.stop_phase != infrabot::StopPhase::None ||
    after.mode != infrabot::Mode::Idle ||
    after.operational_status != infrabot::OperationalStatus::IdleHold ||
    !valid_feedback(after, timeout_ms) || !all_drives_updated(stopped.joints, after.joints)) return false;
  for (std::size_t i = 0; i < INFRABOT_ARM_AXES; ++i) {
    if (std::abs(after.joints.velocity[i]) > 0.05f) return false;
  }
  return true;
}

// Observe a fixed, position-only MIT hold before switching modes. The MCU
// clears velocity and torque feed-forward when it enters RT_JOINT.
class HoldWindow
{
public:
  bool ready(const infrabot::RobotState & s, uint32_t timeout_ms)
  {
    if (!valid_feedback(s, timeout_ms) || s.mode != infrabot::Mode::Idle ||
      s.operational_status != infrabot::OperationalStatus::IdleHold)
    {
      sampling_ = false;
      return false;
    }
    const auto & j = s.joints;
    for (std::size_t i = 0; i < INFRABOT_ARM_AXES; ++i) {
      if (std::abs(j.velocity[i]) > 0.05f || j.command_torque[i] != 0 ||
        j.command_velocity[i] != 0 || !std::isfinite(j.command_position[i]))
      {
        sampling_ = false;
        return false;
      }
    }
    if (!sampling_ || !matches(s)) {
      first_ = s;
      sampling_ = true;
      return false;
    }
    if (j.timestamp_us < first_.joints.timestamp_us + 40000) return false;
    return all_drives_updated(first_.joints, j);
  }

private:
  bool matches(const infrabot::RobotState & s) const
  {
    if (!sampling_ || s.telemetry_epoch != first_.telemetry_epoch) return false;
    for (std::size_t i = 0; i < INFRABOT_ARM_AXES; ++i) {
      if (std::abs(s.joints.position[i] - first_.joints.position[i]) > 0.0021f ||
        s.joints.command_position[i] != first_.joints.command_position[i]) return false;
    }
    return true;
  }

  infrabot::RobotState first_;
  bool sampling_ = false;
};

inline bool confirmed_rt_hold(
  const infrabot::RobotState & s, const infrabot::RobotState & entry,
  const infrabot::JointCommand & hold, uint32_t timeout_ms)
{
  if (!valid_feedback(s, timeout_ms) || s.mode != infrabot::Mode::RtJoint ||
    s.telemetry_epoch != entry.telemetry_epoch) return false;
  const auto & j = s.joints;
  for (std::size_t i = 0; i < INFRABOT_ARM_AXES; ++i) {
    if (std::abs(j.velocity[i]) > 0.05f || j.command_velocity[i] != 0 || j.command_torque[i] != 0 ||
      std::abs(j.position[i] - entry.joints.position[i]) > 0.0021f ||
      !std::isfinite(j.command_position[i]) ||
      std::abs(j.command_position[i] - hold.position[i]) > 0.0011f) return false;
  }
  return true;
}
}  // namespace infrabot_hardware

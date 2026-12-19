// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Yaolin Dong
#pragma once

#include <array>
#include <memory>
#include <string>

#include "infrabot/robot.hpp"
#include "kdl/chaindynparam.hpp"

namespace infrabot_hardware
{
// Private to the MIT bridge. All ROS interfaces stay in encoder coordinates.
class JointSupport
{
public:
  using Positions = std::array<double, INFRABOT_ARM_AXES>;
  using Targets = std::array<float, INFRABOT_ARM_AXES>;

  JointSupport(const std::string & urdf, const std::string & springs, const infrabot::ToolParams & tool);
  JointSupport(const JointSupport &) = delete;
  JointSupport & operator=(const JointSupport &) = delete;  // KDL retains a reference to chain_.

  // Latch once per activation. Never relearn a bias from a tracking error.
  bool latch(const Positions & measured, const Targets & hold, const Targets & kp);
  // Returns a diagnostic on rejection. No allocation or partial writes.
  const char * translate(
    const Positions & desired, const Positions & measured, Targets & targets,
    const Positions & extra_support = {});
  const Positions & entry_gravity() const { return initial_gravity_; }

private:
  bool gravity(const Positions & q, Positions & result);
  KDL::Chain chain_;
  std::unique_ptr<KDL::ChainDynParam> dynamics_;
  KDL::JntArray angles_{INFRABOT_ARM_AXES}, torques_{INFRABOT_ARM_AXES};
  Positions lower_{}, upper_{}, effort_{}, spring_{};
  Positions origin_{}, initial_gravity_{}, previous_{};
  Targets hold_{}, kp_{}, previous_target_{};
  bool latched_ = false;
  bool returning_to_hold_ = false;
};
}  // namespace infrabot_hardware

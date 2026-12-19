// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Yaolin Dong
#include "joint_support.hpp"

#include <cmath>
#include <locale>
#include <sstream>
#include <stdexcept>

#include "kdl_parser/kdl_parser.hpp"
#include "urdf/model.h"

namespace infrabot_hardware
{
namespace
{
// The MCU retains a position setpoint on STOP only within 0.1 rad of feedback.
// Reserve the hardware trajectory path tolerance and one telemetry quantum.
constexpr double kPathTolerance = 0.012;
constexpr double kHoldLimit = 0.100 - 0.001;
constexpr double kMaxSupport = kHoldLimit - kPathTolerance;
constexpr double kMaxStep = 0.010;  // rad per update, also covers a new goal at t=0
constexpr double kHoldStep = 0.003;  // below the MCU's 3.14 mrad per tick
}  // namespace

JointSupport::JointSupport(
  const std::string & xml, const std::string & springs, const infrabot::ToolParams & tool)
{
  urdf::Model model;
  KDL::Tree tree;
  if (!model.initString(xml) || !kdl_parser::treeFromUrdfModel(model, tree) ||
    !tree.getChain("base_link", "Link_flange", chain_) ||
    chain_.getNrOfJoints() != INFRABOT_ARM_AXES)
  {
    throw std::invalid_argument("expected the H7C base_link to Link_flange chain");
  }
  std::istringstream coefficients(springs);
  coefficients.imbue(std::locale::classic());
  std::size_t i = 0;
  for (const auto & segment : chain_.segments) {
    if (segment.getJoint().getType() == KDL::Joint::Fixed) continue;
    const std::string name = "Joint_" + std::to_string(i + 1);
    const auto joint = model.getJoint(name);
    if (segment.getJoint().getName() != name || !joint || joint->type != urdf::Joint::REVOLUTE ||
      !joint->limits || !(segment.getInertia().getMass() > 0))
    {
      throw std::invalid_argument("missing joint limits, mass or wrong chain order at " + name);
    }
    lower_[i] = joint->limits->lower;
    upper_[i] = joint->limits->upper;
    effort_[i] = joint->limits->effort;
    if (!std::isfinite(lower_[i]) || !std::isfinite(upper_[i]) || lower_[i] >= upper_[i] ||
      !std::isfinite(effort_[i]) || effort_[i] <= 0 ||
      !(coefficients >> spring_[i]) || !std::isfinite(spring_[i]))
    {
      throw std::invalid_argument("invalid limits or static_springs at " + name);
    }
    ++i;
  }
  if (!(coefficients >> std::ws).eof()) throw std::invalid_argument("extra static_springs fields");
  if (!std::isfinite(tool.mass_kg) || tool.mass_kg < 0 || tool.mass_kg > 10) {
    throw std::invalid_argument("invalid tool mass");
  }
  for (float xyz : tool.com_m) {
    if (!std::isfinite(xyz) || std::abs(xyz) > 1) throw std::invalid_argument("invalid tool CoM");
  }
  // CoM is in the flange frame. Tool TCP and its orientation are unrelated.
  const auto & c = tool.com_m;
  chain_.addSegment(KDL::Segment(
    "payload", KDL::Joint(KDL::Joint::Fixed), KDL::Frame::Identity(),
    KDL::RigidBodyInertia(tool.mass_kg, KDL::Vector(c[0], c[1], c[2]))));
  dynamics_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0, 0, -9.80665));
}

bool JointSupport::gravity(const Positions & q, Positions & result)
{
  for (std::size_t i = 0; i < q.size(); ++i) {
    if (!std::isfinite(q[i]) || q[i] < lower_[i] || q[i] > upper_[i]) return false;
    angles_(i) = q[i];
  }
  if (dynamics_->JntToGravity(angles_, torques_) != 0) return false;
  for (std::size_t i = 0; i < q.size(); ++i) {
    result[i] = torques_(i) + spring_[i] * q[i];
    if (!std::isfinite(result[i])) return false;
  }
  return true;
}

bool JointSupport::latch(const Positions & measured, const Targets & hold, const Targets & kp)
{
  latched_ = false;
  if (!gravity(measured, initial_gravity_)) return false;
  for (std::size_t i = 0; i < measured.size(); ++i) {
    const double bias = hold[i] - measured[i];
    if (!std::isfinite(kp[i]) || kp[i] <= 0 || !std::isfinite(hold[i]) ||
      hold[i] < lower_[i] || hold[i] > upper_[i] ||
      std::abs(bias) > kMaxSupport || std::abs(bias * kp[i]) > effort_[i]) return false;
  }
  previous_ = origin_ = measured;
  previous_target_ = hold_ = hold;
  kp_ = kp;
  returning_to_hold_ = false;
  latched_ = true;
  return true;
}

const char * JointSupport::translate(
  const Positions & desired, const Positions & measured, Targets & targets,
  const Positions & extra_support)
{
  if (!latched_) return "no confirmed hold";
  Positions current;
  if (!gravity(desired, current)) return "invalid joint reference or gravity";
  // After cancellation or a tolerance violation JTC commands a snapshot of
  // feedback. Allow a bounded retreat to that pose, never a jump to a new
  // destination. Complete the ramp to the fixed snapshot without chasing sag.
  bool measured_hold = true;
  for (std::size_t i = 0; i < desired.size(); ++i) {
    if (!std::isfinite(measured[i])) return "invalid feedback";
    if (std::abs(desired[i] - measured[i]) > 0.0011 ||
      std::abs(desired[i] - previous_[i]) > kPathTolerance + kMaxStep) measured_hold = false;
  }
  const bool retreat = measured_hold || (returning_to_hold_ && desired == previous_);
  bool ramping = false;
  Targets next;
  for (std::size_t i = 0; i < desired.size(); ++i) {
    // The entry spring already supports the arm. Convert only the *change*
    // in static torque through the same MIT stiffness, keeping torque FF zero.
    const double target = hold_[i] + extra_support[i] + (desired[i] - origin_[i]) +
      (current[i] - initial_gravity_[i]) / kp_[i];
    const double bias = target - desired[i];
    if (!std::isfinite(target) || target < lower_[i] || target > upper_[i] ||
      std::abs(bias) > kMaxSupport || std::abs(bias * kp_[i]) > effort_[i])
    {
      return "support exceeds joint, hold or effort limits";
    }
    const double step = target - previous_target_[i];
    if (retreat && std::abs(step) > kHoldStep) {
      next[i] = static_cast<float>(previous_target_[i] + std::copysign(kHoldStep, step));
      ramping = true;
    } else {
      if (std::abs(desired[i] - previous_[i]) > kMaxStep || std::abs(step) > kMaxStep) {
        return "discontinuous joint reference";
      }
      next[i] = static_cast<float>(target);
    }
    if (std::abs(next[i] - measured[i]) > kHoldLimit) return "outside MCU hold window";
  }
  previous_ = desired;
  returning_to_hold_ = ramping;
  targets = previous_target_ = next;
  return nullptr;
}
}  // namespace infrabot_hardware

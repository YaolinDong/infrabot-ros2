// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Yaolin Dong
#include "../src/hold_check.hpp"
#include "../src/joint_support.hpp"

#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"

namespace
{
using infrabot_hardware::JointSupport;
using Positions = JointSupport::Positions;
using Targets = JointSupport::Targets;

// Recorded encoder and MCU hold positions, rad. J4 carries about 7 Nm.
constexpr Positions kMeasured = {-0.072, 0.384, 0.004, 0.438, -0.018, -0.045, 0.029};
constexpr Targets kHold = {-0.072f, 0.395f, 0.004f, 0.485f, -0.019f, -0.046f, 0.056f};
constexpr char kSprings[] =
  "0.01066112183 -0.9272777188 -0.0003100141284 0.004135147856 "
  "0.007003718866 0.02349093696 0.001060621837";
const Targets kGains = infrabot::JointCommand{}.kp;

infrabot::RobotState idle()
{
  infrabot::RobotState s;
  s.mode = infrabot::Mode::Idle;
  s.operational_status = infrabot::OperationalStatus::IdleHold;
  s.telemetry_age_ms = 0;
  s.enabled = s.zero_valid = s.profile_ready = s.joints.has_command = true;
  s.enabled_mask = INFRABOT_ARM_MASK;
  for (std::size_t i = 0; i < kMeasured.size(); ++i) {
    s.joints.position[i] = static_cast<float>(kMeasured[i]);
    s.joints.command_position[i] = kHold[i];
    s.joints.drive_mode[i] = INFRABOT_DRIVE_MODE_MIT;
    s.joints.drive_state[i] = INFRABOT_DRIVE_ENABLED;
    s.joints.motor_flags[i] = INFRABOT_MOTOR_ENABLED;
  }
  return s;
}

TEST(HoldWindow, StopNeedsNewStationaryEnabledIdleTelemetryFromTheSameController)
{
  using infrabot_hardware::confirmed_stop_hold;
  auto before = idle();
  auto after = idle();
  after.safety.valid = true;
  after.joints.feedback_count.fill(1);
  EXPECT_FALSE(confirmed_stop_hold(before, after, 100));
  after.joints.timestamp_us = 1000;
  ASSERT_TRUE(confirmed_stop_hold(before, after, 100));
  auto bad = after;
  ++bad.telemetry_epoch;
  EXPECT_FALSE(confirmed_stop_hold(before, bad, 100));
  bad = after;
  bad.telemetry_age_ms = 101;
  EXPECT_FALSE(confirmed_stop_hold(before, bad, 100));
  bad = after;
  bad.enabled_mask = 0;
  EXPECT_FALSE(confirmed_stop_hold(before, bad, 100));
  bad = after;
  bad.enabled = false;
  EXPECT_FALSE(confirmed_stop_hold(before, bad, 100));
  bad = after;
  bad.safety.stop_phase = infrabot::StopPhase::Holding;
  EXPECT_FALSE(confirmed_stop_hold(before, bad, 100));
  bad = after;
  bad.safety.stop_phase = infrabot::StopPhase::Braking;
  EXPECT_FALSE(confirmed_stop_hold(before, bad, 100));
  bad = after;
  bad.joints.velocity[3] = .056f;
  EXPECT_FALSE(confirmed_stop_hold(before, bad, 100));
  bad = after;
  bad.operational_status = infrabot::OperationalStatus::Stopping;
  EXPECT_FALSE(confirmed_stop_hold(before, bad, 100));
}

TEST(HoldWindow, StopRequiresEveryArmDriveToReplyAfterIdleEvenWithLiveTelemetry)
{
  const auto stopped = idle();
  auto after = stopped;
  after.safety.valid = true;
  after.joints.timestamp_us += 1000;
  for (std::size_t i = 0; i < INFRABOT_ARM_AXES; ++i) {
    EXPECT_FALSE(infrabot_hardware::confirmed_stop_hold(stopped, after, 100)) << i;
    ++after.joints.feedback_count[i];
    after.joints.timestamp_us += 1000;
  }
  // J8 is not an arm axis and can remain off.
  EXPECT_TRUE(infrabot_hardware::confirmed_stop_hold(stopped, after, 100));
}

TEST(HoldWindow, RequiresFreshFeedbackFromEveryArmJointEvenWithLiveTelemetry)
{
  auto s = idle();
  infrabot_hardware::HoldWindow window;
  EXPECT_FALSE(window.ready(s, 100));
  s.joints.timestamp_us = 40000;
  s.joints.feedback_count.fill(40);
  s.joints.feedback_count[3] = 0;
  EXPECT_FALSE(window.ready(s, 100));
  s.joints.feedback_count[3] = 1;
  EXPECT_TRUE(window.ready(s, 100));
  ++s.telemetry_epoch;
  EXPECT_FALSE(window.ready(s, 100));
  s.joints.timestamp_us += 40000;
  s.joints.feedback_count.fill(80);
  s.joints.motor_flags[5] |= INFRABOT_MOTOR_FEEDBACK_STALE;
  EXPECT_FALSE(window.ready(s, 100));
  EXPECT_FALSE(infrabot_hardware::valid_feedback(s, 100));
}

TEST(HoldWindow, RequiresStationaryPositionOnlyHoldForAnEntireWindow)
{
  auto s = idle();
  infrabot_hardware::HoldWindow window;
  auto tick = [&] {
      s.joints.timestamp_us += 40000;
      for (auto & count : s.joints.feedback_count) ++count;
      return window.ready(s, 100);
    };
  EXPECT_FALSE(tick());
  s.joints.command_torque[3] = 1.0f;
  EXPECT_FALSE(tick());
  s.joints.command_torque[3] = 0;
  EXPECT_FALSE(tick());
  s.joints.command_position[3] += 0.001f;
  EXPECT_FALSE(tick());
  s.joints.position[3] += 0.004f;
  EXPECT_FALSE(tick());
  s.joints.velocity[6] = 0.1f;
  EXPECT_FALSE(tick());
  s.joints.velocity[6] = 0;
  EXPECT_FALSE(tick());
  EXPECT_TRUE(tick());
  s.telemetry_age_ms = 101;
  EXPECT_FALSE(tick());
}

TEST(HoldWindow, RejectsModeChangesLostSupportAndPoseDriftAtHandover)
{
  const auto entry = idle();
  infrabot::JointCommand cmd;
  cmd.position = kHold;
  auto s = entry;
  auto confirmed = [&] { return infrabot_hardware::confirmed_rt_hold(s, entry, cmd, 100); };
  EXPECT_FALSE(confirmed());
  s.mode = infrabot::Mode::RtJoint;
  s.joints.command_position[3] -= 0.001f;  // telemetry truncation
  EXPECT_TRUE(confirmed());
  s.joints.command_position[3] = s.joints.position[3];
  EXPECT_FALSE(confirmed());
  s.joints.command_position[3] = kHold[3];
  s.joints.position[3] += 0.003f;
  EXPECT_FALSE(confirmed());
  s.joints.position = entry.joints.position;
  ++s.telemetry_epoch;
  EXPECT_FALSE(confirmed());
}

std::string xml()
{
  std::ifstream file(H7C_TEST_URDF);
  if (!file) throw std::runtime_error("H7C test URDF missing");
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

infrabot::ToolParams payload()
{
  infrabot::ToolParams tool;
  tool.mass_kg = 0.632427633f;
  tool.com_m = {0.07420441f, -0.006843305f, -0.004414083f};
  tool.tcp_m = {0.16153655f, 0.00937233f, -0.01018659f};
  tool.rpy_rad = {-1.492099f, -0.006869f, 1.657678f};
  return tool;
}

TEST(JointSupport, MeasuredTimeZeroAndWristOnlyMotionKeepShoulderAndElbowLoaded)
{
  JointSupport bridge(xml(), kSprings, payload());
  ASSERT_TRUE(bridge.latch(kMeasured, kHold, kGains));
  Targets out;
  ASSERT_EQ(bridge.translate(kMeasured, kMeasured, out), nullptr);
  EXPECT_EQ(out, kHold);
  Positions q = kMeasured;
  for (int i = 0; i <= 100; ++i) {
    q[6] = kMeasured[6] + 0.062595 * i / 100;
    ASSERT_EQ(bridge.translate(q, q, out), nullptr);
    for (int j = 0; j < 6; ++j) {
      EXPECT_EQ(std::lround(1000 * out[j]), std::lround(1000 * kHold[j]));
    }
  }
  EXPECT_EQ(std::lround(1000 * out[6]), 118);
  const Targets settled = out;
  for (int i = 0; i < 1000; ++i) {
    auto lagging = q;
    lagging[3] -= 0.005;
    ASSERT_EQ(bridge.translate(q, lagging, out), nullptr);
  }
  EXPECT_EQ(out, settled);
}

TEST(JointSupport, DifferentialGravityMatchesFirmwareWithAndWithoutTool)
{
  const Positions end = {-0.2, 0.701, 0.17, 0.93, -0.368, 0.32, 0.441};
  // ArmGravity_Evaluate in firmware v0.3.1 at zero velocity, end minus kMeasured.
  const Positions loaded = {-0.00136462, -1.41529381, -1.46767251, -0.50628805,
    0.80384745, -0.97429898, -0.19687295};
  const Positions bare = {-0.00136462, -1.38078713, -0.70867680, -0.23896670,
    0.23339861, -0.32308630, -0.01069109};
  for (bool with_tool : {false, true}) {
    JointSupport bridge(xml(), kSprings, with_tool ? payload() : infrabot::ToolParams{});
    ASSERT_TRUE(bridge.latch(kMeasured, kHold, kGains));
    Targets out;
    for (int k = 0; k < 4; ++k) {
      for (int tick = 0; tick <= 500; ++tick) {
        const double u = (k % 2 ? 500 - tick : tick) / 500.0;
        Positions q;
        for (std::size_t j = 0; j < q.size(); ++j) {
          q[j] = kMeasured[j] + (end[j] - kMeasured[j]) * u;
        }
        ASSERT_EQ(bridge.translate(q, q, out), nullptr);
      }
      if (k % 2) {
        EXPECT_EQ(out, kHold);
      } else {
        for (std::size_t j = 0; j < end.size(); ++j) {
          const double delta_nm = (out[j] - kHold[j] - (end[j] - kMeasured[j])) * kGains[j];
          EXPECT_NEAR(delta_nm, (with_tool ? loaded : bare)[j], 0.00003) << "J" << j + 1;
        }
      }
    }
  }
}

TEST(JointSupport, RejectsDiscontinuitiesInvalidSamplesAndLimitsAtomically)
{
  JointSupport bridge(xml(), kSprings, payload());
  Targets out = kHold;
  EXPECT_NE(bridge.translate(kMeasured, kMeasured, out), nullptr);
  ASSERT_TRUE(bridge.latch(kMeasured, kHold, kGains));
  for (const double bad : {0.065, 2.0, std::numeric_limits<double>::quiet_NaN()}) {
    auto q = kMeasured;
    q[0] += 0.002;
    q[6] = bad;
    EXPECT_NE(bridge.translate(q, kMeasured, out), nullptr);
    EXPECT_EQ(out, kHold);
  }
  auto feedback = kMeasured;
  feedback[3] -= 0.06;
  EXPECT_NE(bridge.translate(kMeasured, feedback, out), nullptr);
  EXPECT_EQ(out, kHold);
  auto invalid = kHold;
  invalid[3] = kMeasured[3] + 0.1f;
  EXPECT_FALSE(bridge.latch(kMeasured, invalid, kGains));
  EXPECT_NE(bridge.translate(kMeasured, kMeasured, out), nullptr);
  auto gains = kGains;
  gains[6] = 0;
  EXPECT_FALSE(bridge.latch(kMeasured, kHold, gains));
  auto edge = kMeasured;
  edge[6] = 1.77;
  auto held = kHold;
  held[6] = 1.799f;
  ASSERT_TRUE(bridge.latch(edge, held, kGains));
  auto target = edge;
  target[6] += 0.005;
  EXPECT_NE(bridge.translate(target, edge, out), nullptr);  // Supported target exceeds J7.
  EXPECT_EQ(out, kHold);
}

TEST(JointSupport, AbortReturnsToSupportedHoldWithoutAnAbruptRebase)
{
  JointSupport bridge(xml(), kSprings, payload());
  ASSERT_TRUE(bridge.latch(kMeasured, kHold, kGains));
  Targets out;
  for (int i = 1; i <= 13; ++i) {
    auto q = kMeasured;
    q[6] += 0.001 * i;  // Jammed J7, then JTC aborts to measured pose.
    ASSERT_EQ(bridge.translate(q, kMeasured, out), nullptr);
  }
  EXPECT_GT(out[6], kHold[6] + 0.012f);
  for (int i = 0; i < 6; ++i) {
    const auto previous = out;
    ASSERT_EQ(bridge.translate(kMeasured, kMeasured, out), nullptr);
    EXPECT_NEAR(out[6], previous[6], 0.003001);
    EXPECT_EQ(out[3], kHold[3]);
  }
  EXPECT_EQ(out, kHold);
  auto other = kHold;
  other[3] -= 0.01f;
  ASSERT_TRUE(bridge.latch(kMeasured, other, kGains));
  ASSERT_EQ(bridge.translate(kMeasured, kMeasured, out), nullptr);
  EXPECT_EQ(out, other);
}

TEST(JointSupport, RejectsIncompleteOrNonfiniteModel)
{
  const auto model = xml();
  EXPECT_THROW(JointSupport(model, "1 2 3", payload()), std::invalid_argument);
  EXPECT_THROW(JointSupport(model, std::string(kSprings) + " 0", payload()), std::invalid_argument);
  auto tool = payload();
  tool.com_m[0] = std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(JointSupport(model, kSprings, tool), std::invalid_argument);
}
}  // namespace

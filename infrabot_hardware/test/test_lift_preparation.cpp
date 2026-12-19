// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Yaolin Dong
#include "../src/lift_preparation.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <string>

#include "gtest/gtest.h"

namespace
{
using infrabot_hardware::LiftPreparation;
using Phase = LiftPreparation::Phase;
using Positions = LiftPreparation::Positions;
constexpr char kOffsets[] = "0 0 0 0 0 0 0";
constexpr Positions kGravity{0., 4.2, 0., 6., 0., 0., .9};
constexpr infrabot_hardware::JointSupport::Targets kStart{-.066f, .004f, .004f, .036f,
  -.002f, -.016f, .024f};

bool says(const char * text, const char * part)
{
  return text && std::strstr(text, part);
}

infrabot::JointState entry()
{
  infrabot::JointState feedback{};
  std::copy(kStart.begin(), kStart.end(), feedback.position.begin());
  feedback.feedback_age_ms.fill(0);
  return feedback;
}

infrabot::JointCommand hold()
{
  infrabot::JointCommand cmd;
  cmd.position = kStart;
  cmd.position[1] += .004f;
  cmd.position[3] += .012f;
  cmd.position[6] += .010f;
  return cmd;
}

struct Bench
{
  infrabot::JointState feedback = entry();
  LiftPreparation lift{kOffsets, feedback, hold(), kGravity};
  Positions desired{kStart[0], kStart[1], kStart[2], kStart[3], kStart[4], kStart[5], kStart[6]};
  std::string status;
  int64_t now = 1000000;

  const char * tick(bool pulse = true)
  {
    now += 10000;
    if (pulse) {
      EXPECT_TRUE(lift.heartbeat(true, now, status));
    }
    return lift.update(now, desired, feedback);
  }

  void reach(Phase phase, int max_ticks = 1000)
  {
    for (int i = 0; i < max_ticks && lift.phase() != phase; ++i) {
      ASSERT_EQ(nullptr, tick());
    }
    ASSERT_EQ(lift.phase(), phase);
  }

  void report_weight()
  {
    for (std::size_t i = 0; i < kGravity.size(); ++i) {
      feedback.torque[i] = static_cast<float>(kGravity[i]);
    }
  }
};

TEST(LiftPreparation, WaitingDoesNotAddSupportOrAllowMovementWithoutLease)
{
  Bench b;
  ASSERT_EQ(nullptr, b.tick(false));
  EXPECT_EQ(b.lift.phase(), Phase::Waiting);
  EXPECT_EQ(b.lift.extra_support(), Positions{});
  b.desired[1] += .001;
  EXPECT_TRUE(says(b.tick(false), "Joint_2 command 0.0010 rad changed before operator confirmation"));
  EXPECT_FALSE(b.lift.heartbeat(true, b.now, b.status));
  EXPECT_TRUE(b.status.find("before operator confirmation") != std::string::npos);
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, RampsOnlyTheMissingSupportAndSettlesBeforeLifting)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  EXPECT_EQ(b.lift.extra_support(), Positions{});
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Settling));
  EXPECT_NEAR(b.lift.extra_support()[1], .010, 1e-7);
  EXPECT_NEAR(b.lift.extra_support()[3], .028, 1e-7);
  EXPECT_NEAR(b.lift.extra_support()[6], .020, 1e-7);
  for (auto i : {0, 2, 4, 5}) EXPECT_EQ(b.lift.extra_support()[i], 0.0);
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  auto support = b.lift.extra_support();

  // Keep encoder and requested angles separate while emulating tracking to 1 mrad.
  for (int i = 1; i <= 1100; ++i) {
    for (auto j : {1, 3}) {
      b.desired[j] = kStart[j] + i * .0001;
      b.feedback.position[j] = static_cast<float>(b.desired[j] - .001);
    }
    ASSERT_EQ(nullptr, b.tick());
  }
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Done));
  ASSERT_EQ(nullptr, b.tick(false));
  // The lift added the measured J4 upward friction (1.10 N m / 150) to the
  // accepted support; the other joints keep the transfer support.
  for (auto i : {0, 1, 2, 4, 5, 6}) EXPECT_EQ(b.lift.extra_support()[i], support[i]);
  EXPECT_NEAR(b.lift.extra_support()[3], support[3] + 1.10 / 150, 1e-7);
  EXPECT_TRUE(b.lift.heartbeat(true, b.now, b.status));
  EXPECT_EQ(b.status, "done");
}

TEST(LiftPreparation, LiftingRampsTheMeasuredJ4FrictionForwardBeforeBreakaway)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  const auto loaded = b.lift.extra_support();
  // Hold the arm on the reference while the lift command advances at 0.01 rad/s.
  for (int i = 1; i <= 300; ++i) {
    for (auto j : {1, 3}) {
      b.desired[j] = static_cast<float>(kStart[j] + i * .0001);
      b.feedback.position[j] = b.desired[j];
    }
    ASSERT_EQ(nullptr, b.tick());
    if (i == 1) {
      EXPECT_EQ(b.lift.extra_support(), loaded);  // smooth start, no step
    }
    if (i == 101) {
      EXPECT_NEAR(b.lift.extra_support()[3] - loaded[3], .55 / 150, 2e-5);
    }
    if (i == 201) {
      EXPECT_NEAR(b.lift.extra_support()[3] - loaded[3], 1.10 / 150, 1e-7);
    }
  }
  EXPECT_EQ(b.lift.phase(), Phase::Lifting);
  for (auto i : {0, 1, 2, 4, 5, 6}) EXPECT_EQ(b.lift.extra_support()[i], loaded[i]);
  EXPECT_NEAR(b.lift.extra_support()[3], loaded[3] + 1.10 / 150, 1e-7);
}

TEST(LiftPreparation, LiftingAcceptsTheMeasuredJ4FrictionPeakButNotMore)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  for (int i = 1; i <= 50; ++i) {
    for (auto j : {1, 3}) {
      b.desired[j] = static_cast<float>(kStart[j] + i * .0001);
      b.feedback.position[j] = b.desired[j];
    }
    b.feedback.torque[3] = i == 25 ? 8.22f : 6.0f;  // recorded breakaway peak
    ASSERT_EQ(nullptr, b.tick()) << "tick " << i;
  }
  EXPECT_EQ(b.lift.phase(), Phase::Lifting);
  b.feedback.torque[3] = 9.6f;
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_4 torque 9.60 N m > 9.50 N m limit during lifting"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LiftingAcceptsMeasuredStickSlipSpikesButNotARunaway)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  for (int i = 1; i <= 20; ++i) {
    for (auto j : {1, 3}) {
      b.desired[j] = static_cast<float>(kStart[j] + i * .0001);
      b.feedback.position[j] = b.desired[j];
    }
    b.feedback.velocity[1] = i == 10 ? 0.120f : 0.0f;  // recorded J2/J4 spikes
    b.feedback.velocity[3] = i == 12 ? 0.124f : 0.0f;
    b.feedback.velocity[3] = i == 14 ? 0.163f : b.feedback.velocity[3];
    ASSERT_EQ(nullptr, b.tick()) << "tick " << i;
  }
  EXPECT_EQ(b.lift.phase(), Phase::Lifting);
  b.feedback.velocity[3] = 0.26f;
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_4 velocity 0.2600 rad/s > 0.2500 rad/s during lifting"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LiftingSettlesAtTheReferenceAgainstMeasuredJ4Friction)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  // Model 6.0 N m, true gravity 5.9 N m, upward friction 1.10 N m fed forward:
  // the arm rests at (6.0 - 5.9) / 150 = 0.67 mrad above the reference.
  for (int i = 1; i <= 1100; ++i) {
    for (auto j : {1, 3}) {
      b.desired[j] = static_cast<float>(kStart[j] + i * .0001);
      b.feedback.position[j] = static_cast<float>(b.desired[j] + (j == 3 ? .00067 : 0.));
    }
    ASSERT_EQ(nullptr, b.tick());
  }
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Done));
}

TEST(LiftPreparation, LiftingAcceptsMeasuredRestOnTheJointsItDoesNotDrive)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  // Recorded 2026-12-19 after one lift: J5 rested 4 mrad below and J7 4 mrad
  // above the reference in static friction while J2 and J4 tracked.
  b.feedback.position[4] = static_cast<float>(kStart[4] - .004);
  b.feedback.position[5] = static_cast<float>(kStart[5] - .001);
  b.feedback.position[6] = static_cast<float>(kStart[6] + .004);
  for (int i = 1; i <= 1100; ++i) {
    for (auto j : {1, 3}) {
      b.desired[j] = static_cast<float>(kStart[j] + i * .0001);
      b.feedback.position[j] = static_cast<float>(kStart[j] + i * .0001 + .00067);
    }
    ASSERT_EQ(nullptr, b.tick()) << "tick " << i;
  }
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Done));
}

TEST(LiftPreparation, LiftingRejectsASagBeyondTheJ5RestBand)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  b.desired[1] += .0001;
  b.desired[3] += .0001;
  b.feedback.position[1] = b.desired[1];
  b.feedback.position[3] = b.desired[3];
  ASSERT_EQ(nullptr, b.tick());
  ASSERT_EQ(b.lift.phase(), Phase::Lifting);
  b.feedback.position[4] = static_cast<float>(kStart[4] - .0071);
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_5 position error 0.0071 rad > 0.0070 rad during lifting"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingAcceptsTheRecordedJ7RiseFromALowerSeatedStart)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.feedback.position[6] = static_cast<float>(kStart[6] + .008);
  ASSERT_EQ(nullptr, b.tick());
  b.feedback.position[6] = static_cast<float>(kStart[6] + .012);
  ASSERT_EQ(nullptr, b.tick());
  b.feedback.position[6] = static_cast<float>(kStart[6] + .0121);
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_7 rose 0.0121 rad > 0.0120 rad while the stand unloads during loading"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingAcceptsTheRecordedJ6RiseAndSettlesWithIt)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  // Recorded 2026-12-20: with the wrist resting on the stand, J6 rose 4 mrad
  // while the support ramped (0.16 N m at kp 40) and held there at full support.
  b.feedback.position[5] = static_cast<float>(kStart[5] + .004);
  b.feedback.torque[5] = -0.12f;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded, 2000));
  for (int i = 0; i < 50; ++i) ASSERT_EQ(nullptr, b.tick());
  EXPECT_EQ(b.lift.phase(), Phase::Loaded);
  b.feedback.position[5] = static_cast<float>(kStart[5] + .0071);
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_6 rose 0.0071 rad > 0.0070 rad while the stand unloads during loaded"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingPausesWhileTheArmMovesAndResumesWhenQuiet)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  for (int i = 0; i < 100; ++i) ASSERT_EQ(nullptr, b.tick());
  const auto before = b.lift.extra_support();
  ASSERT_GT(before[3], 0.0);
  b.feedback.velocity[3] = 0.03f;  // above the quiet speed, below the 0.05 limit
  for (int i = 0; i < 20; ++i) ASSERT_EQ(nullptr, b.tick());
  EXPECT_EQ(b.lift.extra_support(), before);  // the ramp is paused
  EXPECT_EQ(b.lift.phase(), Phase::Loading);
  b.feedback.velocity[3] = 0.0f;
  for (int i = 0; i < 10; ++i) ASSERT_EQ(nullptr, b.tick());  // quiet < 100 ms
  EXPECT_EQ(b.lift.extra_support(), before);
  ASSERT_EQ(nullptr, b.tick());
  EXPECT_GT(b.lift.extra_support()[3], before[3]);  // resumed after the quiet hold
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded, 2000));
  EXPECT_NEAR(b.lift.extra_support()[3], .028, 1e-7);
}

TEST(LiftPreparation, LoadTransferStalledWhenMotionPersists)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.feedback.velocity[3] = 0.03f;
  const char * result = nullptr;
  for (int i = 0; i < 400 && !result; ++i) result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "load transfer stalled: Joint_4 velocity 0.0300 rad/s kept moving"));
  EXPECT_TRUE(says(result, "during loading"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingToleratesABriefSupportReleaseTransient)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  for (int i = 0; i < 100; ++i) ASSERT_EQ(nullptr, b.tick());
  const auto before = b.lift.extra_support();
  // Recorded failure shape: 2 mrad of motion and 0.056 rad/s for a few ms.
  b.feedback.position[3] += .002f;
  b.feedback.velocity[3] = 0.056f;
  for (int i = 0; i < 5; ++i) ASSERT_EQ(nullptr, b.tick());
  EXPECT_EQ(b.lift.extra_support(), before);
  EXPECT_EQ(b.lift.phase(), Phase::Loading);
  b.feedback.velocity[3] = 0.0f;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded, 2000));
}

TEST(LiftPreparation, LoadReleaseTransientHasAnImmediateCeilingOnEveryJoint)
{
  for (auto phase : {Phase::Loading, Phase::Settling}) {
    for (std::size_t i = 0; i < kStart.size(); ++i) {
      Bench b;
      b.report_weight();
      ASSERT_NO_FATAL_FAILURE(b.reach(phase));
      const auto before = b.lift.extra_support();
      const bool supported = i == 1 || i == 3 || i == 6;
      if (supported) {
        b.feedback.velocity[i] = .090f;
        ASSERT_EQ(nullptr, b.tick());
      }
      b.feedback.velocity[i] = supported ? -.101f : .056f;
      const auto result = b.tick();
      ASSERT_TRUE(says(result, "velocity")) << i;
      EXPECT_EQ(b.lift.extra_support(), before);
      EXPECT_EQ(b.lift.phase(), Phase::Failed);
    }
  }
}

TEST(LiftPreparation, BreakawayAllowanceDoesNotApplyToWeightTransfer)
{
  Bench b;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.feedback.torque[3] = 8.0f;
  ASSERT_TRUE(says(b.tick(), "Joint_4 torque 8.00 N m > 7.50 N m limit during loading"));
  b.lift.abort("secondary stream error");
  EXPECT_FALSE(b.lift.heartbeat(false, b.now, b.status));
  EXPECT_NE(b.status.find("Joint_4 torque"), std::string::npos);
  EXPECT_FALSE(b.lift.heartbeat(true, b.now, b.status));
  EXPECT_NE(b.status.find("Joint_4 torque"), std::string::npos);
}

TEST(LiftPreparation, CancellationDoesNotReportTheHostUptimeAsALeaseAge)
{
  Bench b;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.lift.cancel();
  const char * reason = b.tick(false);
  ASSERT_TRUE(says(reason, "cancelled"));
  EXPECT_FALSE(says(reason, "ms old"));
  EXPECT_FALSE(b.lift.heartbeat(true, b.now, b.status));
  EXPECT_EQ(b.status, reason);
}

TEST(LiftPreparation, StreamFailureCannotLeaveAnApparentlyLiveLift)
{
  Bench b;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.lift.abort("telemetry stale");
  EXPECT_FALSE(b.lift.heartbeat(true, b.now, b.status));
  EXPECT_EQ(b.status, "telemetry stale");
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingFailsWhenFastMotionPersists)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.feedback.velocity[3] = 0.056f;
  const char * result = nullptr;
  for (int i = 0; i < 100 && !result; ++i) result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "load transfer did not settle: Joint_4 velocity 0.0560 rad/s > 0.0500 rad/s"));
  EXPECT_TRUE(says(result, "during loading"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingFailsWhenTheArmLeavesThePositionBound)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.feedback.velocity[3] = 0.03f;
  b.feedback.position[3] -= .006f;  // sagging toward the stand is never accepted
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_4 position error 0.0060 rad > 0.0050 rad during loading"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingFailsWhenTheRiseExceedsTheTrajectoryMargin)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.feedback.position[3] += .021f;
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_4 rose 0.0210 rad > 0.0200 rad while the stand unloads during loading"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingAcceptsABoundedRiseWhileTheStandUnloads)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  // Recorded 2026-12-19: from a seated start J4 rose 16 mrad and J7 5 mrad in
  // 1-2 mrad slips while the support ramped; the arm did not visibly move.
  for (int slip = 0; slip < 10; ++slip) {
    for (int i = 0; i < 30; ++i) ASSERT_EQ(nullptr, b.tick());
    b.feedback.position[3] += slip < 6 ? .002f : .001f;
    if (slip % 2) b.feedback.position[6] += .001f;
    b.feedback.velocity[3] = 0.046f;
    ASSERT_EQ(nullptr, b.tick());
    b.feedback.velocity[3] = 0.0f;
  }
  ASSERT_NEAR(b.feedback.position[3] - kStart[3], .016, 1e-6);
  ASSERT_NEAR(b.feedback.position[6] - kStart[6], .005, 1e-6);
  // The stand keeps part of the weight, so effort follows the MIT spring:
  // kp * (hold + support - rise) = 150 * (.040 - .016) and 30 * (.030 - .005).
  b.feedback.torque[3] = 3.6f;
  b.feedback.torque[6] = 0.75f;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded, 2000));
  for (int i = 0; i < 50; ++i) ASSERT_EQ(nullptr, b.tick());
  EXPECT_EQ(b.lift.phase(), Phase::Loaded);

  // The raised axes rejoin the reference once the lift releases the stand.
  for (int i = 1; i <= 1100; ++i) {
    for (auto j : {1, 3}) b.desired[j] = kStart[j] + i * .0001;
    b.feedback.position[1] = static_cast<float>(b.desired[1] - .001);
    b.feedback.position[3] = static_cast<float>(b.desired[3] + .016 - std::min(i, 170) * .0001);
    b.feedback.position[6] = static_cast<float>(kStart[6] + .005 - std::min(i, 50) * .0001);
    ASSERT_EQ(nullptr, b.tick());
  }
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Done));
}

TEST(LiftPreparation, SettlingComparesEffortWithTheHoldSpring)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.feedback.position[3] += .010f;  // risen, yet effort reports the full model torque
  const char * result = nullptr;
  for (int i = 0; i < 2000 && !result; ++i) result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result,
    "load did not settle: Joint_4 torque 6.00 N m differs from the 4.50 N m hold torque"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadingFailsWhenPausesExceedTheTransferTime)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  const char * result = nullptr;
  for (int i = 0; i < 3000 && !result; ++i) {
    b.feedback.velocity[3] = i % 220 < 200 ? 0.03f : 0.0f;  // 2 s pauses, 0.2 s quiet
    result = b.tick();
  }
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "load transfer took 160"));
  EXPECT_TRUE(says(result, "> 16000 ms during loading"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LoadedFailsWhenTheArmKeepsCreeping)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  b.feedback.position[3] += .003f;
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "load changed: Joint_4 moved 0.0030 rad > 0.0021 rad after the transfer settled"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, FailureNamesJointValueThresholdSupportAndFeedbackAge)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  for (int i = 0; i < 50; ++i) ASSERT_EQ(nullptr, b.tick());
  b.feedback.velocity[3] = 0.056f;
  b.feedback.feedback_age_ms[3] = 4;
  const char * result = nullptr;
  for (int i = 0; i < 100 && !result; ++i) result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_4 velocity 0.0560 rad/s > 0.0500 rad/s"));
  EXPECT_TRUE(says(result, "support "));
  EXPECT_TRUE(says(result, "feedback 4 ms"));
  EXPECT_FALSE(b.lift.heartbeat(true, b.now, b.status));
  EXPECT_TRUE(b.status.find("Joint_4 velocity 0.0560 rad/s") != std::string::npos);
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, EffortLimitNamesJointMeasuredValueAndLimit)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  b.feedback.torque[1] = 6.0f;
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_2 torque 6.00 N m > 5.80 N m limit"));
}

TEST(LiftPreparation, MissingEffortNeverPermitsLift)
{
  Bench b;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Settling));
  const char * result = nullptr;
  for (int i = 0; i < 203 && !result; ++i) result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "load did not settle: Joint_2 torque 0.00 N m differs from the 4.20 N m hold torque"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, LossOfJointFeedbackStopsPendingSupport)
{
  Bench b;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  ASSERT_EQ(nullptr, b.tick());
  const auto support = b.lift.extra_support();
  b.feedback.feedback_age_ms[3] = 21;
  const char * result = b.tick();
  ASSERT_NE(nullptr, result);
  EXPECT_TRUE(says(result, "Joint_4 feedback age 21 ms > 20 ms during loading"));
  EXPECT_EQ(b.lift.extra_support(), support);
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
}

TEST(LiftPreparation, AStalledAxisRejectsTheTrajectory)
{
  Bench b;
  b.report_weight();
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loaded));
  for (int i = 1; i < 140; ++i) {
    for (auto j : {1, 3}) b.desired[j] = kStart[j] + i * .0001;
    b.feedback.position[1] = static_cast<float>(b.desired[1]);
    if (const char * error = b.tick()) {
      EXPECT_TRUE(says(error, "Joint_4 position error"));
      EXPECT_TRUE(says(error, "> 0.0120 rad during lifting"));
      EXPECT_NEAR(b.desired[3] - b.feedback.position[3], .012, .00011);
      EXPECT_EQ(b.lift.phase(), Phase::Failed);
      return;
    }
  }
  FAIL() << "stalled joint did not cancel the lift";
}

TEST(LiftPreparation, LeaseLossCannotBeRevivedBeforeOrAfterWrite)
{
  Bench b;
  ASSERT_NO_FATAL_FAILURE(b.reach(Phase::Loading));
  for (int i = 0; i < 40; ++i) ASSERT_EQ(nullptr, b.tick());
  const auto support = b.lift.extra_support();
  ASSERT_GT(support[3], 0.0);
  // A delayed client cannot revive the lease even before write notices the gap.
  EXPECT_FALSE(b.lift.heartbeat(true, b.now + 100001, b.status));
  EXPECT_TRUE(says(b.lift.update(b.now + 100001, b.desired, b.feedback), "lift supervision interrupted"));
  EXPECT_EQ(b.lift.phase(), Phase::Failed);
  EXPECT_EQ(b.lift.extra_support(), support);
  EXPECT_FALSE(b.lift.heartbeat(true, b.now + 100002, b.status));
}

TEST(LiftPreparation, RejectsAnOutOfEnvelopeModelBeforeEnablingTransfer)
{
  const auto feedback = entry();
  auto excessive = kGravity;
  excessive[3] = 9.5;
  EXPECT_THROW(LiftPreparation(kOffsets, feedback, hold(), excessive), std::invalid_argument);
  auto already_loaded = hold();
  already_loaded.position[3] += .070f;
  EXPECT_THROW(LiftPreparation(kOffsets, feedback, already_loaded, kGravity), std::invalid_argument);
}
}  // namespace

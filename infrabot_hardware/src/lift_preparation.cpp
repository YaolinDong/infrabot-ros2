// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Yaolin Dong
#include "lift_preparation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace infrabot_hardware
{
namespace
{
using Phase = LiftPreparation::Phase;
using Positions = LiftPreparation::Positions;
constexpr int64_t kLeaseUs = 100000;
constexpr int64_t kArmUs = 300000;
constexpr int64_t kRampUs = 8000000;
constexpr int64_t kSettleUs = 500000;
constexpr int64_t kQuietHoldUs = 100000;   // quiet time before the ramp resumes
constexpr int64_t kMaxPauseUs = 3000000;   // longest motion pause during loading
constexpr int64_t kFastUs = 500000;        // longest speed > 0.05 transient during transfer
constexpr int64_t kMaxLoadingUs = 16000000;  // ramp plus all motion pauses
constexpr double kQuietSpeed = 0.02;       // rad/s: motion that pauses the ramp
constexpr double kLoadedCreep = 0.0021;    // rad: movement allowed after the transfer settled
constexpr double kDistance = 0.110;        // identical J2 and J4 displacement, radians
// Qualification envelope for a nearly folded, upright H7C. These values are
// deliberately much smaller than the general URDF working range and ratings.
constexpr Positions kLow = {-0.18, 0, -0.06, 0.01, -0.10, -0.10, -0.10};
constexpr Positions kHigh = {0.18, 0.06, 0.06, 0.09, 0.10, 0.10, 0.10};
// Measured on the arm 2026-12-19 (J4 airborne, same lift path): the true
// static torque is about 5.9 N m, below the 6.0 N m model, but the joint
// sticks. Resting after an upward approach it holds 1.10 N m above gravity
// and the breakaway peaks reach 1.8 N m above it (8.2 N m from a seated
// start). The lift only moves J2 and J4 upward, so feed that measured
// friction forward through the same spring; it ramps in over 2 s, before the
// arm breaks away, and stays with the accepted support. No position error is
// integrated.
constexpr Positions kLiftFriction = {0, 0, 0, 1.10, 0, 0, 0};  // N m, upward
constexpr int64_t kFrictionRampUs = 2000000;
constexpr Positions kEffortLimit = {1.5, 5.8, 1.4, 7.5, 0.8, 0.8, 1.35};
constexpr double kJ4BreakawayLimit = 9.5;  // only during the commanded lift
constexpr Positions kMaxIncrease = {0, 0.018, 0, 0.046, 0, 0, 0.035};
constexpr Positions kEffortError = {0, 1.0, 0, 1.0, 0, 0, 0.23};
// A compliant stand or folded stop only unloads by extending, so a supported
// axis rises while the support ramps (recorded: J4 16 mrad, J7 5 mrad from a
// seated start on 2026-12-19, J7 8 mrad from a lower seated start the same
// evening, and J6 4 mrad on 2026-12-20 with the wrist resting on the stand).
// The measured rise is carried into the lift tolerance.
constexpr Positions kRise = {0, 0.010, 0, 0.020, 0, 0.007, 0.012};
// Static friction can rest a joint the lift does not drive off its reference
// while the arm moves. Recorded after one lift: J5 -4 mrad (0.16 N m at kp 40),
// J6 -1 mrad, J7 +4 mrad (0.12 N m at kp 30). The limits are at least 0.25 N m
// at each MIT spring stiffness (J1 1.5, J3 0.9, J5/J6 0.28, J7 0.27 N m). J2
// and J4 keep the 0.0031 rad rest bound because they carry the endpoint.
constexpr Positions kLiftRest = {0.005, 0.0031, 0.006, 0.0031, 0.007, 0.007, 0.009};
constexpr const char * kNames[] = {
  "waiting", "arming", "loading", "settling", "loaded", "lifting", "done", "failed"};
}  // namespace

LiftPreparation::LiftPreparation(
  const std::string & offsets, const infrabot::JointState & feedback,
  const infrabot::JointCommand & hold, const Positions & entry_gravity)
{
  std::istringstream in(offsets);
  in.imbue(std::locale::classic());
  for (std::size_t i = 0; i < start_.size(); ++i) {
    start_[i] = feedback.position[i];
    double offset;
    if (!(in >> offset) || !std::isfinite(offset) || !std::isfinite(start_[i]) ||
      start_[i] < kLow[i] || start_[i] > kHigh[i])
    {
      throw std::invalid_argument("invalid model or start outside folded lift range at Joint_" +
        std::to_string(i + 1));
    }
    gravity_[i] = entry_gravity[i] + offset;
    if (!std::isfinite(gravity_[i]) || std::abs(gravity_[i]) >= kEffortLimit[i]) {
      throw std::invalid_argument("lift model exceeds qualified effort");
    }
    kp_[i] = hold.kp[i];
    existing_[i] = hold.position[i] - start_[i];
    if (kMaxIncrease[i] == 0) continue;
    // Only the missing static torque. Do not learn from contact forces,
    // reduce an existing hold, or integrate a position error to force motion.
    const double existing = hold.position[i] - start_[i];
    const double missing = gravity_[i] / hold.kp[i] - existing;
    if (!(hold.kp[i] > 0) || !std::isfinite(missing) || gravity_[i] <= 0 ||
      missing > kMaxIncrease[i] || missing * hold.kp[i] < -kEffortError[i])
    {
      throw std::invalid_argument("inconsistent support at Joint_" + std::to_string(i + 1));
    }
    correction_[i] = std::max(0.0, missing);
  }
  if (!(in >> std::ws).eof()) throw std::invalid_argument("extra lift_static_offsets fields");
}

void LiftPreparation::cancel()
{
  heartbeat_us_.store(-1);
}

void LiftPreparation::abort(const char * reason)
{
  if (phase() != Phase::Failed) fail("%s", reason);
}

bool LiftPreparation::heartbeat(bool enable, int64_t now, std::string & status)
{
  if (!enable) cancel();
  auto stamp = heartbeat_us_.load();
  // Never revive a session after a missed heartbeat, even if the write thread
  // was delayed too. A late callback cannot overwrite an explicit cancellation.
  while (stamp >= 0 && enable && phase() != Phase::Failed && phase() != Phase::Done) {
    if (stamp && (now < stamp || now - stamp > kLeaseUs)) {
      cancel();
      break;
    }
    if (heartbeat_us_.compare_exchange_weak(stamp, now)) break;
  }
  const auto p = phase();
  if (p == Phase::Failed) {
    status = failure_;
    return false;
  }
  if (heartbeat_us_.load() < 0) {
    status = "cancelled";
    return false;
  }
  status = kNames[static_cast<unsigned>(p)];
  return true;
}

const char * LiftPreparation::fail(const char * format, ...)
{
  va_list args;
  va_start(args, format);
  std::vsnprintf(failure_, sizeof(failure_), format, args);
  va_end(args);
  phase_.store(Phase::Failed);
  return failure_;  // Keep the last accepted support. Never jump back to entry.
}

const char * LiftPreparation::update(
  int64_t now, const Positions & desired, const infrabot::JointState & j)
{
  const auto p = phase();
  if (p == Phase::Done) return nullptr;
  if (p == Phase::Failed) return "lift preparation already stopped";
  const int64_t pulse = heartbeat_us_.load();
  if (!pulse) {
    for (std::size_t i = 0; i < start_.size(); ++i) {
      if (desired[i] != start_[i]) {
        return fail("Joint_%u command %.4f rad changed before operator confirmation (phase %s)",
          static_cast<unsigned>(i + 1), desired[i] - start_[i], kNames[static_cast<unsigned>(p)]);
      }
    }
    return nullptr;
  }
  if (pulse < 0) {
    return fail("lift supervision interrupted: cancelled or expired (phase %s)",
      kNames[static_cast<unsigned>(p)]);
  }
  if (now - pulse > kLeaseUs) {
    return fail("lift supervision interrupted: lease %lld ms old (phase %s)",
      static_cast<long long>((now - pulse) / 1000), kNames[static_cast<unsigned>(p)]);
  }
  if (last_tick_ && (now < last_tick_ || now-last_tick_ > 20000)) {
    return fail("lift control cycle delayed %lld ms (phase %s)",
      static_cast<long long>((now - last_tick_) / 1000), kNames[static_cast<unsigned>(p)]);
  }
  if (!started_) started_ = now;
  const auto elapsed = now - started_;
  const auto dt = last_tick_ ? now - last_tick_ : 0;
  last_tick_ = now;
  const bool moving = p == Phase::Lifting || (p == Phase::Loaded && desired != start_);
  double fraction = 0.0;
  for (std::size_t i = 0; i < start_.size(); ++i) {
    if (correction_[i] > 0.0) fraction = std::max(fraction, extra_[i] / correction_[i]);
  }
  const unsigned support = static_cast<unsigned>(std::lround(std::clamp(fraction, 0.0, 1.0) * 100.0));
  const char * phase = kNames[static_cast<unsigned>(p)];
  // Static MIT spring torque for the commanded support. Motor effort cannot
  // see the stand; it must match the spring law, which fails on missing or
  // stale effort feedback and on support the MCU did not apply.
  const auto hold_torque = [&](std::size_t i) {
      return kp_[i] * (existing_[i] + extra_[i] - (j.position[i] - start_[i]));
    };
  bool settled = true, quiet = true, fast = false;
  unsigned fastest_joint = 0, worst_joint = 0;
  double fastest_speed = 0.0, worst_error = 0.0;
  for (std::size_t i = 0; i < start_.size(); ++i) {
    const unsigned joint = static_cast<unsigned>(i + 1);
    const double delta = desired[i] - start_[i];
    const double error = std::abs(j.position[i] - desired[i]);
    const double speed = std::abs(j.velocity[i]);
    if (!std::isfinite(delta) || !std::isfinite(error) || !std::isfinite(speed) ||
      !std::isfinite(j.torque[i]))
    {
      return fail("Joint_%u non-finite feedback or command during %s (support %u%%)",
        joint, phase, support);
    }
    const double effort_limit = moving && i == 3 ? kJ4BreakawayLimit : kEffortLimit[i];
    if (std::abs(j.torque[i]) > effort_limit) {
      return fail("Joint_%u torque %.2f N m > %.2f N m limit during %s (support %u%%, feedback %u ms)",
        joint, static_cast<double>(j.torque[i]), effort_limit, phase, support,
        static_cast<unsigned>(j.feedback_age_ms[i]));
    }
    if (j.feedback_age_ms[i] > 20) {
      return fail("Joint_%u feedback age %u ms > 20 ms during %s (support %u%%)",
        joint, static_cast<unsigned>(j.feedback_age_ms[i]), phase, support);
    }
    // The stand can unload J2/J4/J7 briefly (recorded up to 0.090 rad/s).
    // The 0.5 s persistence check is not a substitute for an instantaneous
    // ceiling. Other axes do not participate in this transfer.
    const bool lift_axis = i == 1 || i == 3;
    const bool transfer = p == Phase::Loading || p == Phase::Settling;
    const double speed_limit = moving ? (lift_axis ? 0.25 : 0.10) :
      (transfer && kMaxIncrease[i] > 0.0 ? 0.10 : 0.05);
    if (speed > speed_limit) {
      return fail("Joint_%u velocity %.4f rad/s > %.4f rad/s during %s (support %u%%, feedback %u ms)",
        joint, speed, speed_limit, phase, support, static_cast<unsigned>(j.feedback_age_ms[i]));
    }
    if (speed > 0.05) fast = true;
    if ((!moving || !lift_axis) && std::abs(delta) > 1e-6) {
      return fail("Joint_%u command changed %.4f rad during %s (support %u%%)",
        joint, delta, phase, support);
    }
    // A supported axis may rise by kRise while the stand unloads and stay
    // there once loaded. During the lift it may stay above the reference by
    // the rise measured at loaded until the stand releases. A sag, or any
    // other axis, keeps the tight bound; once the lift moves, a joint it does
    // not drive may rest inside its static friction band.
    const bool holding = transfer || (p == Phase::Loaded && !moving);
    const bool rising = kRise[i] > 0 && j.position[i] > desired[i];
    double error_limit = 0.005;
    if (moving && lift_axis) {
      error_limit = 0.012;
    } else if (moving) {
      error_limit = kLiftRest[i];
    }
    if (rising && holding) {
      error_limit = std::max(error_limit, kRise[i]);
    } else if (rising && moving) {
      error_limit = std::max(error_limit, std::min(kRise[i], loaded_[i] - start_[i]) + 0.003);
    }
    if (error > error_limit) {
      if (rising) {
        return fail("Joint_%u rose %.4f rad > %.4f rad while the stand unloads during %s (support %u%%, feedback %u ms)",
          joint, error, error_limit, phase, support, static_cast<unsigned>(j.feedback_age_ms[i]));
      }
      return fail("Joint_%u position error %.4f rad > %.4f rad during %s (support %u%%, feedback %u ms)",
        joint, error, error_limit, phase, support, static_cast<unsigned>(j.feedback_age_ms[i]));
    }
    const double settle_limit = moving && !lift_axis ? kLiftRest[i] :
      (rising && holding ? std::max(0.0031, kRise[i]) : 0.0031);
    if (error > settle_limit || speed > 0.05) {
      settled = false;
    }
    if (error > worst_error) {
      worst_error = error;
      worst_joint = joint;
    }
    if (speed > kQuietSpeed) quiet = false;
    if (speed > fastest_speed) {
      fastest_speed = speed;
      fastest_joint = joint;
    }
    if (kMaxIncrease[i] && holding && p != Phase::Loading &&
      std::abs(j.torque[i] - hold_torque(i)) > kEffortError[i]) settled = false;
  }
  if (p == Phase::Waiting || p == Phase::Arming) {
    if (!settled) {
      return fail("unstable lift start: position error or speed outside the quiet window during %s (support %u%%)",
        phase, support);
    }
    if (elapsed < kArmUs) {
      phase_.store(Phase::Arming);
    } else {
      phase_.store(Phase::Loading);
      phase_since_ = now;
      ramp_us_ = 0;
      paused_since_ = quiet_since_ = fast_since_ = 0;
    }
  } else if (p == Phase::Loading) {
    if (now - phase_since_ > kMaxLoadingUs) {
      return fail("load transfer took %lld ms > %lld ms during loading (support %u%%)",
        static_cast<long long>((now - phase_since_) / 1000),
        static_cast<long long>(kMaxLoadingUs / 1000), support);
    }
    if (fast) {
      if (!fast_since_) fast_since_ = now;
      else if (now - fast_since_ > kFastUs) {
        return fail("load transfer did not settle: Joint_%u velocity %.4f rad/s > 0.0500 rad/s for %lld ms during loading (support %u%%, feedback %u ms)",
          fastest_joint, fastest_speed, static_cast<long long>((now - fast_since_) / 1000), support,
          static_cast<unsigned>(j.feedback_age_ms[fastest_joint - 1]));
      }
    } else {
      fast_since_ = 0;
    }
    // Advance the support ramp only while the arm is quiet. Motion pauses the
    // ramp at its current support; it resumes once the arm has been quiet for
    // kQuietHoldUs. A transfer that keeps moving fails after kMaxPauseUs.
    if (quiet) {
      if (!quiet_since_) quiet_since_ = now;
      if (!paused_since_ || now - quiet_since_ >= kQuietHoldUs) {
        paused_since_ = 0;
        ramp_us_ += dt;
      }
    } else {
      quiet_since_ = 0;
      if (!paused_since_) {
        paused_since_ = now;
      } else if (now - paused_since_ > kMaxPauseUs) {
        return fail("load transfer stalled: Joint_%u velocity %.4f rad/s kept moving for %lld ms during loading (support %u%%)",
          fastest_joint, fastest_speed, static_cast<long long>((now - paused_since_) / 1000), support);
      }
    }
    const double u = std::clamp(static_cast<double>(ramp_us_) / kRampUs, 0.0, 1.0);
    const double f = u*u*u * (10 + u * (6*u - 15));
    for (std::size_t i = 0; i < start_.size(); ++i) extra_[i] = correction_[i] * f;
    if (u == 1.0) {
      phase_.store(Phase::Settling);
      phase_since_ = now;
      settled_since_ = fast_since_ = 0;
    }
  } else if (p == Phase::Settling) {
    if (fast) {
      if (!fast_since_) fast_since_ = now;
      else if (now - fast_since_ > kFastUs) {
        return fail("load did not settle: Joint_%u velocity %.4f rad/s > 0.0500 rad/s for %lld ms during settling (support %u%%, feedback %u ms)",
          fastest_joint, fastest_speed, static_cast<long long>((now - fast_since_) / 1000), support,
          static_cast<unsigned>(j.feedback_age_ms[fastest_joint - 1]));
      }
    } else {
      fast_since_ = 0;
    }
    if (now - phase_since_ > 2000000) {
      for (std::size_t i = 0; i < start_.size(); ++i) {
        const double offset = j.position[i] - desired[i];
        const double limit = offset > 0 ? std::max(0.0031, kRise[i]) : 0.0031;
        if (std::abs(offset) > limit) {
          return fail("load did not settle: Joint_%u position error %.4f rad > %.4f rad during settling (support %u%%, feedback %u ms)",
            static_cast<unsigned>(i + 1), std::abs(offset), limit, support,
            static_cast<unsigned>(j.feedback_age_ms[i]));
        }
        if (kMaxIncrease[i] && std::abs(j.torque[i] - hold_torque(i)) > kEffortError[i]) {
          return fail("load did not settle: Joint_%u torque %.2f N m differs from the %.2f N m hold torque by %.2f N m > %.2f N m during settling (support %u%%, feedback %u ms)",
            static_cast<unsigned>(i + 1), static_cast<double>(j.torque[i]), hold_torque(i),
            std::abs(static_cast<double>(j.torque[i]) - hold_torque(i)), kEffortError[i], support,
            static_cast<unsigned>(j.feedback_age_ms[i]));
        }
      }
      return fail("load did not settle within 2 s during settling (support %u%%)", support);
    }
    if (!settled) {
      settled_since_ = 0;
    } else if (!settled_since_) {
      settled_since_ = now;
    } else if (now - settled_since_ >= kSettleUs) {
      phase_.store(Phase::Loaded);
      settled_since_ = 0;
      phase_since_ = now;
      for (std::size_t i = 0; i < start_.size(); ++i) loaded_[i] = j.position[i];
    }
  } else if (!moving) {
    for (std::size_t i = 0; i < start_.size(); ++i) {
      // The stand has unloaded. Any further creep means the load is shifting.
      const double creep = std::abs(j.position[i] - loaded_[i]);
      if (creep > kLoadedCreep) {
        return fail("load changed: Joint_%u moved %.4f rad > %.4f rad after the transfer settled (support %u%%, feedback %u ms)",
          static_cast<unsigned>(i + 1), creep, kLoadedCreep, support,
          static_cast<unsigned>(j.feedback_age_ms[i]));
      }
    }
    if (!settled) {
      for (std::size_t i = 0; i < start_.size(); ++i) {
        const double offset = j.position[i] - desired[i];
        const double limit = offset > 0 ? std::max(0.0031, kRise[i]) : 0.0031;
        if (std::abs(offset) > limit) {
          return fail("load changed: Joint_%u position error %.4f rad > %.4f rad during loaded (support %u%%, feedback %u ms)",
            static_cast<unsigned>(i + 1), std::abs(offset), limit, support,
            static_cast<unsigned>(j.feedback_age_ms[i]));
        }
        if (kMaxIncrease[i] && std::abs(j.torque[i] - hold_torque(i)) > kEffortError[i]) {
          return fail("load changed: Joint_%u torque %.2f N m differs from the %.2f N m hold torque by %.2f N m > %.2f N m during loaded (support %u%%, feedback %u ms)",
            static_cast<unsigned>(i + 1), static_cast<double>(j.torque[i]), hold_torque(i),
            std::abs(static_cast<double>(j.torque[i]) - hold_torque(i)), kEffortError[i], support,
            static_cast<unsigned>(j.feedback_age_ms[i]));
        }
      }
      return fail("load changed during loaded (support %u%%)", support);
    }
    if (now - phase_since_ > 6000000) {
      return fail("lift did not start within 6 s after the load transfer (support %u%%)", support);
    }
  } else {
    if (!moving_since_) moving_since_ = now;
    // Feed the measured upward static friction forward through the same MIT
    // spring. The smooth ramp starts with the lift command and is complete
    // before the arm breaks away, so the target never steps.
    const double ramp = std::clamp(static_cast<double>(now - moving_since_) / kFrictionRampUs,
      0.0, 1.0);
    const double ease = ramp * ramp * (3.0 - 2.0 * ramp);
    for (std::size_t i = 0; i < start_.size(); ++i) {
      if (kLiftFriction[i] > 0.0) extra_[i] = correction_[i] + kLiftFriction[i] * ease / kp_[i];
    }
    const double step = desired[1] - start_[1];
    if (step >= kDistance - 1e-7 && now - moving_since_ > 18000000) {
      return fail("lift did not settle at the end: Joint_%u position error %.4f rad > 0.0031 rad or a joint above 0.05 rad/s (fastest Joint_%u %.4f rad/s, support %u%%)",
        worst_joint, worst_error, fastest_joint, fastest_speed, support);
    }
    if (std::abs(step - (desired[3] - start_[3])) > 1e-6 ||
      step < progress_ - 1e-7 || step > kDistance + 1e-7 ||
      step - progress_ > 0.0001 + 0.018 * dt * 1e-6 || now - moving_since_ > 18000000)
    {
      return fail("lift path or speed outside approved profile: J2 %.4f rad, J4 %.4f rad, step %.4f rad during %s (support %u%%)",
        desired[1] - start_[1], desired[3] - start_[3], step, phase, support);
    }
    progress_ = step;
    phase_.store(Phase::Lifting);
    if (!settled || step < kDistance - 1e-7) settled_since_ = 0;
    else if (!settled_since_) settled_since_ = now;
    else if (now - settled_since_ >= kSettleUs) phase_.store(Phase::Done);
  }
  return nullptr;
}
}  // namespace infrabot_hardware

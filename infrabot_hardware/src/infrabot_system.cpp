// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 Yaolin Dong
#include "infrabot_hardware/infrabot_system.hpp"
#include "hold_check.hpp"
#include "joint_support.hpp"
#include "lift_preparation.hpp"
#include "tool_match.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/logging.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace infrabot_hardware
{
namespace
{
constexpr uint8_t kArmMask = INFRABOT_ARM_MASK;

int64_t steady_us()
{
  return std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

uint32_t parse_ms(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  uint32_t fallback)
{
  const auto it = params.find(key);
  if (it == params.end()) return fallback;
  const unsigned long value = std::stoul(it->second);
  if (value == 0 || value > 1000) throw std::out_of_range(key + " must be 1-1000 ms");
  return static_cast<uint32_t>(value);
}

bool has(const std::vector<hardware_interface::InterfaceInfo> & list, const std::string & name)
{
  return std::any_of(list.begin(), list.end(), [&](const auto & i) { return i.name == name; });
}
}  // namespace

// No callback touches the hardware or changes a target. The lease is valid
// for a single activation and is never offered by the normal driver.
struct LiftEndpoint
{
  using Pulse = std_srvs::srv::SetBool;
  std::shared_ptr<LiftPreparation> session;
  rclcpp::Service<Pulse>::SharedPtr service;

  LiftEndpoint(
    rclcpp::Node & node, const std::string & offsets, const infrabot::JointState & feedback,
    const infrabot::JointCommand & hold, const JointSupport::Positions & gravity)
  : session(std::make_shared<LiftPreparation>(offsets, feedback, hold, gravity))
  {
    service = node.create_service<Pulse>("infrabot/prepare_lift",
      [state = session](Pulse::Request::SharedPtr request, Pulse::Response::SharedPtr response) {
        response->success = state->heartbeat(request->data, steady_us(), response->message);
      }, rclcpp::ServicesQoS().keep_last(1));
  }
  ~LiftEndpoint() { session->cancel(); }
};

InfrabotSystem::InfrabotSystem() = default;
InfrabotSystem::~InfrabotSystem() = default;

InfrabotSystem::CallbackReturn InfrabotSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  return check_info();
}

InfrabotSystem::CallbackReturn InfrabotSystem::check_info()
{
  const auto & params = info_.hardware_parameters;
  try {
    if (const auto it = params.find("robot_ip"); it != params.end()) robot_ip_ = it->second;
    telemetry_timeout_ms_ = parse_ms(params, "telemetry_timeout_ms", telemetry_timeout_ms_);
    command_timeout_ms_ = parse_ms(params, "command_timeout_ms", command_timeout_ms_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Invalid hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (info_.joints.size() != kJoints) {
    RCLCPP_ERROR(get_logger(), "Expected %zu joints (J1-J7), got %zu", kJoints, info_.joints.size());
    return CallbackReturn::ERROR;
  }
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto & joint = info_.joints[i];
    if (joint.name != "Joint_" + std::to_string(i + 1)) {
      RCLCPP_ERROR(get_logger(), "Expected Joint_%zu, got %s", i + 1, joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    if (joint.command_interfaces.size() != 1 ||
        joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_ERROR(get_logger(), "Joint %s: the only command interface must be position",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
    for (const char * state : {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
                               hardware_interface::HW_IF_EFFORT})
    {
      if (!has(joint.state_interfaces, state)) {
        RCLCPP_ERROR(get_logger(), "Joint %s lacks the %s state interface", joint.name.c_str(), state);
        return CallbackReturn::ERROR;
      }
    }
    position_state_[i] = joint.name + "/" + hardware_interface::HW_IF_POSITION;
    velocity_state_[i] = joint.name + "/" + hardware_interface::HW_IF_VELOCITY;
    effort_state_[i] = joint.name + "/" + hardware_interface::HW_IF_EFFORT;
    position_command_[i] = position_state_[i];
  }
  return CallbackReturn::SUCCESS;
}

bool InfrabotSystem::wait_for_telemetry(std::string & error)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  while (robot_->state().telemetry_age_ms > telemetry_timeout_ms_) {
    if (std::chrono::steady_clock::now() >= deadline) {
      error = "no fresh telemetry from " + robot_ip_;
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return true;
}

bool InfrabotSystem::check_tool(infrabot::ToolParams * applied) const
{
  const auto & config = info_.hardware_parameters;
  const auto fields = config.find("expected_tool");
  const auto name = config.find("expected_tool_name");
  if (fields == config.end() && name == config.end()) return true;
  infrabot::ToolParams tool;
  std::string error;
  if (!infrabot::Tool(*robot_).params(tool, error)) {
    RCLCPP_ERROR(get_logger(), "Cannot verify tool profile: %s", error.c_str());
    return false;
  }
  if (fields == config.end() || name == config.end() ||
    !matches_tool(name->second, fields->second, tool))
  {
    RCLCPP_ERROR(get_logger(), "Active tool %s r%u differs from the planning model. "
      "Reload the same profile in bringup and MoveIt.", tool.name.c_str(), unsigned(tool.revision));
    return false;
  }
  if (applied) *applied = tool;
  return true;
}

InfrabotSystem::CallbackReturn InfrabotSystem::on_configure(const rclcpp_lifecycle::State &)
{
  lift_.reset();
  robot_ = std::make_unique<infrabot::Robot>(robot_ip_);
  std::string error;
  if (!robot_->connect(error) || !wait_for_telemetry(error)) {
    RCLCPP_ERROR(get_logger(), "Connect to %s failed: %s", robot_ip_.c_str(), error.c_str());
    robot_.reset();
    return CallbackReturn::ERROR;
  }
  const auto info = robot_->info();
  if ((info.capabilities & INFRABOT_CAP_JOINT_RT) == 0) {
    RCLCPP_ERROR(get_logger(), "Firmware %s has no RT joint streaming", info.firmware.c_str());
    robot_.reset();
    return CallbackReturn::ERROR;
  }
  infrabot::ToolParams applied;
  if (!robot_->state().joints.has_command) {
    RCLCPP_ERROR(get_logger(), "Position support requires telemetry v3");
    robot_.reset();
    return CallbackReturn::ERROR;
  }
  if (!check_tool(&applied)) {
    robot_.reset();
    return CallbackReturn::ERROR;
  }
  try {
    const auto springs = info_.hardware_parameters.find("static_springs");
    if (springs == info_.hardware_parameters.end()) {
      throw std::invalid_argument("missing static_springs, rebuild infrabot_bringup");
    }
    support_ = std::make_unique<JointSupport>(info_.original_xml, springs->second, applied);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Cannot configure H7C support model: %s", e.what());
    robot_.reset();
    return CallbackReturn::ERROR;
  }
  const auto s = robot_->state();
  const bool mit = s.profile_ready && s.profile == infrabot::MotorProfile::Mit;
  if (!mit) {
    if (s.enabled_mask != 0 || s.mode != infrabot::Mode::Idle) {
      RCLCPP_ERROR(get_logger(),
        "The drives are enabled without the MIT profile; return to IDLE and disable them first");
      robot_.reset();
      return CallbackReturn::ERROR;
    }
    if (!robot_->set_motor_profile(infrabot::MotorProfile::Mit, error)) {
      RCLCPP_ERROR(get_logger(), "MIT drive profile: %s", error.c_str());
      robot_.reset();
      return CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(get_logger(), "Connected to %s, firmware %s, protocol %u.%u", robot_ip_.c_str(),
    info.firmware.c_str(), info.protocol_major, info.protocol_minor);
  return CallbackReturn::SUCCESS;
}

bool InfrabotSystem::confirm_hold(infrabot::RobotState & entry, std::string & error)
{
  using namespace std::chrono_literals;
  const auto deadline = std::chrono::steady_clock::now() + 1s;
  HoldWindow window;
  while (std::chrono::steady_clock::now() < deadline) {
    const auto s = robot_->state();
    if (s.mode != infrabot::Mode::Idle) break;
    if (!window.ready(s, telemetry_timeout_ms_)) {
      std::this_thread::sleep_for(2ms);
      continue;
    }
    // GET_HOLD rounds to mrad; v3 telemetry truncates. Never substitute
    // the measured angles if the MCU cannot confirm its commanded hold.
    std::array<float, 8> hold;
    if (!robot_->read_hold_command(hold, error)) return false;
    entry = robot_->state();
    if (!window.ready(entry, telemetry_timeout_ms_)) break;
    JointSupport::Positions measured;
    for (std::size_t i = 0; i < kJoints; ++i) {
      if (!std::isfinite(hold[i]) || std::abs(hold[i] - entry.joints.command_position[i]) > 0.0011f) {
        error = "hold changed while reading Joint_" + std::to_string(i + 1);
        return false;
      }
      measured[i] = entry.joints.position[i];
      command_.position[i] = hold[i];
    }
    if (support_->latch(measured, command_.position, command_.kp)) return true;
    error = "entry hold outside H7C position or support limits";
    return false;
  }
  error = "need fresh, stationary J1-J7 feedback in IDLE hold with zero feed-forward";
  return false;
}

InfrabotSystem::CallbackReturn InfrabotSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (lift_ && lift_->session->phase() == LiftPreparation::Phase::Failed) {
    RCLCPP_ERROR(get_logger(), "Inspect the failed lift and clean up before reconfiguration");
    return CallbackReturn::FAILURE;
  }
  std::string error;
  if (!robot_ || !support_ || !wait_for_telemetry(error)) {
    RCLCPP_ERROR(get_logger(), "Activate: %s", error.empty() ? "not connected" : error.c_str());
    return CallbackReturn::ERROR;
  }
  const auto before = robot_->state();
  if (before.mode != infrabot::Mode::Idle || !before.zero_valid) {
    RCLCPP_ERROR(get_logger(), "Activation requires calibrated zeros and IDLE mode");
    return CallbackReturn::ERROR;
  }
  const auto offsets = info_.hardware_parameters.find("lift_static_offsets");
  const bool lift = offsets != info_.hardware_parameters.end();
  infrabot::ToolParams applied;
  if (!check_tool(&applied)) return CallbackReturn::ERROR;
  if (lift && (!get_node() || !(applied.mass_kg > 0) || (before.enabled_mask & ~kArmMask))) {
    RCLCPP_ERROR(get_logger(), "Lift preparation requires an executor, a verified tool and J8 off");
    return CallbackReturn::ERROR;
  }
  if ((robot_->state().enabled_mask & kArmMask) != kArmMask) {
    RCLCPP_INFO(get_logger(), "Enabling J1-J7");
    if (!robot_->servo_on(infrabot::MotorGroup::Arm, error)) {
      RCLCPP_ERROR(get_logger(), "Enable J1-J7: %s", error.c_str());
      return CallbackReturn::ERROR;
    }
  }
  command_ = infrabot::JointCommand{};
  infrabot::RobotState entry;
  if (!confirm_hold(entry, error)) {
    RCLCPP_ERROR(get_logger(), "Cannot confirm the MIT hold: %s", error.c_str());
    return CallbackReturn::ERROR;
  }
  lift_.reset();
  if (lift) {
    try {
      lift_ = std::make_unique<LiftEndpoint>(
        *get_node(), offsets->second, entry.joints, command_, support_->entry_gravity());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Cannot prepare lift: %s", e.what());
      return CallbackReturn::ERROR;
    }
  }
  if (!robot_->switch_mode(infrabot::Mode::RtJoint, error)) {
    lift_.reset();
    RCLCPP_ERROR(get_logger(), "Enter RT_JOINT: %s", error.c_str());
    return CallbackReturn::ERROR;
  }
  const auto hold = robot_->hold_command();
  const auto rt = robot_->state();
  if (!confirmed_rt_hold(rt, entry, command_, telemetry_timeout_ms_) ||
    !std::equal(command_.position.begin(), command_.position.end(), hold.begin()))
  {
    RCLCPP_ERROR(get_logger(), "The confirmed MCU hold changed during RT_JOINT handover");
    halt();
    lift_.reset();
    return CallbackReturn::ERROR;
  }
  infrabot::JointStreamOptions options;
  options.command_timeout_ms = command_timeout_ms_;
  options.feedback_timeout_ms = telemetry_timeout_ms_;
  if (!robot_->start_joint_stream(command_, options, error)) {
    RCLCPP_ERROR(get_logger(), "Start the joint stream: %s", error.c_str());
    halt();
    lift_.reset();
    return CallbackReturn::ERROR;
  }
  // RT_JOINT locks the MCU tool. Verify once more while the native stream
  // holds its entry pose, before accepting ROS trajectory commands.
  if (!check_tool() || !confirmed_rt_hold(robot_->state(), entry, command_, telemetry_timeout_ms_)) {
    RCLCPP_ERROR(get_logger(), "Tool or hold changed before accepting ROS commands");
    halt();
    lift_.reset();
    return CallbackReturn::ERROR;
  }
  // A MoveIt trajectory (including t=0) uses encoder coordinates. Only the
  // wire command carries the support offset, even during JTC activation.
  for (std::size_t i = 0; i < kJoints; ++i) {
    measured_[i] = entry.joints.position[i];
    set_command(position_command_[i], measured_[i]);
  }
  stream_epoch_ = entry.telemetry_epoch;
  feedback_ = rt.joints;
  active_ = true;
  if (lift_) RCLCPP_INFO(get_logger(), "Lift preparation enabled. Waiting in the entry hold.");
  RCLCPP_INFO(get_logger(), "Streaming RT_JOINT with verified hold and differential gravity support");
  return CallbackReturn::SUCCESS;
}

bool InfrabotSystem::halt()
{
  active_ = false;
  if (!robot_) return false;
  robot_->stop_joint_stream();
  const auto before = robot_->state();
  std::string error;
  // The SDK's waiting form refuses to send if telemetry is stale. Never
  // interpret a successful datagram send as evidence that the arm is at rest.
  if (before.telemetry_age_ms <= telemetry_timeout_ms_ && robot_->stop(error, true)) {
    using namespace std::chrono_literals;
    const auto stopped = robot_->state();
    // The first IDLE packet can still carry pre-stop CAN samples. With the
    // stream halted, allow at most one lift feedback timeout for all seven.
    const auto deadline = std::chrono::steady_clock::now() + 20ms;
    while (stopped.enabled && before.telemetry_epoch == stopped.telemetry_epoch &&
      std::chrono::steady_clock::now() < deadline)
    {
      std::this_thread::sleep_for(1ms);
      const auto after = robot_->state();
      if (!after.enabled || after.telemetry_epoch != stopped.telemetry_epoch) break;
      if (confirmed_stop_hold(stopped, after, telemetry_timeout_ms_)) {
        RCLCPP_INFO(get_logger(), "Controlled stop confirmed by the MCU; arm holds enabled");
        return true;
      }
    }
    RCLCPP_ERROR(get_logger(), "Controlled stop not confirmed: no fresh seven-axis enabled IDLE hold");
    return false;
  }
  RCLCPP_WARN(get_logger(), "Controlled stop not confirmed: %s",
    error.empty() ? "stale telemetry" : error.c_str());
  if (!robot_->stop(error, false)) RCLCPP_ERROR(get_logger(), "Controlled stop: %s", error.c_str());
  return false;
}

InfrabotSystem::CallbackReturn InfrabotSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  const bool stopped = !active_ || halt();
  // Leave the failed session queryable until cleanup, not renewable.
  if (lift_ && lift_->session->phase() != LiftPreparation::Phase::Failed) lift_.reset();
  if (!stopped) return CallbackReturn::ERROR;
  return CallbackReturn::SUCCESS;
}

InfrabotSystem::CallbackReturn InfrabotSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (active_) halt();
  lift_.reset();
  robot_.reset();
  return CallbackReturn::SUCCESS;
}

InfrabotSystem::CallbackReturn InfrabotSystem::on_shutdown(const rclcpp_lifecycle::State & state)
{
  return on_cleanup(state);
}

InfrabotSystem::CallbackReturn InfrabotSystem::on_error(const rclcpp_lifecycle::State &)
{
  if (lift_) lift_->session->abort("hardware or stream fault; check the driver log");
  if (active_) halt();
  // Keep robot_ and lift_ until cleanup: the client reads the failure reason
  // from the next /infrabot/prepare_lift heartbeat instead of timing out on a
  // vanished service, and telemetry keeps the MCU in its IDLE hold.
  return CallbackReturn::SUCCESS;
}

hardware_interface::return_type InfrabotSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!robot_) return hardware_interface::return_type::OK;
  const infrabot::RobotState s = robot_->state();
  if (s.telemetry_age_ms > telemetry_timeout_ms_) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Telemetry is %u ms old",
      s.telemetry_age_ms);
    if (active_ && lift_) lift_->session->abort("telemetry timeout; stop not confirmed");
    return active_ ? hardware_interface::return_type::ERROR : hardware_interface::return_type::OK;
  }
  if (active_ && (s.mode != infrabot::Mode::RtJoint || s.telemetry_epoch != stream_epoch_ ||
    (lift_ && s.enabled_mask != kArmMask) ||
    !valid_feedback(s, telemetry_timeout_ms_)))
  {
    RCLCPP_ERROR(get_logger(), "Lost RT_JOINT or valid drive feedback (%s, stop reason %u)",
      infrabot::status_name(s.operational_status), unsigned(s.safety.stop_reason));
    if (lift_) lift_->session->abort("lost RT_JOINT or valid drive feedback");
    return hardware_interface::return_type::ERROR;
  }
  if (lift_) feedback_ = s.joints;
  for (std::size_t i = 0; i < kJoints; ++i) {
    measured_[i] = s.joints.position[i];
    set_state(position_state_[i], measured_[i]);
    set_state(velocity_state_[i], double(s.joints.velocity[i]));
    set_state(effort_state_[i], double(s.joints.torque[i]));
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type InfrabotSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!active_) return hardware_interface::return_type::OK;
  JointSupport::Positions desired;
  for (std::size_t i = 0; i < kJoints; ++i) {
    desired[i] = get_command<double>(position_command_[i]);
  }
  JointSupport::Positions extra{};
  if (lift_) {
    if (const char * problem = lift_->session->update(steady_us(), desired, feedback_)) {
      RCLCPP_ERROR(get_logger(), "Lift preparation stopped: %s", problem);
      // Stop before giving up the interfaces. On Jazzy, ERROR removes them
      // before the controller manager can release the trajectory claims.
      // Only a confirmed, enabled hold permits orderly self-deactivation.
      return halt() ? hardware_interface::return_type::DEACTIVATE :
             hardware_interface::return_type::ERROR;
    }
    extra = lift_->session->extra_support();
  }
  if (const char * problem = support_->translate(desired, measured_, command_.position, extra)) {
    RCLCPP_ERROR(get_logger(), "Rejected RT_JOINT command: %s", problem);
    if (lift_) lift_->session->abort(problem);
    return hardware_interface::return_type::ERROR;
  }
  if (!robot_->servej(command_, error_)) {
    RCLCPP_ERROR(get_logger(), "Joint stream: %s", error_.c_str());
    if (lift_) lift_->session->abort(error_.c_str());
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

}  // namespace infrabot_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(infrabot_hardware::InfrabotSystem, hardware_interface::SystemInterface)

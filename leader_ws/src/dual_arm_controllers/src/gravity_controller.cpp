#include "dual_arm_controllers/gravity_controller.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>
#include <limits>
#include <set>
#include <stdexcept>

namespace dual_arm_controllers
{
namespace
{
constexpr const char * kCommands[] = {"position", "velocity", "kp", "kd", "effort"};
constexpr const char * kStates[] = {
  "position", "velocity", "effort", "valid", "feedback_age", "error_code", "temperature"};
}
controller_interface::CallbackReturn GravityController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints", {
      "j0_joint", "j1_joint", "j2_joint", "j3_joint", "j4_joint", "j5_joint"});
    auto_declare<std::string>("model_path", "");
    auto_declare<std::vector<double>>("gravity_gains", std::vector<double>(6, 1.0));
    auto_declare<std::vector<double>>("gravity_gains_negative", {});
    auto_declare<std::vector<double>>("gravity_phase", std::vector<double>(6, 0.0));
    auto_declare<std::vector<double>>("kp", std::vector<double>(6, 0.0));
    auto_declare<std::vector<double>>("kd", std::vector<double>(6, 0.2));
    auto_declare<std::vector<double>>("effort_limits", {});
    auto_declare<double>("ramp_seconds", 4.0);
    auto_declare<double>("feedback_timeout", 0.1);
    auto_declare<bool>("reference_runtime", false);
    auto_declare<bool>("home_enabled", false);
    auto_declare<std::vector<double>>("home_lower", {});
    auto_declare<std::vector<double>>("home_upper", {});
    auto_declare<std::string>("status_topic", "/leader/status");
    auto_declare<std::string>("joint_states_topic", "/leader/joint_states");
    return controller_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Initialization failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
}
controller_interface::InterfaceConfiguration GravityController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration result;
  result.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    for (const auto * command : kCommands) { result.names.push_back(joint + "/" + command); }
  }
  return result;
}
controller_interface::InterfaceConfiguration GravityController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration result;
  result.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : joints_) {
    for (const auto * state : kStates) { result.names.push_back(joint + "/" + state); }
  }
  return result;
}
controller_interface::CallbackReturn GravityController::on_configure(const rclcpp_lifecycle::State &)
{
  try {
    joints_ = get_node()->get_parameter("joints").as_string_array();
    if (joints_.size() != kJoints || std::set<std::string>(joints_.begin(), joints_.end()).size() != kJoints ||
        std::any_of(joints_.begin(), joints_.end(), [](const auto & n) { return n.empty(); })) {
      throw std::invalid_argument("joints must contain exactly six unique nonempty names");
    }
    const auto load = [this](const char * name, AxisValues & values) {
      const auto input = get_node()->get_parameter(name).as_double_array();
      if (input.size() != kJoints) { throw std::invalid_argument(std::string(name) + " requires 6 values"); }
      std::copy(input.begin(), input.end(), values.begin());
    };
    load("gravity_gains", parameters_.gravity_gains);
    if (get_node()->get_parameter("gravity_gains_negative").as_double_array().empty()) {
      parameters_.gravity_gains_negative = parameters_.gravity_gains;
    } else {
      load("gravity_gains_negative", parameters_.gravity_gains_negative);
    }
    load("gravity_phase", parameters_.gravity_phase);
    load("kp", parameters_.kp);
    load("kd", parameters_.kd);
    load("effort_limits", parameters_.effort_limits);
    parameters_.ramp_seconds = get_node()->get_parameter("ramp_seconds").as_double();
    parameters_.feedback_timeout = get_node()->get_parameter("feedback_timeout").as_double();
    parameters_.reference_runtime = get_node()->get_parameter("reference_runtime").as_bool();
    validate_parameters(parameters_);
    model_ = std::make_unique<GravityModel>(get_node()->get_parameter("model_path").as_string(), joints_);
    status_pub_ = std::make_unique<StatusPublisher>(get_node(),
      get_node()->get_parameter("status_topic").as_string(), rclcpp::QoS(10));
    joint_pub_ = std::make_unique<JointPublisher>(get_node(),
      get_node()->get_parameter("joint_states_topic").as_string(), rclcpp::QoS(10));
    auto & status = status_pub_->msg_;
    status.joint_names = joints_;
    status.valid.resize(kJoints);
    status.feedback_age.resize(kJoints);
    status.error_code.resize(kJoints);
    status.temperature.resize(kJoints);
    status.mode = "gravity";
    auto & joint = joint_pub_->msg_;
    joint.name = joints_;
    joint.position.resize(kJoints);
    joint.velocity.resize(kJoints);
    joint.effort.resize(kJoints);
    if (get_node()->get_parameter("home_enabled").as_bool()) {
      if (parameters_.reference_runtime) {
        throw std::invalid_argument("Homing requires strict feedback checks");
      }
      load("home_lower", home_lower_);
      load("home_upper", home_upper_);
      for (std::size_t i = 0; i < kJoints; ++i) {
        if (!std::isfinite(home_lower_[i]) || !std::isfinite(home_upper_[i]) ||
          home_lower_[i] >= home_upper_[i] || home_lower_[i] > 0 || home_upper_[i] < 0)
        {
          throw std::invalid_argument("Homing needs joint limits containing zero");
        }
      }
      home_service_ = get_node()->create_service<Trigger>("/leader/home",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          auto expected = Home::ready;
          response->success = home_.compare_exchange_strong(expected, Home::requested_zero);
          response->message = response->success ? "Home queued; not a completion signal" :
            "Controller inactive, faulted, or request already in progress";
        });
      const auto cancel_motion = [this](Trigger::Response::SharedPtr response) {
        auto expected = home_.load();
        while (expected == Home::requested_zero || expected == Home::requested_point ||
               expected == Home::running) {
          if (home_.compare_exchange_weak(expected, Home::cancel)) {
            response->success = true;
            response->message = "Motion cancel queued";
            return;
          }
        }
        response->message = "No motion to cancel";
      };
      cancel_home_service_ = get_node()->create_service<Trigger>("/leader/cancel_home",
        [cancel_motion](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          cancel_motion(response);
        });
      cancel_point_service_ = get_node()->create_service<Trigger>("/leader/cancel_point",
        [cancel_motion](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          cancel_motion(response);
        });
      // Record the current pose as point A. In-memory only: lost on restart.
      record_point_service_ = get_node()->create_service<Trigger>("/leader/record_point",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          if (home_.load() != Home::ready) {
            response->message = "Controller inactive, faulted, or a motion is in progress";
            return;
          }
          if (std::any_of(v_.begin(), v_.end(), [](double v) { return std::abs(v) > .05; })) {
            response->message = "Arm is moving; stop before recording";
            return;
          }
          for (std::size_t i = 0; i < kJoints; ++i) {
            if (!(q_[i] >= home_lower_[i] && q_[i] <= home_upper_[i])) {
              response->message = "Current pose is outside the configured joint limits";
              return;
            }
          }
          {
            std::lock_guard<std::mutex> lock(point_mutex_);
            point_ = q_;
          }
          point_valid_.store(true);
          response->success = true;
          response->message = "Point recorded (in memory only)";
        });
      goto_point_service_ = get_node()->create_service<Trigger>("/leader/goto_point",
        [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
          if (!point_valid_.load()) {
            response->message = "No point recorded";
            return;
          }
          AxisValues goal;
          {
            std::lock_guard<std::mutex> lock(point_mutex_);
            goal = point_;
          }
          for (std::size_t i = 0; i < kJoints; ++i) {
            if (!(goal[i] >= home_lower_[i] && goal[i] <= home_upper_[i])) {
              response->message = "Recorded point is outside the configured joint limits";
              return;
            }
          }
          auto expected = Home::ready;
          response->success = home_.compare_exchange_strong(expected, Home::requested_point);
          response->message = response->success ? "Point move queued; not a completion signal" :
            "Controller inactive, faulted, or request already in progress";
        });
    } else {
      home_service_.reset();
      cancel_home_service_.reset();
      record_point_service_.reset();
      goto_point_service_.reset();
      cancel_point_service_.reset();
      point_valid_.store(false);
    }
    return controller_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Configuration rejected: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
}
controller_interface::CallbackReturn GravityController::on_activate(const rclcpp_lifecycle::State &)
{
  fault_ = false;
  first_fault_ = FirstFault{};
  fault_logged_ = false;
  attempted_valid_ = false;
  elapsed_ = 0.0;
  activation_start_ = std::chrono::steady_clock::now();
  const auto locate = [](const auto & interfaces, const std::string & name) {
    std::size_t index = interfaces.size();
    for (std::size_t i = 0; i < interfaces.size(); ++i) {
      if (interfaces[i].get_name() == name) {
        if (index != interfaces.size()) { throw std::invalid_argument("Duplicate interface: " + name); }
        index = i;
      }
    }
    if (index == interfaces.size()) { throw std::invalid_argument("Missing interface: " + name); }
    return index;
  };
  try {
    if (command_interfaces_.size() != kJoints * 5 || state_interfaces_.size() != kJoints * 7) {
      throw std::invalid_argument("Wrong command/state interface count");
    }
    for (std::size_t i = 0; i < kJoints; ++i) {
      for (std::size_t j = 0; j < 5; ++j) {
        commands_[i][j] = locate(command_interfaces_, joints_[i] + "/" + kCommands[j]);
      }
      for (std::size_t j = 0; j < 7; ++j) {
        states_[i][j] = locate(state_interfaces_, joints_[i] + "/" + kStates[j]);
      }
    }
    if (!read_feedback(parameters_.reference_runtime)) {
      throw std::runtime_error("Invalid/stale initial feedback");
    }
    target_ = q_;  // Latch actual joint positions exactly once per activation.
    if (!zero_commands()) { throw std::runtime_error("Initial command write failed"); }
    last_command_ = MitCommand{};
    last_command_.position = target_;
    const auto model_q = gravity_positions(parameters_, q_);
    if (!std::all_of(model_q.begin(), model_q.end(), [](double q) { return std::isfinite(q); })) {
      throw std::runtime_error("Nonfinite phase-shifted gravity position");
    }
    model_->compute(model_q.data(), gravity_.data());
    for (double g : gravity_) {
      if (!std::isfinite(g)) { throw std::runtime_error("Nonfinite model gravity"); }
    }
    home_.store(home_service_ ? Home::ready : Home::inactive);
    return controller_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    // Do not use potentially incomplete name mappings to zero on failed interface lookup.
    for (auto & command : command_interfaces_) {
      // Preserve position: zero may be outside a physical joint's legal range.
      if (command.get_interface_name() != "position") { (void)command.set_value(0.0, 1); }
    }
    fault_ = true;
    RCLCPP_ERROR(get_node()->get_logger(), "Activation rejected: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
}
bool GravityController::read_feedback(bool reference_runtime)
{
  bool healthy = true;
  for (std::size_t i = 0; i < kJoints; ++i) {
    // Always replace EVERY sample, including failures. A failed read must never reuse old valid data.
    for (std::size_t j = 0; j < 7; ++j) {
      feedback_[i][j] = state_interfaces_[states_[i][j]].get_optional<double>(1).value_or(
        std::numeric_limits<double>::quiet_NaN());
    }
    const auto & f = feedback_[i];
    q_[i] = f[0];
    v_[i] = f[1];
    const bool usable = reference_runtime ? reference_feedback_usable(f[0], f[1], f[2]) :
      feedback_valid(f[0], f[1], f[2], f[3], f[4], f[5], f[6], parameters_.feedback_timeout);
    healthy = usable && healthy;
  }
  return healthy;
}
bool GravityController::zero_commands()
{
  bool success = true;
  for (std::size_t i = 0; i < kJoints; ++i) {
    success = command_interfaces_[commands_[i][0]].set_value(target_[i], 1) && success;
    for (std::size_t j = 1; j < 5; ++j) {
      success = command_interfaces_[commands_[i][j]].set_value(0.0, 1) && success;
    }
  }
  return success;
}
controller_interface::CallbackReturn GravityController::on_deactivate(const rclcpp_lifecycle::State &)
{
  home_.store(Home::inactive);
  const bool success = zero_commands();
  // Deactivation is not healthy feedback authority for a mirror.
  publish(get_node()->now(), true);
  return success ? controller_interface::CallbackReturn::SUCCESS : controller_interface::CallbackReturn::ERROR;
}
void GravityController::update_home(double seconds, ControlParameters & command_parameters)
{
  auto phase = home_.load();
  if (phase == Home::cancel) {
    target_ = q_;
    home_.store(Home::ready);
    return;
  }
  if (phase == Home::requested_zero || phase == Home::requested_point) {
    if (std::any_of(v_.begin(), v_.end(), [](double v) { return std::abs(v) > .05; })) {
      home_.compare_exchange_strong(phase, Home::ready);
      return;
    }
    if (phase == Home::requested_point) {
      if (!point_valid_.load()) {
        home_.compare_exchange_strong(phase, Home::ready);
        return;
      }
      std::lock_guard<std::mutex> lock(point_mutex_);
      goal_ = point_;
    } else {
      goal_.fill(0.);
    }
    for (std::size_t i = 0; i < kJoints; ++i) {
      if (!(goal_[i] >= home_lower_[i] && goal_[i] <= home_upper_[i])) {
        home_.compare_exchange_strong(phase, Home::ready);
        return;
      }
    }
    if (!home_.compare_exchange_strong(phase, Home::running)) { return; }
    home_start_ = q_;
    home_duration_ = 1.;
    for (std::size_t i = 0; i < kJoints; ++i) {
      home_duration_ = std::max(home_duration_, 2. * std::abs(q_[i] - goal_[i]) / .75);
    }
    home_elapsed_ = 0.;
    target_ = q_;
    phase = Home::running;
  }
  if (phase != Home::running) { return; }
  const double s = std::clamp(home_elapsed_ / home_duration_, 0., 1.);
  const double blend = s*s*s*(10. + s*(-15. + 6.*s));
  for (std::size_t i = 0; i < kJoints; ++i) {
    target_[i] = home_start_[i] + (goal_[i] - home_start_[i]) * blend;
  }
  home_elapsed_ += std::min(seconds, .01);
  if (home_elapsed_ >= home_duration_ + 1.0) {
    auto expected = Home::running;
    if (home_.compare_exchange_strong(expected, Home::ready)) { target_ = q_; }
    return;
  }
  command_parameters.kp.fill(30.0);
  command_parameters.kd.fill(2.0);
}
void GravityController::publish(const rclcpp::Time & time, bool fault)
{
  // Publish the pair only if BOTH slots are available: no timestamp-unmatched source sample.
  if (!status_pub_->trylock()) { return; }
  if (!joint_pub_->trylock()) { status_pub_->unlock(); return; }
  auto & status = status_pub_->msg_;
  auto & joint = joint_pub_->msg_;
  status.header.stamp = time;
  joint.header.stamp = status.header.stamp;
  status.fault = fault;
  status.mode = "gravity";
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto & f = feedback_[i];
    status.valid[i] = !fault && feedback_valid(f[0], f[1], f[2], f[3], f[4], f[5], f[6],
                                              parameters_.feedback_timeout);
    status.feedback_age[i] = f[4];
    status.error_code[i] = std::isfinite(f[5]) && f[5] >= 0 && f[5] <= 255 && std::floor(f[5]) == f[5] ?
      static_cast<uint8_t>(f[5]) : 255;
    status.temperature[i] = f[6];
    joint.position[i] = f[0];
    joint.velocity[i] = f[1];
    joint.effort[i] = f[2];
  }
  joint_pub_->unlockAndPublish();
  status_pub_->unlockAndPublish();
}
void GravityController::capture_fault(
  const char * reason, const char * phase, const char * message, double period,
  std::size_t axis, std::size_t interface, const MathDiagnostic * math)
{
  fault_ = true;
  if (first_fault_.captured) { return; }
  auto & f = first_fault_;
  f.captured = true;
  f.reason = reason; f.phase = phase; f.axis = axis; f.interface = interface;
  f.period = period; f.elapsed = elapsed_; f.feedback = feedback_;
  f.last_command = last_command_; f.attempted_command = attempted_command_;
  f.attempted_valid = attempted_valid_;
  if (math) { f.math = *math; f.math_valid = true; }
  std::snprintf(f.message.data(), f.message.size(), "%s", message);
}
void GravityController::log_first_fault()
{
  if (!first_fault_.captured || fault_logged_) { return; }
  fault_logged_ = true;
  const auto & f = first_fault_;
  const auto axis = f.axis;
  const auto interface = f.interface;
  // Fault path only: fixed count (one summary + six axes), never per healthy cycle.
  // ROS logging is not hard realtime; no claim is made that the logging backend is lock-free.
  RCLCPP_ERROR(get_node()->get_logger(),
    "[gravity_first_fault] reason=%s phase=%s axis=%zu joint=%s interface=%s "
    "period=%.17g elapsed=%.17g attempted_valid=%d message=%s",
    f.reason, f.phase, axis, axis < joints_.size() ? joints_[axis].c_str() : "none",
    interface < 5 ? kCommands[interface] : "none", f.period, f.elapsed, f.attempted_valid, f.message.data());
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto & v = f.feedback[i];
    RCLCPP_ERROR(get_node()->get_logger(),
      "[gravity_first_fault_axis] axis=%zu joint=%s q=%.17g v=%.17g effort_feedback=%.17g "
      "valid=%.17g age=%.17g error=%.17g temp=%.17g "
      "last_position=%.17g last_velocity=%.17g last_kp=%.17g last_kd=%.17g last_ff=%.17g "
      "attempt_position=%.17g attempt_velocity=%.17g attempt_kp=%.17g attempt_kd=%.17g attempt_ff=%.17g",
      i, joints_[i].c_str(), v[0], v[1], v[2], v[3], v[4], v[5], v[6],
      f.last_command.position[i], f.last_command.velocity[i], f.last_command.kp[i],
      f.last_command.kd[i], f.last_command.effort[i], f.attempted_command.position[i],
      f.attempted_command.velocity[i], f.attempted_command.kp[i], f.attempted_command.kd[i],
      f.attempted_command.effort[i]);
  }
}
controller_interface::return_type GravityController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const double seconds = period.seconds();
  const char * phase = "read_feedback";
  try {
    const bool healthy = read_feedback(parameters_.reference_runtime);
    if (!fault_) {
      attempted_valid_ = false;
      if (!healthy) {
        std::size_t axis = 0;
        for (; axis < kJoints; ++axis) {
          const auto & f = feedback_[axis];
          const bool usable = parameters_.reference_runtime ?
            reference_feedback_usable(f[0], f[1], f[2]) :
            feedback_valid(f[0], f[1], f[2], f[3], f[4], f[5], f[6], parameters_.feedback_timeout);
          if (!usable) { break; }
        }
        capture_fault("readfeedbackinvalid", phase, "Invalid/stale feedback", seconds, axis);
      } else if (!std::isfinite(seconds) || seconds <= 0) {
        capture_fault("periodinvalid", "period", "Invalid update period", seconds);
      } else {
        phase = "model";
        const auto model_q = gravity_positions(parameters_, q_);
        for (std::size_t i = 0; i < kJoints; ++i) {
          if (!std::isfinite(model_q[i])) {
            capture_fault("modelfinite", phase, "Nonfinite phase-shifted gravity position", seconds, i);
            break;
          }
        }
        if (!fault_) {
          model_->compute(model_q.data(), gravity_.data());
          for (std::size_t i = 0; i < kJoints; ++i) {
            if (!std::isfinite(gravity_[i])) {
              capture_fault("modelfinite", phase, "Nonfinite model gravity", seconds, i);
              break;
            }
          }
        }
        if (!fault_) {
          phase = "command";
          if (parameters_.reference_runtime) {
            elapsed_ = std::chrono::duration<double>(
              std::chrono::steady_clock::now() - activation_start_).count();
          }
          auto command_parameters = parameters_;
          phase = "home";
          update_home(seconds, command_parameters);
          phase = "command";
          attempted_command_ = gravity_command(command_parameters, q_, v_, gravity_, target_, elapsed_);
          attempted_valid_ = true;
          if (!parameters_.reference_runtime) { elapsed_ += seconds; }
          phase = "interface_write";
          // Preserve existing write policy: attempt every interface, retain first failure only.
          for (std::size_t i = 0; i < kJoints; ++i) {
            const auto & c = attempted_command_;
            const double values[] = {c.position[i], c.velocity[i], c.kp[i], c.kd[i], c.effort[i]};
            for (std::size_t j = 0; j < 5; ++j) {
              if (!command_interfaces_[commands_[i][j]].set_value(values[j], 1)) {
                capture_fault("interfacewritefailed", phase, "Command interface set_value returned false",
                              seconds, i, j);
              }
            }
          }
          if (!fault_) { last_command_ = attempted_command_; }
        }
      }
    }
  } catch (const CommandException & e) {
    capture_fault("commandexception", phase, e.what(), seconds, e.diagnostic.axis, 5, &e.diagnostic);
  } catch (const std::exception & e) {
    capture_fault("commandexception", phase, e.what(), seconds);
  } catch (...) {
    capture_fault("unknownexception", phase, "Unknown non-std exception", seconds);
  }
  if (fault_) {
    home_.store(Home::inactive);
    (void)zero_commands();
    log_first_fault();  // Evidence captured before zero; logging cannot delay the zero attempt.
  }
  publish(time, fault_);
  return fault_ ? controller_interface::return_type::ERROR : controller_interface::return_type::OK;
}
}  // namespace dual_arm_controllers
PLUGINLIB_EXPORT_CLASS(dual_arm_controllers::GravityController, controller_interface::ControllerInterface)

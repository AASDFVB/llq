#pragma once
#include "dual_arm_controllers/control_math.hpp"
#include "dual_arm_controllers/gravity_model.hpp"
#include <controller_interface/controller_interface.hpp>
#include <dual_arm_interfaces/msg/leader_status.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <atomic>
#include <mutex>
#include <vector>
#include <chrono>

namespace dual_arm_controllers
{
// One fixed-size record per activation, captured before safe zeroing. Read-only host-test seam.
struct FirstFault
{
  bool captured{false};
  const char * reason{"none"};
  const char * phase{"idle"};
  std::size_t axis{kJoints}, interface{5};
  double period{}, elapsed{};
  std::array<std::array<double, 7>, kJoints> feedback{};
  MitCommand last_command{}, attempted_command{};
  bool attempted_valid{false}, math_valid{false};
  MathDiagnostic math{};
  std::array<char, 1024> message{};
};
class GravityController final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;
  const FirstFault & first_fault() const noexcept { return first_fault_; }
private:
  void capture_fault(const char * reason, const char * phase, const char * message,
                     double period, std::size_t axis = kJoints, std::size_t interface = 5,
                     const MathDiagnostic * math = nullptr);
  void log_first_fault();
  bool fault_logged_{false};
  FirstFault first_fault_{};
  MitCommand last_command_{}, attempted_command_{};
  bool attempted_valid_{false};
  bool read_feedback(bool reference_runtime = false);
  bool zero_commands();
  void publish(const rclcpp::Time &, bool fault);
  ControlParameters parameters_;
  std::vector<std::string> joints_;
  std::unique_ptr<GravityModel> model_;
  std::array<std::array<std::size_t, 5>, kJoints> commands_{};
  std::array<std::array<std::size_t, 7>, kJoints> states_{};
  std::array<std::array<double, 7>, kJoints> feedback_{};
  AxisValues q_{}, v_{}, gravity_{}, target_{};
  // Service callbacks only post requests; update owns feedback and trajectory state.
  // requested_zero = /leader/home, requested_point = /leader/goto_point.
  enum class Home {inactive, ready, requested_zero, requested_point, running, cancel};
  std::atomic<Home> home_{Home::inactive};
  using Trigger = std_srvs::srv::Trigger;
  rclcpp::Service<Trigger>::SharedPtr home_service_, cancel_home_service_,
    record_point_service_, goto_point_service_, cancel_point_service_;
  AxisValues home_lower_{}, home_upper_{}, home_start_{}, goal_{}, point_{};
  // point_ is written by /leader/record_point (service thread) and read by update();
  // the mutex only guards the six-double copy, never any I/O.
  std::atomic<bool> point_valid_{false};
  std::mutex point_mutex_;
  double home_elapsed_{}, home_duration_{};
  void update_home(double seconds, ControlParameters & command_parameters);
  bool fault_{false};
  double elapsed_{0.0};
  std::chrono::steady_clock::time_point activation_start_{};
  using StatusPublisher = realtime_tools::RealtimePublisher<dual_arm_interfaces::msg::LeaderStatus>;
  using JointPublisher = realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>;
  std::unique_ptr<StatusPublisher> status_pub_;
  std::unique_ptr<JointPublisher> joint_pub_;
};
}  // namespace dual_arm_controllers

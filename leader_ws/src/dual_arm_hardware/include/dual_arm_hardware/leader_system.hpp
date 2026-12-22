#pragma once
#include "dual_arm_hardware/transport.hpp"
#include "dual_arm_hardware/reference_bus.hpp"
#include <hardware_interface/system_interface.hpp>
namespace dual_arm_hardware {
class LeaderSystem : public hardware_interface::SystemInterface {
 public:
  LeaderSystem() = default;
  // Host fixture supplies all frame IO; production default never opens mock devices.
  explicit LeaderSystem(ReferenceBus::IO io) : reference_io_(std::move(io)),reference_fixture_(true) {}
  ~LeaderSystem() override;
  // Jazzy: the HardwareInfo overload is deprecated; the framework calls the params one.
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams &) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  hardware_interface::return_type prepare_command_mode_switch(const std::vector<std::string>&,const std::vector<std::string>&) override;
  hardware_interface::return_type perform_command_mode_switch(const std::vector<std::string>&,const std::vector<std::string>&) override;
  hardware_interface::return_type read(const rclcpp::Time &,const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &,const rclcpp::Duration &) override;
 private:
  std::vector<AxisConfig> axes_;
  std::vector<std::array<double,7>> states_;
  std::vector<JointCommand> commands_;
  std::unique_ptr<AsyncTransport> io_;
  std::unique_ptr<ReferenceBus> reference_bus_;
  ReferenceBus::IO reference_io_;
  bool reference_fixture_{false};
  std::string type_{"mock"},device_;
  int bitrate_{1000000};double timeout_{0.2};bool reference_runtime_{false},commissioned_{false},active_{false},faulted_{false},claimed_{false};
};
} // namespace dual_arm_hardware

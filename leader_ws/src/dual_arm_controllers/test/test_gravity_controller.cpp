#include "dual_arm_controllers/gravity_controller.hpp"
#include <gtest/gtest.h>
#include <hardware_interface/handle.hpp>
#include <rclcpp/rclcpp.hpp>
#include <fstream>
#include <filesystem>
#include <future>
#include <thread>

using namespace dual_arm_controllers;
namespace
{
class ControllerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    if (!rclcpp::ok()) { rclcpp::init(0, nullptr); }
    model_path = std::filesystem::temp_directory_path() / "dual_arm_controller_test.urdf";
    std::ofstream model(model_path);
    model << "<robot name='six'><link name='base'/>";
    for (int i = 0; i < 6; ++i) {
      model << "<link name='l" << i << "'/><joint name='j" << i
            << "_joint' type='continuous'><parent link='base'/><child link='l" << i
            << "'/><axis xyz='0 1 0'/></joint>";
    }
    model << "</robot>"; model.close();
    ASSERT_EQ(controller.init("gravity_test", "", 200, "", rclcpp::NodeOptions()),
              controller_interface::return_type::OK);
    controller.get_node()->set_parameter(rclcpp::Parameter("model_path", model_path.string()));
    controller.get_node()->set_parameter(rclcpp::Parameter("effort_limits", std::vector<double>(6, 10)));
    controller.get_node()->set_parameter(rclcpp::Parameter("kp", std::vector<double>(6, 2)));
    controller.get_node()->set_parameter(rclcpp::Parameter("ramp_seconds", 0.0));
    ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
    const auto commands = controller.command_interface_configuration().names;
    const auto states = controller.state_interface_configuration().names;
    ASSERT_EQ(commands.size(), 30u); ASSERT_EQ(states.size(), 42u);
    command_handles.reserve(30); state_handles.reserve(42);
    for (std::size_t i = 0; i < commands.size(); ++i) {
      const auto split = commands[i].find('/');
      command_handles.emplace_back(commands[i].substr(0, split), commands[i].substr(split+1), &command[i]);
    }
    for (std::size_t i = 0; i < states.size(); ++i) {
      const auto split = states[i].find('/');
      state_handles.emplace_back(states[i].substr(0, split), states[i].substr(split+1), &state[i]);
    }
    for (std::size_t i = 0; i < kJoints; ++i) {
      state[i*7] = 1.0 + .1*i; state[i*7+3] = 1; state[i*7+4] = .01;
      state[i*7+5] = 1; state[i*7+6] = 30;
    }
    std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
    std::vector<hardware_interface::LoanedStateInterface> loaned_states;
    // Reverse order proves the controller maps by name, not handle order.
    for (auto it = command_handles.rbegin(); it != command_handles.rend(); ++it) {
      loaned_commands.emplace_back(*it);
    }
    for (auto it = state_handles.rbegin(); it != state_handles.rend(); ++it) {
      loaned_states.emplace_back(*it);
    }
    controller.assign_interfaces(std::move(loaned_commands), std::move(loaned_states));
  }
  void TearDown() override
  {
    controller.release_interfaces();
    std::filesystem::remove(model_path);
  }
  std::filesystem::path model_path;
  std::array<double, 30> command{};
  std::array<double, 42> state{};
  std::vector<hardware_interface::CommandInterface> command_handles;
  std::vector<hardware_interface::StateInterface> state_handles;
  GravityController controller;
};
TEST_F(ControllerTest, Claims30Commands42StatesAndLatchesOncePerActivation)
{
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  for (std::size_t i = 0; i < kJoints; ++i) {
    EXPECT_DOUBLE_EQ(command[i*5], 1.0 + .1*i);
    EXPECT_DOUBLE_EQ(command[i*5+2], 0);
    state[i*7] += .1;
  }
  ASSERT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::OK);
  for (std::size_t i = 0; i < kJoints; ++i) {
    EXPECT_DOUBLE_EQ(command[i*5], 1.0 + .1*i);
    EXPECT_DOUBLE_EQ(command[i*5+1], 0); EXPECT_DOUBLE_EQ(command[i*5+2], 2);
    EXPECT_DOUBLE_EQ(command[i*5+3], .2); EXPECT_DOUBLE_EQ(command[i*5+4], 0);
  }
  ASSERT_EQ(controller.on_deactivate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  for (std::size_t i = 0; i < kJoints; ++i) {
    EXPECT_DOUBLE_EQ(command[i*5], 1.0 + .1*i);
    for (std::size_t j = 1; j < 5; ++j) { EXPECT_DOUBLE_EQ(command[i*5+j], 0); }
  }
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(command[0], 1.1);
}
TEST_F(ControllerTest, ReferenceRuntimeAcceptsOldFeedbackAndRetainsTunedGains)
{
  ASSERT_TRUE(controller.get_node()->set_parameter(rclcpp::Parameter("reference_runtime", true)).successful);
  ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  for (std::size_t i = 0; i < kJoints; ++i) {
    state[i*7+4] = 1.0;
    state[i*7] += .25;
  }
  ASSERT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::OK);
  EXPECT_FALSE(controller.first_fault().captured);
  for (std::size_t i = 0; i < kJoints; ++i) {
    EXPECT_DOUBLE_EQ(command[i*5], 1.25 + .1*i);
    EXPECT_DOUBLE_EQ(command[i*5+2], 2.0);
    EXPECT_DOUBLE_EQ(command[i*5+3], .2);
  }
}
TEST_F(ControllerTest, ReferenceRuntimeActivatesFromConfigPositionWithoutFreshFeedbackOrErrOne)
{
  ASSERT_FALSE(controller.get_node()->get_parameter("reference_runtime").as_bool());
  ASSERT_TRUE(controller.get_node()->set_parameter(rclcpp::Parameter("reference_runtime", true)).successful);
  ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  for (std::size_t i = 0; i < kJoints; ++i) {
    state[i*7+3] = 0;
    state[i*7+4] = std::numeric_limits<double>::infinity();
    state[i*7+5] = 0;
    state[i*7+6] = 0;
  }
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  EXPECT_DOUBLE_EQ(command[0], 1.0);
  ASSERT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command[2], 2.0);
}
TEST_F(ControllerTest, DefaultRuntimeStillRequiresFreshActivation)
{
  state[4] = 1.0;
  EXPECT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::ERROR);
}
TEST_F(ControllerTest, DefaultRuntimeRejectsOldFeedback)
{
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  state[4] = 1.0;
  EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::ERROR);
  EXPECT_EQ(controller.first_fault().axis, 0u);
}
TEST_F(ControllerTest, ReferenceRuntimeRejectsNonfinitePhysicalFeedbackAndLocatesEffectiveFaultAxis)
{
  controller.get_node()->set_parameter(rclcpp::Parameter("reference_runtime", true));
  ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  const auto fresh = state;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const std::vector<std::pair<std::size_t, double>> invalid = {
    {0,nan}, {1,nan}, {2,nan},
    {0,std::numeric_limits<double>::infinity()},
    {1,std::numeric_limits<double>::infinity()},
    {2,std::numeric_limits<double>::infinity()}};
  for (const auto & sample : invalid) {
    SCOPED_TRACE(sample.first);
    state = fresh;
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
    state[4] = 1.0; // Stale axis 0 is allowed; the actual invalid sample is on axis 2.
    state[2*7+sample.first] = sample.second;
    EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
              controller_interface::return_type::ERROR);
    EXPECT_STREQ(controller.first_fault().reason, "readfeedbackinvalid");
    EXPECT_EQ(controller.first_fault().axis, 2u);
    EXPECT_DOUBLE_EQ(command[2*5+2], 0);
    EXPECT_DOUBLE_EQ(command[2*5+3], 0);
  }
}
TEST_F(ControllerTest, ReferenceRuntimeIgnoresAllDiagnosticHealthFields)
{
  controller.get_node()->set_parameter(rclcpp::Parameter("reference_runtime", true));
  ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto & sample : std::vector<std::pair<std::size_t, double>>{
      {3,0}, {3,nan}, {4,nan}, {4,-.01}, {4,std::numeric_limits<double>::infinity()},
      {5,0}, {5,8}, {5,nan}, {6,0}, {6,nan}}) {
    SCOPED_TRACE(sample.first);
    state[2*7+sample.first] = sample.second;
    ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
    EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
              controller_interface::return_type::OK);
    EXPECT_FALSE(controller.first_fault().captured);
  }
}
TEST_F(ControllerTest, ReferenceRuntimeFailedOptionalReadDoesNotReuseCachedPosition)
{
  controller.get_node()->set_parameter(rclcpp::Parameter("reference_runtime", true));
  ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  state[4] = 1.0;
  std::promise<void> locked, release;
  auto released = release.get_future();
  std::thread holder([&]() {
    std::unique_lock<std::shared_mutex> lock(state_handles[2*7].get_mutex());
    locked.set_value();
    released.wait();
  });
  locked.get_future().wait();
  const auto result = controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005));
  release.set_value(); holder.join();
  EXPECT_EQ(result, controller_interface::return_type::ERROR);
  EXPECT_STREQ(controller.first_fault().reason, "readfeedbackinvalid");
  EXPECT_EQ(controller.first_fault().axis, 2u);
  EXPECT_TRUE(std::isnan(controller.first_fault().feedback[2][0]));
}
TEST_F(ControllerTest, ReferenceRuntimePublishesStaleStatusWithoutFreshAuthority)
{
  controller.get_node()->set_parameter(rclcpp::Parameter("reference_runtime", true));
  ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  auto observer = std::make_shared<rclcpp::Node>("reference_status_observer");
  dual_arm_interfaces::msg::LeaderStatus::SharedPtr received;
  auto subscription = observer->create_subscription<dual_arm_interfaces::msg::LeaderStatus>(
    "/leader/status", 10, [&](dual_arm_interfaces::msg::LeaderStatus::SharedPtr msg) { received = msg; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(observer);
  for (std::size_t i = 0; i < kJoints; ++i) { state[i*7+4] = 1.0; }
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (!received && std::chrono::steady_clock::now() < deadline) {
    ASSERT_EQ(controller.update(rclcpp::Time(1), rclcpp::Duration::from_seconds(.005)),
              controller_interface::return_type::OK);
    executor.spin_some();
    std::this_thread::yield();
  }
  ASSERT_NE(received, nullptr);
  EXPECT_FALSE(received->fault);
  ASSERT_EQ(received->valid.size(), kJoints);
  ASSERT_EQ(received->feedback_age.size(), kJoints);
  for (std::size_t i = 0; i < kJoints; ++i) {
    EXPECT_FALSE(received->valid[i]);
    EXPECT_DOUBLE_EQ(received->feedback_age[i], 1.0);
  }
}
TEST_F(ControllerTest, TotalTorqueFaultZeroesGainsAndFfButPreservesTarget)
{
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  state[0] = 7; // kp*(1-7) = -12 > 10 Nm limit; FF is zero.
  EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::ERROR);
  for (std::size_t i = 0; i < kJoints; ++i) {
    EXPECT_DOUBLE_EQ(command[i*5], 1.0 + .1*i);
    for (std::size_t j = 1; j < 5; ++j) { EXPECT_DOUBLE_EQ(command[i*5+j], 0); }
  }
  state[0] = 1;
  EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::ERROR); // Latched fault.
}
TEST_F(ControllerTest, MockHomeMovesTowardZeroCancelsAndRejectsAfterFeedbackLoss)
{
  auto node = controller.get_node();
  node->set_parameter(rclcpp::Parameter("home_enabled", true));
  node->set_parameter(rclcpp::Parameter("home_lower", std::vector<double>(6, -3.)));
  node->set_parameter(rclcpp::Parameter("home_upper", std::vector<double>(6, 3.)));
  ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  auto client_node = std::make_shared<rclcpp::Node>("mock_home_test_client");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(client_node);
  using Trigger = std_srvs::srv::Trigger;
  auto home = client_node->create_client<Trigger>("/leader/home");
  auto cancel = client_node->create_client<Trigger>("/leader/cancel_home");
  auto call = [&](const auto & client) {
    auto reply = client->async_send_request(std::make_shared<Trigger::Request>());
    return executor.spin_until_future_complete(reply, std::chrono::seconds(2)) ==
      rclcpp::FutureReturnCode::SUCCESS && reply.get()->success;
  };
  auto tick = [&]() { return controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)); };
  ASSERT_TRUE(home->wait_for_service(std::chrono::seconds(2)));
  ASSERT_TRUE(cancel->wait_for_service(std::chrono::seconds(2)));
  EXPECT_FALSE(call(home));
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  ASSERT_TRUE(call(home));
  EXPECT_FALSE(call(home));
  for (int i = 0; i < 200; ++i) { ASSERT_EQ(tick(), controller_interface::return_type::OK); }
  EXPECT_LT(command[0], 1.);
  EXPECT_GT(command[0], 0.);
  EXPECT_DOUBLE_EQ(command[2], 30.);
  ASSERT_TRUE(call(cancel));
  ASSERT_EQ(tick(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command[0], state[0]);
  EXPECT_DOUBLE_EQ(command[2], 2.);
  ASSERT_TRUE(call(home));
  for (int i = 0; i < 6000; ++i) {
    ASSERT_EQ(tick(), controller_interface::return_type::OK);
    for (std::size_t j = 0; j < kJoints; ++j) { state[j*7] = command[j*5]; }
  }
  EXPECT_NEAR(command[0], 0., .025);
  EXPECT_DOUBLE_EQ(command[2], 2.);
  ASSERT_TRUE(call(home));
  ASSERT_EQ(tick(), controller_interface::return_type::OK);
  state[4] = 1.;
  EXPECT_EQ(tick(), controller_interface::return_type::ERROR);
  EXPECT_STREQ(controller.first_fault().reason, "readfeedbackinvalid");
  EXPECT_DOUBLE_EQ(command[2], 0.);
  EXPECT_FALSE(call(home));
}
TEST_F(ControllerTest, MockPointRecordGotoCancelAndRejections)
{
  auto node = controller.get_node();
  node->set_parameter(rclcpp::Parameter("home_enabled", true));
  node->set_parameter(rclcpp::Parameter("home_lower", std::vector<double>(6, -3.)));
  node->set_parameter(rclcpp::Parameter("home_upper", std::vector<double>(6, 3.)));
  ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  auto client_node = std::make_shared<rclcpp::Node>("mock_point_test_client");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());
  executor.add_node(client_node);
  using Trigger = std_srvs::srv::Trigger;
  auto record = client_node->create_client<Trigger>("/leader/record_point");
  auto go = client_node->create_client<Trigger>("/leader/goto_point");
  auto cancel = client_node->create_client<Trigger>("/leader/cancel_point");
  auto call = [&](const auto & client) {
    auto reply = client->async_send_request(std::make_shared<Trigger::Request>());
    return executor.spin_until_future_complete(reply, std::chrono::seconds(2)) ==
      rclcpp::FutureReturnCode::SUCCESS && reply.get()->success;
  };
  auto tick = [&]() { return controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)); };
  ASSERT_TRUE(record->wait_for_service(std::chrono::seconds(2)));
  ASSERT_TRUE(go->wait_for_service(std::chrono::seconds(2)));
  ASSERT_TRUE(cancel->wait_for_service(std::chrono::seconds(2)));
  // Inactive controller and missing point are both rejected.
  EXPECT_FALSE(call(record));
  EXPECT_FALSE(call(go));
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(tick(), controller_interface::return_type::OK);
  EXPECT_FALSE(call(go));
  // Record point A at the current pose (q = 1.0 + 0.1*i).
  ASSERT_TRUE(call(record));
  // Recording while the arm moves is rejected.
  state[1] = .2;
  ASSERT_EQ(tick(), controller_interface::return_type::OK);
  EXPECT_FALSE(call(record));
  state[1] = 0.;
  // Simulate the arm moved away to pose B.
  for (std::size_t j = 0; j < kJoints; ++j) { state[j*7] = .2; }
  ASSERT_EQ(tick(), controller_interface::return_type::OK);
  // Return to A: queued once, kp raised during motion.
  ASSERT_TRUE(call(go));
  EXPECT_FALSE(call(go));
  for (int i = 0; i < 200; ++i) {
    ASSERT_EQ(tick(), controller_interface::return_type::OK);
    for (std::size_t j = 0; j < kJoints; ++j) { state[j*7] = command[j*5]; }
  }
  // Still travelling to A: duration is max(1, 2*max|dq|/.75) ~ 3.5 s and 200 ticks is 1 s.
  EXPECT_GT(command[0], .2);
  EXPECT_LT(command[0], 1.0);
  EXPECT_DOUBLE_EQ(command[2], 30.);
  // Cancel latches the current pose and restores the configured gains.
  ASSERT_TRUE(call(cancel));
  ASSERT_EQ(tick(), controller_interface::return_type::OK);
  EXPECT_DOUBLE_EQ(command[0], state[0]);
  EXPECT_DOUBLE_EQ(command[2], 2.);
  // Full run reaches A, then gravity compensation is restored.
  ASSERT_TRUE(call(go));
  for (int i = 0; i < 6000; ++i) {
    ASSERT_EQ(tick(), controller_interface::return_type::OK);
    for (std::size_t j = 0; j < kJoints; ++j) { state[j*7] = command[j*5]; }
  }
  EXPECT_NEAR(command[0], 1.0, .025);
  EXPECT_DOUBLE_EQ(command[2], 2.);
  // A recorded point outside the configured limits is refused at record time.
  for (std::size_t j = 0; j < kJoints; ++j) { state[j*7] = 3.5; }
  ASSERT_EQ(tick(), controller_interface::return_type::OK);
  EXPECT_FALSE(call(record));
}
TEST_F(ControllerTest, FirstInvalidFeedbackSnapshotSurvivesZeroAndLaterFaults)
{
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  ASSERT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::OK);
  state[2*7+3] = 0;
  EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::ERROR);
  const auto first = controller.first_fault();
  ASSERT_TRUE(first.captured);
  EXPECT_STREQ(first.reason, "readfeedbackinvalid");
  EXPECT_EQ(first.axis, 2u);
  EXPECT_DOUBLE_EQ(first.feedback[2][3], 0);
  EXPECT_DOUBLE_EQ(first.last_command.kp[2], 2);
  EXPECT_DOUBLE_EQ(command[2*5+2], 0);
  state[2*7+3] = 1;
  EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0)),
            controller_interface::return_type::ERROR);
  EXPECT_STREQ(controller.first_fault().reason, "readfeedbackinvalid");
  EXPECT_DOUBLE_EQ(controller.first_fault().feedback[2][3], 0);
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  EXPECT_FALSE(controller.first_fault().captured);
  EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(0)),
            controller_interface::return_type::ERROR);
  EXPECT_STREQ(controller.first_fault().reason, "periodinvalid");
}
TEST_F(ControllerTest, CommandExceptionSnapshotRetainsMathAndOriginalWhat)
{
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  state[2*7] += 6;
  EXPECT_EQ(controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005)),
            controller_interface::return_type::ERROR);
  const auto & f = controller.first_fault();
  EXPECT_STREQ(f.reason, "commandexception");
  EXPECT_STREQ(f.phase, "command");
  ASSERT_TRUE(f.math_valid);
  EXPECT_EQ(f.axis, 2u);
  EXPECT_DOUBLE_EQ(f.math.total, -12);
  EXPECT_NE(std::string(f.message.data()).find("Estimated total MIT torque"), std::string::npos);
  EXPECT_NE(std::string(f.message.data()).find("axis=2"), std::string::npos);
}
TEST_F(ControllerTest, FailedWriteCapturesFirstNamedInterfaceBeforeZero)
{
  ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), controller_interface::CallbackReturn::SUCCESS);
  // Real Jazzy handle contention, no production fault injection seam or hardware.
  std::promise<void> locked, release;
  auto released = release.get_future();
  std::thread holder([&]() {
    std::unique_lock<std::shared_mutex> lock(command_handles[2*5+3].get_mutex());
    locked.set_value();
    released.wait();
  });
  locked.get_future().wait();
  const auto result = controller.update(rclcpp::Time(0), rclcpp::Duration::from_seconds(.005));
  release.set_value(); holder.join();
  EXPECT_EQ(result, controller_interface::return_type::ERROR);
  const auto & f = controller.first_fault();
  EXPECT_STREQ(f.reason, "interfacewritefailed");
  EXPECT_EQ(f.axis, 2u); EXPECT_EQ(f.interface, 3u);
  EXPECT_TRUE(f.attempted_valid);
  EXPECT_DOUBLE_EQ(f.attempted_command.kd[2], .2);
  EXPECT_DOUBLE_EQ(command[2*5+2], 0);
}
}  // namespace

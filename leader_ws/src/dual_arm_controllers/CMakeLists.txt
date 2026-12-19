cmake_minimum_required(VERSION 3.16)
project(dual_arm_controllers)

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(dual_arm_interfaces REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pinocchio REQUIRED)

add_library(dual_arm_gravity_model SHARED src/gravity_model.cpp)
target_compile_features(dual_arm_gravity_model PUBLIC cxx_std_17)
target_include_directories(dual_arm_gravity_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(dual_arm_gravity_model PUBLIC pinocchio::pinocchio)

add_library(dual_arm_gravity_controller SHARED src/gravity_controller.cpp)
target_compile_features(dual_arm_gravity_controller PUBLIC cxx_std_17)
target_include_directories(dual_arm_gravity_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(dual_arm_gravity_controller
  controller_interface dual_arm_interfaces hardware_interface pluginlib rclcpp rclcpp_lifecycle
  realtime_tools sensor_msgs std_srvs)
target_link_libraries(dual_arm_gravity_controller dual_arm_gravity_model)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(dual_arm_gravity_model PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(dual_arm_gravity_controller PRIVATE -Wall -Wextra -Wpedantic)
endif()
pluginlib_export_plugin_description_file(controller_interface gravity_controller_plugin.xml)
install(TARGETS dual_arm_gravity_controller dual_arm_gravity_model
  EXPORT export_dual_arm_controllers ARCHIVE DESTINATION lib LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_control_math test/test_control_math.cpp)
  target_include_directories(test_control_math PRIVATE include)
  target_compile_features(test_control_math PRIVATE cxx_std_17)
  ament_add_gtest(test_gravity_controller test/test_gravity_controller.cpp)
  target_link_libraries(test_gravity_controller dual_arm_gravity_controller)
  ament_target_dependencies(test_gravity_controller
    controller_interface dual_arm_interfaces hardware_interface rclcpp rclcpp_lifecycle
    realtime_tools sensor_msgs std_srvs)
  add_executable(gravity_probe test/gravity_probe.cpp)
  target_link_libraries(gravity_probe dual_arm_gravity_model)
  ament_add_gtest(test_gravity_model test/test_gravity_model.cpp)
  target_link_libraries(test_gravity_model dual_arm_gravity_model)
  target_compile_definitions(test_gravity_model PRIVATE
    TEST_MODEL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/models")
endif()
ament_export_targets(export_dual_arm_controllers HAS_LIBRARY_TARGET)
ament_export_dependencies(controller_interface dual_arm_interfaces hardware_interface pluginlib
  rclcpp rclcpp_lifecycle realtime_tools sensor_msgs std_srvs pinocchio)
ament_package()

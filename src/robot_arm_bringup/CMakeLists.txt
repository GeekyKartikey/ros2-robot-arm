cmake_minimum_required(VERSION 3.8)
project(robot_arm_bringup)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rviz_common REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

add_library(rviz_mode_shortcuts SHARED src/rviz_mode_shortcuts.cpp)
target_compile_features(rviz_mode_shortcuts PRIVATE cxx_std_17)
ament_target_dependencies(rviz_mode_shortcuts pluginlib rclcpp rcl_interfaces rviz_common)
target_link_libraries(rviz_mode_shortcuts Qt5::Widgets)
pluginlib_export_plugin_description_file(rviz_common rviz_plugins.xml)
install(TARGETS rviz_mode_shortcuts LIBRARY DESTINATION lib)

install(DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(reference_arm_launch test/test_reference_arm_launch.py TIMEOUT 60)
  ament_add_pytest_test(phase3_motion test/test_phase3_motion.py TIMEOUT 180)
  ament_add_pytest_test(sim_joystick test/test_sim_joystick.py TIMEOUT 100)
  ament_add_pytest_test(stm32_joystick_bridge test/test_stm32_joystick_bridge.py TIMEOUT 100)
  ament_add_pytest_test(joystick_pairs test/test_joystick_pairs.py TIMEOUT 135)
  ament_add_pytest_test(workcell test/test_workcell.py TIMEOUT 150)
endif()

ament_package()

cmake_minimum_required(VERSION 3.8)
project(strawberry_greenhouse_sim)

find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(strawberry_gazebo_drive_panel SHARED src/gazebo_drive_panel.cpp)
target_compile_features(strawberry_gazebo_drive_panel PUBLIC cxx_std_17)
target_include_directories(strawberry_gazebo_drive_panel PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(strawberry_gazebo_drive_panel ${GAZEBO_LIBRARIES} Qt5::Widgets)
ament_target_dependencies(strawberry_gazebo_drive_panel rclcpp geometry_msgs sensor_msgs std_msgs)
install(TARGETS strawberry_gazebo_drive_panel LIBRARY DESTINATION lib)

install(DIRECTORY launch worlds models config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/verify_streams.py scripts/register_beds.py scripts/verify_reach.py scripts/point_head.py scripts/drive.py
  scripts/ee_command_gate.py scripts/home_greenhouse.py scripts/vr_state_bridge.py
  scripts/flower_transform.py scripts/flower_approach_controller.py scripts/flower_motion_controller.py scripts/flower_assisted_controller.py scripts/demo_flower_pose.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/flower_geometry.py scripts/flower_target.py scripts/flower_motion.py scripts/flower_assistance.py scripts/flower_posture.py scripts/flower_redundancy.py scripts/assisted_protocol.py scripts/flower_preparation.py scripts/flower_workspace.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  foreach(test_name flower_geometry flower_nodes flower_gate vision_integration flower_motion flower_assistance flower_posture flower_redundancy)
    ament_add_pytest_test(${test_name} test/test_${test_name}.py)
  endforeach()
endif()

ament_package()

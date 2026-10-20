cmake_minimum_required(VERSION 3.8)
project(strawberry_greenhouse_sim)

find_package(ament_cmake REQUIRED)
find_package(gazebo REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(strawberry_gazebo_drive_panel SHARED src/gazebo_drive_panel.cpp)
target_compile_features(strawberry_gazebo_drive_panel PUBLIC cxx_std_17)
target_include_directories(strawberry_gazebo_drive_panel PRIVATE ${GAZEBO_INCLUDE_DIRS})
target_link_libraries(strawberry_gazebo_drive_panel ${GAZEBO_LIBRARIES} Qt5::Widgets)
ament_target_dependencies(strawberry_gazebo_drive_panel rclcpp geometry_msgs sensor_msgs)
install(TARGETS strawberry_gazebo_drive_panel LIBRARY DESTINATION lib)

install(DIRECTORY launch worlds models DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/verify_streams.py scripts/register_beds.py scripts/verify_reach.py scripts/point_head.py scripts/drive.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()

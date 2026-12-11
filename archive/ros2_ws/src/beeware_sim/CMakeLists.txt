cmake_minimum_required(VERSION 3.8)
project(beeware_sim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(beeware_msgs REQUIRED)

# Plugin Gazebo Classic : applique poussée + couples des 4 moteurs au châssis.
add_library(beeware_multirotor_plugin SHARED src/multirotor_plugin.cpp)
target_include_directories(beeware_multirotor_plugin PUBLIC
  ${GAZEBO_INCLUDE_DIRS}
  ${gazebo_ros_INCLUDE_DIRS}
)
target_link_directories(beeware_multirotor_plugin PUBLIC ${GAZEBO_LIBRARY_DIRS})
target_link_libraries(beeware_multirotor_plugin
  ${GAZEBO_LIBRARIES}
  ${gazebo_ros_LIBRARIES}
  rclcpp::rclcpp
)
ament_export_libraries(beeware_multirotor_plugin)

install(TARGETS beeware_multirotor_plugin
  LIBRARY DESTINATION lib
)

install(DIRECTORY launch urdf worlds models meshes
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS beeware_sim/sim_bridge_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

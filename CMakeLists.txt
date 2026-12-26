cmake_minimum_required(VERSION 3.8)
project(mpc_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(rclcpp REQUIRED)
find_package(nav2_common REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)

set(library_name mpc_controller)

add_library(${library_name} SHARED
  src/mpc_controller.cpp
  src/mpc.cpp
  src/unicycle_model.cpp
  src/path_manager.cpp
  src/osqp_solver_wrapper.cpp
  src/qp_problem.cpp
)

target_include_directories(${library_name}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)

# Use ament_target_dependencies() for Nav2 packages that do not export
# CMake targets (variable-based dependency mechanism).
ament_target_dependencies(${library_name}
  PUBLIC
    nav2_core
    nav2_msgs
)

# Use target_link_libraries() for dependencies that export CMake targets.
target_link_libraries(${library_name}
  PUBLIC
    rclcpp::rclcpp
    pluginlib::pluginlib
    tf2::tf2
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
    geometry_msgs::geometry_msgs
    nav_msgs::nav_msgs
    nav2_util::nav2_util_core
    nav2_costmap_2d::nav2_costmap_2d_core
    Eigen3::Eigen
    osqp::osqp
)

pluginlib_export_plugin_description_file(
  nav2_core
  config/mpc_controller_descr.xml
)

install(TARGETS ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()

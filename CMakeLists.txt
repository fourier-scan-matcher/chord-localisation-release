cmake_minimum_required(VERSION 3.16)
project(chord_localisation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(FFTW3 REQUIRED IMPORTED_TARGET fftw3)

add_library(chord_localisation_core SHARED
  src/chord_localisation/geometry.cpp
  src/chord_localisation/harmonics.cpp
  src/chord_localisation/joint_estimator.cpp
  src/chord_localisation/occupancy_grid.cpp
  src/chord_localisation/odometry.cpp
  src/chord_localisation/scan_layout.cpp)

target_compile_features(chord_localisation_core PUBLIC cxx_std_20)

target_include_directories(chord_localisation_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(chord_localisation_core
  PUBLIC Eigen3::Eigen
  PRIVATE PkgConfig::FFTW3)

add_library(chord_localisation_interface SHARED
  src/chord_localisation/chord_localisation_interface.cpp)

target_link_libraries(chord_localisation_interface PUBLIC
  chord_localisation_core
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${rcl_interfaces_TARGETS}
  ${sensor_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_srvs_TARGETS})

add_executable(chord_localisation_interface_node
  src/chord_localisation/chord_localisation_interface_node.cpp)

target_link_libraries(chord_localisation_interface_node
  chord_localisation_interface)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)

  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)

  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_chord_localisation_geometry
    test/test_geometry.cpp)

  ament_add_gtest(test_chord_localisation_harmonics
    test/test_harmonics.cpp)

  ament_add_gtest(test_chord_localisation_joint_estimator
    test/test_joint_estimator.cpp)

  ament_add_gtest(test_chord_localisation_occupancy_grid
    test/test_occupancy_grid.cpp)

  ament_add_gtest(test_chord_localisation_odometry
    test/test_odometry.cpp)

  ament_add_gtest(test_chord_localisation_reference_agreement
    test/test_reference_agreement.cpp)
  target_compile_definitions(test_chord_localisation_reference_agreement PRIVATE
    CHORD_LOCALISATION_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")

  ament_add_gtest(test_chord_localisation_scan_layout
    test/test_scan_layout.cpp)

  ament_add_gtest(test_chord_localisation_node_params
    test/test_node_params.cpp
    ENV ROS_DOMAIN_ID=81)
  target_link_libraries(test_chord_localisation_node_params
    chord_localisation_interface)

  find_package(launch_testing_ament_cmake REQUIRED)

  # CTest runs the tests one after the other, so two of them may share a
  # domain.
  add_launch_test(test/test_node_startup.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=82
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_node_behaviour.py TIMEOUT 400
    ENV ROS_DOMAIN_ID=83
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_initial_pose.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=84
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_amelioration_behaviour.py TIMEOUT 600
    ENV ROS_DOMAIN_ID=85
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_amelioration_startup.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=86
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_mode_switch.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=87
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_refuses_to_start.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=88
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_upside_down_sensor.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=89
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_wheel_start_without_route.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=81
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_odometry_drive.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=82
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_covariance.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=83
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_range_noise.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=84
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_robot_tree.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=85
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  add_launch_test(test/test_moving_sensor.py TIMEOUT 300
    ENV ROS_DOMAIN_ID=86
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/test)

  foreach(test_target test_chord_localisation_geometry
                      test_chord_localisation_harmonics
                      test_chord_localisation_joint_estimator
                      test_chord_localisation_occupancy_grid
                      test_chord_localisation_odometry
                      test_chord_localisation_reference_agreement
                      test_chord_localisation_scan_layout)
    if(TARGET ${test_target})
      target_link_libraries(${test_target} chord_localisation_core)
    endif()
  endforeach()
endif()

install(TARGETS
  chord_localisation_core
  chord_localisation_interface
  EXPORT export_chord_localisation
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include)

install(TARGETS
  chord_localisation_interface_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_chord_localisation HAS_LIBRARY_TARGET)

ament_export_dependencies(
  rclcpp
  rcl_interfaces
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  Eigen3)

ament_package()

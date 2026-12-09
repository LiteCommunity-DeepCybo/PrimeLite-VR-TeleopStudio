cmake_minimum_required(VERSION 3.16)
project(bar_msgs)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

set(msg_files
  msg/MITCommand.msg
  msg/ControlMode.msg
  msg/StandbyState.msg
  msg/SafetyStatus.msg
  msg/VRState.msg
)
# PianoKeyCommand and any other piano-task-specific message live in
# the pianist_ros2 repo (sibling colcon package). See README.md
# "Layout" — bar_msgs only carries interfaces shared across every
# task package.

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  # Relax copyright lint: BAR uses a per-package LICENSE rather than per-file headers.
  set(ament_cmake_copyright_FOUND TRUE)
  # Point ament_flake8 at the repo-root ament_flake8.ini (drops Q-code
  # enforcement so single/double quotes are equivalent; see the file
  # for the full rationale).
  find_file(BAR_AMENT_FLAKE8_CONFIG ament_flake8.ini
            PATHS ${CMAKE_CURRENT_SOURCE_DIR}/..
                  ${CMAKE_CURRENT_SOURCE_DIR}/../..
            NO_DEFAULT_PATH)
  if(BAR_AMENT_FLAKE8_CONFIG)
    set(ament_cmake_flake8_CONFIG_FILE "${BAR_AMENT_FLAKE8_CONFIG}")
  endif()
  ament_lint_auto_find_test_dependencies()

  # Pins SafetyStatus.flags bit values so a stray renumber fails CI rather
  # than silently breaking wire compatibility for /safety_status consumers.
  ament_add_gtest(test_safety_status_flags test/test_safety_status_flags.cpp)
  rosidl_get_typesupport_target(cpp_typesupport_target
    ${PROJECT_NAME} rosidl_typesupport_cpp)
  target_link_libraries(test_safety_status_flags ${cpp_typesupport_target})
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()

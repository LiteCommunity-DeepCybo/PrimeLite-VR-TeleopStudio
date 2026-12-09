cmake_minimum_required(VERSION 3.16)
project(bar_teleop_ik)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_kinematics REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_library(MOVEIT_KDL_PLUGIN_LIBRARY NAMES moveit_kdl_kinematics_plugin
  HINTS "${moveit_kinematics_DIR}/../../../lib" REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(srdfdom REQUIRED)
find_package(urdf REQUIRED)

ament_python_install_package(${PROJECT_NAME})
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
pybind11_add_module(_moveit_backend src/moveit_backend.cpp)
target_include_directories(_moveit_backend PRIVATE vendor/lite_ik_node/include)
target_link_libraries(_moveit_backend PRIVATE Eigen3::Eigen ${MOVEIT_KDL_PLUGIN_LIBRARY})
ament_target_dependencies(_moveit_backend PUBLIC
  moveit_core moveit_kinematics kdl_parser orocos_kdl_vendor
  moveit_msgs pluginlib rclcpp srdfdom urdf)
install(TARGETS _moveit_backend
  LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")
pybind11_add_module(_collision_backend src/collision_backend.cpp)
ament_target_dependencies(_collision_backend PUBLIC moveit_core srdfdom urdf)
install(TARGETS _collision_backend
  LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")
install(PROGRAMS scripts/ik_solver DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ik_tests test TIMEOUT 120)
endif()

ament_package()

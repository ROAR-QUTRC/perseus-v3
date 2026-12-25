# PROJECT SETUP
cmake_minimum_required(VERSION 3.23)

project(
  teleop
  VERSION 3.0.0
  LANGUAGES CXX)

# credit https://www.kitware.com/cmake-and-the-default-build-type/
set(default_build_type "Debug")
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  message(
    STATUS
      "Setting build type to '${default_build_type}' as none was specified.")
  set(CMAKE_BUILD_TYPE
      "${default_build_type}"
      CACHE STRING "Choose the type of build." FORCE)
  # Set the possible values of build type for cmake-gui
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS "Debug" "Release"
                                               "MinSizeRel" "RelWithDebInfo")
endif()
# we always want debug info for stack tracing, so switch to RelWithDebInfo from
# Release
if(CMAKE_BUILD_TYPE STREQUAL "Release")
  set(CMAKE_BUILD_TYPE "RelWithDebInfo")
endif()
message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow)
endif()
# Add -Werror flag for release builds
if(CMAKE_BUILD_TYPE MATCHES "Rel.*")
  add_compile_options(-Werror)
endif()

# Set the C++ standard
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# INCLUDE DEPENDENCIES

# public dependencies (which should propagate)
set(THIS_PACKAGE_INCLUDE_DEPENDS
    rclcpp
    rcpputils
    rosidl_runtime_cpp
    rosidl_typesupport_introspection_cpp
    builtin_interfaces
    sensor_msgs
    geometry_msgs
    actuator_msgs)

# packages which must be present but aren't linked against
set(THIS_PACKAGE_BUILD_DEPENDS backward_ros ament_cmake ament_cmake_python)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_BUILD_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# COMPILE (Executables)

# Find all source files for the executables
file(GLOB_RECURSE GENERIC_CONTROLLER_CODE_SOURCES CONFIGURE_DEPENDS
     src/generic_controller/*.cpp)

# Add exec targets
add_executable(generic_controller ${GENERIC_CONTROLLER_CODE_SOURCES})

# Add include dirs
target_include_directories(generic_controller
                           PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Add dependencies for the executables
ament_target_dependencies(generic_controller PUBLIC
                          ${THIS_PACKAGE_INCLUDE_DEPENDS})

# Install ROS Executable
install(TARGETS generic_controller DESTINATION lib/${PROJECT_NAME})

# INSTALL (Python)

# Installs the teleop python package (and its teleop_keyboard script submodule)
# into site-packages_publish_task
ament_python_install_package(${PROJECT_NAME})

# Install the python nodes as `ros2 run`-able executables
install(
  PROGRAMS ${PROJECT_NAME}/script/teleop_keyboard.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME teleop_keyboard)
install(
  PROGRAMS ${PROJECT_NAME}/script/teleop_console.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME teleop_console)

# INSTALL (ROS)
install(
  DIRECTORY config launch maps rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(std_srvs REQUIRED)

  # Each part of the controller gets its own test program
  foreach(Part IN ITEMS controller_config runtime_message)
    ament_add_gtest(test_${Part} test/test_${Part}.cpp
                    src/generic_controller/${Part}.cpp)
    target_include_directories(test_${Part}
                               PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    ament_target_dependencies(test_${Part} ${THIS_PACKAGE_INCLUDE_DEPENDS}
                              std_srvs)
  endforeach()

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_generic_controller.launch.py TIMEOUT 180 ENV
                  ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
endif()

ament_package()

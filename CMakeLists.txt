cmake_minimum_required(VERSION 3.16)
project(pico_lsm6ds3_ros2 LANGUAGES CXX)

# The driver runs for every report; an unoptimised build would waste what C++ is here to save.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

# The logic, without ROS, so the tests can feed it synthetic reports.
add_library(imu_core STATIC
  src/evdev_device.cpp
  src/imu_pipeline.cpp
  src/report.cpp
  src/stationary.cpp
  src/timesync.cpp
)
set_target_properties(imu_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(imu_core PUBLIC cxx_std_17)
target_include_directories(imu_core PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)

# The component, and driver_node, the executable that runs it alone
add_library(pico_lsm6ds3_driver SHARED src/imu_driver.cpp)
target_link_libraries(pico_lsm6ds3_driver
  PUBLIC
    imu_core
    rclcpp::rclcpp
    Threads::Threads
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
  PRIVATE
    diagnostic_updater::diagnostic_updater
    rclcpp_components::component
    ${builtin_interfaces_TARGETS}
    ${diagnostic_msgs_TARGETS}
    ${rcl_interfaces_TARGETS}
)
rclcpp_components_register_node(pico_lsm6ds3_driver
  PLUGIN "pico_lsm6ds3_ros2::ImuDriver"
  EXECUTABLE driver_node
)
install(TARGETS pico_lsm6ds3_driver LIBRARY DESTINATION lib)

# The Python driver and tools: the module, and the executables listed in setup.cfg
ament_python_install_package(${PROJECT_NAME} SCRIPTS_DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The style in .clang-format
  find_program(CLANG_FORMAT clang-format)
  if(CLANG_FORMAT)
    file(GLOB cpp_files CONFIGURE_DEPENDS src/*.?pp test/*.?pp)
    add_test(NAME clang_format COMMAND ${CLANG_FORMAT} --dry-run --Werror ${cpp_files}
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  else()
    message(STATUS "clang-format was not found: the code style is not tested")
  endif()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  foreach(test IN ITEMS report timesync stationary)
    ament_add_gtest(test_${test}_cpp test/test_${test}.cpp)
    target_link_libraries(test_${test}_cpp imu_core)
  endforeach()

  # The component without a device, on a private ROS graph
  ament_add_gtest(test_imu_driver test/test_imu_driver.cpp
    ENV ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  target_link_libraries(test_imu_driver pico_lsm6ds3_driver)

  # python -m pytest puts its working directory first on the path: this way the tests get the
  # sources here, not an older install of the package.
  foreach(test IN ITEMS report timesync stationary)
    ament_add_pytest_test(test_${test} test/test_${test}.py
      WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
  endforeach()

  # The Python and the C++ logic on the same event stream
  add_executable(replay test/replay.cpp)
  target_link_libraries(replay imu_core)
  ament_add_pytest_test(test_cpp_matches_python test/test_cpp_matches_python.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV "REPLAY=$<TARGET_FILE:replay>" TIMEOUT 240)

  # Both drivers on a virtual device; skipped unless PICO_LSM6DS3_UINPUT=1 (README, Tests)
  ament_add_pytest_test(test_virtual_device test/test_virtual_device.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV ROS_DOMAIN_ID=84 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST TIMEOUT 240)
endif()

ament_package()

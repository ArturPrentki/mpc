cmake_minimum_required(VERSION 3.8)
project(whole_body_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include(FetchContent)
FetchContent_Declare(
  osqp_eigen
  GIT_REPOSITORY https://github.com/robotology/osqp-eigen.git
  GIT_TAG        v0.11.0
  SYSTEM
)
set(BUILD_TESTING_SAVED ${BUILD_TESTING})
set(BUILD_TESTING OFF)
FetchContent_MakeAvailable(osqp_eigen)
set(BUILD_TESTING ${BUILD_TESTING_SAVED})

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(osqp_vendor REQUIRED)
find_package(wbc_control_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)

# ---------------------------------------------------------------------------
# wbc_core: ROS-independent WBC + locomotion planner (unit tested, any robot)
# ---------------------------------------------------------------------------
add_library(wbc_core STATIC
  src/robot_model.cpp
  src/dynamic_system.cpp
  src/wbic.cpp
  src/trajectory_interpolator.cpp
  src/safety_supervisor.cpp
  src/wbc_core.cpp
  src/mpc/gait_scheduler.cpp
  src/mpc/srbd_mpc.cpp
  src/mpc/locomotion_planner.cpp
  src/rl/residual_policy.cpp
)
set_target_properties(wbc_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(wbc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_features(wbc_core PUBLIC cxx_std_17)
target_link_libraries(wbc_core PUBLIC
  Eigen3::Eigen
  pinocchio::pinocchio
  OsqpEigen::OsqpEigen
)

# ---------------------------------------------------------------------------
# ros2_control plugin
# ---------------------------------------------------------------------------
generate_parameter_library(wbc_parameters config/whole_body_params.yaml)

# Optional: ONNX Runtime for the residual RL policy (rl.enabled).
# Found as a CMake package, or under ONNXRUNTIME_ROOT / the usual prefixes.
set(ONNXRUNTIME_ROOT "$ENV{ONNXRUNTIME_ROOT}" CACHE PATH "ONNX Runtime install prefix")
find_package(onnxruntime QUIET)
if(TARGET onnxruntime::onnxruntime)
  set(WBC_ONNX_TARGET onnxruntime::onnxruntime)
else()
  find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
    HINTS ${ONNXRUNTIME_ROOT}/include /usr/local/include /opt/onnxruntime/include
    PATH_SUFFIXES onnxruntime onnxruntime/core/session)
  find_library(ONNXRUNTIME_LIBRARY onnxruntime
    HINTS ${ONNXRUNTIME_ROOT}/lib /usr/local/lib /opt/onnxruntime/lib)
  if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    add_library(wbc_onnxruntime INTERFACE)
    target_include_directories(wbc_onnxruntime SYSTEM INTERFACE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(wbc_onnxruntime INTERFACE ${ONNXRUNTIME_LIBRARY})
    set(WBC_ONNX_TARGET wbc_onnxruntime)
  endif()
endif()

add_library(whole_body_controller SHARED
  src/whole_body_controller.cpp
  src/rl/onnx_policy.cpp)
target_link_libraries(whole_body_controller
  wbc_core
  wbc_parameters
)
if(WBC_ONNX_TARGET)
  message(STATUS "whole_body_controller: residual RL policy enabled (ONNX Runtime found)")
  target_compile_definitions(whole_body_controller PRIVATE WBC_HAVE_ONNXRUNTIME)
  target_link_libraries(whole_body_controller ${WBC_ONNX_TARGET})
else()
  message(WARNING "whole_body_controller: ONNX Runtime not found, rl.enabled will "
    "be refused. Set ONNXRUNTIME_ROOT to enable the residual RL policy.")
endif()
ament_target_dependencies(whole_body_controller
  rclcpp
  rclcpp_lifecycle
  controller_interface
  hardware_interface
  pluginlib
  std_msgs
  geometry_msgs
  wbc_control_msgs
)
pluginlib_export_plugin_description_file(controller_interface plugin.xml)

install(TARGETS whole_body_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_wbc_core test/test_wbc_core.cpp TIMEOUT 300)
  target_compile_definitions(test_wbc_core PRIVATE
    WBC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  target_link_libraries(test_wbc_core wbc_core)

  ament_add_gtest(test_locomotion test/test_locomotion.cpp TIMEOUT 600)
  target_compile_definitions(test_locomotion PRIVATE
    WBC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  target_link_libraries(test_locomotion wbc_core)

  ament_add_gtest(test_residual_policy test/test_residual_policy.cpp TIMEOUT 300)
  target_compile_definitions(test_residual_policy PRIVATE
    WBC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  target_link_libraries(test_residual_policy wbc_core)

  if(WBC_ONNX_TARGET)
    ament_add_gtest(test_onnx_policy test/test_onnx_policy.cpp src/rl/onnx_policy.cpp)
    target_compile_definitions(test_onnx_policy PRIVATE WBC_HAVE_ONNXRUNTIME
      WBC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
    target_link_libraries(test_onnx_policy wbc_core ${WBC_ONNX_TARGET})
  endif()
endif()

ament_export_dependencies(rclcpp rclcpp_lifecycle controller_interface
  hardware_interface pluginlib)
ament_package()

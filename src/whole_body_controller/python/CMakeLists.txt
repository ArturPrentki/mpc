# Python bindings of the ROS-free WBC core (wbc_core): the same C++ planner,
# WBC and residual-policy observation code as the robot runs, for training.
#
#   pip install ./src/whole_body_controller/python
#
# Needs Eigen, Pinocchio and pybind11 (pip: cmeel-eigen, pin, pybind11 are
# pulled in by pyproject.toml). OSQP is built from source if not installed.
cmake_minimum_required(VERSION 3.16)
project(wbc_py LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

get_filename_component(WBC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

find_package(Python COMPONENTS Interpreter Development.Module REQUIRED)
# Pinocchio / Eigen from pip (cmeel) live in <prefix>/cmeel.prefix:
#  * WBC_DEPS_PREFIX: a separate `pip install --target <dir> libpinocchio ...`
#    folder, kept out of the interpreter's site-packages (Isaac Sim: its numpy
#    1.x would be upgraded by the cmeel packages otherwise);
#  * else the interpreter's own site-packages (`pip install pin`).
set(WBC_DEPS_PREFIX "$ENV{WBC_DEPS_PREFIX}" CACHE PATH
  "pip --target folder holding cmeel.prefix (libpinocchio, cmeel-eigen, ...)")
if(WBC_DEPS_PREFIX)
  set(CMEEL_PREFIX "${WBC_DEPS_PREFIX}/cmeel.prefix")
  if(NOT EXISTS "${CMEEL_PREFIX}")
    message(FATAL_ERROR "WBC_DEPS_PREFIX: ${CMEEL_PREFIX} does not exist")
  endif()
  set(WBC_RPATH "${CMEEL_PREFIX}/lib")
else()
  execute_process(
    COMMAND "${Python_EXECUTABLE}" -c "import cmeel; print(cmeel.__path__[0] + '/../cmeel.prefix')"
    OUTPUT_VARIABLE CMEEL_PREFIX OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  set(WBC_RPATH "$ORIGIN/../cmeel.prefix/lib")
endif()
if(CMEEL_PREFIX AND EXISTS "${CMEEL_PREFIX}")
  get_filename_component(CMEEL_PREFIX "${CMEEL_PREFIX}" ABSOLUTE)
  list(APPEND CMAKE_PREFIX_PATH "${CMEEL_PREFIX}")
endif()
execute_process(
  COMMAND "${Python_EXECUTABLE}" -m pybind11 --cmakedir
  OUTPUT_VARIABLE pybind11_DIR OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)

find_package(pybind11 CONFIG REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(OpenMP)

# --- OSQP (same version as ROS' osqp_vendor) and osqp-eigen ----------------
include(FetchContent)
find_package(osqp QUIET)
if(NOT osqp_FOUND)
  set(OSQP_SRC "${CMAKE_BINARY_DIR}/osqp-src")
  set(OSQP_INSTALL "${CMAKE_BINARY_DIR}/osqp-install")
  if(NOT EXISTS "${OSQP_INSTALL}/lib/cmake/osqp/osqp-config.cmake")
    FetchContent_Populate(osqp_src
      GIT_REPOSITORY https://github.com/osqp/osqp.git
      GIT_TAG v0.6.3
      GIT_SHALLOW TRUE
      GIT_SUBMODULES_RECURSE TRUE
      SOURCE_DIR "${OSQP_SRC}")
    # Same generator, build tool and compilers as this build: scikit-build-core
    # may use a ninja that is not on PATH (pip's, inside Isaac Sim's Python)
    execute_process(COMMAND ${CMAKE_COMMAND} -S "${OSQP_SRC}" -B "${OSQP_SRC}/build"
      -G "${CMAKE_GENERATOR}" -DCMAKE_MAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}
      -DCMAKE_C_COMPILER=${CMAKE_C_COMPILER} -DCMAKE_CXX_COMPILER=${CMAKE_CXX_COMPILER}
      -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON
      -DCMAKE_INSTALL_PREFIX=${OSQP_INSTALL} -DCMAKE_POLICY_VERSION_MINIMUM=3.5
      RESULT_VARIABLE r1)
    execute_process(COMMAND ${CMAKE_COMMAND} --build "${OSQP_SRC}/build"
      --target install --parallel RESULT_VARIABLE r2)
    if(r1 OR r2)
      message(FATAL_ERROR "Building OSQP failed")
    endif()
  endif()
  list(APPEND CMAKE_PREFIX_PATH "${OSQP_INSTALL}")
  find_package(osqp REQUIRED)
endif()
FetchContent_Declare(osqp_eigen
  GIT_REPOSITORY https://github.com/robotology/osqp-eigen.git
  GIT_TAG v0.11.0)  # no SYSTEM: needs CMake >= 3.25 (Ubuntu 22.04 has 3.22)
set(BUILD_TESTING OFF CACHE BOOL "" FORCE)
set(OSQPEIGEN_RUN_Valgrind_tests OFF CACHE BOOL "" FORCE)
set(BUILD_SHARED_LIBS OFF)
FetchContent_MakeAvailable(osqp_eigen)

# --- wbc_core (same sources as the ROS package) -----------------------------
add_library(wbc_core_py STATIC
  ${WBC_DIR}/src/robot_model.cpp
  ${WBC_DIR}/src/dynamic_system.cpp
  ${WBC_DIR}/src/wbic.cpp
  ${WBC_DIR}/src/trajectory_interpolator.cpp
  ${WBC_DIR}/src/safety_supervisor.cpp
  ${WBC_DIR}/src/wbc_core.cpp
  ${WBC_DIR}/src/mpc/gait_scheduler.cpp
  ${WBC_DIR}/src/mpc/srbd_mpc.cpp
  ${WBC_DIR}/src/mpc/locomotion_planner.cpp
  ${WBC_DIR}/src/rl/residual_policy.cpp
)
target_include_directories(wbc_core_py PUBLIC ${WBC_DIR}/include)
target_link_libraries(wbc_core_py PUBLIC Eigen3::Eigen pinocchio::pinocchio
  OsqpEigen::OsqpEigen)

pybind11_add_module(_wbc bindings.cpp)
target_include_directories(_wbc PRIVATE ${WBC_DIR}/test)
target_compile_definitions(_wbc PRIVATE WBC_TEST_DATA_DIR="${WBC_DIR}/test/data")
target_link_libraries(_wbc PRIVATE wbc_core_py)
if(OpenMP_CXX_FOUND)
  target_link_libraries(_wbc PRIVATE OpenMP::OpenMP_CXX)
endif()
if(CMEEL_PREFIX)
  # find libpinocchio / libboost from the pip packages at run time
  set_target_properties(_wbc PROPERTIES INSTALL_RPATH "${WBC_RPATH}"
    BUILD_WITH_INSTALL_RPATH OFF)
endif()

install(TARGETS _wbc LIBRARY DESTINATION wbc_py)
install(FILES ${WBC_DIR}/config/whole_body_params.yaml DESTINATION wbc_py)

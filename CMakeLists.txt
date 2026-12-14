cmake_minimum_required(VERSION 3.8)
project(iii_drone_configuration)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The runtime (SIM, HIL and the Pi's cross-build) is a Debug build, and GCC's
# default for it is -O0. Unoptimized, the nodes' own code (the rclcpp, Eigen
# and std templates instantiated here, the executor, the adapters) cost about
# as much CPU as the DDS traffic they handle: on 2026-12-14 the Pi's idle
# started stack took 42 % of its four cores, led by the mission executor and
# the maneuver controller (docs/build-and-environments.md). Debug builds keep
# their debug info and assertions (no NDEBUG) and are optimized: -O2, frame
# pointers kept for profiling (perf), and -ffp-contract=off so floating-point
# results stay those of the unoptimized build (no fused multiply-add on the
# Pi's ARM64).
option(III_DRONE_OPTIMIZE_DEBUG
  "Optimize Debug builds (-O2, debug info and assertions kept)" ON)
if(III_DRONE_OPTIMIZE_DEBUG AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-O2>"
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-fno-omit-frame-pointer>"
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-ffp-contract=off>"
  )
endif()

if(NOT DEFINED CMAKE_SUPPRESS_DEVELOPER_WARNINGS)
     set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "No dev warnings")
endif()

# Includes and link:
set(III_DRONE_CONFIGURATION_INCLUDE_DIRS
  "${PROJECT_SOURCE_DIR}/include/"
)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclpy REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(iii_drone_interfaces REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)

set(PYTHON_INSTALL_DIR "lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages")

find_package(pybind11 QUIET CONFIG)
if(NOT pybind11_FOUND)
  find_package(pybind11_vendor QUIET)
  find_package(pybind11 QUIET CONFIG)
endif()
if(NOT pybind11_FOUND)
  include(FetchContent)
  FetchContent_Declare(
    pybind11
    GIT_REPOSITORY https://github.com/pybind/pybind11.git
    GIT_TAG        v2.13.6
  )
  FetchContent_MakeAvailable(pybind11)
endif()

# Yaml cpp
# Prefer system package to avoid building vendored yaml-cpp and its deprecation warnings.
find_package(yaml-cpp QUIET CONFIG)
if(NOT yaml-cpp_FOUND)
  include(FetchContent)
  FetchContent_Declare(
    yaml_cpp
    GIT_REPOSITORY https://github.com/DIII-SDU-Group/yaml-cpp.git
    GIT_TAG        0.8.0
  )

  FetchContent_GetProperties(yaml_cpp)

  if(NOT yaml_cpp_POPULATED)
    message(STATUS "Fetching yaml-cpp...")
    FetchContent_Populate(yaml_cpp)
    set(YAML_CPP_BUILD_TESTS OFF CACHE BOOL "Disable yaml-cpp tests" FORCE)
    set(YAML_CPP_BUILD_TOOLS OFF CACHE BOOL "Disable yaml-cpp tools" FORCE)
    set(YAML_BUILD_SHARED_LIBS ON CACHE BOOL "Build shared yaml-cpp library" FORCE)
    set(_old_cmake_warn_deprecated ${CMAKE_WARN_DEPRECATED})
    set(CMAKE_WARN_DEPRECATED OFF)
    add_subdirectory(${yaml_cpp_SOURCE_DIR} ${yaml_cpp_BINARY_DIR})
    set(CMAKE_WARN_DEPRECATED ${_old_cmake_warn_deprecated})
  endif()
endif()

if(TARGET yaml-cpp::yaml-cpp)
  set(III_DRONE_CONFIGURATION_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  set(III_DRONE_CONFIGURATION_YAML_CPP_TARGET yaml-cpp)
else()
  message(FATAL_ERROR "yaml-cpp target not found")
endif()

# Library files:
set(III_DRONE_CONFIGURATION_LIBRARY_HEADERS
  "${PROJECT_SOURCE_DIR}/include/iii_drone_configuration/configurator.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_configuration/configuration.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_configuration/python_core.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_configuration/schema_validator.hpp"
)

set(III_DRONE_CONFIGURATION_LIBRARY_SOURCES
  "${PROJECT_SOURCE_DIR}/src/configurator.cpp"
  "${PROJECT_SOURCE_DIR}/src/configuration.cpp"
  "${PROJECT_SOURCE_DIR}/src/python_core.cpp"
  "${PROJECT_SOURCE_DIR}/src/schema_validator.cpp"
)

include_directories(
  ${III_DRONE_CONFIGURATION_INCLUDE_DIRS}
)

# Library:
add_library(iii_drone_configuration_lib 
  SHARED
  ${III_DRONE_CONFIGURATION_LIBRARY_HEADERS}
  ${III_DRONE_CONFIGURATION_LIBRARY_SOURCES}
)

target_sources(iii_drone_configuration_lib
  PUBLIC
  ${III_DRONE_CONFIGURATION_LIBRARY_HEADERS}
  ${III_DRONE_CONFIGURATION_LIBRARY_SOURCES}
)

target_include_directories(iii_drone_configuration_lib
  PUBLIC
  ${III_DRONE_CONFIGURATION_INCLUDE_DIRS}
)

target_link_libraries(iii_drone_configuration_lib
  ${III_DRONE_CONFIGURATION_YAML_CPP_TARGET}
)

ament_target_dependencies(iii_drone_configuration_lib
  ament_index_cpp
  rclcpp
  rclcpp_lifecycle
  rcl_interfaces
  std_msgs
  std_srvs
  iii_drone_interfaces
)

ament_export_libraries(iii_drone_configuration_lib)
ament_export_include_directories(include)

pybind11_add_module(_native MODULE
  "${PROJECT_SOURCE_DIR}/src/python_bindings.cpp"
)
set_target_properties(_native PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}"
)
if(CMAKE_CROSSCOMPILING)
  # FindPython runs the build-host interpreter, whose EXT_SUFFIX names x86_64.
  # The module itself is linked for the aircraft, so give it the target CPython
  # ABI suffix explicitly or Python on ARM64 will silently ignore it.
  set_target_properties(_native PROPERTIES
    SUFFIX ".cpython-312-aarch64-linux-gnu.so"
  )
endif()
target_link_libraries(_native
  PRIVATE
  iii_drone_configuration_lib
)
target_include_directories(_native
  PRIVATE
  ${III_DRONE_CONFIGURATION_INCLUDE_DIRS}
)

install(TARGETS iii_drone_configuration_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(TARGETS _native
  LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}"
)

############
# Install ##
############
# Install Python modules
ament_python_install_package(${PROJECT_NAME})
# Install Python executables
# install(PROGRAMS
#   "${PROJECT_SOURCE_DIR}/scripts/configuration_server_node/configuration_server_node.py"
#   "${PROJECT_SOURCE_DIR}/scripts/configuration_client_node/configuration_client_node.py"
#   DESTINATION lib/${PROJECT_NAME}
# )

# Export information to downstream packages
if(ROS_DISTRO IN_LIST ROS_DISTROS)
  ament_export_dependencies(ament_cmake rclcpp rosidl_default_runtime)
else()
  ament_export_dependencies(ament_cmake rclcpp rosidl_default_runtime)
endif()

# Install header files
install(DIRECTORY 
  "${PROJECT_SOURCE_DIR}/include/"
  DESTINATION include
)

ament_package()

set(python_programs
  "${PROJECT_NAME}/configuration_server_node.py"
  "${PROJECT_NAME}/configuration_client_node.py"
)

set(python_entrypoint_wrappers
  "${PROJECT_SOURCE_DIR}/scripts/configuration_server"
  "${PROJECT_SOURCE_DIR}/scripts/configuration_client"
  "${PROJECT_SOURCE_DIR}/scripts/parameter_read_report"
)

install(
  PROGRAMS ${python_programs}
           ${python_entrypoint_wrappers}
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
  PATTERN "configuration_contract" EXCLUDE
)

# Capture the immutable configuration contract at CMake configure time.  This is
# intentionally staged through the build tree so --symlink-install points at a
# built artifact rather than directly at editable workspace source files.
set(III_CONFIGURATION_CONTRACT_BUILD_DIR
  "${CMAKE_CURRENT_BINARY_DIR}/configuration_contract"
)
file(MAKE_DIRECTORY
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/schema"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/tracked_defaults/real"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/tracked_defaults/sim"
)
configure_file(
  "${PROJECT_SOURCE_DIR}/config/configuration_contract/package-manifest.json"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/package-manifest.json"
  COPYONLY
)
configure_file(
  "${PROJECT_SOURCE_DIR}/config/configuration_contract/configuration-package.schema.json"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/configuration-package.schema.json"
  COPYONLY
)
configure_file(
  "${PROJECT_SOURCE_DIR}/config/configuration_contract/profiles.json"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/profiles.json"
  COPYONLY
)
configure_file(
  "${PROJECT_SOURCE_DIR}/config/configuration_contract/migrations.json"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/migrations.json"
  COPYONLY
)
configure_file(
  "${PROJECT_SOURCE_DIR}/config/parameters/parameter_manifest.yaml"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/schema/parameter_manifest.yaml"
  COPYONLY
)
configure_file(
  "${PROJECT_SOURCE_DIR}/config/parameter_sets/real/tracked/default.yaml"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/tracked_defaults/real/default.yaml"
  COPYONLY
)
configure_file(
  "${PROJECT_SOURCE_DIR}/config/parameter_sets/sim/tracked/default.yaml"
  "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/tracked_defaults/sim/default.yaml"
  COPYONLY
)
install(
  DIRECTORY "${III_CONFIGURATION_CONTRACT_BUILD_DIR}/"
  DESTINATION share/${PROJECT_NAME}/configuration_contract
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  set(III_DRONE_CONFIGURATION_TEST_SCHEMA_FILE
    "${PROJECT_SOURCE_DIR}/test/resources/test_parameter_manifest.yaml"
  )
  set(III_DRONE_CONFIGURATION_PRODUCTION_SCHEMA_FILE
    "${PROJECT_SOURCE_DIR}/config/parameters/parameter_manifest.yaml"
  )
  set(III_DRONE_CONFIGURATION_PRODUCTION_ROS_PARAMS_REAL_FILE
    "${PROJECT_SOURCE_DIR}/config/parameter_sets/real/tracked/default.yaml"
  )
  set(III_DRONE_CONFIGURATION_PRODUCTION_ROS_PARAMS_SIM_FILE
    "${PROJECT_SOURCE_DIR}/config/parameter_sets/sim/tracked/default.yaml"
  )

  ament_add_gtest(test_schema_validator
    "${PROJECT_SOURCE_DIR}/test/test_schema_validator.cpp"
  )
  target_link_libraries(test_schema_validator iii_drone_configuration_lib)
  target_compile_definitions(test_schema_validator PRIVATE
    TEST_SCHEMA_FILE="${III_DRONE_CONFIGURATION_TEST_SCHEMA_FILE}"
    PRODUCTION_SCHEMA_FILE="${III_DRONE_CONFIGURATION_PRODUCTION_SCHEMA_FILE}"
    PRODUCTION_ROS_PARAMS_REAL_FILE="${III_DRONE_CONFIGURATION_PRODUCTION_ROS_PARAMS_REAL_FILE}"
    PRODUCTION_ROS_PARAMS_SIM_FILE="${III_DRONE_CONFIGURATION_PRODUCTION_ROS_PARAMS_SIM_FILE}"
  )
  ament_target_dependencies(test_schema_validator rclcpp)

  ament_add_gtest(test_configuration
    "${PROJECT_SOURCE_DIR}/test/test_configuration.cpp"
  )
  target_link_libraries(test_configuration iii_drone_configuration_lib)
  ament_target_dependencies(test_configuration rclcpp)

  # Run in a coordinated ROS domain instead of the inherited one (the
  # devcontainer exports ROS_DOMAIN_ID=0), never a live SIM/HIL domain.
  ament_add_gtest(test_configurator
    "${PROJECT_SOURCE_DIR}/test/test_configurator.cpp"
    RUNNER "${PROJECT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
  )
  target_link_libraries(test_configurator iii_drone_configuration_lib)
  target_compile_definitions(test_configurator PRIVATE
    TEST_SCHEMA_FILE="${III_DRONE_CONFIGURATION_TEST_SCHEMA_FILE}"
  )
  ament_target_dependencies(test_configurator rclcpp rclcpp_lifecycle)

  ament_add_gtest(test_python_core
    "${PROJECT_SOURCE_DIR}/test/test_python_core.cpp"
  )
  target_link_libraries(test_python_core iii_drone_configuration_lib)
  target_compile_definitions(test_python_core PRIVATE
    TEST_SCHEMA_FILE="${III_DRONE_CONFIGURATION_TEST_SCHEMA_FILE}"
  )
  ament_target_dependencies(test_python_core rclcpp)

  add_executable(configurator_managed_test_node
    "${PROJECT_SOURCE_DIR}/test/configurator_managed_test_node.cpp"
  )
  target_link_libraries(configurator_managed_test_node iii_drone_configuration_lib)
  target_compile_definitions(configurator_managed_test_node PRIVATE
    TEST_SCHEMA_FILE="${III_DRONE_CONFIGURATION_TEST_SCHEMA_FILE}"
  )
  ament_target_dependencies(configurator_managed_test_node rclcpp rclcpp_lifecycle)

  ament_add_pytest_test(
    test_python_schema_utils
    "${PROJECT_SOURCE_DIR}/test/test_schema_utils.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  # The workspace logging lint (docs/logging-conventions.md).
  ament_add_pytest_test(
    test_python_logging_lint
    "${PROJECT_SOURCE_DIR}/test/test_logging_lint.py"
  )

  ament_add_pytest_test(
    test_python_installed_contracts
    "${PROJECT_SOURCE_DIR}/test/test_installed_contracts.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_opti_track_pose_relay_parameters
    "${PROJECT_SOURCE_DIR}/test/test_opti_track_pose_relay_parameters.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_object_min_standoff
    "${PROJECT_SOURCE_DIR}/test/test_object_min_standoff.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_retired_yaw_runaway_parameters
    "${PROJECT_SOURCE_DIR}/test/test_retired_yaw_runaway_parameters.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_configuration
    "${PROJECT_SOURCE_DIR}/test/test_python_configuration.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_parameter_handler
    "${PROJECT_SOURCE_DIR}/test/test_parameter_handler.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
    ENV
      III_DRONE_PRODUCTION_SCHEMA_FILE=${III_DRONE_CONFIGURATION_PRODUCTION_SCHEMA_FILE}
      III_DRONE_PRODUCTION_ROS_PARAMS_REAL_FILE=${III_DRONE_CONFIGURATION_PRODUCTION_ROS_PARAMS_REAL_FILE}
      III_DRONE_PRODUCTION_ROS_PARAMS_SIM_FILE=${III_DRONE_CONFIGURATION_PRODUCTION_ROS_PARAMS_SIM_FILE}
  )

  ament_add_pytest_test(
    test_python_configuration_server
    "${PROJECT_SOURCE_DIR}/test/test_configuration_server.py"
    # The server is a live node from its construction: a coordinated domain
    # keeps it off the graph of a stack (and of a concurrent test run) on the
    # same host. A fixed domain was shared by every worktree's run.
    RUNNER "${PROJECT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
    TIMEOUT 120
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_configuration_e2e
    "${PROJECT_SOURCE_DIR}/test/test_configuration_e2e.py"
    RUNNER "${PROJECT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
    ENV
      III_CONFIGURATOR_MANAGED_TEST_NODE=${CMAKE_CURRENT_BINARY_DIR}/configurator_managed_test_node
  )

  ament_add_pytest_test(
    test_python_install_layout
    "${PROJECT_SOURCE_DIR}/test/test_install_layout.py"
  )

  ament_add_pytest_test(
    test_python_reconciliation
    "${PROJECT_SOURCE_DIR}/test/test_reconciliation.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_tuning
    "${PROJECT_SOURCE_DIR}/test/test_tuning.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  # Runtime parameter-freshness probe (real ROS) in a coordinated domain.
  ament_add_pytest_test(
    test_python_parameter_read_tracking
    "${PROJECT_SOURCE_DIR}/test/test_parameter_read_tracking.py"
    RUNNER "${PROJECT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
    TIMEOUT 120
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
    ENV
      III_CONFIGURATOR_MANAGED_TEST_NODE=${CMAKE_CURRENT_BINARY_DIR}/configurator_managed_test_node
  )

  # Static parameter-freshness scan of every III package's managed nodes.
  ament_add_pytest_test(
    test_python_parameter_freshness_static
    "${PROJECT_SOURCE_DIR}/test/test_parameter_freshness_static.py"
    TIMEOUT 180
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  # Managed-parameter use in code against the schema, the tracked defaults and
  # the system specification's managed nodes (same workspace scan).
  ament_add_pytest_test(
    test_python_parameter_schema_consistency
    "${PROJECT_SOURCE_DIR}/test/test_parameter_schema_consistency.py"
    TIMEOUT 180
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_cable_takeoff_pose_contract
    "${PROJECT_SOURCE_DIR}/test/test_cable_takeoff_pose_contract.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  # The server holds arming around every write. It builds live configuration
  # servers, so it runs in a coordinated domain of its own.
  ament_add_pytest_test(
    test_python_configuration_arming_holds
    "${PROJECT_SOURCE_DIR}/test/test_configuration_arming_holds.py"
    RUNNER "${PROJECT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
    TIMEOUT 180
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_flight_record_feed
    "${PROJECT_SOURCE_DIR}/test/test_flight_record_feed.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  # The conftest's guard against writes into the live configuration roots.
  ament_add_pytest_test(
    test_python_live_root_guard
    "${PROJECT_SOURCE_DIR}/test/test_live_root_guard.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )

  ament_add_pytest_test(
    test_python_worktree_roots
    "${PROJECT_SOURCE_DIR}/test/test_worktree_roots.py"
    APPEND_ENV
      PYTHONPATH=${PROJECT_SOURCE_DIR}:${CMAKE_CURRENT_BINARY_DIR}:$ENV{PYTHONPATH}
  )
endif()

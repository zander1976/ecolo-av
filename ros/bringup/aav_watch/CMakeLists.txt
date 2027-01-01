cmake_minimum_required(VERSION 3.10)
# A Rust package, built the same way as aav_run_info: CMake only runs cargo and installs
# the result. The crates watch-core and watch-rclrs are libraries other Rust nodes use by
# path; this installs the watch-trace tool (ros2 run aav_watch watch-trace merge <dir>).
project(aav_watch NONE)

find_package(ament_cmake REQUIRED)

find_program(CARGO cargo)
if(NOT CARGO)
  message(FATAL_ERROR "cargo not found: build with `pixi run build`, or install Rust 1.85 "
    "or newer with rustup (Ubuntu's apt cargo is too old for rclrs)")
endif()

set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/target)
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS --unset=CARGO_MAKEFLAGS
    CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
    ${CARGO} build --release --locked --quiet -p watch-trace -p watch-rclrs
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release -p watch-trace -p watch-rclrs"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/watch-trace
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # The numbers, the trace and the merge, without ROS; the cost budget (release).
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(watch_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p watch-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # A setting read once at the start stays in `ros2 param`. It makes a node, so it needs ROS.
  ament_add_test(kept_param
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p kept-param
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

ament_package()

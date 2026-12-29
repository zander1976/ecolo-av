cmake_minimum_required(VERSION 3.10)
# A Rust package. CMake only runs cargo and installs the result, so colcon, `ros2 run`
# and launch files treat Ravensim's nodes like any other.
project(aav_sim_nodes NONE)

find_package(ament_cmake REQUIRED)

find_program(CARGO cargo)
if(NOT CARGO)
  message(FATAL_ERROR "cargo not found: build with `pixi run build`, or install Rust 1.85 "
    "or newer with rustup (Ubuntu's apt cargo is too old for rclrs)")
endif()

# The nodes, one binary each (crates/sim-nodes/src/bin).
set(NODES mock_battery real_camera real_lidar sim_adapter sim_camera_relay sim_gps sim_imu
  sim_lidar_relay sim_radar)
set(BIN_ARGS)
set(BIN_FILES)
foreach(node ${NODES})
  list(APPEND BIN_ARGS --bin ${node})
  list(APPEND BIN_FILES ${CMAKE_CURRENT_BINARY_DIR}/target/release/${node})
endforeach()

# Build in colcon's build folder, not in src/. cargo itself decides what's out of date.
# make's jobserver flags are dropped: cargo can't reach the jobserver from here, and says so.
set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/target)
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS --unset=CARGO_MAKEFLAGS
    CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
    ${CARGO} build --release --locked --quiet ${BIN_ARGS}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release ${BIN_ARGS}"
  VERBATIM)

install(PROGRAMS ${BIN_FILES} DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # The rules without ROS: cargo test -p sim-parts.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(sim_parts
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p sim-parts
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The processes: topics, fields, QoS and /system/source, on a ROS domain of their own.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(sim_nodes test/test_sim_nodes.py TIMEOUT 240)
endif()

ament_package()

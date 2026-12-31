cmake_minimum_required(VERSION 3.10)
# A Rust package, built as aav_stands is: CMake only runs cargo and installs the result, so
# colcon, `ros2 run` and launch files treat the peer nodes like any other node.
project(aav_peer NONE)
find_package(ament_cmake REQUIRED)
find_program(CARGO cargo)
if(NOT CARGO)
  message(FATAL_ERROR "cargo not found: build with `pixi run build`, or install Rust 1.85 "
    "or newer with rustup (Ubuntu's apt cargo is too old for rclrs)")
endif()
# Build in colcon's build folder, not in src/. cargo itself decides what's out of date.
# make's jobserver flags are dropped: cargo can't reach the jobserver from here.
set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/target)
set(PEER_BINS world_link world_hints sim_bodies pad_link sensor_link crowd virtual_things)
set(BIN_ARGS)
set(BIN_FILES)
foreach(bin ${PEER_BINS})
  list(APPEND BIN_ARGS --bin ${bin})
  list(APPEND BIN_FILES ${CARGO_TARGET_DIR}/release/${bin})
endforeach()
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS --unset=CARGO_MAKEFLAGS
    CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
    ${CARGO} build --release --locked --quiet ${BIN_ARGS}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release ${BIN_ARGS}"
  VERBATIM)
install(PROGRAMS ${BIN_FILES} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  # The world's logic, without ROS: cargo test -p peer-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(peer_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p peer-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # Two world links on one computer see each other; a stopped one goes.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(world_link test/test_world_link.py TIMEOUT 120)
  # What one car sees, another is warned of, and a third hears of second-hand.
  ament_add_pytest_test(world_hints test/test_world_hints.py TIMEOUT 120)
  # A controller on another domain drives only the car that picked it.
  ament_add_pytest_test(pad_link test/test_pad_link.py TIMEOUT 120)
  # A camera and a lidar on another domain reach the car that names their computer.
  ament_add_pytest_test(sensor_link test/test_sensor_link.py TIMEOUT 120)
endif()
ament_package()

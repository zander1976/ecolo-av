cmake_minimum_required(VERSION 3.10)
project(aav_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # car.launch.py finds its machine files in this package's own install folder.
  ament_add_pytest_test(test_car_launch test/test_car_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  ament_add_pytest_test(test_sim_launch test/test_sim_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  # target:= and source:=: one launch for every target, and each profile's two muxes.
  ament_add_pytest_test(test_stack_launch test/test_stack_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  # The Lab on a Mac (lab.launch.py): the lidar group, the camera, nothing that drives.
  ament_add_pytest_test(test_lab_launch test/test_lab_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  # The start heading's doubt (start_yaw_sigma:=) and the GPS heading's gate.
  ament_add_pytest_test(test_localization_start test/test_localization_start.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  # Nav2's settings with and without reversing, as navigation.launch.py writes them.
  ament_add_pytest_test(test_navigation_launch test/test_navigation_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 240)
  # The car file (the digital twin, step 2): the default car files start today's nodes.
  ament_add_pytest_test(test_car_file_launch test/test_car_file_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 240)
  # watch:= and trace:= (aav_watch): one switch reaches every node of a run, or none.
  ament_add_pytest_test(test_watch_launch test/test_watch_launch.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX})
  # A launch value reaches the Rust node (namespace '/'): ego's max_speed, the legacy
  # bridge's port and frame, the output mux's target, read back from the running processes.
  ament_add_pytest_test(test_rust_overrides test/test_rust_overrides.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 180)
  # rclrs's two parameter bugs, on our nodes (docs/rclrs-upstream.md): a later wildcard
  # wins, wildcard names match, and a parameter read once stays in `ros2 param`.
  ament_add_pytest_test(test_rclrs_parameters test/test_rclrs_parameters.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 180)
  # The parts keeper in a running virtual car (the digital twin, step 3): a GPS swap
  # pauses the car and lets it go on; a late announcement fails the slot, latching nothing.
  # Here, not in aav_parts: aav_bringup depends on aav_parts, so the reverse would loop.
  ament_add_pytest_test(test_parts_keeper test/test_parts_keeper.py
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}
    TIMEOUT 600)
endif()

ament_package()

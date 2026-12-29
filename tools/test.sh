#!/usr/bin/env bash
# Run every test that doesn't need ROS: our packages' Python unit tests, the Rust spine
# library, the HUD's, the map window's, the debug HUD's and the hardware panel's logic
# (hud-core, map-core, debug-core, panel-core), NDT (ndt-core), AMCL (amcl-core), and the check that docs/interfaces.md matches
# docs/interfaces.yaml. Where the mcp environment is installed, also the MCP server over
# stdio (on a private, local domain).
# Needs Python 3 with pytest and PyYAML; Rust (cargo) for the spine. Works on any OS.
#
# usage: tools/test.sh
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
# The Rust: every workspace below with no cargo settings of its own builds in one folder,
# target/tests, so the libraries they share compile once, not once each (CI caches it:
# rust-tests-* in .github/workflows/test.yml). A CARGO_TARGET_DIR already set wins. The
# board programs keep their own folders (below): they cross-compile, with settings of their
# own, and their programs are read from there.
export CARGO_TARGET_DIR=${CARGO_TARGET_DIR:-$PWD/target/tests}

# Each section's time, in the log, so it shows where the minutes go (bash 3.2's SECONDS).
section_name=''
section_start=0
section_time() {
  if [[ -n $section_name ]]; then
    echo "   ($section_name: $((SECONDS - section_start)) s)"
  fi
}
section() {
  section_time
  section_name=${1%%:*}
  section_start=$SECONDS
  echo "== $1"
}
# Tests never reach the network: no car on the same WiFi hears them, and on GitHub's Macs
# a test's ROS program that used multicast never ended (Cyclone DDS, TODO 42).
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

# Each package's tests import the package, so pytest runs from inside it.
# (aav_sim_models's adapter test imports ROS messages, so only `colcon test` runs that one.)
# Inside `pixi run test` (AAV_COLCON_TEST_FOLLOWS=1), colcon test runs these same tests
# right after, so they run once, there; AAV_PYTEST_LOOP=1 runs them here too (the nightly
# Mac, so the tests still pass from the source folder). tools/tests/
# test_colcon_runs_the_tests.py checks colcon has every test file of a CMake package.
pytest_loop=1
if [[ ${AAV_COLCON_TEST_FOLLOWS:-0} == 1 && ${AAV_PYTEST_LOOP:-0} != 1 ]]; then
  pytest_loop=0
  section "ros/*: the packages' Python tests (in colcon test, next)"
fi
for pkg in ros/control/aav_ego ros/safety/aav_io_mux ros/spine/aav_spine_py \
           ros/sim/aav_sim_models \
           ros/inputs/aav_scripted ros/inputs/aav_language ros/plan/aav_navigation \
           ros/inputs/aav_actuator_tests ros/inputs/aav_drive_to_point ros/plan/aav_routes \
           ros/bringup/aav_description \
           ros/perception/aav_lane_finder ros/perception/aav_lidar \
           ros/safety/aav_safety \
           ros/sim/aav_bench; do
  [[ $pytest_loop == 1 ]] || break
  section "$pkg"
  (cd "$pkg" && python3 -m pytest -q -p no:cacheprovider)
done
# The Rust packages' Python yardsticks: only the tests with no ROS (the rest: colcon test).
if [[ $pytest_loop == 1 ]]; then
  section "ros/sensors/aav_camera_stream, ros/perception/aav_stop_sign, ros/spine/aav_legacy: the yardsticks"
  (cd ros/sensors/aav_camera_stream && python3 -m pytest -q -p no:cacheprovider \
     test/test_decoders.py test/test_latest.py test/test_lens.py test/test_timecode.py \
     test/test_mediamtx_config.py)
  (cd ros/perception/aav_stop_sign && python3 -m pytest -q -p no:cacheprovider \
     test/test_stop_sign_rules.py test/test_stop_sign_vectors.py)
  (cd ros/spine/aav_legacy && python3 -m pytest -q -p no:cacheprovider \
     test/test_legacy_protocol.py test/test_uart_relay.py test/test_speed_control.py \
     test/test_uplink_reader.py test/test_link_report.py)
fi

section "tools: the MCP server's parts, the Pico 2's UF2 converter, CI's annotations"
python3 -m pytest -q -p no:cacheprovider tools/tests

section "firmware/spine"
if command -v cargo >/dev/null; then
  (cd firmware/spine && cargo test -q)
  section "ros/sensors/aav_imu_yahboom: the IMU's serial frames"
  (cd ros/sensors/aav_imu_yahboom && cargo test -q -p yahboom-protocol)
  section "ros/perception/aav_radar_clusters: DBSCAN, the boxes, the C++ node's answers"
  (cd ros/perception/aav_radar_clusters && cargo test -q --locked -p radar-clustering)
  section "ros/perception/aav_voxels: the cubes in Rust, the Python's answers"
  (cd ros/perception/aav_voxels && cargo test -q --locked -p voxels)
  section "ros/perception/aav_lidar: the flat scan in Rust, the Python's ranges"
  (cd ros/perception/aav_lidar && cargo test -q --locked -p lidar-scan)
  section "ros/perception/aav_things: the things in Rust, the Python modules' answers"
  (cd ros/perception/aav_things && cargo test -q --locked -p things-core -p scene-core)
  section "ros/perception/aav_voxel_map: the one voxel map's sums, levels, rings, rays and band"
  (cd ros/perception/aav_voxel_map && cargo test -q --locked -p voxel-map-core -p voxel-place)
  section "ros/perception/aav_lidar_group: the lidar group's wiring (which nodes, who reads the cloud, the newest-only slot)"
  (cd ros/perception/aav_lidar_group && cargo test -q --locked -p lidar-group-core)
  section "ros/perception/aav_lane_finder: the lane finder in Rust, the Python's lanes on the same pictures"
  (cd ros/perception/aav_lane_finder && cargo test -q --locked -p lane-core)
  section "ros/perception/aav_lane_finder_learned: the learned lane finder's maths (crop as Pillow, decode, ground, lane)"
  (cd ros/perception/aav_lane_finder_learned && cargo test -q --locked -p ufld-core)
  section "ros/sensors/aav_camera_stream: the camera stream in Rust, the Python modules' answers"
  (cd ros/sensors/aav_camera_stream && cargo test -q --locked -p stream-core)
  section "ros/perception/aav_detector: the detector's maths in Rust (resize, decode, labels)"
  (cd ros/perception/aav_detector && cargo test -q --locked -p detector-core)
  section "ros/control/aav_ego: ego and look_ahead in Rust, the Python modules' answers"
  (cd ros/control/aav_ego && cargo test -q --locked -p ego-core)
  section "ros/plan/aav_behaviour: the behaviour planner in Rust, the Python modules' answers"
  (cd ros/plan/aav_behaviour && cargo test -q --locked -p behaviour-core)
  section "ros/safety/aav_watchdog: the sensor watchdog in Rust, the Python node's answers"
  (cd ros/safety/aav_watchdog && cargo test -q --locked -p watchdog-core)
  section "ros/safety/aav_self_test: the boot self-test's checks and verdict (TODO 255)"
  (cd ros/safety/aav_self_test && cargo test -q --locked -p self-test-core)
  section "ros/safety/aav_io_mux: the sensor mux and the output mux in Rust, the Python's answers"
  (cd ros/safety/aav_io_mux && cargo test -q --locked -p io-mux-core)
  section "ros/pose/aav_localization_health: localization_health in Rust, the Python's answers"
  (cd ros/pose/aav_localization_health && cargo test -q --locked -p health-core)
  section "ros/spine/aav_spine: the Rust CAN bridge's logic, the shared CAN vectors"
  (cd ros/spine/aav_spine && cargo test -q --locked -p spine-bridge)
  section "ros/spine/aav_legacy: the Rust UART bridge's logic, the Python modules' answers"
  (cd ros/spine/aav_legacy && cargo test -q --locked -p legacy-bridge)
  section "ros/inputs/aav_rc: rc_driver's rules in Rust, rc_drive.py's answers"
  (cd ros/inputs/aav_rc && cargo test -q --locked -p rc-core)
  section "ros/bringup/aav_run_info: run_info's words in Rust (algorithms.py, ported 15 Dec)"
  (cd ros/bringup/aav_run_info && cargo test -q --locked -p run-info-core)
  section "ros/bringup/aav_watch: a node's own numbers, its trace and the merge (0.9)"
  (cd ros/bringup/aav_watch && cargo test -q --locked -p watch-core)
  section "ros/inputs/aav_joy_teleop: the joystick as an Ackermann driver, its rules"
  (cd ros/inputs/aav_joy_teleop && cargo test -q --locked -p joy-teleop-core)
  section "ros/safety/aav_joy_alive: joy_alive's rules in Rust, joy_alive.py's answers"
  (cd ros/safety/aav_joy_alive && cargo test -q --locked -p joy-alive-core)
  section "ros/safety/aav_safety: the geofence, stop hold and leash in Rust, the Python's answers"
  (cd ros/safety/aav_safety && cargo test -q --locked -p safety-core)
  section "ros/pose/aav_gps_heading: the GPS heading in Rust, course.py's answers"
  (cd ros/pose/aav_gps_heading && cargo test -q --locked -p gps-heading-core)
  section "ros/pose/aav_lane_pose: the lane finder as a pose sensor in Rust, lane_fix.py's answers"
  (cd ros/pose/aav_lane_pose && cargo test -q --locked -p lane-fix)
  section "ros/pose/aav_level_body: the level body: the filter, the frames, the self-check"
  (cd ros/pose/aav_level_body && cargo test -q --locked -p level-core)
  section "ros/pose/aav_gps_guard: navsat's placeholder held back from the EKF"
  (cd ros/pose/aav_gps_guard && cargo test -q --locked -p gps-guard-core)
  section "ros/sensors/aav_battery_victron: the VE.Direct parser in Rust, the Python's cases"
  (cd ros/sensors/aav_battery_victron && cargo test -q --locked -p vedirect)
  section "ros/sensors/aav_radar_ti: the TI radar's cfg and frames in Rust, the Python's cases"
  (cd ros/sensors/aav_radar_ti && cargo test -q --locked -p ti-mmwave)
  section "ros/plan/aav_routes: street routes and the campus graph in Rust, the Python's answers"
  (cd ros/plan/aav_routes && cargo test -q --locked -p route-core)
  section "ros/sensors/aav_ntrip: the NTRIP client and RTCM framer, against a pretend caster"
  (cd ros/sensors/aav_ntrip && cargo test -q --locked -p ntrip-core)
  section "ros/safety/aav_mux_state: who is driving, by twist_mux's rule and files"
  (cd ros/safety/aav_mux_state && cargo test -q --locked -p mux-state-core)
  section "ros/bringup/aav_parts: who a car is, from its car file"
  (cd ros/bringup/aav_parts && cargo test -q --locked -p parts-core)
  section "ros/sim/aav_stands: the stands model: the twin's pose, the lidar merge"
  (cd ros/sim/aav_stands && cargo test -q --locked -p stands-core)
  section "ros/sim/aav_drone: the drone's eye, the marker reader, landings with noise and wind"
  (cd ros/sim/aav_drone && cargo test -q --locked -p drone-core)
  section "ros/sim/aav_sim_nodes: Ravensim's car and sensor nodes' rules in Rust, the Python's cases"
  (cd ros/sim/aav_sim_nodes && cargo test -q --locked -p sim-parts)
  section "ros/sim/aav_ghost: ghost_obstacle's maths and the ghost command's words, ghost.py's cases"
  (cd ros/sim/aav_ghost && cargo test -q --locked -p ghost-core)
  section "ros/sim/aav_peer: the peer-to-peer world: bodies, the table, the clock, walkers"
  (cd ros/sim/aav_peer && cargo test -q --locked -p peer-core)
  section "ros/perception/aav_stop_sign: stop_sign_watcher's rules in Rust, stop_sign.py's answers"
  (cd ros/perception/aav_stop_sign && cargo test -q --locked -p stop-sign-core)
  section "ros/perception/aav_camera_obstacles: boxes to points on the road, in Rust"
  (cd ros/perception/aav_camera_obstacles && cargo test -q --locked -p ground-core)
  section "ros/inputs/aav_scripted: the scripted drive in Rust, speed_profile.py's cases"
  (cd ros/inputs/aav_scripted && cargo test -q --locked -p scripted-core)
  section "ros/inputs/aav_drive_to_point: the point driver in Rust, the Python modules' answers"
  (cd ros/inputs/aav_drive_to_point && cargo test -q --locked -p point-core)
  section "ros/bringup/aav_description/car-model: the car model's Rust twin, the shared vectors"
  (cd ros/bringup/aav_description/car-model && cargo test -q --locked)
  section "ros/bringup/aav_description/car-fit: Betsi's Allan maths, her report, and the springs in Rust, the Python's answers"
  (cd ros/bringup/aav_description/car-fit && cargo test -q --locked)
  section "ros/bringup/aav_description/cloud-view: a PointCloud2's bytes, shared (TODO 176)"
  (cd ros/bringup/aav_description/cloud-view && cargo test -q --locked)
  section "ros/bringup/aav_description/map-chunks: the map's fixed 64 m chunks (TODO 175)"
  (cd ros/bringup/aav_description/map-chunks && cargo test -q --locked)
  section "ros/bringup/aav_description/map-edit: the map editor's edits, saves and layers (TODO 251)"
  (cd ros/bringup/aav_description/map-edit && cargo test -q --locked)
  section "ros/bringup/aav_description/map-edit-web: the map editor's page, its routes and refusals"
  (cd ros/bringup/aav_description/map-edit-web && cargo test -q --locked)
  section "ros/bringup/aav_description/lanelet-map: Lanelet2 maps in Rust (TODO 175)"
  (cd ros/bringup/aav_description/lanelet-map && cargo test -q --locked)
  section "ros/bringup/aav_description/map-tiles: RavenTiles with every layer (1 Dec)"
  (cd ros/bringup/aav_description/map-tiles && cargo test -q --locked --features sdf,bag)
  section "ros/safety/aav_stop_zone: the stop zone's decision in Rust (TODO 182)"
  (cd ros/safety/aav_stop_zone && cargo test -q --locked -p stop-zone)
  section "ros/pose/aav_ndt: NDT's maths, the filters, LOST; the design's checks"
  (cd ros/pose/aav_ndt && cargo test -q --locked -p ndt-core)
  section "ros/pose/aav_pose_check: NDT leads, the GPS checks; who is wrong; the seed"
  (cd ros/pose/aav_pose_check && cargo test -q --locked -p pose-check-core)
  section "ros/pose/aav_amcl: AMCL's filter: a near guess, a kidnap, KLD's bounds"
  (cd ros/pose/aav_amcl && cargo test -q --locked -p amcl-core)
  section "ros/sim/aav_simulator: Ravensim's core: the car, the rays, the worlds, the camera lockstep"
  (cd ros/sim/aav_simulator && cargo test -q --locked -p sim-core --features shared)
  section "ros/sim/aav_spine_sim: bench mode's car: the spine's real logic on a model car"
  (cd ros/sim/aav_spine_sim && cargo test -q --locked -p bench-car)
  section "ros/sim/aav_spine_sim: the virtual car's ESP32 (the Rust firmware's logic on a laptop)"
  (cd ros/sim/aav_spine_sim && cargo test -q --locked -p virtual-esp32)
  # The closed-loop runs (tests/closed_loop.rs) are the slowest Rust tests we have. Inside
  # `pixi run test` (AAV_COLCON_TEST_FOLLOWS=1), colcon test runs the whole crate again in
  # release, so they run once, there; alone, tools/test.sh runs them too (TODO 209).
  if [[ ${AAV_COLCON_TEST_FOLLOWS:-0} == 1 ]]; then
    section "ros/control/aav_mpc: the lag-aware MPC in Rust, against the Python's vectors (closed loop: in colcon test)"
    (cd ros/control/aav_mpc && cargo test -q --locked -p follow-core -p mpc-core --lib --test vectors)
  else
    section "ros/control/aav_mpc: the lag-aware MPC in Rust, against the Python's vectors; closed loop"
    (cd ros/control/aav_mpc && cargo test -q --locked -p follow-core -p mpc-core)
  fi
  section "ros/plan/aav_costmap: our own costmap's layers and hand-made scenes"
  (cd ros/plan/aav_costmap && cargo test -q --locked -p costmap)
  section "ros/plan/aav_nav_group: which navigation nodes the group runs"
  (cd ros/plan/aav_nav_group && cargo test -q --locked -p nav-group-core)
  section "ros/plan/aav_planner: our own planner's curves and hand-made maps"
  (cd ros/plan/aav_planner && cargo test -q --locked -p lattice-planner)
  section "ros/plan/aav_navigator: our own navigator's goals against a pretend planner and follower"
  (cd ros/plan/aav_navigator && cargo test -q --locked -p navigator)
  section "ros/control/aav_smoother: our own velocity smoother, for a car"
  (cd ros/control/aav_smoother && cargo test -q --locked -p car-smoother)
  # Only the logic: the window (raylib) needs a screen's libraries, and colcon builds it.
  section "ros/hud/aav_hud: the HUD's state, GPS, e-stop and formatting; the map's maths; the hardware panel's buttons"
  (cd ros/hud/aav_hud && cargo test -q --locked -p hud-core -p map-core -p debug-core -p panel-core)
  # The Orin's web page without ROS: its contract check, its snapshot, its read-only page.
  section "ros/hud/aav_hud: the Orin's web page (aav_web): the contract check, the snapshot"
  (cd ros/hud/aav_hud && cargo test -q --locked -p web-app --no-default-features)
  # Only the logic crate: -p keeps Bevy (the windows themselves) out of the build.
  section "ros/view/aav_dev_window: the test ladder's window (TODO 271) and the navigation view (TODO 276): their logic"
  (cd ros/view/aav_dev_window && cargo test -q --locked -p ladder-core -p nav-core)
  # The world sim's logic only: the car registry, the guard on the real car's domain, the
  # pose carried on to now. -p keeps Bevy (world-app, world-view) out of the build.
  section "ros/view/aav_world: the world sim (the digital twin, step 4): its logic"
  (cd ros/view/aav_world && cargo test -q --locked -p world-core)
  # The views in a browser (the digital twin, step 8): their frames, and what they draw,
  # with no Bevy (world-view's web feature). The app itself is built by pixi run web-views.
  section "the views in a browser (the digital twin, step 8): the frames, the model they draw"
  (cd ros/hud/aav_hud && cargo test -q --locked -p views-wire -p results-core)
  # wire: the info pages' rows as JSON (screens in the browser, step 4).
  (cd ros/view/aav_dev_window && cargo test -q --locked -p world-view --no-default-features --features web,wire)
  # Only the logic: the pictures need Bevy and a GPU (cargo test --release there).
  section "ros/sim/aav_sim_cameras: the simulator's cameras: lenses, camera_info, mounts, rates"
  (cd ros/sim/aav_sim_cameras && cargo test -q --locked -p camera-core)
  # The Rust API Guidelines' tools: rustfmt on every crate (the ROS nodes too: it needs no
  # build), clippy with warnings as errors on the crates above. The rclrs node crates need
  # ROS's generated messages, so clippy can't build them here.
  section "Rust style: cargo fmt --check everywhere, cargo clippy -D warnings on the logic"
  rust_style() {
    local dir=$1; shift
    (cd "$dir" && cargo fmt --all --check \
       && cargo clippy -q --locked --all-targets "$@" -- -D warnings) \
      || { echo "Rust style failed in $dir (cargo fmt --all; cargo clippy $*)"; return 1; }
  }
  rust_style firmware/spine
  rust_style ros/sensors/aav_imu_yahboom -p yahboom-protocol
  rust_style ros/perception/aav_radar_clusters -p radar-clustering
  rust_style ros/control/aav_ego -p ego-core
  rust_style ros/perception/aav_lidar -p lidar-scan
  rust_style ros/perception/aav_things -p things-core -p scene-core
  rust_style ros/perception/aav_lidar_group -p lidar-group-core
  rust_style ros/perception/aav_voxel_map -p voxel-map-core
  rust_style ros/perception/aav_lane_finder -p lane-core
  rust_style ros/perception/aav_lane_finder_learned -p ufld-core
  rust_style ros/sensors/aav_camera_stream -p stream-core
  rust_style ros/plan/aav_behaviour -p behaviour-core
  rust_style ros/safety/aav_watchdog -p watchdog-core
  rust_style ros/safety/aav_self_test -p self-test-core
  rust_style ros/safety/aav_io_mux -p io-mux-core
  rust_style ros/spine/aav_spine -p spine-bridge
  rust_style ros/spine/aav_legacy -p legacy-bridge
  rust_style ros/inputs/aav_rc -p rc-core
  rust_style ros/bringup/aav_run_info -p run-info-core
  rust_style ros/bringup/aav_watch -p watch-core -p watch-trace
  rust_style ros/inputs/aav_joy_teleop -p joy-teleop-core
  rust_style ros/safety/aav_joy_alive -p joy-alive-core
  rust_style ros/safety/aav_safety -p safety-core
  rust_style ros/pose/aav_gps_heading -p gps-heading-core
  rust_style ros/pose/aav_lane_pose -p lane-fix
  rust_style ros/pose/aav_gps_guard -p gps-guard-core
  rust_style ros/sensors/aav_ntrip -p ntrip-core
  rust_style ros/sensors/aav_battery_victron -p vedirect
  rust_style ros/sensors/aav_radar_ti -p ti-mmwave
  rust_style ros/plan/aav_routes -p route-core
  rust_style ros/safety/aav_mux_state -p mux-state-core
  rust_style ros/bringup/aav_parts -p parts-core
  rust_style ros/sim/aav_stands -p stands-core
  rust_style ros/sim/aav_drone -p drone-core
  rust_style ros/sim/aav_sim_nodes -p sim-parts
  rust_style ros/sim/aav_ghost -p ghost-core
  rust_style ros/sim/aav_peer -p peer-core
  rust_style ros/perception/aav_stop_sign -p stop-sign-core
  rust_style ros/perception/aav_camera_obstacles -p ground-core
  rust_style ros/inputs/aav_scripted -p scripted-core
  rust_style ros/inputs/aav_drive_to_point -p point-core
  rust_style ros/bringup/aav_description/car-model
  rust_style ros/bringup/aav_description/car-fit
  rust_style ros/pose/aav_level_body -p level-core
  rust_style ros/bringup/aav_description/cloud-view
  rust_style ros/bringup/aav_description/map-chunks
  rust_style ros/bringup/aav_description/map-edit
  rust_style ros/bringup/aav_description/map-edit-web
  rust_style ros/bringup/aav_description/lanelet-map
  rust_style ros/bringup/aav_description/map-tiles --features sdf,bag
  rust_style ros/safety/aav_stop_zone -p stop-zone
  rust_style ros/pose/aav_ndt -p ndt-core
  rust_style ros/pose/aav_pose_check -p pose-check-core
  rust_style ros/sim/aav_simulator -p sim-core --features shared
  rust_style ros/sim/aav_spine_sim -p bench-car -p virtual-esp32
  rust_style ros/control/aav_mpc -p mpc-core
  rust_style ros/control/aav_mpc -p follow-core
  rust_style ros/plan/aav_costmap -p costmap
  rust_style ros/plan/aav_nav_group -p nav-group-core
  rust_style ros/plan/aav_planner -p lattice-planner
  rust_style ros/plan/aav_navigator -p navigator
  rust_style ros/control/aav_smoother -p car-smoother
  rust_style ros/hud/aav_hud -p hud-core -p map-core -p debug-core -p panel-core
  rust_style ros/hud/aav_hud -p web-app -p panel-feed --no-default-features
  rust_style ros/view/aav_dev_window -p ladder-core -p nav-core
  rust_style ros/view/aav_world -p world-core
  rust_style ros/hud/aav_hud -p views-wire -p results-core
  rust_style ros/view/aav_dev_window -p world-view --no-default-features --features web,wire
  (cd ros/view/aav_web_views && cargo fmt --all --check) \
    || { echo "cargo fmt --check failed in ros/view/aav_web_views"; exit 1; }
  rust_style ros/sim/aav_sim_cameras -p camera-core
  for board in firmware/spine/boards/*/; do
    (cd "$board" && cargo fmt --all --check) || { echo "cargo fmt --check failed in $board"; exit 1; }
  done
  echo "clean"
  # Every firmware crate must build without the standard library, for the Pico 2's chip.
  if [[ -d "$(rustc --print target-libdir --target thumbv8m.main-none-eabihf 2>/dev/null)" ]]; then
    section "firmware/spine, no_std, for the Pico 2 (thumbv8m.main-none-eabihf)"
    (cd firmware/spine && cargo build -q --target thumbv8m.main-none-eabihf -p spine-core \
       -p aav-inputs -p wheel-encoder -p sentinel -p wheel-core -p legacy-link -p jrk-g2 \
       -p ad5311 -p pca9555 -p mcp2515 -p ibus -p hd44780 -p spine-board -p adaptive-brake \
       && echo "builds")
    # The board programs: each a workspace of its own, built only for the Pico 2's chip.
    # Their UF2 files too, the ones to drag on: tools/elf2uf2.py checks the boot ROM's
    # IMAGE_DEF. pico2 is the spine; the other two replace the 2025-26 C++ Pico 2s.
    for board in pico2:spine-pico2 wheel-encoder-pico2:wheel-encoder-pico2 \
                 sentinel-pico2:sentinel-pico2; do
      dir=${board%%:*} bin=${board##*:}
      section "firmware/spine/boards/$dir: a board program, for the Pico 2"
      (unset CARGO_TARGET_DIR; cd "firmware/spine/boards/$dir" \
         && cargo build -q --release --locked && echo "builds")
      python3 tools/elf2uf2.py \
        "firmware/spine/boards/$dir/target/thumbv8m.main-none-eabihf/release/$bin"
    done
  fi
  # Today's ESP32 control board: only with Espressif's Xtensa Rust (pixi run esp tools).
  section "firmware/spine/boards/esp32-umod: the spine on today's ESP32 control board"
  (unset CARGO_TARGET_DIR; tools/esp32.sh check)
  # The same firmware in Espressif's QEMU (pixi run esp qemu-tools): the heartbeat check.
  section "the ESP32 firmware in QEMU: it brakes when the Orin's heartbeat stops"
  (unset CARGO_TARGET_DIR; tools/esp32.sh qemu-check)
else
  echo "skipped: no cargo here (pixi run test has it; or install Rust with rustup)"
fi

section "the stand-ins stay on this computer"
# turtle, virtualcar and bench must never meet a real car on the same network and domain.
python3 - <<'PY'
import re
import sys
tasks = dict(re.findall(r'^([\w-]+) = \{ cmd = "([^"]*)"', open('pixi.toml').read(), re.M))
bad = [t for t in ('turtle', 'virtualcar', 'virtualcars', 'bench', 'bench-check', 'sim-check', 'sim-fault',
                   'demo', 'ravensim', 'ndt-map', 'laptop-bench',
                   'barrier-watch', 'dry-run', 'jacks', 'tests-page', 'nightly', 'run-all', 'lab-sim', 'profile',
                   'latency', 'perception', 'robot', 'drone', 'hard-stop', 'showcase')
       if not tasks.get(t, '').startswith('tools/ros.sh --local ')]
# The families that start Ravensim or drive it: each choice's line in its script.
for script, choices in (('tools/screen.sh', ('hw-panel',)), ('tools/sim_cameras.sh', ('--ros',)),
                        ('tools/measure.sh', ('controllers', 'timing', 'stream', 'atob')),
                        ('tools/car_test.sh', ('sim',))):
    text = open(script).read()
    for choice in choices:
        line = re.search(rf'^ *{re.escape(choice)}\) .*$', text, re.M)
        if not line or 'tools/ros.sh --local' not in line.group(0):
            bad.append(f'{script} {choice}')
sys.exit(f'these pixi tasks need "tools/ros.sh --local": {bad}' if bad else None)
PY
if [[ -f install/setup.bash ]]; then
  got=$(env -u ROS_AUTOMATIC_DISCOVERY_RANGE ROS_STATIC_PEERS=192.0.2.1 tools/ros.sh --local \
        bash -c 'echo "$ROS_AUTOMATIC_DISCOVERY_RANGE ${ROS_STATIC_PEERS:-no-peers}"')
  [[ "$got" == "LOCALHOST no-peers" ]] || { echo "tools/ros.sh --local gave: $got"; exit 1; }
  # As pixi runs it: its activation has already set SUBNET (15 Oct: --local wasn't local).
  got=$(ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET tools/ros.sh --local \
        bash -c 'echo "$ROS_AUTOMATIC_DISCOVERY_RANGE"')
  [[ "$got" == "LOCALHOST" ]] || { echo "tools/ros.sh --local kept SUBNET: $got"; exit 1; }
  got=$(AAV_DISCOVERY=SUBNET tools/ros.sh --local bash -c 'echo "$ROS_AUTOMATIC_DISCOVERY_RANGE"')
  [[ "$got" == "SUBNET" ]] || { echo "tools/ros.sh --local ignored AAV_DISCOVERY: $got"; exit 1; }
fi
# The keyboard with --sim or --local stays here too (a stand-in ros2 prints what it got).
stub=$(mktemp -d)
trap 'rm -rf "$stub"' EXIT
printf '#!/usr/bin/env bash\necho "${ROS_AUTOMATIC_DISCOVERY_RANGE:-unset} ${ROS_STATIC_PEERS:-no-peers}"\n' \
  > "$stub/ros2"
chmod +x "$stub/ros2"
for flag in --sim --local; do
  got=$(ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=192.0.2.1 PATH="$stub:$PATH" \
        tools/keyboard.sh $flag)
  [[ "$got" == "LOCALHOST no-peers" ]] || { echo "tools/keyboard.sh $flag gave: $got"; exit 1; }
done
# The actuator tests and the preflight with --sim or --bench too; without them, the car's.
for flag in --sim --bench; do
  got=$(ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=192.0.2.1 PATH="$stub:$PATH" \
        tools/actuator_test.sh preflight --stands $flag)
  [[ "$got" == "LOCALHOST no-peers" ]] || { echo "tools/actuator_test.sh $flag gave: $got"; exit 1; }
done
got=$(ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET PATH="$stub:$PATH" tools/actuator_test.sh preflight --stands)
[[ "$got" == SUBNET* ]] || { echo "tools/actuator_test.sh (the car) went local: $got"; exit 1; }
echo "they do"

section "the car kit's scripts (docs/car-install.md)"
for s in tools/car_kit.sh tools/car_install.sh tools/car_listen.sh tools/car_screen.sh \
         tools/car_screens_install.sh; do bash -n "$s"; done
# Away from a kit, the installer must stop at its checks, and say it changed nothing.
if out=$(bash tools/car_install.sh --dry-run --no-verify 2>&1); then
  echo "car_install.sh --dry-run passed with no kit: $out"; exit 1
fi
[[ "$out" == *"nothing was changed"* ]] || { echo "car_install.sh: $out"; exit 1; }
AAV_PREFIX=/nonexistent bash tools/car_listen.sh > /dev/null
echo "they parse, the installer refuses cleanly, and car_listen runs"

section "vendor/ stays out of the build"
# Without COLCON_IGNORE, pixi run build would try to build all of ROS 2's source.
[[ -f vendor/COLCON_IGNORE ]] || { echo "vendor/COLCON_IGNORE is missing"; exit 1; }
python3 -c "import glob, yaml; [yaml.safe_load(open(f))['repositories'] for f in glob.glob('vendor/*.repos')]"
echo "it does"

section "the MCP server, over stdio, as an AI app starts it"
if [[ -d .pixi/envs/mcp ]] && command -v pixi >/dev/null; then
  pixi run --frozen -e mcp python3 tools/tests/mcp_smoke.py
else
  echo "skipped: the mcp environment isn't installed (pixi install -e mcp)"
fi

section "docs/interfaces.md"
python3 tools/gen_interfaces_md.py --check && echo "in sync"

section "docs/bench-to-road.md's jobs"
python3 tools/gen_jobs.py --check && echo "in sync"

section "docs/codemap.md"
python3 tools/codemap.py --check && echo "in sync"
section_time
echo "tools/test.sh: $SECONDS s in all"

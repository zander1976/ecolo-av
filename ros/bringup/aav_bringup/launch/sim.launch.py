"""
The whole stack in a simulator: same nodes and configs as the car, simulated hardware.

  ros2 launch aav_bringup sim.launch.py [setup:=|car] [stack:=ours|best|car|]
      [pose:=] [path:=] [steer:=] [lanes:=]
      [world:=empty|test_lot|road|lot|proving_ground|campus] [nav:=true]
      [teleop:=false] [joy_teleop:=stock]
      [perception:=false] [lane:=false|true] [camera_obstacles:=false] [hud:=false]
      [map:=false] [chase_camera:=true] [cameras:=true]
      [obstacle:=false] [start_x:=0.0] [start_y:=0.0] [start_yaw:=0.0] [lidar:=true] [radar:=true]
      [actuator_model:=true] [speed_loop:=default|smooth|lqi|firm] [speed_loop_model:=]
      [sim_speed:=]
      [payload:=0] [adaptive_brake:=false]
      [reversing:=true] [planner:=] [tracker:=] [costmap:=] [navigator:=]
      [smoother:=] [behaviour:=]
      [amcl:=false] [amcl_impl:=rust] [voxels:=false] [voxels_impl:=rust] [kerbs:=]
      [ego_impl:=rust]
      [lidar_impl:=rust] [things_impl:=rust] [lane_finder_impl:=rust]
      [behaviour_impl:=rust] [watchdog_impl:=rust] [localization_health_impl:=rust]
      [io_mux_impl:=rust] [stop_sign_impl:=rust]
      [geofence_impl:=rust] [stop_hold_impl:=rust] [goal_leash_impl:=rust]
      [ndt:=false] [ndt_ekf:=auto] [pose_source:=gps] [ndt_gate:=wide]
      [ndt_map:=maps/ndt/test_lot.pcd]
      [gps_cov_scale:=3.0] [start_yaw_sigma:=]
      [lane_pose:=false] [lane_pose_impl:=rust]
      [plan_around:=true] [things:=false]
      [watchdog:=true] [geofence:=true] [geofence_radius:=]
      [watch_hud:=false] [faults:=false] [spine:=false] [arm:=true]
      [esp32:=false] [esp32_loop:=pi] [esp32_impl:=rust] [esp32_status_port:=8766]
      [esp32_arm:=itself]
      [legacy_impl:=rust]
      [bridge:=rust|python]
      [ghost:=false]
      [simulator:=ravensim] [camera_lockstep:=auto] [graphics:=auto]
      [season:=auto] [sun_time:=]
  pixi run virtualcar                                   the virtual car: setup:=car (below)
  pixi run virtualcar world:=road                       the road: the car's camera and radar
  pixi run virtualcar world:=campus                     Carleton, every level ours
  pixi run virtualcar stack:=best                       every level's champion (as the car)
  pixi run virtualcar path:=hybrid steer:=mpc one level's league option each

Named set-ups (setup:=, aav_description's setups.py; docs/wrap-up.md section 3): a few
switches under one name, as stack:= names the algorithms. `pixi run virtualcar` passes
setup:=car: Ravensim as today's car (world:=road esp32:=true), every topic the car has
(pixi run check virtual). With no setup:= (every test, dry-run, sim-check, car-test --sim)
world:= and esp32:= keep their old defaults, empty and false. world:= and esp32:= are
declared empty ("the set-up's choice"), so one given by hand wins: pixi run virtualcar
world:=test_lot is the car's set-up in the test lot.

Ours is the default (Ben, 14 Nov: "Ours default now, then delete"): stack:=ours sets the
planner, path follower, costmap, navigator, smoother, behaviour and pose at once
(aav_description's config/stacks.yaml, docs/league.md). Those switches are empty by
default, meaning "the stack's choice"; any value given by hand wins over the stack.
One switch per level (one shape, "From 36 switches to 8"): pose:=, path:=, steer:= and
lanes:= pick that level's option by its name in stacks.yaml (path:=lane), over
the stack's pick; a single switch given by hand (planner:=) still wins over both.
stack:= (empty): no stack, each switch as given, else the champions'. The real
car (car.launch.py) keeps its own choices until ours wins there too.
  pixi run -e ml virtualcar world:=road perception:=true
                                          adds the detector and the stop-sign watcher
  pixi run virtualcar world:=test_lot sim_speed:=3 hud:=true   Ravensim, navigation, the HUD
  pixi run virtualcar world:=test_lot map:=true           ... and the big screen's map window

world:=empty pairs with the empty map (phase 2); world:=test_lot with
maps/example_lot.yaml (phase 3); world:=road, the bench's road in 3D, with the empty
map: chosen automatically. The car starts at the world origin facing east, which is also
the map origin (the datum); start_x, start_y and start_yaw move it, as on the bench.
world:=campus is Carleton (pixi run campus makes it): its map, its NDT guess and a start in lot
P4 come with it, because the datum itself is on a station shelter there.

The road and test_lot worlds render the car's three cameras, its radar stand-in and the
roof lidar (aav_sim_models worlds.has_sensors), so the car's whole graph runs there, with the
bench's argument names:

  the radar           where the world renders it (radar:=false drops it, to test the
                      lidar alone): radar_clusters, and our costmap's obstacle layer and
                      the stop zone (navigation.launch.py radar:=true)
  perception:=true    the detector (RF-DETR; the ml environment) and stop_sign_watcher: twist_mux's
                      stop-sign lock
  lane:=true          the lane finder alone, on /perception/lane/geometry (the lane
                      follower went on 19 Nov, TODO 264: lanes:=camera draws its lines into
                      the costmap, and starts it too)
  camera_obstacles    the detectors' boxes into our local costmap
  hud:=true           the HUD window (aav_hud, as pixi run hud): needs a screen
  map:=true           the map window (aav_hud, as pixi run map): the map, the
                      car, the plan, the distance left. Needs a screen
  chase_camera:=false no chase camera: by default a camera behind and above the car
                      (aav_sim_models), for the developer window's scene (pixi run
                      ravensim): /vehicle/sim/chase_camera/compressed
  cameras:=false      no cameras at all (no picture, no chase camera): Ravensim then
                      runs on a computer with no GPU, as CI's runners; perception, lane
                      and camera_obstacles are refused
  cameras:=chase      only the chase camera, the picture to watch (the tools' scenes:
                      the hard stop, RUN ALL, the Lab); the car's own cameras off, as false
  car_file:=<file>    a virtual car (docs/designs/2026-12-03_digital-twin.md): the
                      domain is checked first (a virtual car only on ROS_DOMAIN_ID
                      61-80, and no other car there), then car_announcer says who this
                      car is on /system/car. Empty (the default): neither, as before.
                      Its slots (step 2) set their switches (config/cars/virtual.yaml:
                      tracker, gps_part, imu_part, ndt_ekf) under those typed by hand, over
                      setup:= and stack:= (aav_description car_file.py)
  keeper:=true        the parts keeper (aav_parts parts_keeper; the digital twin, step 3):
                      the gps, imu and follower slots are left out here, and the keeper
                      starts their parts itself, from the car file (car_file:=, else
                      config/cars/virtual.yaml), so /system/swap_part can swap one while
                      the car drives; it publishes /system/parts (car_announcer then
                      doesn't). false (the default): as before. gps_announce_delay:=
                      (s, 0) holds sim_gps's announcement back, for a test
  watch:=true         every watched Rust node (aav_watch) publishes /system/<node>/health
                      once a second (its topics, callbacks, process); trace:=true also
                      writes each one's trace (~/aav-tests/trace). The safety locks aren't
                      wired. false (both defaults): as before, nothing set
  web_port:=8780      with web: the web page's port; web_parts:= its Parts tab's swap
                      buttons (true; empty, the default: with keeper:=true)
  gps_part:=real      the GPS part (aav_sim_models part_gps.launch.py): real (sim_gps as
                      always), world (no noise) or off (no GPS); a car file's gps slot
  imu_part:=sim       the IMU part (aav_sim_models part_imu.launch.py): sim (sim_imu as
                      always) or off (no IMU); a car file's imu slot
  sensor_noise:=plain plain: today's sensor noise, exactly (the default). measured: each
                      sensor's component in the car file (car_file:=, else the default
                      virtual one): the IMU's model (config/sensors/imu_yahboom.yaml,
                      GUESS until measured on the stand), 200 Hz, its seed, its mount
                      error; imu_model.<key>:=<number> typed by hand wins (physics and
                      sensor parts, step 1). The GPS's (config/sensors/zed_f9r.yaml,
                      GUESS): drift, and jumps and no fix near buildings, its covariance
                      growing with them; gps_model.<key>:=<number> wins (step 2)
  run_info            always: which algorithms the run uses, from these arguments, on
                      /system/algorithms (aav_run_info), for the cockpit's Algorithms table
  obstacle:=true      the bench's 1 m box in the lane, 15 m ahead (aav_sim_models)
  lidar:=false        no roof lidar. It's on by default (15 Oct): a simulated 16-beam
                      lidar on /sensors/lidar/points, which the costmap reads as a 2D scan
                      (navigation.launch.py lidar:=true: its local costmap and
                      collision_monitor). Its earlier flakiness on a Mac came from other
                      programs competing
  lidar:=real         a real Velodyne on this computer: what stands in a box in front of it
                      stands in front of the virtual car (real_lidar_ip, _port, _height,
                      real_from, real_to, real_width; part_real_sensors.launch.py)
  lidar:=from/<computer>, cameras:=from/<computer>
                      the same, but plugged into that computer, which shares it in its
                      Garage (aav_peer sensor_link; share_sensor.launch.py)
  cameras:=real       a real camera as the front left one (real_camera:=0, a number or a
                      picture or video file; real_camera_view, rad); names the things
  watch_screens:=dev_window,hw_panel  commands flow only while those screens beat (they
                      send it with --developer): close one and the output mux closes, and
                      with spine:=true the spine's own state machine latches
  sim_speed:=3        a higher top speed (m/s, up to 5), for ego and the follower, simulators only:
                      the car's 1.0 m/s cap (ego.yaml, nav2.yaml) is for its first drives.
                      ego refuses it outside a simulator
  nav_speed:=1        the follower's top speed alone (m/s), under sim_speed:=: navigation slow
                      while a test's driver may go faster (RUN ALL repositions at 1 m/s);
                      empty: sim_speed's
  planner:=own        (the default) our planner (aav_planner: Nav2's lattice in
                      Rust; docs/own-planner.md). Nav2's planners went on 17 Nov.
                      lattice_headings:=32: the lattice's trial file, 32 headings
                      plan_smoothing:=strong: the planner's smoother pulls harder, so a
                      road at an angle is no staircase (a challenger, TODO 168)
                      mpc_corridor:=true: mpc keeps between its lane's two
                      lines, from the world's lane map (with path:=lane or
                      lane_costs:=true; a challenger, Ben 26 Nov); the tube elsewhere
                      planner_search:=hybrid: ours runs Nav2's Hybrid-A* ported instead
                      of the lattice (a challenger, the league's hybrid)
  tracker:=mpc        the path follower: the one MPC with its barriers, the only one
                      since 15 Dec (MPPI went: save/mppi-2026-12-15). It reverses
  costmap:=own, navigator:=own, smoother:=own
                      each the only option since Nav2 went (17 Nov, TODO 184; its scores:
                      docs/history/league-results-2026-11-16.md)
  behaviour:=false    no behaviour planner (on by default with stack:=ours). On:
                      the behaviour states and a speed cap on the follower from the stopping law
                      (aav_behaviour, a trial: docs/stopping.md); it also sends the road ahead
                      (/world/road_ahead), and ego holds navigation to it (ego road_ahead:=true)
  kerbs:=true         the kerbs (TODO 119), where the lidar runs: the Rust voxels node finds
                      steps in the ground (aav_voxels steps:=true) and the local
                      costmap's kerb_layer and the stop zone read them. Empty: the
                      stack's choice (on in ours since 16 Nov; stacks.yaml's kerbs level)
  lane_map:=world    with behaviour:=true: the road ahead's line is the lane's centre, from
                      the world's lane map (road: aav_sim_models worlds/road.lanes.yaml; campus:
                      maps/campus/lanes.yaml), with its edges; or a lanes.yaml's path.
                      Empty (the default): the line is /plan's
  lane_costs:=true    the lanes layer, a challenger (TODO 148, D2): our global costmap
                      (costmap:=own) draws the lane map (lane_map:='s, else the world's
                      own) as soft costs, lowest at the right lane's centre, so our planner
                      keeps right. A world with no lane map (the test lot): nothing drawn.
  lane_source:=camera  with lane_costs:=true (stacks.yaml's lanes:=camera, both): the
                      lanes layer from the lane finder's lines (it starts), the same costs:
                      kerb high, the centre line and oncoming lane medium, the right lane's
                      centre low (TODO 264); both: the lane map wins where it has a road.
                      Empty: the stack's choice (off)
  costmap_chunks:=auto  our global costmap (costmap:=own) from the map's 64 m chunks: the
                      3 x 3 round the car and those along the route ahead, read and
                      inflated each on its own core (TODO 175). auto: the campus's chunks
                      when pixi run campus made them, else the whole map; off: the whole
                      map; a folder: those chunks. Empty: the stack's choice (auto in
                      ours since 16 Nov, else off)
  lane_route:=true    the lane-centre planner (path:=lane; ours' pick since 16 Nov, TODO
                      148): our planner (planner:=own) routes along the lane map
                      (lane_map:='s, else the world's own) and plans the right lane's
                      centre, the lattice joining the car and the goal to it; off the map,
                      or a world with none (the test lot), the lattice alone.
                      Empty: the stack's choice (on in stack:=ours, else off)
  lane_graph:=lanemap  with lane_route: route on the lane layer (the default since 22
                      Dec, the lane layer plan's step 9; lanelet-map in Rust): its lanes,
                      their neighbours, the stop lines on the way; a tiles folder's
                      lanemap/, lanemap:=<folder> (empty: the world's own, as
                      lanemap:=world; none: lanes.yaml, said). lanes_yaml: the lane map's
                      roads. Empty: the stack's choice. (lanelet2, Lanelet2's .osm, and
                      lanes_from:= went on 18 Dec: the lane layer plan's step 10.)
  lanemap:=world      every lane part (planner, behaviour, costmap, corridor, lane pose)
                      on this world's lane layer: worlds/road.lanemap (in git), the
                      campus's maps/campus/chunks (pixi run campus); or a tiles folder
                      (refused without a lane layer)
  local_chunks:=true  with costmap_chunks: the local costmap's static layer from the 3 x 3
                      chunks round the car too, so no costmap reads /map (TODO 175).
                      Empty: the stack's choice (true in ours since 16 Nov)
  lane_pass:=false    with lane_route: a parked obstacle on the lane line gives the whole
                      path to the lattice (before 16 Nov); true (the default): only the
                      blocked stretch moves left, the least that clears it, then back
  lane_corners:=clothoid  with lane_route: the lane line's corners as clothoid, arc,
                      clothoid, the curvature continuous (TODO 211, a challenger: a tie
                      on University Drive); arc (the default): circle arcs
  things:=true        the lidar's cubes as things with an id, a speed and a memory, on
                      /world/things (aav_things; voxels runs for it): only with nav:=true
                      and the lidar. The behaviour planner waits for what moves (a hold
                      for anything moving near, 17 Nov). Empty: the stack's choice (on in
                      ours, where nav and the lidar run)
  people:=false       with behaviour and things: no stop for people (a person's
                      reachable circle against the car's path before it can stop, 29 Nov,
                      docs/stopping.md); the 10 m moving hold for them instead
  things_background:=true  with things (the default): low cubes on the saved map are not
                      things (TODO 175); false: every cube is;
                      things_background_chunks:=maps/campus/chunks/ndt: the NDT map's
                      chunks round the car instead of /map;
                      things_background_below:=0.7 (the default): only cubes under
                      it drop
  amcl:=true          AMCL beside the global EKF, scored only (docs/trials.md): only
                      in world:=test_lot with nav:=true and the lidar, from the start pose;
                      (aav_amcl; stock nav2_amcl removed 20 Nov)
  voxels:=true        our local costmap and the stop zone read the lidar as 0.25 m
                      cubes (aav_voxels, a trial: docs/designs/2026-10-30_voxels.md)
                      instead of the flat scan; only with the lidar
  lidar_impl:=rust    lidar_scan is aav_lidar's (the default since 17 Nov; the Python
                      one went on 22 Nov, tag save/python-fallbacks-1)
  lane_finder_impl:=learned  the learned lane_finder (aav_lane_finder_learned, a
                      challenger) in the Rust one's place (aav_lane_finder, the default
                      since 18 Nov; the Python one went on 22 Nov), with lane:=true or
                      lane_pose:=true: the same topics
  voxels_impl:=rust   the Rust voxels node (aav_voxels) in the Python one's place, for
                      voxels:=true or screen_cubes:=true: the same topics and answers
  nav_group:=false    costmap, planner, navigator, smoother and follower each its own
                      program; true (the default since 15 Dec, TODO 23): one program,
                      aav_nav_group, the same nodes and answers, 4 fewer processes
  voxel_map:=false    the local costmap's lidar layer reads the scan, as before 15 Dec;
                      empty (the default): the one voxel map (aav_voxel_map, TODO 22)
                      feeds it wherever the lidar is drawn; the stop zone keeps the scan
  lidar_group:=false  lidar_scan, voxels, things and radar_clusters each its own
                      program, as before 13 Dec; true (the default): one program, the
                      same nodes and topics (aav_lidar_group;
                      docs/designs/2026-12-13_lidar-merge.md)
  detector_impl:=rust with perception:=true, the detector (aav_detector: RF-DETR through
                      Core ML itself on a Mac, ONNX Runtime elsewhere; docs/onnx.md). The
                      only one since 17 Dec (the Python, aav_detector_py, removed; tag
                      save/camera-stream-detector-py-2026-12-17); auto means rust
  ego_impl:=rust      ego and look_ahead in Rust, one process (aav_ego), in the Python
                      nodes' place: the same node names, topics and answers (TODO 185);
                      the default on the car and here since 16 Nov; the only one since
                      22 Nov (aav_ego's two Python nodes removed)
  behaviour_impl:=rust  the behaviour node in Rust (aav_behaviour), with behaviour on
                      (TODO 185); the only one since the Python went on 20 Nov
  watchdog_impl:=rust  the sensor watchdog in Rust (aav_watchdog): the same topics and
                      answers as the Python's had; the only one since 20 Nov (Ben, 16 Nov:
                      "watchdog in rust sure")
  stop_sign_impl:=rust  with perception:=true, stop_sign_watcher in Rust (aav_stop_sign):
                      the default since 17 Nov, the only one since 22 Nov (the Python
                      removed; tag save/python-fallbacks-1)
  io_mux_impl:=rust  the sensor mux and the output mux in Rust (aav_io_mux): the same
                      node names, topics and answers; the default on the car and here
                      since 17 Nov (Ben: "Rust tomorrow"); the only ones since 22 Nov
                      (the Python, aav_io_mux's, removed)
  lane_pose_impl:=rust  lane_pose in Rust (aav_lane_pose, the default since 13 Dec:
                      lane_fix.py's answers on shared vectors; the Python went 15 Dec)
  localization_health_impl:=rust  localization_health in Rust
                      (aav_localization_health): warn only (TODO 185); the only one
                      since the Python went on 20 Nov
  ndt:=true          NDT on the saved lidar map (aav_ndt, Rust), scored only, never TF
                      (docs/designs/2026-10-29_ndt.md): only in world:=test_lot with the
                      lidar, from the start pose, and only once ndt_map (pixi run ndt-map
                      drive) is there
  ndt_chunks:=        with ndt:=true, the map in 64 m chunks, only the 3 x 3 round the car
                      held (TODO 175). Empty: on the campus, its chunks when pixi run
                      campus made them (scored as good as the whole map, 15 Nov), else the
                      whole map; off: the whole map; a folder: those chunks
  ndt_cubes:=         with NDT on chunks, where its cubes come from. Empty (the default
                      since 15 Dec): voxels, the one voxel map's voxels/ layer beside them
                      (levels 3-5, voxel-bake's; pixi run campus bakes it), where it was
                      baked, else pcd; pcd: the chunks' points (scores: docs/trials.md)
  ndt_ekf:=auto       NDT as above (ndt:=true is implied), and ekf_global takes its pose
                      (x, y, yaw) beside the GPS (aav_localization config/ekf_global_ndt.yaml).
                      auto, the default since 3 Dec: on where the world has its NDT map
                      (test_lot, campus) and the lidar, else the global EKF on GPS alone;
                      the log says which ("NDT on: <map>" / "NDT off: ..."). true: on, and
                      refused without the map; false: off
  pose_source:=ndt    a challenger (TODO 210): NDT leads, the GPS checks. NDT runs (as
                      ndt:=true); pose_check (aav_pose_check) passes NDT's pose to
                      ekf_global while NDT is trusted, the GPS's only while it isn't, and
                      says HOLD when neither is. The watchdog watches gps_check (the GPS's
                      checks, warn only) and pose_check (stops on HOLD) in gps's place; the
                      geofence's fix is /localization/pose_check/fix. Default gps: today's
  ndt_min_score:=     NDT's poor-fit floor (score per point). Empty: the world's (the
                      campus 1.3 since 14 Dec, else ndt.yaml's 2.3); a number wins
                      (6 Dec, docs/trials.md)
  ndt_gate:=wide      the default since 14 Dec (6 Dec's challenger won): ekf_global refuses
                      NDT's fits only past 20 sigma, not 5, so NDT pulls it back at once
                      after a stretch on a drifting GPS (aav_localization
                      config/ekf_global_ndt_wide.yaml; docs/trials.md); narrow: as before
  lane_pose:=true     a trial (TODO 155): the lane finder as a pose sensor. lane_finder runs
                      (as lane:=true, without the lane follower) and lane_pose
                      (aav_lane_pose) turns its lines and the lane map (lane_map:=, else
                      the world's own) into the car's place across its lane; ekf_global
                      takes its x and y beside the GPS (aav_localization
                      config/ekf_global_lane.yaml). Needs the camera. Empty: the
                      stack's choice (on in ours since 17 Nov, where there is a camera
                      and a lane map; stacks.yaml's pose level, ekf_lane)
  truth_pose:=true    a test (the wiggle, TODO 149): the simulator's truth is the car's pose.
                      No ekf_global; aav_sim_models's truth_localizer publishes
                      /localization/odom/global and map -> odom so that map -> base_link
                      is the truth. ekf_local still gives odom -> base_link. Never the car
  replan_hz:=1.0      how often the navigator plans a to-pose goal again (navigation.launch.py;
                      1.0 as Nav2's own tree). replan_hz:=0: plan once per goal, the wiggle's
                      second test
  replan_from:=car    the fallback: the navigator's replan for the same goal starts at the
                      car; path, the default since 3 Dec (keep the line, 29 Nov): on the
                      old path 2 m ahead of the car (navigation.launch.py)
  goal_snap:=line     a challenger (29 Nov): the planner plans a goal less than one cell
                      beside the car's line to the point on it, no swerve near the goal;
                      off, the default: the asked goal (navigation.launch.py)
  stop_box_check:=false  the planner checks the car's outline only; true, the default
                      (21 Dec): the stop zone's box too, so it never plans what the
                      stop zone stops (navigation.launch.py)
  joy_teleop:=ackermann  a challenger (1 Dec), with teleop:=true: our joystick driver
                      (aav_joy_teleop), the stick the wheels' angle, and its car command
                      beside each twist (ego steers by it with car_command:=true); stock,
                      the default: teleop_twist_joy (teleop.launch.py)
  car_command:=true   a challenger (1 Dec): Ackermann down the stack - navigation's
                      steering angle beside each twist, ego steers by it (no atan, the
                      wheels turn at a standstill); false, the default: twists only
                      (navigation.launch.py, ego.launch.py)
  trajectory:=false   the fallback: no /world/trajectory. true, the default since 3 Dec
                      (1 Dec), with behaviour: the behaviour planner also publishes it, the
                      road ahead with a planned speed, acceleration and time at each point
                      (navigation.launch.py)
  reference:=path     the fallback: the follower's speed the path's flat one. trajectory,
                      the default since 3 Dec (1 Dec), with trajectory:=true and behaviour:
                      the follower (mpc) takes its speed from the
                      trajectory, the line it follows stays the path's; with another
                      tracker or no trajectory, the path's (navigation.launch.py)
  map_correction:=slow  the default since 29 Nov (Ben: the straight-line wander cut 3 to 4
                      times): the follower's held map -> odom, moved toward the newest slowly
                      (TODO 186); newest: each new path by the newest map -> odom
  plan_around:=false  the planner sees only the map, not the radar and lidar: the car
                      stops for an obstacle instead of planning round it (the stop tests)
  watchdog:=true      the sensor watchdog (aav_safety): twist_mux's sensors lock stops navigation
                      and the AI slot when the wheels, the IMU, the GPS or an EKF go quiet,
                      NaN or frozen, or the GPS jumps; and the camera, where something
                      reads it (perception, lane, camera_obstacles, faults). With
                      hud:=true, the HUD too: its /hud/heartbeat stops when its screen
                      freezes or dies
  geofence:=true      the geofence (aav_safety): twist_mux's geofence lock holds every
                      program (scripted, point, navigation, AI; never a person) before its
                      stopping distance reaches a circle of geofence_radius m (200 here,
                      600 on the campus: past every sim check's drive; the car's is 30)
                      round where the car starts (0, start_y), or while the global pose
                      can't be trusted
  watch_hud:=true     the watchdog watches /hud/heartbeat without the HUD window: something
                      else beats (sim-check --faults stands in for the screen)
  faults:=true        the front left picture through sim_camera_relay and the lidar through
                      sim_lidar_relay, so fault.camera and fault.lidar work (pixi run
                      sim-fault camera freeze, lidar stop); the other faults always do
  spine:=true         the spine in the loop: ego -> spine_bridge -> CAN frames -> spine_sim
                      (the spine's own firmware logic: arming, its 100 ms command
                      watchdog, both e-stops, faults, its speed loop) -> the actuator
                      model -> Ravensim; its measurements back as CAN frames ->
                      spine_bridge -> /vehicle/*. arm:=true arms it after 12 s
  rc_pad:=true        with spine:=true: an RC receiver on the spine, and a PS4 gamepad as
                      the FS-i6X (aav_spine_sim's rc_pad): the firmware's RC rules drive
                      Ravensim's car. rc_pad_mode:=high (manual, the default) or low
                      (normal: the right stick up gives the car to the computer)
  esp32:=true         today's car in the loop: ego -> legacy_uart_bridge (the car's own)
                      -> 13-byte frames over local TCP -> sim_esp32 (the Rust
                      firmware's own logic, aav_spine_sim's virtual_esp32) -> the
                      actuator model -> Ravensim. esp32_loop:= is the bridge's
                      speed_loop.mode: pi (the default here) or open (the 2025-26 mapping)
                      legacy_impl:=rust (the default, aav_legacy) or python picks the
                      bridge's language. Like the car, it also runs the boot self-test
                      (actuators: the bridge's frames) and a battery stand-in (mock_battery)
                      esp32_impl:=rust only (17 Dec: the C++ in Python went); its page
                      has Controls, Measure and Tests at http://127.0.0.1:8766/bench
  ghost:=true        a pretend person only navigation sees (aav_ghost), for stopping tests
                      with nothing in the world: pixi run ghost ahead 10, pixi run ghost off.
                      Its own costmap layer and stop zone source: it only adds
                      (docs/ghost-obstacles.md)
  pads:=true         with world_peer: a controller on any computer, picked on the web
                      page's Drive tab, drives this car (aav_peer pad_link)
  world_peer:=true   the peer-to-peer world (aav_peer; docs/designs/2026-12-14_p2p-world.md):
                      world_link sends this car's body to the world domain 101 and brings the
                      others' in; sim_bodies places them in this Ravensim. world_range:=SUBNET
                      (LOCALHOST for a test on one computer), world_domain:=101. Off by default.
                      virtual_things:=true (with it): the others as virtual things, into
                      perception (their own stop zone source and costmap layer, a second
                      behaviour tracker, the MPC's circles) instead of this Ravensim
  actuator_model:=false  the old instant car instead of the actuator model (sim_adapter;
                      vehicle.yaml's actuators:), to compare the two
  actuators:="throttle_lag=0.3,drag=0.2"  the simulated car's own actuator numbers, over
                      vehicle.yaml's, while every driver still reads vehicle.yaml: a known
                      car for the hallway fits to find (car-test --hallway --sim, TODO 248)
  odometry:=car       the wheels as today's car reads them: the front ones' mean, no sign of
                      their own, no turn rate (with sensor_noise:=measured, in pulses too)
  wheel_noise:=0.05 wheel_slip:=0.02 noise_seed:=1  noisy, slipping wheels (Ravensim's;
                      0: off)
  body_springs:=true  the body on springs (vehicle.yaml's body_springs:): braking, speeding
                      up and turning pitch and roll the sensors; off by default, a flat body.
                      A vehicle file's path: its springs, every driver still reading
                      vehicle.yaml (RUN ALL's hidden car, tools/run_all.py)
  level_body:=true    the level body (aav_level_body, TODO 5c): the IMU's tilt as
                      base_link -> body -> body_lidar, voxel_map's cloud levelled with it;
                      the IMU's self-check on the watchdog (warn only). Off by default
  deskew:=true        voxel_map moves each lidar point to the cloud's stamp (a per-point
                      time field; Ravensim's lidar has none: no change). Off by default
  places:=true        the web page's Places tab, Hall, Lot and Campus (their tools run in
                      this repository); hall_scene:=hall; the Lab too, in maps/scenes/lab
                      unless lab:= names another folder
  lab:=maps/scenes/lab  the web page's Places tab, Lab (with on_stands:=true, as on the car):
                      steering calibration, pedal pulses, the room recorded and baked into
                      that folder; things takes the baked room out
  on_stands:=true     Ravensim's car starts on stands (on jacks): the rear wheels spin and
                      steer, the car stays put; pixi run jacks down lowers it (TODO 272).
                      speed_wheels:=front: the odometry reads the front wheels, as today's
                      car, so 0 on stands; free_wheel_mass:=20: kg the motor moves there
                      (vehicle.yaml free_wheel_mass, a guess; the bridge's pi loop reads it too)
  stands_twin:=true stands_publisher:=<node>  the virtual check of the stands model (the
                      digital twin, step 7; aav_stands): this car stands on its stands and
                      plays the real one, its wheels and lidar feeding the stands model,
                      which drives a twin on this world; the output mux's target is stands
                      (STANDS on every topic this car announces, and the interlock from
                      stands_publisher). NDT and lidar odometry off. Needs esp32:=false
                      spine:=false faults:=false. tools/stands_check.py drives it (CUJ 4)
  lag_scale:=2        the actuator model's throttle, brake and steering lags twice
                      vehicle.yaml's, while every driver still reads vehicle.yaml: how a
                      follower copes with a car slower than it was told (1.0: as written)
  speed_loop:=firm    the spine's speed loop profile the modelled car runs (default,
                      smooth, lqi, firm), and the one every model of the car assumes: the
                      path follower's (the MPC refuses lqi),
                      ego's trace and the behaviour planner's stopping
                      law (TODO 163). The real car's spine runs default
  speed_loop_model:=smooth  the loop every model of the car assumes, when it is not the
                      car's own: the car runs speed_loop:=, the models plan with this
                      (TODO 163: car firm, models smooth). Empty (the default): speed_loop's
  simulator:=ravensim  Ravensim, our own simulator in Rust (aav_simulator,
                      docs/own-simulator.md), the only one since Gazebo was removed (16 Nov):
                      the worlds, the lidar and radar by ray casting, the cameras by Bevy
                      (aav_sim_cameras), no window.
  camera_lockstep:=auto  Ravensim's clock waits for each camera's picture: auto when
                      tools/software_gl.sh draws them (no GPU), true or false
  clock_hz:=1000      Ravensim's /clock a second; every node on sim time wakes for each.
                      pixi run virtualcars sends 200: timers step in 5 ms, far less CPU
  graphics:=auto      how much the cameras draw: pretty (grain, a sky, haze, grass blades,
                      the season), simple (plain colours, as Gazebo drew); auto: pretty on
                      a GPU, simple in software. Every test and check pins simple
  season:=auto        the pretty pictures' season: christmas (snow, lights on the trees),
                      none; auto: Christmas from 25 Nov to 6 Jan. Tests pin none
  sun_time:=          the pretty pictures' sun where it is over Carleton then, an Ottawa
                      local time such as 2026-06-21T17:30 (Bevy's atmosphere draws the
                      sky from it); empty: the world's own sun

The empty and test_lot worlds render nothing, so they run headless anywhere, and the
camera's parts need world:=road. Every node runs on simulated time.
"""

import os
import sys

from aav_description import (car_file as car_files, cars, place as places, setups, stacks, vehicle,
                             watching)
from aav_description.lane_map import (check_lane_graph, check_lane_source,
                                      DEFAULT_LANE_GRAPH, DEFAULT_LANE_SOURCE,
                                      lanemap_folder)
from aav_sim_models import sources, worlds
from aav_spine_py import bridges
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare
import yaml

MAPS = {'empty': 'empty.yaml', 'test_lot': 'example_lot.yaml', 'road': 'empty.yaml',
        'lot': 'empty.yaml',   # RUN ALL's open lot (tools/lot_world.py)
        'proving_ground': 'proving_ground.yaml',   # the empty map, 100 m longer east (rung 5)
        worlds.CAMPUS: os.path.abspath(worlds.CAMPUS_MAP)}
DEFAULT_NDT_MAP = os.path.join('maps', 'ndt', 'test_lot.pcd')
# The worlds with an NDT map (pixi run ndt-map drive; pixi run campus): where NDT may run,
# and where ndt_ekf:=auto turns it on once the map is there.
NDT_WORLDS = ('test_lot', worlds.CAMPUS)


def campus_ndt_chunks(given, world, ndt_map):
    """
    Return ndt_chunks:= for NDT: '' for the whole map, else the chunks' folder.

    Empty (the default): the campus's chunks when pixi run campus made them and NDT is on
    the campus's own map (TODO 175: as good as the whole map, 15 Nov), else the whole map.
    off: the whole map. Anything else: that folder.
    """
    if given == 'off':
        return ''
    if given:
        return given
    chunks = worlds.CAMPUS_NDT_CHUNKS
    if (world == worlds.CAMPUS
            and os.path.abspath(ndt_map) == os.path.abspath(worlds.CAMPUS_NDT)
            and os.path.isfile(os.path.join(os.path.dirname(chunks), 'chunks.yaml'))):
        return chunks
    return ''


def map_stops_file(share, world, given):
    """
    Return the lanes.yaml whose stops the behaviour planner reads (map_stops:=), or ''.

    world (the default): this world's own lane map, '' if it has none; false or empty:
    none; else a lanes.yaml's path (which must be there).
    """
    given = (given or '').strip()
    if given.lower() in ('', 'false'):
        return ''
    if given != 'world':
        return worlds.lane_map_file(share, world, given)
    try:
        return worlds.lane_map_file(share, world, 'world')
    except ValueError:
        return ''


def detector_or_warning(root, platform=sys.platform, exists=os.path.exists):
    """
    Return why the detector can't run here ('' if it can), as a warning to print.

    The detector reads models/rf-detr-nano.onnx (a Mac: the .mlpackage first; not in git:
    pixi run get models, then tools/export_model.py --format onnx or coreml). Without it
    the virtual car still starts: the stop-sign watcher runs, sees nothing, and the map's
    stop lines still stop the car. detector.launch.py also checks ONNX Runtime's library
    on Linux, and says so if it is missing.
    """
    models = [os.path.join(root, m) for m in vehicle.detector_models('', platform)]
    if any(exists(m) for m in models):
        return ''
    return (f'perception:=true: no {" or ".join(models)}, so no detector (pixi run get '
            'models, then pixi run -e ml python3 tools/export_model.py --format onnx; '
            "docs/onnx.md). The stop-sign watcher runs and sees nothing; the map's stop "
            'lines still stop the car')


def campus_costmap_chunks(given, world):
    """
    Return costmap_chunks:= for navigation.launch.py: '' for the whole map, else a folder.

    off (or false): the whole map. auto (or true): the campus's chunks when pixi run
    campus made them, else the whole map (the test lot and the road world have none).
    Anything else: that folder.
    """
    given = given.strip()
    if given.lower() in ('', 'off', 'false'):
        return ''
    if given.lower() in ('auto', 'true'):
        chunks = worlds.CAMPUS_CHUNKS
        if world == worlds.CAMPUS and os.path.isfile(os.path.join(chunks, 'chunks.yaml')):
            return os.path.abspath(chunks)
        return ''
    return os.path.abspath(given)


# The detector's floor with things named: the things' name_still_vehicle_score (14 Dec).
NAMES_CONFIDENCE = '0.3'


# The parts that read the camera, so need a world that renders it.
def detector_labels(context, road_users):
    """
    Return the labels the detector keeps: stop signs, and the road users when asked.

    stop_sign_watcher needs only the stop sign (it picks it out itself). The things' names
    (things_names:=true) and camera_obstacles need the road users too: camera_obstacles.yaml's
    classes, as car.launch.py's stream_labels. Without them a parked car is never named
    (sim-check --parked-car, 12 Dec).
    """
    labels = ['stop sign']
    if road_users:
        path = os.path.join(FindPackageShare('aav_camera_obstacles').perform(context),
                            'config', 'camera_obstacles.yaml')
        with open(path) as f:
            classes = yaml.safe_load(f)['camera_obstacles']['ros__parameters']['classes']
        labels += [c for c in classes if c not in labels]
    return ','.join(labels)


CAMERA_PARTS = ('perception', 'camera_obstacles')


def voxel_map_on(word, lidar):
    """Whether the one voxel map feeds the costmap: empty is on wherever the lidar is drawn."""
    word = word.strip().lower()
    if word not in ('', 'true', 'false'):
        raise ValueError(f'voxel_map:={word}: empty, true or false')
    if word == 'true' and not lidar:
        raise ValueError('voxel_map:=true needs the lidar (lidar:=true, a world that draws it)')
    return lidar if word == '' else word == 'true'


def check_pose_source(word):
    """Return pose_source:= checked: gps (today's) or ndt (NDT leads, TODO 210)."""
    word = word.strip().lower()
    if word not in ('gps', 'ndt'):
        raise ValueError(f'pose_source:={word}: use gps or ndt')
    return word


def package_found(package):
    """Say if a package is built and installed here."""
    try:
        get_package_share_directory(package)
    except PackageNotFoundError:
        return False
    return True


def stands_check_topics(real_car):
    """
    Return the topics STANDS may come on in the virtual stands check (stands_twin:=true).

    The real car file's stands slots, and everything sim_adapter announces: there the
    simulator's car on its stands plays the real car, so its wheels and cameras are
    STANDS too (on the real car they are REAL).
    """
    everything = (sources.VEHICLE + sources.ALWAYS + sources.RENDERED + [sources.LIDAR])
    topics = car_files.stands_topics(real_car) + [t for _, t in everything]
    return ','.join(dict.fromkeys(topics))


def check_stands_twin(ndt, ndt_ekf, pose_ndt):
    """Refuse NDT with the stands model: its near lidar is a garage."""
    asked = [n for n, on in (('ndt:=true', ndt), ('ndt_ekf:=true', ndt_ekf == 'true'),
                             ('pose_source:=ndt', pose_ndt)) if on]
    if asked:
        raise ValueError(f'stands_twin:=true with {", ".join(asked)}: the stands model runs '
                         'without NDT')


def include(context, package, launch_file, **args):
    share = FindPackageShare(package).perform(context)
    return IncludeLaunchDescription(
        os.path.join(share, 'launch', launch_file),
        launch_arguments={k: str(v).lower() if isinstance(v, bool) else str(v)
                          for k, v in args.items()}.items())


# The switches a stack (stack:=, config/stacks.yaml) may set. Each is declared empty
# (stacks.CHOSEN: "the stack's choice"), so any value given by hand wins; with no stack,
# an empty one takes its fallback here (the champions': ours since Nav2 went, 17 Nov).
STACK_FALLBACK = {'tracker': vehicle.DEFAULT_TRACKER,
                  'planner': vehicle.DEFAULT_PLANNER, 'costmap': vehicle.DEFAULT_COSTMAP,
                  'navigator': vehicle.DEFAULT_NAVIGATOR, 'smoother': vehicle.DEFAULT_SMOOTHER,
                  'behaviour': 'false', 'ndt_ekf': vehicle.DEFAULT_NDT_EKF,
                  'planner_search': vehicle.PLANNER_SEARCHES[0],
                  'plan_smoothing': 'nav2', 'map_correction': 'slow',
                  'lane_pass_shape': '',
                  'lane_costs': 'false', 'lane_source': DEFAULT_LANE_SOURCE, 'lane_route': 'false',
                  'costmap_chunks': 'off', 'kerbs': 'false', 'things': 'false',
                  'lane_graph': DEFAULT_LANE_GRAPH,
                  'local_chunks': 'false', 'lane_pose': 'false'}


# The parts' switches a car file may set that are neither a stack's nor a set-up's,
# declared empty so one typed by hand wins; with neither, this fallback.
PART_FALLBACK = {'gps_part': 'real', 'imu_part': 'sim',
                 # RavenBody step 4: the lidar, radar and wheels slots.
                 'lidar': 'true', 'radar': 'true', 'wheels_part': 'sim',
                 # RavenBody step 9: the cameras' slot.
                 'cameras': 'true'}
# lidar:=real, cameras:=real: their arguments (part_real_sensors.launch.py's, which says what
# each means).
REAL_SENSORS = {'real_lidar_ip': '192.168.1.201', 'real_lidar_port': '2368',
                'real_lidar_height': '1.0', 'real_from': '0.8', 'real_to': '6.0',
                'real_width': '3.0', 'real_camera': '0', 'real_camera_view': '1.2',
                'real_lidar_from': '', 'real_camera_from': ''}
# Every switch a car file may set (car_file.check_switches).
CAR_FILE_SWITCHES = (*STACK_FALLBACK, *setups.FALLBACK, *PART_FALLBACK)

# Each level switch's options, for its help text (config/stacks.yaml).
LEVEL_OPTIONS = {level: tuple(stacks.load()['levels'][level]['options'])
                 for level in stacks.LEVEL_SWITCHES}


def launch_setup(context):
    def raw(name):
        return LaunchConfiguration(name).perform(context)

    # watch:=, trace:= (aav_watch): checked first; off sets nothing.
    watched = watching.from_configurations(context.launch_configurations)
    if watched:
        print(f'[sim.launch.py] watching ROS itself: {":=true ".join(watched)}:=true',
              flush=True)

    # Who's who (the digital twin, step 1): a virtual car only on 61-80, and only where no
    # other car is; checked before anything starts.
    car_file = raw('car_file').strip()
    if car_file:
        from aav_io_mux.domains import car_on
        car = cars.check_start(car_file, cars.VIRTUAL, cars.domain_from_env(os.environ),
                               car_on)
        print(f"[sim.launch.py] car '{car['name']}' ({car_file})", flush=True)
    # The car file's slots (step 2): each sets its switch, under one typed by hand and over
    # setup:= and stack:= (car_file.py).
    car_args = {}
    if car_file:
        the_car = car_files.load(car_file)
        car_args = car_files.arguments(the_car)
        car_files.check_switches(car_args, CAR_FILE_SWITCHES, 'sim.launch.py')
        print(f'[sim.launch.py] {car_files.describe(the_car)}', flush=True)

    # keeper:=true (step 3): the parts keeper starts the swappable slots' parts itself, from
    # the car file (car_file:=, else the default virtual one), so it can swap them.
    keeper = raw('keeper').strip().lower() == 'true'
    keeper_file = ''
    keeper_slots = []
    if keeper:
        keeper_file = os.path.abspath(car_file or car_files.default_path(cars.VIRTUAL))
        keeper_car = car_files.load(keeper_file)
        if keeper_car['kind'] != cars.VIRTUAL:
            raise ValueError(f'keeper:=true: {keeper_file} is a {keeper_car["kind"]} car; '
                             'only a virtual car swaps parts while it runs')
        keeper_slots = [name for name in car_files.KEEPER_SLOTS
                        if keeper_car['slots'].get(name, {}).get('launch')]

    # stack:= sets the switches in STACK_FALLBACK at once; one given by hand still wins.
    stack = raw('stack').strip().lower()
    league = stacks.load()
    levels = {level: raw(level) for level in stacks.LEVEL_SWITCHES}
    picked = stacks.resolve(league, stack, {n: raw(n) for n in STACK_FALLBACK},
                            STACK_FALLBACK, levels, car=car_args)
    print(f'[sim.launch.py] {stacks.describe(league, stack, levels)}', flush=True)

    # setup:= sets world:= and esp32:= at once; one given by hand still wins.
    setup = raw('setup')
    picked.update(setups.resolve(setup, {n: raw(n) for n in setups.FALLBACK}, car=car_args))
    picked.update(car_files.resolve({n: raw(n) for n in PART_FALLBACK}, car_args,
                                    PART_FALLBACK))
    print(f'[sim.launch.py] {setups.describe(setup, picked)}', flush=True)

    def arg(name):
        return picked[name] if name in picked else raw(name)

    # lidar:=from/<computer>: the real one that computer shares (the Garage, step 6).
    for slot, switch in (('lidar', 'real_lidar_from'), ('cameras', 'real_camera_from')):
        if arg(slot).startswith('from/'):
            picked[switch] = arg(slot).removeprefix('from/')
            picked[slot] = 'real'

    # The Lab page's folder: lab:=, or with places:=true maps/scenes/lab in this repository,
    # so every Places page is on in the simulator (14 Dec).
    root = os.environ.get('PIXI_PROJECT_ROOT', os.getcwd())
    lab_dir = (os.path.abspath(os.path.expanduser(arg('lab'))) if arg('lab')
               else os.path.join(root, 'maps', 'scenes', 'lab')
               if arg('places').lower() == 'true' else '')

    world = arg('world')
    maps = dict(MAPS)
    start_x, start_y, start_yaw = arg('start_x'), arg('start_y'), arg('start_yaw')
    ndt_map = arg('ndt_map')
    if worlds.is_world_file(world):
        # A twin (tools/twin_world.py, TODO 253): its own 2D map, NDT's points and start.
        worlds.world_file('', world)
        twin = worlds.twin(world)
        maps[world] = twin['map']
        if float(start_x) == 0.0 and float(start_y) == 0.0:
            start_x, start_y, start_yaw = (str(v) for v in twin['start'])
        if ndt_map == DEFAULT_NDT_MAP and twin['ndt']:
            ndt_map = twin['ndt']
    if world not in maps:
        raise ValueError(f"world:={world}: pick one of {sorted(MAPS)}, or a twin's .sdf")
    if world == worlds.CAMPUS:
        # Not on the world's origin unless someone asks: it's on a station shelter.
        worlds.world_file('', world)
        with open(worlds.CAMPUS_PLACE) as place:
            x, y, yaw = worlds.campus_spot(arg('spot'), place.read())
        if float(start_x) == 0.0 and float(start_y) == 0.0:
            start_x, start_y, start_yaw = str(x), str(y), str(yaw)
        if ndt_map == DEFAULT_NDT_MAP:
            ndt_map = worlds.CAMPUS_NDT
    ndt_chunks = campus_ndt_chunks(arg('ndt_chunks'), world, ndt_map)
    sim_speed = arg('sim_speed') or (worlds.CAMPUS_SPEED if world == worlds.CAMPUS else '')
    flag = {n: arg(n).lower() == 'true'
            for n in ('nav', 'teleop', 'perception', 'camera_obstacles', 'hud',
                      'map', 'reversing', 'watchdog', 'faults',
                      'ghost', 'plan_around', 'watch_hud', 'geofence', 'voxels',
                      'screen_cubes', 'behaviour', 'things', 'kerbs', 'lidar_group',
                      'world_peer', 'virtual_things', 'pads', 'nav_group', 'level_body', 'deskew')}
    if flag['virtual_things'] and not flag['world_peer']:
        raise ValueError('virtual_things:=true needs world_peer:=true: the world link '
                         'brings the virtual things in')
    if flag['pads'] and (flag['teleop'] or not flag['world_peer']):
        raise ValueError('pads:=true needs world_peer:=true (the pads are on the world '
                         "domain) and not teleop:=true (that is this computer's own pad)")
    lane = arg('lane').lower()
    if lane not in ('false', 'true'):
        raise ValueError(f'lane:={lane}: use true (the lane finder) or false')
    tracker = vehicle.check_tracker(arg('tracker'), flag['reversing'])
    # The simulated car's speed loop, and the one the followers', ego's and behaviour's
    # models assume: the car's own unless speed_loop_model:= says otherwise (TODO 163).
    speed_loop = vehicle.check_speed_loop(arg('speed_loop'))
    model_loop = vehicle.check_speed_loop_model(arg('speed_loop_model'), speed_loop,
                                                tracker if flag['nav'] else None)
    planner = vehicle.check_planner(arg('planner'))
    amcl = arg('amcl').lower() == 'true'
    # ndt_ekf: ekf_global takes NDT's pose, so NDT runs too. auto (the default since
    # 3 Dec): on where this world has its NDT map, decided below once the lidar is known.
    ndt_ekf_given = (arg('ndt_ekf').strip() or vehicle.DEFAULT_NDT_EKF).lower()
    # pose_source:=ndt: NDT leads ekf_global's pose, the GPS checks (TODO 210).
    pose_ndt = check_pose_source(arg('pose_source')) == 'ndt'
    truth_pose = arg('truth_pose').lower() == 'true'
    if truth_pose and (ndt_ekf_given == 'true' or pose_ndt):
        raise ValueError('truth_pose:=true has no ekf_global for ndt_ekf:=true or '
                         'pose_source:=ndt to feed')
    lane_pose = arg('lane_pose').lower() == 'true'
    # Picked by the stack (ours' pose level since 17 Nov), not by hand: only where it can run
    # (an ekf_global, a camera, a lane map; below).
    lane_pose_stack = raw('lane_pose').strip() == stacks.CHOSEN
    if truth_pose and lane_pose and lane_pose_stack:
        lane_pose = False
    if truth_pose and lane_pose:
        raise ValueError('truth_pose:=true has no ekf_global for lane_pose:=true to feed')
    # The virtual check of the stands model (the digital twin, step 7): this car on its
    # stands plays the real one, and the stands model drives a twin on the campus.
    stands_twin = arg('stands_twin').lower() == 'true'
    if stands_twin:
        check_stands_twin(arg('ndt').lower() == 'true', ndt_ekf_given, pose_ndt)
        ndt_ekf_given = 'false'
    models_share = FindPackageShare('aav_sim_models').perform(context)
    simulator = worlds.check_simulator(arg('simulator'))
    world_path = worlds.world_file(models_share, world)
    lane_map = worlds.lane_map_file(models_share, world, arg('lane_map').strip())
    # The lane layer (the lane layer plan): lanemap:= a tiles folder, or world (this
    # world's own: the road world's in git, the campus's tiles); with lane_graph:=lanemap
    # (the default since 22 Dec, step 9) and none given, the world's. Every lane part
    # reads it. None for the world (the test lot, the proving ground, the campus's tiles
    # made before the layer): lanes.yaml where there is one, else the lattice alone, said
    # in one line. Only lanemap:= typed by hand without a layer is refused.
    lanemap_arg = arg('lanemap').strip()
    lane_graph = check_lane_graph(arg('lane_graph'))
    lanemap_implied = not lanemap_arg and lane_graph == 'lanemap'
    if lanemap_implied:
        lanemap_arg = 'world'
    try:
        lanemap = worlds.lanemap_folder(models_share, world, lanemap_arg)
        if lanemap:
            lanemap = lanemap_folder(lanemap)
    except ValueError as e:
        if not lanemap_implied:
            raise
        print(f'[sim.launch.py] lane_graph:=lanemap, but no lane layer here ({e}): '
              + ('lanes.yaml' if lane_map or worlds.has_lane_map(models_share, world)
                 else 'the lattice alone'), flush=True)
        lanemap = ''
        lane_graph = 'lanes_yaml'
    # The map's stop lines (lanes.yaml's stops; the campus's from OpenStreetMap): the
    # behaviour planner stands 2 s at each on its way. world: this world's lane map, if
    # it has one; false (or empty): none.
    map_stops = map_stops_file(models_share, world, arg('map_stops'))
    # lane_costs: the lane map lane_map:= names, else the world's own, if it has one;
    # lane_source:=camera|both: the lane finder's lines too (TODO 264).
    lane_costs = ''
    lanes_on = arg('lane_costs').lower() == 'true'
    lane_source = check_lane_source(arg('lane_source')) if lanes_on else DEFAULT_LANE_SOURCE
    lane_camera = lane_source != 'map'
    if lanes_on and lane_source != 'camera':
        try:
            lane_costs = lane_map or worlds.lane_map_file(models_share, world, 'world')
        except ValueError as e:
            print(f'[sim.launch.py] lane_costs:=true, but no lane map here: {e}', flush=True)
    # lane_route (path:=lane): the lane map lane_map:= names, else the world's own.
    lane_route = ''
    if arg('lane_route').lower() == 'true':
        try:
            lane_route = lane_map or worlds.lane_map_file(models_share, world, 'world')
        except ValueError as e:
            print(f'[sim.launch.py] lane_route:=true, but no lane map here ({e}): '
                  'the lattice alone', flush=True)
    # The lidar and radar where the world has them; the cameras only where they're drawn.
    sensors = worlds.has_sensors(world_path)
    cameras = (worlds.has_cameras(world_path, simulator)
               and arg('cameras').lower() in ('true', 'real'))
    # cameras:=chase: only the chase camera, the picture to watch; the car's own are off.
    chase_only = (worlds.has_cameras(world_path, simulator)
                  and arg('cameras').lower() == 'chase')
    # lane_pose: the lane map lane_map:= names, else the world's own.
    pose_map = ''
    if lane_pose:
        try:
            pose_map = lane_map or worlds.lane_map_file(models_share, world, 'world')
        except ValueError:
            if not lane_pose_stack:
                raise
        if lane_pose_stack and not (pose_map and cameras):
            print("[sim.launch.py] the stack's lane_pose: off here (no camera or no lane "
                  'map)', flush=True)
            lane_pose, pose_map = False, ''
    # Each only where the world renders it, as ravensim.launch.py decides.
    radar = sensors and arg('radar').lower() == 'true'
    lidar = sensors and arg('lidar').lower() in ('true', 'real')
    # A real sensor on this virtual car (28 Dec): through Ravensim's own, same topics.
    real_lidar = arg('lidar').lower() == 'real'
    real_camera = arg('cameras').lower() == 'real'
    if (real_lidar and not lidar) or (real_camera and not cameras):
        raise ValueError(f'lidar:=real, cameras:=real: world:={world} draws none to add to '
                         '(use world:=road, test_lot or campus)')
    if (real_lidar or real_camera) and raw('faults').strip() == setups.CHOSEN:
        # The set-up's faults:=true (setup:=car) takes the place the real sensors need.
        flag['faults'] = False
    # A real camera names what a real lidar sees. One real and one virtual look at two
    # worlds: a real person's name would land on a virtual post (28 Dec), so no names.
    things_names = arg('things_names')
    if real_camera != real_lidar:
        things_names = 'false'
    elif real_camera and flag['things']:
        things_names = 'true'
    # The one voxel map feeds the local costmap wherever the lidar is drawn (the default
    # since 15 Dec); voxel_map:=false is the scan's, the baseline in docs/trials.md.
    flag['voxel_map'] = voxel_map_on(arg('voxel_map'), lidar)
    # Picked by the set-up (setup:=car), not by hand: only where a camera is drawn.
    if flag['perception'] and raw('perception').strip() == setups.CHOSEN and not cameras:
        print(f'[sim.launch.py] perception: off here (world:={world} draws no camera)',
              flush=True)
        flag['perception'] = False
    wanted = ([n for n in CAMERA_PARTS if flag[n]] + (['lane'] if lane == 'true' else [])
              + (['lane_pose'] if lane_pose else [])
              + ([f'lane_source:={lane_source}'] if lane_camera else []))
    if amcl and not (world == 'test_lot' and flag['nav'] and lidar):
        raise ValueError('amcl:=true needs world:=test_lot nav:=true lidar:=true: the only '
                         'world with a real map, and AMCL reads the lidar')
    if flag['things'] and raw('things').strip() == stacks.CHOSEN and not (lidar and flag['nav']):
        # Picked by the stack (ours' behaviour level), not by hand: only where it can run.
        flag['things'] = False
    if flag['things'] and not (lidar and flag['nav']):
        raise ValueError('things:=true needs the lidar and nav:=true (navigation.launch.py '
                         'starts it, with voxels)')
    if (flag['voxels'] or flag['screen_cubes']) and not lidar:
        raise ValueError('voxels:=true needs the lidar (lidar:=true, world:=road or test_lot): '
                         'the cubes come from it')
    # ndt_ekf:=auto: NDT into ekf_global where this world has its map (the lot's
    # maps/ndt/test_lot.pcd, the campus's guessed one), the GPS and the EKF alone elsewhere
    # (Ben, 3 Dec: "Yes, default with a map"). true and false given by hand win.
    ndt_blocked = ('no lidar' if not lidar
                   else 'truth_pose:=true has no ekf_global' if truth_pose else '')
    ndt_ekf, ndt_line = vehicle.check_ndt_ekf(
        ndt_ekf_given, ndt_map if world in NDT_WORLDS else '', os.path.isfile(ndt_map),
        f'world:={world}', ndt_blocked)
    print(f'[sim.launch.py] {ndt_line}', flush=True)
    ndt = arg('ndt').lower() == 'true' or ndt_ekf or pose_ndt
    if ndt and not (world in NDT_WORLDS and lidar):
        raise ValueError('ndt:=true (and ndt_ekf:=true) needs world:=test_lot or campus and '
                         'lidar:=true: the only worlds with '
                         'a lidar map (pixi run ndt-map drive), and NDT reads the lidar')
    if ndt and not os.path.isfile(ndt_map):
        raise ValueError(f'ndt:=true: no map at ndt_map:={ndt_map}. Make it with '
                         '`pixi run ndt-map drive`')
    if wanted and not cameras:
        raise ValueError(f'{", ".join(wanted)}: world:={world} has no camera with '
                         f'simulator:={simulator} cameras:={arg("cameras")}. Use '
                         'world:=road, test_lot or campus, and cameras:=true')
    nav_share = FindPackageShare('aav_navigation').perform(context)
    actions = [
        # Every node on simulated time, those in the included files too.
        SetParameter(name='use_sim_time', value=True),
        # watch:=true, trace:=true: every watched Rust node, the included files' too
        # (aav_watch; the safety locks aren't wired, so they ignore it).
        *[SetParameter(name=name, value=True) for name in watched],
        include(context, 'aav_sim_models', 'ravensim.launch.py', world=world,
                obstacle=arg('obstacle'), gps_part=arg('gps_part'),
                gps_announce_delay=arg('gps_announce_delay'),
                keeper_slots=','.join(s for s in keeper_slots if s in ('gps', 'imu')),
                # Physics and sensor parts, step 1: the IMU's slot, and plain or the car
                # file's sensor components (its imu_model.<key>:= typed by hand too).
                imu_part=arg('imu_part'),
                sensor_noise=car_files.check_profile(arg('sensor_noise')),
                car_file=os.path.abspath(car_file) if car_file else '',
                **{f'{car_files.IMU_PREFIX}{k}': v for k, v in
                   car_files.typed_imu_model(context.launch_configurations).items()},
                # Step 2: the GPS model's gps_model.<key>:= typed by hand.
                **{f'{car_files.GPS_PREFIX}{k}': v for k, v in
                   car_files.typed_gps_model(context.launch_configurations).items()},
                start_x=start_x, start_y=start_y, start_yaw=start_yaw,
                # The ESP32 stand-in's cap follows ego's top speed (sim_speed:=).
                esp32_sim_speed=sim_speed,
                lidar=arg('lidar'), radar=arg('radar'), chase_camera=arg('chase_camera'),
                wheels_part=arg('wheels_part'),
                cameras=('chase' if chase_only else 'real' if real_camera
                         else str(cameras).lower()),
                actuator_model=arg('actuator_model'), speed_loop=speed_loop,
                payload=arg('payload'), adaptive_brake=arg('adaptive_brake'),
                lag_scale=arg('lag_scale'), actuators=arg('actuators'),
                wheel_noise=arg('wheel_noise'), wheel_slip=arg('wheel_slip'),
                odometry=arg('odometry'),
                body_springs=arg('body_springs'),
                on_stands=arg('on_stands'), speed_wheels=arg('speed_wheels'),
                stands_twin=str(stands_twin).lower(),
                free_wheel_mass=arg('free_wheel_mass'),
                noise_seed=arg('noise_seed'),
                faults=flag['faults'],
                spine=arg('spine'), arm=arg('arm'), bridge=arg('bridge'),
                rc_pad=arg('rc_pad'), rc_pad_mode=arg('rc_pad_mode'),
                arm_when_open_impl=vehicle.check_arm_when_open_impl(
                    arg('arm_when_open_impl')),
                esp32=arg('esp32'), esp32_loop=arg('esp32_loop'),
                esp32_arm=arg('esp32_arm'), esp32_impl=arg('esp32_impl'),
                esp32_status_port=arg('esp32_status_port'),
                legacy_impl=vehicle.check_legacy_impl(arg('legacy_impl')),
                camera_lockstep=arg('camera_lockstep'), graphics=arg('graphics'),
                real_time_factor=arg('real_time_factor'), clock_hz=arg('clock_hz'),
                season=arg('season'), sun_time=arg('sun_time')),
        include(context, 'aav_command_mux', 'mux.launch.py', use_sim_time='true',
                sensor_lock=flag['watchdog'], geofence_lock=flag['geofence'],
                # The guard runs in navigation, wherever its stop zone does (below).
                programs_lock=bool(flag['nav'] and (radar or lidar or flag['ghost']
                                                    or flag['virtual_things']))),
        # behaviour:=true: the road ahead's writer runs, so ego holds navigation to it. Its writer
        # runs inside navigation: with nav:=false there is no road ahead, and ego held the
        # point driver at 0 for ever waiting for one (TODO 94, 15 Nov).
        include(context, 'aav_ego', 'ego.launch.py', use_sim_time='true',
                sim_max_speed=sim_speed,
                road_ahead=str(flag['behaviour'] and flag['nav']).lower(),
                car_command=str(vehicle.check_car_command(arg('car_command'))
                                and flag['nav']).lower(),
                ego_impl=vehicle.check_ego_impl(arg('ego_impl')),
                # The models' speed loop: the car's unless told (TODO 163).
                speed_loop=model_loop),
        # ego's commands go to Ravensim (sim_adapter, or spine_bridge with spine:=true)
        # only while every source is SIM (aav_io_mux).
        include(context, 'aav_io_mux', 'io_mux.launch.py',
                **({'target': 'stands', 'source': '',
                    'stands_topics': stands_check_topics(
                        car_files.load(car_files.default_path('real'))),
                    'stands_publisher': arg('stands_publisher').strip()}
                   if stands_twin else {'target': 'sim', 'source': 'sim'}),
                io_mux_impl=vehicle.check_io_mux_impl(arg('io_mux_impl')),
                **({'screens': arg('watch_screens')} if arg('watch_screens') else {})),
        # sim_speed:= past the scripted driver's own 2 m/s: it may be asked for that too.
        include(context, 'aav_scripted', 'scripted.launch.py', use_sim_time='true',
                **({'scripted_max_speed': str(max(2.0, float(sim_speed)))} if sim_speed else {})),
        include(context, 'aav_drive_to_point', 'drive_to_point.launch.py', use_sim_time='true',
                watchdog=arg('watchdog'), drive_by_wheels='true',
                drive_to_point_impl=vehicle.check_drive_to_point_impl(
                    arg('drive_to_point_impl'))),
        # Only the IMU filter: Ravensim stands in for the drivers.
        Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
             name='imu_filter_madgwick',
             parameters=[os.path.join(FindPackageShare('aav_sensors').perform(context),
                                      'config', 'imu_filter.yaml'), {'use_sim_time': True}],
             remappings=[('imu/data_raw', '/sensors/imu/data_raw'),
                         ('imu/data', '/sensors/imu/data')]),
        include(context, 'aav_localization', 'localization.launch.py', use_sim_time='true',
                ndt_ekf=str(ndt_ekf).lower(),
                pose_source='ndt' if pose_ndt else 'gps', ndt_gate=arg('ndt_gate'),
                pose_trust_score=(worlds.CAMPUS_POSE_TRUST
                                  if pose_ndt and world == worlds.CAMPUS else ''),
                global_ekf=str(not truth_pose).lower(),
                gps_cov_scale=arg('gps_cov_scale'),
                start_yaw_sigma=arg('start_yaw_sigma'),
                lane_pose=str(lane_pose).lower(), lane_map=pose_map, lanemap=lanemap,
                lane_pose_impl=vehicle.check_lane_pose_impl(arg('lane_pose_impl')),
                localization_health_impl=vehicle.check_localization_health_impl(
                    arg('localization_health_impl'))),
    ]
    if truth_pose:
        # The wiggle's first test: the truth as the pose, in ekf_global's place.
        actions.append(Node(package='aav_sim_models', executable='truth_localizer',
                            name='truth_localizer', parameters=[{'use_sim_time': True}]))
    # What this run uses, in words, for the cockpit's Algorithms table (aav_run_info).
    profile = f'sim world:={world}'
    actions.append(Node(package='aav_run_info', executable='run_info', name='run_info',
                        parameters=[{'use_sim_time': True, 'profile': profile,
                                     'nav': flag['nav'], 'planner': planner,
                                     'tracker': tracker,
                                     'lidar': lidar, 'radar': radar,
                                     'voxels': flag['voxels'], 'amcl': amcl, 'ndt': ndt,
                                     'ndt_ekf': ndt_ekf,
                                     'virtual_things': flag['virtual_things']}]))
    if real_lidar or real_camera:
        actions.append(include(context, 'aav_sim_models', 'part_real_sensors.launch.py',
                               real_lidar_on=real_lidar, real_camera_on=real_camera,
                               world_range=arg('world_range'),
                               world_domain=arg('world_domain'),
                               **{name: arg(name) for name in REAL_SENSORS}))
    if car_file:
        actions.append(Node(package='aav_parts', executable='car_announcer',
                            name='car_announcer',
                            parameters=[{'car_file': os.path.abspath(car_file),
                                         # One publisher on /system/parts: the keeper's
                                         # when it runs.
                                         'parts': not keeper}]))
    # lidar_group:=true (the default): radar_clusters joins the lidar group in navigation
    # (navigation.launch.py radar_clusters:=true), alone where no lidar node runs.
    lidar_group = flag['lidar_group']
    radar_in_nav = radar and flag['nav'] and lidar_group
    if radar and not radar_in_nav:
        # The radar stand-in, as the bench's: few points per object, so small clusters.
        actions.append(include(context, 'aav_radar_clusters', 'radar_clusters.launch.py',
                               minimum_points='5'))
    if flag['nav']:
        # Where the world renders the radar and the lidar, our local costmap reads them,
        # and the stop zone guards navigation's commands, as on a car with them.
        actions.append(include(context, 'aav_navigation', 'navigation.launch.py',
                               use_sim_time='true',
                               keeper_slots=','.join(s for s in keeper_slots
                                                     if s == 'follower'),
                               map=os.path.join(nav_share, 'maps', maps[world]),
                               radar=radar, lidar=lidar, ghost=flag['ghost'],
                               virtual_things=flag['virtual_things'],
                               voxels=flag['voxels'], kerbs=flag['kerbs'],
                               voxel_map=flag['voxel_map'], nav_group=flag['nav_group'],
                               level_body=flag['level_body'], deskew=flag['deskew'],
                               lidar_group=str(lidar_group).lower(),
                               radar_clusters=str(radar_in_nav).lower(),
                               radar_minimum_points='5',
                               screen_cubes=flag['screen_cubes'],
                               voxels_impl=vehicle.check_voxels_impl(arg('voxels_impl')),
                               lidar_impl=vehicle.check_lidar_impl(arg('lidar_impl')),
                               things_impl=vehicle.check_things_impl(arg('things_impl')),
                               stop_hold_impl=vehicle.check_stop_hold_impl(
                                   arg('stop_hold_impl')),
                               cube_floor=(worlds.CAMPUS_CUBE_FLOOR
                                           if world == worlds.CAMPUS and not flag['voxels']
                                           else ''),
                               stop_zone=(radar or lidar or flag['ghost']
                                          or flag['virtual_things']),
                               camera_obstacles=flag['camera_obstacles'],
                               max_speed=arg('nav_speed') or sim_speed,
                               reversing=str(flag['reversing']).lower(),
                               tracker=tracker, planner=planner,
                               costmap=vehicle.check_costmap(arg('costmap')),
                               navigator=vehicle.check_navigator(arg('navigator')),
                               smoother=vehicle.check_smoother(arg('smoother')),
                               lattice_headings=arg('lattice_headings'),
                               plan_smoothing=vehicle.check_plan_smoothing(
                                   arg('plan_smoothing')),
                               mpc_corridor=arg('mpc_corridor'),
                               lidar_memory=arg('lidar_memory'),
                               global_window=arg('global_window'),
                               costmap_chunks=campus_costmap_chunks(arg('costmap_chunks'),
                                                                    world),
                               things_background=arg('things_background'),
                               things_background_below=arg('things_background_below'),
                               things_background_chunks=os.path.abspath(
                                   arg('things_background_chunks'))
                               if arg('things_background_chunks') else '',
                               things_names=things_names,
                               # The web page's Lab: its baked room is not things. Only in the
                               # Lab: on the road, what stood where a lab wall is was hidden
                               # (29 Dec; places:=true alone turned it on).
                               things_scene=(os.path.join(lab_dir, 'scene.yaml')
                                             if arg('lab') or arg('on_stands').lower() == 'true'
                                             else ''),
                               planner_search=arg('planner_search'),
                               amcl=amcl, amcl_x=start_x, amcl_y=start_y,
                               amcl_impl=vehicle.check_amcl_impl(arg('amcl_impl')),
                               amcl_yaw=start_yaw,
                               # The test lot's map for AMCL: finer, outlines only
                               # (maps/README.md). AMCL runs only in the test lot.
                               amcl_map=(os.path.join(nav_share, 'maps',
                                                      'example_lot_amcl.yaml')
                                         if amcl else ''),
                               plan_around=str(flag['plan_around']).lower(),
                               replan_hz=arg('replan_hz'),
                               replan_from=vehicle.check_replan_from(arg('replan_from')),
                               goal_snap=vehicle.check_goal_snap(arg('goal_snap')),
                               stop_box_check=str(
                                   arg('stop_box_check').lower() != 'false').lower(),
                               car_command=str(vehicle.check_car_command(
                                   arg('car_command'))).lower(),
                               trajectory=str(arg('trajectory').lower() == 'true').lower(),
                               reference=vehicle.check_reference(arg('reference')),
                               map_correction=arg('map_correction'),
                               behaviour=str(flag['behaviour']).lower(),
                               behaviour_impl=vehicle.check_behaviour_impl(
                                   arg('behaviour_impl')),
                               things=str(flag['things']).lower(),
                               people=arg('people'),
                               lane_map=lane_map, lane_costs=lane_costs,
                               map_stops=map_stops,
                               lane_source=lane_source,
                               # Every model of the car: the car's loop unless told (TODO 163).
                               speed_loop=model_loop,
                               lane_route=lane_route, lane_pass=arg('lane_pass'),
                               lane_corners=arg('lane_corners'),
                               lane_pass_shape=arg('lane_pass_shape'),
                               lane_graph=lane_graph,
                               lanemap=lanemap,
                               local_chunks=arg('local_chunks')))
    if ndt:
        # Scored only (measure controllers --ndt), unless ndt_ekf is on (auto with a map,
        # or true): then ekf_global reads its pose (measure controllers --ndt-ekf scores
        # the difference).
        here = ({'ndt_min_score': worlds.CAMPUS_NDT_MIN_SCORE,
                 'ndt_min_height': worlds.CAMPUS_NDT_FLOOR} if world == worlds.CAMPUS else {})
        if arg('ndt_min_score').strip():
            # Typed by hand: wins over the world's (a challenger's floor, 6 Dec).
            here['ndt_min_score'] = str(float(arg('ndt_min_score')))
        # NDT's cubes from the voxels/ layer beside the chunks, where it was baked (the
        # default since 15 Dec, Ben: "not worried about breaking things"); else, or with
        # ndt_cubes:=pcd, from the chunks' points. ndt.launch.py checks.
        cubes = arg('ndt_cubes').strip().lower() or (
            'voxels' if ndt_chunks and os.path.isdir(
                os.path.join(os.path.dirname(ndt_chunks), 'voxels')) else '')
        if cubes:
            here['ndt_cubes'] = cubes
        actions.append(include(context, 'aav_ndt', 'ndt.launch.py', use_sim_time='true',
                               ndt_map=ndt_map, ndt_chunks=ndt_chunks,
                               ndt_x=start_x, ndt_y=start_y,
                               ndt_yaw=start_yaw, **here))
    if flag['level_body']:
        # The level body (TODO 5c): the IMU's tilt as base_link -> body -> body_lidar, for
        # voxel_map. Ravensim's IMU is no Yahboom (no 10 Hz line, no lag): its self-check
        # judges the run against itself only, and the frames carry no lag.
        actions.append(Node(package='aav_level_body', executable='level_body',
                            name='level_body',
                            parameters=[{'use_sim_time': True, 'model_checks': False,
                                         'imu_lag': 0.0}]))
    if flag['watchdog']:
        # What this world has, and the camera only where something reads it: watching it
        # costs one more stream of pictures.
        camera = cameras and (flag['perception'] or flag['camera_obstacles'] or lane != 'false'
                              or lane_pose or lane_camera or flag['faults'])
        # NDT leading: the GPS's checks warn only, pose_check's HOLD stops (TODO 210).
        gps = ['gps_check', 'pose_check'] if pose_ndt else ['gps']
        if not pose_ndt and vehicle.ndt_watched(ndt_ekf, True):
            gps.append('pose_check')   # apart, they stop the car (the audit's A19)
        inputs = (['odom', 'imu'] + gps + ['local', 'global'] + (['camera'] if camera else [])
                  + (['radar'] if radar else [])
                  # The roof lidar, where this world has one (TODO 246's step 5e): the stop
                  # zone and the costmap see through it, so a dead one stops, as the camera.
                  + (['lidar'] if lidar else [])
                  # The steering asked against measured (TODO 207): the adapter or
                  # spine_bridge publishes it; not checked yet with the ESP32 in the loop.
                  + ([] if arg('esp32').lower() == 'true' else ['steering'])
                  # Ego's speed against the wheels' (TODO 207): a stuck throttle.
                  + ['speed']
                  + (['hud'] if flag['hud'] or flag['watch_hud'] else [])
                  # The level body's self-check: warn only (TODO 5c).
                  + (['status_level_body'] if flag['level_body'] else [])
                  + our_nodes(nav=flag['nav'], costmap=vehicle.check_costmap(arg('costmap')),
                              planner=planner, tracker=tracker,
                              navigator=vehicle.check_navigator(arg('navigator')),
                              smoother=vehicle.check_smoother(arg('smoother')),
                              behaviour=flag['behaviour'],
                              cubes=(flag['voxels'] or flag['screen_cubes']
                                     or flag['things'] or (flag['kerbs'] and lidar)),
                              things=flag['things']))
        actions.append(include(context, 'aav_safety', 'watchdog.launch.py',
                               inputs=','.join(inputs), use_sim_time='true',
                               # Ravensim's car on its stands (on_stands:=true, pixi run
                               # jacks): sim_adapter beats the interlock as the hardware
                               # does, and the wheels' cross check pauses there, as on the car.
                               stands_topic='/safety/stands', stands_max_age='0.3',
                               watchdog_impl=vehicle.check_watchdog_impl(
                                   arg('watchdog_impl'))))
    # The goal leash (TODO 116): a laptop driver (aav_language) that goes quiet loses its
    # goals, as on the car. Does nothing until the language driver beats.
    actions.append(Node(package=vehicle.GOAL_LEASH_IMPLS[
                            vehicle.check_goal_leash_impl(arg('goal_leash_impl'))],
                        executable='goal_leash', name='goal_leash',
                        parameters=[{'use_sim_time': True}]))
    if flag['geofence']:
        actions.append(include(context, 'aav_safety', 'geofence.launch.py',
                               backend=('spine' if arg('spine').lower() == 'true' else
                                        'sim_esp32' if arg('esp32').lower() == 'true'
                                        else 'sim'),
                               radius=fence_radius(arg('geofence_radius'), world),
                               centre_x=start_x,
                               centre_y=start_y, max_speed=sim_speed,
                               fix_topic=('/localization/pose_check/fix' if pose_ndt
                                          else '/localization/gps/odom'),
                               geofence_impl=vehicle.check_geofence_impl(
                                   arg('geofence_impl')),
                               use_sim_time='true'))
    if arg('esp32').lower() == 'true':
        # Today's car in the loop runs what the car runs beside its mux (car.launch.py), so
        # Ravensim gives the screens every topic the car does (docs/wrap-up.md, step 1):
        # the boot self-test, judging the UART bridge's frames as on the car ('link'),
        # and the bench's battery stand-in (the car's Victron part is optional), saying SIM.
        locks = ([lock for lock, on in (('watchdog', flag['watchdog']),
                                        ('geofence', flag['geofence'])) if on]
                 + ['output_gate']
                 + (['stop_zone'] if flag['nav'] and (radar or lidar or flag['ghost']
                                                      or flag['virtual_things'])
                    else []))
        actions += [
            include(context, 'aav_self_test', 'self_test.launch.py', use_sim_time='true',
                    self_test_actuators='link', self_test_locks=','.join(locks),
                    self_test_clocks='imu,odom,gps'),
            # Rust (aav_sim_nodes): the namespace lets this dict win over bench.yaml.
            Node(package='aav_sim_nodes', executable='mock_battery', name='mock_battery',
                 namespace='/',
                 parameters=[os.path.join(get_package_share_directory('aav_bench'),
                                          'config', 'bench.yaml'),
                             {'use_sim_time': True, 'source': 'sim'}]),
        ]
    if arg('web').lower() == 'true' and not package_found('aav_hud'):
        # The car's own build skips aav_hud (tools/car_install.sh), so nothing may depend
        # on it: without it, the simulator runs with no web page and says so.
        actions.append(LogInfo(msg='web:=true, but aav_hud is not built: no web page'))
    elif arg('web').lower() == 'true':
        # The Orin's web page, as on the car (docs/designs/2026-11-27_web-screens.md): it
        # reads the simulated ESP32's lines straight from it, as it will the board's.
        actions.append(include(
            context, 'aav_hud', 'web.launch.py', use_sim_time='true',
            profile='virtual' if setup.strip().lower() == setups.CAR else 'sim',
            # The Drive tab (D1): on in the simulator, so GO from the page drives Ravensim.
            drive=arg('web_drive'),
            port=arg('web_port'),
            # The Places tab's Lab page (a virtual car on stands: on_stands:=true).
            lab=lab_dir,
            stands=arg('on_stands'),
            # The Places tab's Hall, Lot and Campus (a simulator: the held moves need no
            # hall:=, SIM is allowed).
            places=root if arg('places').lower() == 'true' else '',
            hall_scene=arg('hall_scene'),
            # A virtual car's place is its world (T4): another is picked by starting it in
            # another world, through the Garage that started it (tools/virtualcar.py).
            place=places.for_the_page(
                {worlds.CAMPUS: 'campus', 'test_lot': 'lot'}.get(world, ''), 'world',
                {'ndt': (ndt_chunks or ndt_map) if ndt else '',
                 'occupancy': os.path.join(nav_share, 'maps', maps[world])
                 if flag['nav'] else '',
                 'amcl': os.path.join(nav_share, 'maps', 'example_lot_amcl.yaml')
                 if amcl else '',
                 'lanes': (lanemap or lane_map) if flag['behaviour'] and flag['nav']
                 else (lanemap or pose_map) if lane_pose else ''},
                restart=os.environ.get('AAV_GARAGE_CAR', ''), maps=os.path.join(root, 'maps')),
            # No cameras (cameras:=false): the Nodes tab doesn't call them missing.
            cameras=str(cameras).lower(),
            # The Parts tab's swap buttons: with the keeper, unless web_parts says.
            parts=str(arg('web_parts').strip().lower() == 'true' if arg('web_parts').strip()
                      else keeper).lower(),
            esp32=(f"ws://127.0.0.1:{arg('esp32_status_port')}/ws"
                   if arg('esp32').lower() == 'true' else '')))
    if flag['teleop'] or flag['pads']:
        # With pads, pad_link says the stick (the controller picked on the page).
        actions.append(include(context, 'aav_teleop', 'teleop.launch.py', use_sim_time='true',
                               joy_device=str(flag['teleop']).lower(),
                               joy_teleop=vehicle.check_joy_teleop(arg('joy_teleop'))))
    if flag['perception']:
        detector_impl = vehicle.check_detector_impl(arg('detector_impl'))
        why = detector_or_warning(os.environ.get('PIXI_PROJECT_ROOT', os.getcwd()))
        if why:
            print(f'[sim.launch.py] WARNING {why}', flush=True)
        else:
            names = flag['things'] and things_names.lower() == 'true'
            actions.append(include(context, 'aav_detector', 'detector.launch.py',
                                   labels=detector_labels(context, names or real_camera
                                                          or flag['camera_obstacles']),
                                   use_sim_time='true',
                                   # Named things (14 Dec): the weak vehicle boxes too, for
                                   # a still thing (things' name_still_vehicle_score); the
                                   # stop sign watcher and camera_obstacles keep 0.5.
                                   confidence=NAMES_CONFIDENCE if names else '0.5',
                                   detector_impl=detector_impl))
        actions += [
            # With things named (TODO 192), the lidar gives the stop sign's distance.
            Node(package=vehicle.STOP_SIGN_IMPLS[
                     vehicle.check_stop_sign_impl(arg('stop_sign_impl'))],
                 executable='stop_sign_watcher', name='stop_sign_watcher',
                 parameters=[{'use_sim_time': True,
                              'lidar_distance': flag['things']
                              and things_names.lower() == 'true'}]),
        ]
    if flag['camera_obstacles']:
        actions.append(Node(package='aav_camera_obstacles', executable='camera_obstacles',
                            name='camera_obstacles', namespace='/',
                            parameters=[os.path.join(FindPackageShare('aav_camera_obstacles')
                                                     .perform(context), 'config',
                                                     'camera_obstacles.yaml'),
                                        {'use_sim_time': True}]))
    if lane == 'true' or lane_pose or lane_camera:
        actions.append(include(
            context, 'aav_lane_finder', 'lane_finder.launch.py',
            lane_finder_impl=vehicle.check_lane_finder_impl(arg('lane_finder_impl'))))
    if flag['hud']:
        actions.append(include(context, 'aav_hud', 'hud.launch.py'))
    if flag['map']:
        actions.append(include(context, 'aav_hud', 'map.launch.py'))
    if flag['world_peer']:
        # The peer-to-peer world: this car's own door to it (aav_peer), off by default.
        named = car_files.load(car_file) if car_file else None
        actions.append(include(
            context, 'aav_peer', 'world_peer.launch.py', car_kind='virtual',
            car_name=named['name'] if named else 'sim',
            colour=named['colour'] if named else '#3cb44b',
            world=world_path,
            world_peers=','.join(named['world']['peers']) if named else '',
            world_range=arg('world_range'), world_domain=arg('world_domain'),
            # virtual_things:=true: the others go into perception instead of this
            # Ravensim, so the real car's path runs on a laptop.
            sim_bodies=str(not flag['virtual_things']).lower(),
            virtual_things=str(flag['virtual_things']).lower(),
            pads=str(flag['pads']).lower(), use_sim_time='true'))
    if stands_twin:
        # The stands model on this car's wheels, on the simulated clock, from where this
        # car stands; its far points from this world.
        actions.append(include(context, 'aav_stands', 'stands.launch.py', use_sim_time='true',
                               world=world_path, start_x=start_x, start_y=start_y,
                               start_yaw=start_yaw))
    if keeper:
        # Last: the included launches have left their keeper slots' arguments by now.
        actions.append(OpaqueFunction(function=keeper_node,
                                      args=[keeper_file, keeper_slots, watched]))
    return actions


def keeper_node(context, keeper_file, slots, watched=()):
    """
    Return the parts keeper, given each slot the included launches left to it.

    Each launch that leaves a slot (ravensim.launch.py the gps, navigation.launch.py the
    follower) sets keeper_part_<slot> to its part launch's arguments (car_file.py). Its
    parts run as their own launches, out of SetParameter's reach: watch:= and trace:= go
    with their arguments.
    """
    entries = []
    for slot in slots:
        text = context.launch_configurations.get(car_files.keeper_key(slot))
        if text is not None:
            entries += car_files.keeper_entries(slot, text)
    held = sorted({e.split(' ', 1)[0] for e in entries})
    entries += watching.keeper_entries(held, list(watched))
    if not entries:
        print('[sim.launch.py] keeper:=true, but no slot here for it to hold (nav:=false?)',
              flush=True)
        return []
    print(f'[sim.launch.py] the parts keeper holds {", ".join(held)} ({keeper_file})',
          flush=True)
    return [Node(package='aav_parts', executable='parts_keeper', name='parts_keeper',
                 output='screen',
                 parameters=[{'car_file': keeper_file, 'arguments': entries}])]


# m: the geofence's circle when geofence_radius is empty. On the campus 200 m held the car
# at a junction 197 m from the start, half way round a tour (15 Nov).
FENCE_RADIUS = 200.0
CAMPUS_FENCE_RADIUS = 600.0


def fence_radius(given, world):
    """Return the geofence's radius as text: the one given, else by the world."""
    if given.strip():
        return given.strip()
    return str(CAMPUS_FENCE_RADIUS if world == worlds.CAMPUS else FENCE_RADIUS)


def our_nodes(nav, costmap, planner, tracker, navigator, smoother, behaviour, cubes,
              things):
    """
    Return the watchdog's node inputs for our own nodes this launch starts (TODO 180).

    Ben, 14 Nov: the watchdog warns about our nodes, warn only. The names are
    config/sensor_watchdog.yaml's node_* inputs; ego and look_ahead always run. And
    (Ben, 18 Nov, TODO 171) the status_* inputs: the same nodes in their own words, on
    their status topics, warn only too.
    """
    names = ['node_ego', 'node_look_ahead']
    if nav:
        names += [name for name, on in (
            ('node_costmap', costmap == 'own'), ('node_planner', planner == 'own'),
            ('node_navigator', navigator == 'own'),
            ('node_mpc', tracker == 'mpc'),
            ('node_smoother', smoother == 'own'), ('node_behaviour', behaviour),
            ('node_voxels', cubes), ('node_things', things),
            ('status_costmap_local', costmap == 'own'),
            ('status_costmap_global', costmap == 'own'),
            ('status_planner', planner == 'own'),
            ('status_navigator', navigator == 'own'),
            ('status_mpc', tracker == 'mpc')) if on]
    return names


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('stack', default_value=stacks.DEFAULT,
                              description='the league (config/stacks.yaml): ours (the '
                              'default), best or car sets the planner, path '
                              'follower, costmap, navigator, smoother, behaviour and pose '
                              'at once; a switch given by hand still wins. Empty: every '
                              "switch as given, else the champions'"),
        *[DeclareLaunchArgument(level, default_value=stacks.CHOSEN,
                                description=f'the {level} level by its league name '
                                f'(config/stacks.yaml: {", ".join(options)}), over the '
                                "stack's pick; a single switch given by hand still wins. "
                                "Empty: the stack's choice")
          for level, options in LEVEL_OPTIONS.items()],
        DeclareLaunchArgument('setup', default_value=setups.NONE,
                              description='a named set-up (aav_description setups.py): car '
                                          "(pixi run virtualcar's: world:=road esp32:=true, the "
                                          'virtual car). Empty: each switch its own default'),
        DeclareLaunchArgument('keeper', default_value='false',
                              description='true: the parts keeper (aav_parts) starts the '
                                          'gps and follower parts itself and swaps them on '
                                          '/system/swap_part (a virtual car; the car file, '
                                          'or the default virtual one). false: as before'),
        DeclareLaunchArgument('gps_announce_delay', default_value='0.0',
                              description='s before the simulated GPS announces itself '
                                          '(a test: a part that announces late)'),
        DeclareLaunchArgument('web_port', default_value='8780',
                              description="with web: the web page's HTTP port"),
        DeclareLaunchArgument('web_parts', default_value='',
                              description="with web: true, the Parts tab's swap buttons "
                                          '(a virtual car only); empty: with keeper:=true'),
        DeclareLaunchArgument('car_file', default_value='',
                              description='a virtual car file (the digital twin): check the '
                                          'domain (61-80, no other car there) and say who '
                                          'this car is on /system/car; empty: neither, as '
                                          'before'),
        DeclareLaunchArgument('world', default_value=setups.CHOSEN,
                              description='empty, test_lot, road, campus or a twin .sdf. '
                                          "Empty: the set-up's choice, else empty"),
        DeclareLaunchArgument('nav', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='false',
                              description='true if a joystick is plugged into this computer'),
        DeclareLaunchArgument('joy_teleop', default_value=vehicle.DEFAULT_JOY_TELEOP,
                              description="the joystick's driver: stock (teleop_twist_joy, "
                                          'the default) or ackermann (aav_joy_teleop: the '
                                          "stick the wheels' angle, and /drivers/joy/car_cmd)"),
        DeclareLaunchArgument('perception', default_value=setups.CHOSEN,
                              description='the object detector and the stop-sign watcher (the ml '
                                          'environment; world:=road)'),
        DeclareLaunchArgument('lane', default_value='false',
                              description='true: the lane finder, on '
                                          '/perception/lane/geometry (world:=road, campus)'),
        DeclareLaunchArgument('camera_obstacles', default_value='false',
                              description="the detectors' boxes into the local costmap "
                                          '(world:=road)'),
        DeclareLaunchArgument('hud', default_value='false',
                              description='the HUD window (aav_hud); needs a screen'),
        DeclareLaunchArgument('map', default_value='false',
                              description="the big screen's map window (aav_hud); "
                                          'needs a screen'),
        DeclareLaunchArgument('gps_part', default_value=car_files.CHOSEN,
                              description='the GPS part: real (empty: sim_gps as always, '
                                          "or the car file's), world (no noise) or off"),
        DeclareLaunchArgument('imu_part', default_value=car_files.CHOSEN,
                              description='the IMU part: sim (empty: sim_imu as always, '
                                          "or the car file's) or off"),
        DeclareLaunchArgument('sensor_noise', default_value='plain',
                              description="plain (today's sensor noise, exactly) or "
                                          "measured (the car file's sensor components: "
                                          'the IMU model, rate, seed, mount error)'),
        DeclareLaunchArgument('obstacle', default_value='false',
                              description="a 1 m box in the car's lane, 15 m ahead"),
        DeclareLaunchArgument('start_x', default_value='0.0',
                              description='m: start the car this far ahead (east) of the origin'),
        DeclareLaunchArgument('start_y', default_value='0.0',
                              description="m: start the car this far left of the road's centre"),
        DeclareLaunchArgument('start_yaw', default_value='0.0',
                              description='rad: start the car turned this far left of east '
                                          '(the EKFs still start facing east)'),
        DeclareLaunchArgument('chase_camera', default_value='true',
                              description='a camera behind and above the car, for the '
                                          "developer window's scene"),
        DeclareLaunchArgument('cameras', default_value=car_files.CHOSEN,
                              description='false: no cameras, so Ravensim runs on a '
                              'computer with no GPU (the parts that read them are refused); '
                              "chase: only the chase camera (the car's own off); "
                              "empty: the car file's cameras slot, else true"),
        DeclareLaunchArgument('lidar', default_value=car_files.CHOSEN,
                              description='a simulated 16-beam roof lidar, on '
                                          '/sensors/lidar/points, read by the costmap '
                                          "(world:=road or test_lot); empty: the car file's "
                                          'lidar slot, else true'),
        *[DeclareLaunchArgument(name, default_value=value,
                                description='with lidar:=real or cameras:=real '
                                            '(aav_sim_models part_real_sensors.launch.py)')
          for name, value in REAL_SENSORS.items()],
        DeclareLaunchArgument('radar', default_value=car_files.CHOSEN,
                              description='the radar stand-in (world:=road or test_lot); '
                                          'false: the lidar alone guards the car; empty: '
                                          "the car file's radar slot, else true"),
        DeclareLaunchArgument('wheels_part', default_value=car_files.CHOSEN,
                              description="the wheels: sim (empty: the car file's; under "
                                          'sensor_noise:=measured its encoder steps and '
                                          'slip) or ideal (perfect wheels)'),
        DeclareLaunchArgument('actuator_model', default_value='true',
                              description="the actuators as vehicle.yaml's actuators: say; "
                                          'false: the old instant car'),
        DeclareLaunchArgument('actuators', default_value='',
                              description="the simulated car's own actuator numbers over "
                                          'vehicle.yaml\'s ("throttle_lag=0.3,drag=0.2"); the '
                                          'drivers keep vehicle.yaml (TODO 248)'),
        DeclareLaunchArgument('odometry', default_value='exact',
                              description="exact, or car: the front wheels' mean, no sign, "
                                          'no turn rate (its pulses: sensor_noise:=measured)'),
        DeclareLaunchArgument('wheel_noise', default_value='0',
                              description='m/s of noise on each wheel speed (0: off)'),
        DeclareLaunchArgument('wheel_slip', default_value='0',
                              description='the wheels read this share too far (0: off)'),
        DeclareLaunchArgument('noise_seed', default_value='1',
                              description="the sensors' noise seed"),
        DeclareLaunchArgument('body_springs', default_value='false',
                              description='true: the body on springs (vehicle.yaml '
                                          'body_springs:), the sensors pitch and roll with it'),
        DeclareLaunchArgument('level_body', default_value='false',
                              description='true: the level body (aav_level_body, TODO 5c): '
                                          "the IMU's tilt as base_link -> body -> body_lidar; "
                                          "voxel_map levels the lidar's cloud with it"),
        DeclareLaunchArgument('deskew', default_value='false',
                              description='true: voxel_map moves each lidar point to the '
                                          "cloud's stamp (needs a per-point time field)"),
        DeclareLaunchArgument('world_peer', default_value='false',
                              description='true: the peer-to-peer world (aav_peer world_link '
                                          'and sim_bodies): share bodies on the world domain'),
        DeclareLaunchArgument('virtual_things', default_value='false',
                              description='world_peer only: the others as virtual things '
                                          '(aav_peer virtual_things) into perception, not '
                                          "this Ravensim: the real car's path on a laptop. "
                                          'They only add caution'),
        DeclareLaunchArgument('pads', default_value='false',
                              description='world_peer only: a controller on any computer may '
                                          'drive this car once picked on its page (aav_peer '
                                          'pad_link)'),
        DeclareLaunchArgument('world_range', default_value='SUBNET',
                              description="world_peer only: the world domain's discovery, "
                                          'SUBNET or LOCALHOST (a test on one computer)'),
        DeclareLaunchArgument('world_domain', default_value='101',
                              description='world_peer only: the world domain (a test may move '
                                          'it)'),
        DeclareLaunchArgument('stands_twin', default_value='false',
                              description='true: the virtual check of the stands model '
                                          '(aav_stands): this car on its stands plays the real '
                                          'one; the output mux target stands'),
        DeclareLaunchArgument('stands_publisher', default_value='',
                              description='stands_twin only: the one node trusted on '
                                          '/safety/stands (a test node, tools/stands_check.py)'),
        DeclareLaunchArgument('on_stands', default_value='false',
                              description="true: Ravensim's car starts on stands: the wheels "
                                          'spin, the car stays put (pixi run jacks)'),
        DeclareLaunchArgument('speed_wheels', default_value='rear',
                              description='the wheels the simulated odometry reads: rear '
                                          "(driven) or front (today's car: 0 on stands)"),
        DeclareLaunchArgument('free_wheel_mass',
                              default_value=str(vehicle.load()['vehicle']['free_wheel_mass']),
                              description='kg the motor moves on stands (a GUESS)'),
        DeclareLaunchArgument('lag_scale', default_value='1.0',
                              description="the actuator model's lags times this (a "
                                          'robustness test; the drivers keep vehicle.yaml)'),
        DeclareLaunchArgument('speed_loop', default_value='default',
                              description="the speed loop's profile: default (today's gains)"
                                          ', smooth (TODO 27), lqi (TODO 3) or firm (TODO '
                                          '163); every model of the car assumes it, '
                                          'unless speed_loop_model says otherwise'),
        DeclareLaunchArgument('speed_loop_model', default_value='',
                              description='the loop every model of the car assumes '
                                          "(ego's trace, the follower, the behaviour "
                                          "planner); empty: speed_loop's (TODO 163)"),
        DeclareLaunchArgument('payload', default_value='0',
                              description='kg aboard the modelled car: it speeds up and '
                                          'brakes less (ego is not told)'),
        DeclareLaunchArgument('adaptive_brake', default_value='false',
                              description='true: brake harder when the car slows less than '
                                          'expected, within vehicle.yaml brake: '
                                          '(docs/stopping.md); not with spine or esp32'),
        DeclareLaunchArgument('spine', default_value='false',
                              description='the spine in the loop: spine_bridge, CAN frames '
                                          "and spine_sim (the spine's own logic) before the "
                                          'actuator model'),
        DeclareLaunchArgument('arm', default_value='true',
                              description='with spine:=true: arm the spine after 12 s'),
        DeclareLaunchArgument('rc_pad', default_value='false',
                              description='with spine:=true: an RC receiver on the spine, '
                                          'and a PS4 gamepad as the FS-i6X (rc_pad)'),
        DeclareLaunchArgument('rc_pad_mode', default_value='high',
                              description="with rc_pad:=true: the mode switch's start, "
                                          'high (manual) or low (normal)'),
        DeclareLaunchArgument('spot', default_value=setups.CHOSEN,
                              description='where the car starts on the campus: p4 (place.yaml, '
                              'the default) or edc (the lot outside the Engineering Design '
                              "Center; setup:=car's); start_x/start_y win"),
        DeclareLaunchArgument('places', default_value='false',
                              description="true: the web page's Places tab, Hall, Lot and "
                                          'Campus'),
        DeclareLaunchArgument('hall_scene', default_value='hall',
                              description="The Places tab's hall scene: maps/scenes/<this>"),
        DeclareLaunchArgument('lab', default_value='',
                              description="The web page's Places tab, Lab: the scene's "
                                          'folder (maps/scenes/lab); things takes its baked '
                                          'room out. Empty: off, or with places:=true '
                                          'maps/scenes/lab'),
        DeclareLaunchArgument('web', default_value=setups.CHOSEN,
                              description="the Orin's web page (aav_hud aav_web; its Drive "
                                          'tab on, web_drive) '
                                          'on 127.0.0.1:8780: the car, the hops, ROS against '
                                          "the contract. Empty: the set-up's choice, else "
                                          'false'),
        DeclareLaunchArgument('web_drive', default_value='true',
                              description="with web: the Orin page's Drive tab sends the "
                                          "hardware panel's buttons (twist_mux slot 45); "
                                          'false: read only. web.launch.py alone (the car) '
                                          'keeps it off'),
        DeclareLaunchArgument('esp32', default_value=setups.CHOSEN,
                              description="today's car in the loop: legacy_uart_bridge and "
                                          'sim_esp32, the Rust firmware standing in. Empty: '
                                          "the set-up's choice, else false"),
        DeclareLaunchArgument('legacy_impl', default_value=vehicle.DEFAULT_LEGACY_IMPL,
                              description='with esp32:=true: legacy_uart_bridge in rust '
                                          '(aav_legacy, the only one)'),
        DeclareLaunchArgument('esp32_arm', default_value='itself',
                              description='with esp32:=true: who arms the bridge: itself, or '
                                          'person (as on the car: pixi run arm --sim)'),
        DeclareLaunchArgument('esp32_impl', default_value='rust',
                              description='with esp32:=true: which ESP32 stands in: rust '
                                          "only (virtual_esp32, the Rust firmware's own, with "
                                          'Controls, Measure and Tests on its page)'),
        DeclareLaunchArgument('esp32_status_port', default_value='8766',
                              description="with esp32:=true: the ESP32 stand-in's page and "
                                          '/ws on 127.0.0.1, which the web page reads; another '
                                          'for a second run on this computer'),
        DeclareLaunchArgument('esp32_loop', default_value='pi',
                              description="with esp32:=true: the bridge's speed_loop.mode, "
                                          'pi or open'),
        DeclareLaunchArgument('bridge', default_value=bridges.DEFAULT,
                              description='with spine:=true: spine_bridge in rust '
                                          '(aav_spine) or python (aav_spine_py)'),
        DeclareLaunchArgument('watchdog', default_value='true',
                              description='the sensor watchdog: stops navigation and the AI slot '
                                          'when a sensor they need fails (aav_safety)'),
        DeclareLaunchArgument('geofence', default_value='true',
                              description='the geofence: holds every program near the edge of '
                                          'a circle round the start (aav_safety)'),
        DeclareLaunchArgument('geofence_radius', default_value='',
                              description="m: the geofence's circle; empty: 600 on the "
                                          'campus (its routes go 250 m and more from the '
                                          "start), else 200 (the car's: 30)"),
        DeclareLaunchArgument('watch_hud', default_value='false',
                              description="the watchdog also wants the HUD's heartbeat, "
                                          'with no HUD window (hud:=true watches it anyway)'),
        DeclareLaunchArgument('faults', default_value=setups.CHOSEN,
                              description='route the front left picture and the lidar '
                                          'through their relays, for fault.camera and '
                                          "fault.lidar (setup:=car's: car-test's faults)"),
        DeclareLaunchArgument('watch_screens', default_value='',
                              description='screens whose heartbeat commands need, such as '
                                          'dev_window,hw_panel: lose one and, with '
                                          'spine:=true, the spine latches'),
        DeclareLaunchArgument('screen_cubes', default_value='false',
                              description='true: the cubes for the developer window, while '
                                          'the costmap stays on the flat scan'),
        DeclareLaunchArgument('things', default_value=stacks.CHOSEN,
                              description='true: the cubes as tracked things on /world/things '
                                          '(aav_things; with nav and the lidar). Empty: the '
                                          "stack's choice (on in ours since 17 Nov, where the "
                                          'lidar and nav run)'),
        DeclareLaunchArgument('voxels', default_value='false',
                              description='true: the costmap reads the lidar as 0.25 m cubes '
                                          '(aav_voxels, a trial) instead of the flat scan'),
        DeclareLaunchArgument('lidar_impl', default_value=vehicle.DEFAULT_LIDAR_IMPL,
                              description='rust (aav_lidar; the Python removed 22 Nov): '
                                          'which lidar_scan flattens the lidar'),
        DeclareLaunchArgument('drive_to_point_impl',
                              default_value=vehicle.DEFAULT_DRIVE_TO_POINT_IMPL,
                              description='rust (aav_drive_to_point; the Python '
                                          'removed 22 Nov): which point_driver drives to '
                                          'a point'),
        DeclareLaunchArgument('arm_when_open_impl',
                              default_value=vehicle.DEFAULT_ARM_WHEN_OPEN_IMPL,
                              description='rust: arm_when_open, which arms the spine '
                                          "(aav_spine's; the Python removed 22 Nov)"),
        DeclareLaunchArgument('lane_finder_impl',
                              default_value=vehicle.DEFAULT_LANE_FINDER_IMPL,
                              description='rust (aav_lane_finder; the Python removed '
                                          '22 Nov) or learned (a challenger): which '
                                          'lane_finder finds the lane lines'),
        DeclareLaunchArgument('things_impl', default_value=vehicle.DEFAULT_THINGS_IMPL,
                              description='rust (aav_things): which things node tracks '
                                          'the cubes (the Python removed 20 Nov)'),
        DeclareLaunchArgument('nav_group', default_value='true',
                              description='true (the default since 15 Dec): the navigation '
                                          'nodes in one program (aav_nav_group, TODO 23); '
                                          'false: each its own'),
        DeclareLaunchArgument('voxel_map', default_value='',
                              description='empty (the default since 15 Dec): the one voxel '
                                          'map (aav_voxel_map, TODO 22) feeds the local '
                                          'costmap wherever the lidar is drawn; true: also '
                                          'so; false: the scan, as before'),
        DeclareLaunchArgument('lidar_group', default_value='true',
                              description='true: lidar_scan, voxels, things and '
                                          'radar_clusters in one program (aav_lidar_group); '
                                          'false: each its own, as before'),
        DeclareLaunchArgument('voxels_impl', default_value=vehicle.DEFAULT_VOXELS_IMPL,
                              description='rust (aav_voxels; the Python went 15 Dec): the '
                                          'voxels node that cuts the cubes'),
        DeclareLaunchArgument('detector_impl', default_value=setups.CHOSEN,
                              description='rust (auto means it too): the object detector, '
                                          'with perception:=true (aav_detector; the '
                                          'Python removed 17 Dec)'),
        DeclareLaunchArgument('geofence_impl', default_value=vehicle.DEFAULT_GEOFENCE_IMPL,
                              description='rust (aav_safety; the Python removed 20 Nov): '
                                          'the geofence'),
        DeclareLaunchArgument('stop_hold_impl', default_value=vehicle.DEFAULT_STOP_HOLD_IMPL,
                              description='rust (aav_safety; the Python removed 20 Nov): '
                                          'stop_hold, with navigation'),
        DeclareLaunchArgument('goal_leash_impl', default_value=vehicle.DEFAULT_GOAL_LEASH_IMPL,
                              description='rust (aav_safety; the Python removed 20 Nov): '
                                          'the goal leash'),
        DeclareLaunchArgument('watchdog_impl', default_value=vehicle.DEFAULT_WATCHDOG_IMPL,
                              description='rust (aav_watchdog): which sensor watchdog '
                                          'runs (the Python removed 20 Nov)'),
        DeclareLaunchArgument('stop_sign_impl', default_value=vehicle.DEFAULT_STOP_SIGN_IMPL,
                              description='rust (aav_stop_sign; the Python removed 22 Nov): '
                                          'which stop_sign_watcher runs, with '
                                          'perception:=true'),
        DeclareLaunchArgument('io_mux_impl', default_value=vehicle.DEFAULT_IO_MUX_IMPL,
                              description='rust (aav_io_mux; the Python removed 22 Nov): '
                                          'which sensor mux and output mux run'),
        DeclareLaunchArgument('lane_pose_impl', default_value=vehicle.DEFAULT_LANE_POSE_IMPL,
                              description='rust (aav_lane_pose; the Python went 15 Dec): '
                                          'which lane_pose runs, with lane_pose'),
        DeclareLaunchArgument('localization_health_impl',
                              default_value=vehicle.SIM_DEFAULT_LOCALIZATION_HEALTH_IMPL,
                              description='rust (aav_localization_health): which '
                                          'localization_health runs'),
        DeclareLaunchArgument('behaviour_impl',
                              default_value=vehicle.SIM_DEFAULT_BEHAVIOUR_IMPL,
                              description='rust (aav_behaviour): which behaviour node '
                                          'runs, with behaviour on'),
        DeclareLaunchArgument('ego_impl', default_value=vehicle.SIM_DEFAULT_EGO_IMPL,
                              description='rust: which ego runs (aav_ego: ego and look_ahead '
                                          'in one process; the Python removed 22 Nov)'),
        DeclareLaunchArgument('ghost', default_value='false',
                              description='a pretend person only navigation sees (aav_ghost); '
                                          'place it with pixi run ghost ahead 10'),
        DeclareLaunchArgument('sim_speed', default_value='',
                              description='m/s, up to 5: a higher top speed for ego and the '
                                          "follower than the car's 1.0, simulators only"),
        DeclareLaunchArgument('nav_speed', default_value='',
                              description="m/s: the follower's top speed alone, under "
                                          "sim_speed's (empty: sim_speed's)"),
        DeclareLaunchArgument('reversing', default_value='true',
                              description='the car may drive backwards, at up to '
                                          "vehicle.yaml's max_reverse_speed "
                                          '(docs/learn-navigation.md, Reversing)'),
        DeclareLaunchArgument('planner', default_value=stacks.CHOSEN,
                              description=', '.join(vehicle.PLANNERS) + ': the planner. '
                                          "own (ours) keeps to the car's turning radius "
                                          '(docs/own-planner.md). '
                                          "Empty: the stack's choice"),
        DeclareLaunchArgument('mpc_corridor', default_value='false',
                              description='with tracker:=mpc: true, it keeps between '
                                          "its lane's two lines, from the world's lane map "
                                          '(path:=lane or lane_costs:=true; a challenger, '
                                          'Ben 26 Nov)'),
        DeclareLaunchArgument('plan_smoothing', default_value=stacks.CHOSEN,
                              description="the planner's smoother: nav2, Nav2's weights; "
                                          "strong, it also takes out the lattice's staircase "
                                          "(TODO 168). Empty: the stack's choice (ours: "
                                          'strong; best: nav2)'),
        DeclareLaunchArgument('lattice_headings',
                              default_value=str(vehicle.LATTICE_HEADINGS[0]),
                              description='with planner:=own: 16 headings (the default) '
                                          'or 32 (a trial file)'),
        DeclareLaunchArgument('lidar_memory', default_value='0.0',
                              description='s the local lidar layer keeps a mark after the '
                                          'lidar loses it (0: the newest scan only; TODO 188)'),
        DeclareLaunchArgument('global_window', default_value='0.0',
                              description='m: the global costmap a square rolling with the '
                                          'car (192: the 3 x 3 chunks; 0: the whole map)'),
        DeclareLaunchArgument('things_background', default_value='true',
                              description='with things:=true: low cubes on the saved map '
                                          'are not things (TODO 175 step 5; the default '
                                          'since 16 Nov); false: every cube'),
        DeclareLaunchArgument('things_background_chunks', default_value='',
                              description='with things_background: a folder of the NDT '
                                          "map's chunks (maps/campus/chunks/ndt) as the "
                                          'background instead of /map'),
        DeclareLaunchArgument('things_background_below', default_value='0.7',
                              description='with things_background: m, only cubes lower '
                                          'than this drop (kerbs, grass; not a body). '
                                          'Empty: any height'),
        DeclareLaunchArgument('things_names', default_value='false',
                              description='with things:=true: things take the camera '
                                          "detector's labels (TODO 192)"),
        DeclareLaunchArgument('planner_search', default_value=stacks.CHOSEN,
                              description='lattice, the State Lattice; '
                                          "hybrid, Nav2's Hybrid-A* in Rust (a challenger). "
                                          "Empty: the stack's choice (the lattice)"),
        DeclareLaunchArgument('behaviour', default_value=stacks.CHOSEN,
                              description='true: the behaviour states, the road ahead and '
                                          'a speed cap (aav_behaviour); false: none. '
                                          "Empty: the stack's choice (on in ours)"),
        DeclareLaunchArgument('map_stops', default_value='world',
                              description="with behaviour:=true: world (the world's lane "
                                          "map's stops, if it has a lane map), false, or a "
                                          "lanes.yaml: the map's stop lines, 2 s at each"),
        DeclareLaunchArgument('lane_map', default_value='',
                              description="with behaviour:=true: world (the world's lane "
                                          "map) or a lanes.yaml: the road ahead's line on "
                                          "the lane's centre; empty: /plan's line"),
        DeclareLaunchArgument('kerbs', default_value=stacks.CHOSEN,
                              description='true: the kerbs, where the lidar runs (the Rust '
                                          "voxels node's step finder, the local costmap's "
                                          'kerb_layer; TODO 119); false: none. Empty: the '
                                          "stack's choice (on in ours)"),
        DeclareLaunchArgument('lane_costs', default_value=stacks.CHOSEN,
                              description='true: the lanes layer in our global costmap, '

                                          "lowest at the right lane's centre (TODO 148); "
                                          "false: none. Empty: the stack's choice (off)"),
        DeclareLaunchArgument('lane_source', default_value=stacks.CHOSEN,
                              description="with lane_costs:=true: map (the lane map's roads), "
                                          "camera (the lane finder's lines, which it then "
                                          'starts; TODO 264) or both (the map wins where it '
                                          "has a road). Empty: the stack's choice (map)"),
        DeclareLaunchArgument('costmap_chunks', default_value=stacks.CHOSEN,
                              description="with costmap:=own: auto, the map's 64 m chunks "
                                          'round the car and along the route (the '
                                          "campus's, when pixi run campus made them); off, "
                                          'the whole map; or a folder (TODO 175). Empty: '
                                          "the stack's choice (auto in ours)"),
        DeclareLaunchArgument('lane_route', default_value=stacks.CHOSEN,
                              description='true: the lane-centre planner (path:=lane): '
                                          "the right lane's centre along the lane map, "
                                          'planner:=own (TODO 148); false: none. Empty: '
                                          "the stack's choice (on in ours)"),
        DeclareLaunchArgument('lane_graph', default_value=stacks.CHOSEN,
                              description='with lane_route: lanemap (the lane layer, '
                                          "lanemap:=) or lanes_yaml (the lane map's roads). "
                                          "Empty: the stack's choice (lanemap)"),
        DeclareLaunchArgument('lanemap', default_value='',
                              description='a tiles folder whose lane layer (lanemap/) every '
                                          'lane part reads (the planner with '
                                          'lane_graph:=lanemap, behaviour, the costmap, the '
                                          "corridor, lane pose); world: this world's own "
                                          '(worlds/road.lanemap, maps/campus/chunks); '
                                          'empty: none, or with lane_graph:=lanemap (the '
                                          "default) the world's"),
        DeclareLaunchArgument('local_chunks', default_value=stacks.CHOSEN,
                              description="true, with costmap_chunks: the local costmap's "
                                          'static layer from the chunks round the car too, '
                                          "not /map (TODO 175). Empty: the stack's choice"),
        DeclareLaunchArgument('lane_pass', default_value='true',
                              description='with lane_route: true, a parked obstacle is '
                                          'passed by moving only its stretch left; false: '
                                          "the whole path is the lattice's (before 16 Nov)"),
        DeclareLaunchArgument('lane_pass_shape', default_value=stacks.CHOSEN,
                              description='with lane_route: the pass round a parked obstacle, '
                                          'cosine (the default) or jerk, a QP holding the '
                                          'lateral jerk (TODO 214, a challenger: '
                                          'path:=lane_jerk)'),
        DeclareLaunchArgument('lane_corners', default_value='arc',
                              description="with lane_route: the lane line's corners, "
                                          'arc (circle arcs, the default) or clothoid '
                                          '(continuous curvature, TODO 211, a challenger)'),
        DeclareLaunchArgument('navigator', default_value=stacks.CHOSEN,
                              description="own (aav_navigator, in bt_navigator's place; "
                                          'docs/own-navigator.md), the only one since Nav2 '
                                          "went. Empty: the stack's choice"),
        DeclareLaunchArgument('smoother', default_value=stacks.CHOSEN,
                              description='own: our velocity smoother, for a car '
                                          '(aav_smoother; docs/own-smoother.md), the only '
                                          "one since Nav2 went. Empty: the stack's choice"),
        DeclareLaunchArgument('costmap', default_value=stacks.CHOSEN,
                              description='own (aav_costmap; docs/own-costmap.md), the only '
                                          "one since Nav2 went. Empty: the stack's choice"),
        DeclareLaunchArgument('tracker', default_value=stacks.CHOSEN,
                              description='the path follower: ' +
                                          ', '.join(vehicle.TRACKERS) +
                                          ' (docs/trials.md). Empty: '
                                          "the stack's choice"),
        DeclareLaunchArgument('amcl', default_value='false',
                              description='AMCL beside the EKF, scored only '
                                          '(world:=test_lot nav:=true lidar:=true)'),
        DeclareLaunchArgument('amcl_impl', default_value=vehicle.DEFAULT_AMCL_IMPL,
                              description='rust: which AMCL (aav_amcl; stock nav2_amcl '
                                          'removed 20 Nov)'),
        DeclareLaunchArgument('ndt', default_value='false',
                              description='NDT on the saved lidar map, scored only '
                                          '(world:=test_lot lidar:=true, ndt_map present)'),
        DeclareLaunchArgument('start_yaw_sigma', default_value='',
                              description="the start heading's doubt, rad (1 sigma): empty, "
                                          "ekf_global.yaml's 0.32; 0.05 for a start known to "
                                          '3 degrees, as car.launch.py'),
        DeclareLaunchArgument('gps_cov_scale', default_value='3.0',
                              description="gps_guard's cov_scale: each GPS pose's "
                                          'sigma times this for ekf_global, not for '
                                          'the checks (1: as navsat says, the default '
                                          'until 26 Dec)'),
        DeclareLaunchArgument('ndt_ekf', default_value=stacks.CHOSEN,
                              description='auto, true or false: NDT (ndt:=true implied) and '
                                          'its pose into ekf_global, beside the GPS. Empty: '
                                          "the stack's choice (auto: on where the world has "
                                          'its NDT map, the default since 3 Dec)'),
        DeclareLaunchArgument('pose_source', default_value='gps',
                              description="gps (today's) or ndt: NDT leads ekf_global's "
                                          'pose, the GPS checks it (a challenger, TODO 210)'),
        DeclareLaunchArgument('ndt_min_score', default_value='',
                              description="NDT's poor-fit floor; empty: the world's"),
        DeclareLaunchArgument('ndt_gate', default_value='wide',
                              description='wide (the default since 14 Dec: ekf_global '
                                          'refuses NDT past 20 sigma) or narrow (5 sigma, '
                                          'as before; the car keeps narrow)'),
        DeclareLaunchArgument('ndt_cubes', default_value='',
                              description='with NDT on chunks: empty, the voxels/ layer '
                                          'beside them where baked, else pcd; pcd: '
                                          "the chunks' points; voxels"),
        DeclareLaunchArgument('ndt_chunks', default_value='',
                              description='with ndt:=true: the map in 64 m chunks from this '
                                          "folder (TODO 175). Empty: the campus's chunks "
                                          'when pixi run campus made them, else the whole '
                                          'map; off: the whole map'),
        DeclareLaunchArgument('ndt_map', default_value=DEFAULT_NDT_MAP,
                              description="NDT's map (pixi run ndt-map drive); relative to "
                                          'where the launch starts'),
        DeclareLaunchArgument('people', default_value='true',
                              description='with behaviour and things: the stop for people '
                                          "(a person's reachable circle against the car's "
                                          'path, 29 Nov); false: the 10 m moving hold'),
        DeclareLaunchArgument('plan_around', default_value='true',
                              description='true: the planner plans round what the radar '
                                          'and lidar see; false: the map only, so the car '
                                          'stops for it'),
        DeclareLaunchArgument('lane_pose', default_value=stacks.CHOSEN,
                              description='the lane finder as a pose sensor into ekf_global '
                                          "(aav_lane_pose, TODO 155). Empty: the stack's "
                                          'choice (on in ours since 17 Nov, where a camera '
                                          'and a lane map are)'),
        DeclareLaunchArgument('truth_pose', default_value='false',
                              description="a test: the simulator's truth as the pose, in "
                                          "ekf_global's place (aav_sim_models truth_localizer)"),
        DeclareLaunchArgument('map_correction', default_value=stacks.CHOSEN,
                              description='with a trial tracker: newest, or slow (the held '
                                          "map -> odom, TODO 186). Empty: the stack's "
                                          'choice (ours: slow; best: newest)'),
        DeclareLaunchArgument('replan_from', default_value=vehicle.DEFAULT_REPLAN_FROM,
                              description='where the navigator replans the same goal from: '
                                          'path (keep the line, the default since 3 Dec) '
                                          'or car (the fallback)'),
        DeclareLaunchArgument('car_command', default_value='false',
                              description='true: navigation sends its steering angle beside '
                                          'each twist, and ego steers by it (no atan, the '
                                          'wheels turn at a standstill); a challenger, 1 Dec'),
        DeclareLaunchArgument('trajectory', default_value=vehicle.DEFAULT_TRAJECTORY,
                              description='true (the default since 3 Dec), with behaviour: '
                                          '/world/trajectory too, the road ahead with a '
                                          'planned speed, acceleration and time; false: '
                                          'none (the fallback)'),
        DeclareLaunchArgument('reference', default_value=vehicle.DEFAULT_REFERENCE,
                              description="the follower's speed: trajectory (the default "
                                          "since 3 Dec: /world/trajectory's planned speed, "
                                          'with trajectory:=true and behaviour; '
                                          "else the path's) or path (the "
                                          'fallback)'),
        DeclareLaunchArgument('stop_box_check', default_value='true',
                              description=("the planner keeps the stop zone's box clear on "
                                           'every pose it plans (21 Dec); false: the '
                                           "car's outline only, to measure")),
        DeclareLaunchArgument('goal_snap', default_value=vehicle.DEFAULT_GOAL_SNAP,
                              description="the planner's goal: off, the asked goal (the "
                                          'default); line, a goal less than one cell beside '
                                          "the car's line planned to the line (a challenger, "
                                          '29 Nov)'),
        DeclareLaunchArgument('replan_hz', default_value='1.0',
                              description='how often the navigator plans a to-pose goal '
                                          'again; 0: once per goal (a test)'),
        DeclareLaunchArgument('simulator', default_value=worlds.DEFAULT_SIMULATOR,
                              description='ravensim: our own simulator (aav_simulator, '
                                          'aav_sim_cameras), the only one; own: its old '
                                          'name, for one release'),
        DeclareLaunchArgument('camera_lockstep', default_value='auto',
                              description="Ravensim's clock waits for each picture: auto "
                                          '(when tools/software_gl.sh draws them), true or '
                                          'false'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0',
                              description="Ravensim's simulated seconds per wall second "
                                          '(1.0; 0: as fast as it can)'),
        DeclareLaunchArgument('clock_hz', default_value='1000',
                              description="Ravensim's /clock a second (1000). Every node on "
                                          'sim time wakes for each one: pixi run virtualcars '
                                          'sends 200 (timers then step in 5 ms)'),
        DeclareLaunchArgument('graphics', default_value='auto',
                              description='how much the cameras draw: pretty, simple, or '
                                          'auto (pretty on a GPU, simple in software)'),
        DeclareLaunchArgument('season', default_value='auto',
                              description="the pretty pictures' season: christmas, none, "
                                          'or auto (Christmas from 25 Nov to 6 Jan)'),
        DeclareLaunchArgument('sun_time', default_value='',
                              description="the pretty pictures' sun: an Ottawa local time "
                                          "(2026-06-21T17:30); empty: the world's own"),
        # Watching ROS itself (aav_watch; docs/designs/2026-12-21_watching-ros.md).
        *[DeclareLaunchArgument(name, default_value=watching.DEFAULTS[name],
                                description=text)
          for name, text in watching.SWITCHES.items()],
        OpaqueFunction(function=launch_setup),
    ])

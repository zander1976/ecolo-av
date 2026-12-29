"""
The real car. One launch file for every machine; a machine file picks the parts.

  ros2 launch aav_bringup car.launch.py machine:=orin
      [place:=page]       (whose maps: the place picked on the web page's Places tab; none,
                           or a place by its name: aav_description place.py)
      [gps:=true] [gps_driver:=ublox] [map:=<map yaml>] [start_x:=0] [start_y:=0]
      [start_yaw:=0] [start_yaw_sigma:=] [max_speed:=0.3]
      [reversing:=true]   (on since 1 Nov: the car may back up, at 0.5 m/s at most, where
                           the machine runs something that sees behind: the lidar, or
                           camera_obstacles with a detector on the rear camera that keeps
                           people. Without, it stays forward only and says why. Until the
                           wheels tell direction (H5), the speed's sign is the last
                           command's. false: forward only)
      [planner:=]         (empty: own, our planner (aav_planner: Nav2's State Lattice in
                           Rust, our primitives), forward or reversing: the only one on the
                           car since Nav2 went (17 Nov))
      [replan_from:=path] (the default since 3 Dec, untested on the car: the navigator's
                           replan for the same goal starts on the old path 2 m ahead of the
                           car, so the follower is pulled back to the line; car, the
                           fallback: from the car, Nav2's way)
      [goal_snap:=off]    (line: a challenger, 29 Nov, untested on the car: the planner plans
                           a goal less than one cell beside the car's line to the line)
      [stop_box_check:=true] (21 Dec, untested on the car: the planner keeps the stop
                           zone's box clear on every pose; false: the outline only)
      [car_command:=false] (true: a challenger, 1 Dec, untested on the car: navigation's
                           steering angle beside each twist, ego steers by it; the RC's
                           too, rc_driver's car_command, Rust only)
      [behaviour:=false]  (true: the behaviour planner, as in the simulator, where
                           navigation runs with the lidar: it slows the car for what is
                           ahead and says why (the HUD's SLOWING), the tracked things
                           with it, and ego holds navigation to its road ahead. It only
                           ever slows; the locks still stop the car. Untested on the
                           car: first on stands, docs/car-day.md)
      [trajectory:=true]  (the default since 3 Dec, untested on the car: with the
                           behaviour planner, /world/trajectory too; false: none)
      [reference:=trajectory] (the default since 3 Dec, untested on the car: the
                           follower's speed from /world/trajectory, where the behaviour
                           planner writes one; else, and with path, the path's)
      [watch:=false] [trace:=false]
                          (true: every watched Rust node (aav_watch) publishes
                           /system/<node>/health once a second; trace also writes each
                           one's trace. Not measured on the car yet; the safety locks
                           aren't wired; trace is for the bench, not a drive)
      [car_file:=]        (empty: no announcement, as before. A car file
                           (docs/designs/2026-12-03_digital-twin.md): where ego runs, the
                           domain is checked (a real car only on ROS_DOMAIN_ID 42, and no
                           other car there) and car_announcer says who this car is on
                           /system/car; elsewhere only the domain is checked. Its
                           slots (step 2; config/cars/real.yaml) set tracker, ndt_ekf,
                           imu, gps and lidar under those typed by hand)
      [target:=car]       (stands: the real car on its stands, the digital twin, step 6.
                           The output mux still sends to /control/car/actuator_cmd, and
                           takes REAL, and STANDS on the car file's stands: true slots'
                           topics only; it waits for the interlock, /safety/stands, from
                           stands_publisher:= alone (empty, the default until the hardware
                           lead names it: nothing trusted, the gate stays at WAIT). false,
                           0.3 s of silence or a second publisher: STOP, latched. Untested
                           on the car. car: exactly as before)
      [stands_publisher:=] (target:=stands only: the node publishing /safety/stands)
      [world_peer:=false] (true: the peer-to-peer world, aav_peer world_link: the car's
                           body goes to the world domain 101; nothing comes into its stack.
                           Off by default; never yet run on the car)
      [virtual_things:=false] (true, with world_peer: virtual people and cones from the
                           car file's world.accept into the stack: their own stop zone
                           source and costmap layer, a second behaviour tracker, the MPC's
                           circles; they only add caution. Never yet run on the car)
      [stands_twin:=false] (true: the stands model, the digital twin, step 7 (aav_stands):
                           the car on its stands thinks it drives on the campus. target:=
                           stands; the lidar driver's cloud moves to
                           /sensors/lidar/points_raw; the real IMU and GPS drivers are not
                           started; where the lidar runs (the Orin), stands_twin,
                           lidar_merge, sim_imu and sim_gps give /sensors/imu/data_raw,
                           /sensors/gps/fix and /sensors/lidar/points, all STANDS; NDT off;
                           no geofence (as stands:=true). Its stands topics come from the
                           car file, else config/cars/real.yaml. Needs the campus there:
                           pixi run campus --to-orin. Untested on the car (DQ1))
      [imu:=true]         (false: no IMU driver anywhere, whatever the machine file says)
      [tracker:=mpc]      (the path follower: mpc, the one MPC with its barriers; the
                           only one since 15 Dec)
      [stack:=car]        (the league, config/stacks.yaml: car, the default since 13 Dec,
                           is ours' picks, as the virtual car runs (Ben, 13 Dec: "Car =
                           ours"): the EKF with the lane pose, the costmap from chunks,
                           the lane-centre route with strong smoothing, the MPC with
                           the slow map correction, the behaviour planner with
                           the things, the kerbs. Untested on the car (docs/car-day.md).
                           best: every level's champion, the car before 13 Dec. Each
                           switch typed by hand wins: behaviour:=false, things:=false,
                           kerbs:=false, lane_pose:=false, lane_route:=false,
                           plan_smoothing:=nav2, costmap_chunks:=off, local_chunks:=false
                           (empty is the stack's choice))
      [lane_map:=]        (the lanes.yaml the lane parts read: lane_pose, lane_route, the
                           road ahead's line and the map's stop lines. Empty:
                           ~/aav/maps/campus/lanes.yaml, where pixi run campus --to-orin
                           copies the campus's; none: no lane map. As NDT's map: with the
                           file they run, without it each falls back to its champion's
                           way, said in one line; the car always starts)
      [lane_pose_impl:=rust] (the Python went 15 Dec)
      [joy_teleop:=stock]  (ackermann: a challenger, 1 Dec, untested on the car: our
                           joystick driver, aav_joy_teleop, the stick the wheels' angle,
                           and its car command; teleop.launch.py)
      [lidar:=true]       (false: no lidar anywhere, whatever the machine file says)
      [voxels:=false]     (true: the costmap reads the lidar as 0.25 m cubes, aav_voxels, trial
                           not yet tried on the car: docs/designs/2026-10-30_voxels.md)
      [voxels_impl:=rust] (the Python went 15 Dec)
      [lidar_group:=true] (false: lidar_scan, voxels, things and radar_clusters each its
      own program, as before 13 Dec; true: one program, aav_lidar_group)
      [nav_group:=true]   (costmap, planner, navigator, smoother and follower in one
      program, aav_nav_group, the default since 15 Dec; false: each its own)
      [ego_impl:=rust] [behaviour_impl:=rust] [watchdog_impl:=rust]
      [localization_health_impl:=rust] [lidar_impl:=rust] [things_impl:=rust]
      [io_mux_impl:=rust] [legacy_impl:=rust] [rc_impl:=rust] [lane_finder_impl:=rust]
      [joy_alive_impl:=rust] [stop_sign_impl:=rust] [drive_to_point_impl:=rust]
      [drive_by_wheels:=true]   (with the drive_to_point part: also /drive_by_wheels, to a
                           point by counting the wheels alone, at most 0.5 m/s; off)
      [camera_stream_impl:=rust] [detector_impl:=rust]
      [geofence_impl:=rust] [stop_hold_impl:=rust] [goal_leash_impl:=rust]
                          (Rust on the car since Ben, 16 Nov: aav_ego, aav_behaviour,
                           aav_watchdog, aav_localization_health; since 17 Nov
                           aav_lidar, aav_things, aav_io_mux (both muxes),
                           aav_legacy (legacy_uart_bridge), aav_rc (rc_driver),
                           aav_joy_alive (joy_alive) and aav_stop_sign
                           (stop_sign_watcher); since 18 Nov aav_lane_finder
                           (lane_finder, the lane part), aav_drive_to_point
                           (point_driver) and aav_camera_stream (camera_stream); since
                           17 Dec aav_detector (the detector part: the Python camera
                           stream and detector removed, TODO 2a). rust is the only
                           language each has now: the switches stay as hooks.
                           docs/car-day.md)
      [ghost:=false]      (true: a pretend person only navigation sees, where it runs, for
                           stopping tests with nothing real to hit: pixi run ghost ahead 10)
      [geofence_radius:=30.0] [geofence_site:=] [stands:=false] [geofence:=true]
                          (the geofence, beside the mux, always: every program (scripted,
                           replay, point, navigation, AI; never a person) stops before its
                           stopping distance reaches a circle of geofence_radius m round
                           the marked start spot (start_x, start_y), or while the global
                           pose or the GPS is stale, unsure or jumped. geofence_site: a
                           polygon in aav_safety's config/geofence.yaml instead (else the
                           machine file's geofence: site:; the test lot's is a TODO for
                           the team, once its datum is surveyed). With actuators:=uart in
                           speed_loop open the car coasts: every program stays held.
                           stands:=true: the wheels are off the ground, so NO fence, said
                           loudly; the front wheels rolling 1 m hold every program.
                           geofence:=false: on the ground indoors, no fence, the rest kept.
                           gps:=false needs one of the two. docs/geofence.md)
      [lab:=]             (the web page's Places tab, Lab: the car on stands, the scene's folder,
                           such as maps/scenes/lab. The web page calibrates the steering,
                           pulses the pedals (with stands:=true), records and bakes the
                           room there; things takes the baked room out. docs/car-day.md,
                           "The Lab page")
      [places:=false] [hall:=false] [hall_scene:=hall] [always_record:=light|lidar|off]
                          (places:=true: the web page's Places tab, Hall, Lot and Campus: their
                           tools run in this repository, and the record strip keeps the last
                           minute before REC. hall:=true: the car is in the hall, on
                           the ground, spotters out: the Hall's held moves may drive it, very
                           slowly (docs/car-day.md, "The Hall page"))
      [amcl:=false] [amcl_map:=]
                          (amcl:=true: AMCL (aav_amcl) beside NDT, a check only (it never
                           drives the car), on amcl_map:= (the hall's ndt/map2d.yaml) and the
                           lidar's scan; the Hall page gives it its start from NDT)
      [gps_cov_scale:=3.0] (gps_guard's cov_scale: each GPS pose's sigma times this for
                           ekf_global; at least 1. 3 since 26 Dec; 1: as navsat says)
      [level_body:=false] (true, where the machine runs localization: the level body,
                           aav_level_body, TODO 5c: the IMU's tilt as base_link -> body ->
                           body_lidar; its self-check on the watchdog, WARN only. Untested
                           on the car)
      [watch_hud:=true]   (the safety drivers rely on the HUD: the sensor watchdog stops
                           navigation and the AI slot while its /hud/heartbeat is missing. false:
                           a session with no HUD screen, said in the test card)
      [bridge:=rust]      (spine_bridge's language, where the machine runs the spine: rust,
                           aav_spine; or python, aav_spine_py's)
      [ndt:=false] [ndt_map:=] [ndt_chunks:=] [ndt_cubes:=pcd] [ndt_ekf:=auto]
      [pose_source:=gps]
                          (ndt:=true: NDT on the lot's saved lidar map (aav_ndt, Rust), where
                           the machine file has the ndt part (the Orin, beside the lidar), as
                           sim.launch.py runs it: from the start pose, the same parameters,
                           ndt_chunks:= for the map in chunks (empty: the campus tiles,
                           ~/aav/maps/campus/chunks/ndt, when pixi run campus --to-orin put
                           them there; off: none); ndt_cubes:=voxels its cubes
                           from the voxel map's baked levels (the voxels/ layer beside the
                           chunks; the simulator's default), pcd (the car's) the chunks'
                           points. Needs ndt_map:= (pixi run
                           map-drive makes it) or the tiles, and the lidar. Never TF.
                           ndt_ekf:=auto (the default since 3 Dec): with ndt_map:= given and
                           there, and the lidar, NDT runs and ekf_global takes its pose beside
                           the GPS; with no map, the GPS and the EKF alone, as before. No map
                           is ever required. true: refused without the map; false: NDT
                           scored only.
                           pose_source:=ndt (TODO 210): NDT leads ekf_global, the GPS checks
                           (aav_pose_check); only with ndt:=true and ndt_map:=. The watchdog
                           then watches gps_check and pose_check in gps's place, and the
                           geofence's fix is /localization/pose_check/fix, as in the sim.
                           docs/designs/2026-11-19_ndt-leads.md)
      [legacy_port:=] [frame_version:=] [full_throttle_speed:=]
                          (legacy_uart_bridge's serial port, frame and open-mode scale for
                           this machine, over legacy.yaml's (empty: the file's). For a Motor
                           Pi whose wiring or ESP32 differs from the file: since 30 Nov the
                           car's Motor Pi talks
                           on UART5 (legacy_port:=/dev/ttyAMA1; GPIO14/15 are burnt) to the
                           Rust firmware (frame_version 4, the default here), whose open
                           loop says 0.9 m/s at full throttle since 2 Dec
                           (full_throttle_speed:=0.9, the same as its ESP32's). Set in its
                           ~/.config/aav/car.env
                           (AAV_CAR_ARGS), which a kit update keeps; docs/car-setup.md)
      [adaptive_brake:=false]
                          (true: the adaptive brake (TODO 258, docs/stopping.md section 4)
                           in legacy_uart_bridge, after its pi speed loop and before the brake
                           actuator: harder when the car slows less than the car model says,
                           never above vehicle.yaml's brake: safe_max; e-stops and stale
                           commands never pass through it. Needs actuators:=uart and
                           legacy.yaml's speed_loop.mode pi. With actuators:=can the spine's
                           firmware runs the speed loop: refused there, for now)
      [actuators:=uart]   (who drives the car: docs/can-plan.md. uart, the car as wired
                           today (Ben, 23 Oct; the hardware lead confirms): the ESP32,
                           through legacy_uart_bridge on the Motor Pi, and the Orin's CAN
                           bus for sensors only (spine_bridge role:=sensors). can: the
                           KEFC plan's CAN spine drives, and legacy_uart doesn't start.
                           Give every machine the same value)

machine: config/machines/<machine>.yaml lists which parts run on that computer
(orin, motor_pi, laptop, all), and the detector's and the camera streams' settings
there. Every machine uses the same ROS_DOMAIN_ID, so the parts find each other over the
network; see docs/platforms.md. The arguments win over the machine file: gps:=false starts
no GPS driver anywhere, and lidar:=false no lidar. A part that can't run here (no model
file, no ONNX Runtime library, no usb_cam, no decoder program) is skipped with a warning.

Parts and what they start:
  description     robot_state_publisher (+ joint_state_publisher): the car's frames
  mux, ego        twist_mux -> /control/cmd_vel -> ego -> /ego/actuator_cmd; with the
                  mux, the sensor watchdog (aav_safety): it stops navigation and the AI slot when
                  a sensor they need fails, or the HUD's screen (watch_hud), and they stop
                  too if it goes quiet; and the geofence (aav_safety): every program stops
                  before the fence's edge, or with no trusted global pose; and the boot
                  self-test (aav_self_test, TODO 255): READY or NOT READY and why, on
                  /safety/self_test/status, and spine_bridge refuses /spine/arm until
                  READY (require_ready). With ego,
                  the sensor mux and the output mux
                  (aav_io_mux, target car): ego's commands reach /control/car/actuator_cmd,
                  and so the backends, only while every source is REAL
  teleop          joystick -> /drivers/joy/cmd_vel, e-stop button -> /safety/estop
  scripted        /scripted_drive action -> /drivers/scripted/cmd_vel
  drive_to_point  /drive_to_point action (drive to a GPS point, stop there)
                  -> /drivers/point/cmd_vel
  imu, gps,       sensor drivers (on the machine the device is plugged into);
  radar, battery  gps_driver picks the GPS's: ublox (the default), nmea or ublox_dgnss
  lidar           the roof Velodyne VLP-16, through the stock velodyne driver ->
                  /sensors/lidar/points. On the machine its packets go to: the Jetson.
                  Where the mux runs too, the sensor watchdog watches it (lidar: STALE
                  after 1 s, FROZEN; it stops navigation and the AI slot)
  camera          usb_cam -> /sensors/camera/front_left/image_raw (Linux only)
  hud, map        the two screens (aav_hud: hud.launch.py, map.launch.py), full screen, on
                  the dash Pi (machines/dash.yaml). They only listen. At boot the dash
                  starts them by aav-hud.service and aav-map.service (tools/screens),
                  which pick each one's monitor: never both ways at once
  web             the Orin's web page (aav_hud's aav_web, read only), on port 8780 of every
                  address (web_bind:=), for laptops on the car's network: http://<the Orin>:8780.
                  Built on the Orin without the screens (car_install.sh: AAV_WEB_ONLY).
                  Its Views tab and HTTPS (https://aav-orin:8781, where browsers give the
                  views WebGPU) only where their files are on the Orin: web_views:=,
                  web_views_assets:=, web_maps:= (the chunks streamed), web_tls:=
                  (web_options; empty turns one off).
                  Its car picker lists only the real car: domains '42', the Orin's own,
                  never 61-80 (the virtual cars come by a laptop's relay, step 10)
  camera_stream   the front cameras' H.264 streams from the camera Pi's MediaMTX (RTSP,
                  port 8554): one camera_stream_<camera> node each (aav_camera_stream,
                  Rust), which decodes and undistorts, with the machine file's host and
                  decoder. No model: with the detector part here they publish image_raw
                  for it, and no detections of their own; without it, image_raw only for
                  the lane part, and an empty /perception/detections per picture. Where
                  the mux runs too, the sensor watchdog watches each camera's detections
                  (<camera>_stream): the detector's, when it reads the streams.
                  docs/camera-pipeline.md
  detector        RF-DETR (aav_detector, Rust) -> /perception/detections, as
                  object_detector_<machine>, with the machine file's settings: on the
                  streamed cameras' image_raw (front_left, then the others as
                  extra_images) unless they name an image; else
                  /sensors/camera/front_left/image_raw. The model: models/rf-detr-nano.onnx
                  (a Mac: the .mlpackage first). On Linux ONNX Runtime is opened at start
                  (ORT_DYLIB_PATH, the car kit's ~/aav-jazzy/onnxruntime: TensorRT, then
                  CUDA, then the CPU)
                  With either part, camera_status_<machine> (ros2 topic pub) says, latched,
                  on /perception/camera/status whether its cameras look for stop signs:
                  NO CAMERA and why when a model, the runtime library or the decoder is
                  missing (the part is skipped, the car still drives); the HUD and the web
                  page show it red
  stop_signs      stop_sign_watcher -> /perception/stop_sign, twist_mux's stop-sign lock (the
                  lock is in aav_command_mux's config). One per car, next to the mux
  radar_clusters  DBSCAN (aav_radar_clusters, Rust) on /sensors/radar/points ->
                  /perception/radar/clusters, /perception/radar/cluster_boxes
  camera_obstacles
                  the detectors' boxes as points on the road -> /perception/camera_obstacles,
                  for our costmap. Off until the cameras are calibrated (Q22)
  lane            the lane finder: lane_finder on /sensors/camera/front_left/image_raw ->
                  /perception/lane/geometry, for the costmap's lanes (lane_source:=camera)
                  and the lane pose. It drives nothing (the lane follower went on 19 Nov,
                  TODO 264). Off on every machine file; it runs anyway where the lane
                  pose does (stack car with the lane map) and this machine streams the
                  front left camera and runs localization (the Orin)
  localization    ekf_local, ekf_global, navsat_transform; lane_pose with the lane map
  navigation      our navigation (Nav2's ports, Nav2 deleted 17 Nov: the map server,
                  costmaps, planner, navigator, mpc, smoother, stop zone) ->
                  /drivers/nav/cmd_vel. The local costmap reads the sensors this machine
                  runs: with radar, /sensors/radar/points, and the stop zone (aav_stop_zone)
                  stops the car for radar points just ahead; with camera_obstacles, the
                  camera's points; with lidar, /sensors/lidar/points (and the stop zone
                  stops the car for lidar points, or a silent lidar)
  spine           the CAN bus, on the machine it is wired to (the Orin): ros2_socketcan +
                  spine_bridge. actuators:=uart: role sensors, the wheel nodes' frames
                  into /vehicle/odom and /vehicle/wheels, nothing sent (no CAN sender
                  starts). actuators:=can: role spine, the backend. Linux only (SocketCAN)
  legacy_uart     backend with actuators:=uart: today's ESP32 over UART (the Pi wired to it)
  legacy_encoder  the 2025-26 wheel encoder over UDP (a Pico 2). Not where the spine part
                  runs: both would publish /vehicle/odom, and the output mux stops for two
  ndt             NDT (aav_ndt) on ndt_map, only with ndt:=true: on the Orin, where the
                  lidar's packets go

The detector is aav_detector's Rust node (detector.launch.py): no Python and no PyTorch on
the car (TODO 2a, 17 Dec). docs/onnx.md says how the Orin gets its ONNX Runtime.
"""

import json
import os
import re
import shutil
import sys

from aav_description import (car_file as car_files, cars, one_stack, place as places, stacks,
                             vehicle, watching)
from aav_description.lane_map import DEFAULT_LANE_GRAPH, DEFAULT_LANE_SOURCE, lane_layer
from aav_spine_py import bridges
from ament_index_python.packages import (get_package_prefix, get_package_share_directory,
                                         PackageNotFoundError)
from launch import Action, LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import evaluate_condition_expression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, SetParameter
import yaml

PARTS = ('description', 'mux', 'ego', 'teleop', 'scripted', 'drive_to_point', 'imu', 'gps',
         'radar', 'lidar', 'battery', 'camera', 'camera_stream', 'detector', 'stop_signs',
         'radar_clusters',
         'camera_obstacles', 'lane', 'localization', 'navigation', 'spine', 'legacy_uart',
         'legacy_encoder', 'ndt', 'hud', 'map', 'web')
# What a machine file holds: the parts, the detector's settings and the camera streams'.
SECTIONS = ('parts', 'detector', 'camera_stream', 'geofence')


def launch_file(package, name):
    return os.path.join(get_package_share_directory(package), 'launch', name)


def lab_dir(lab):
    """Return the Lab page's scene folder, absolute ('' when off)."""
    return os.path.abspath(os.path.expanduser(lab)) if lab.strip() else ''


def lab_scene(lab):
    """Return the Lab's baked scene file for the things node ('' when off)."""
    return os.path.join(lab_dir(lab), 'scene.yaml') if lab.strip() else ''


def include(package, name, **args):
    # Pass every argument the included file needs: included files share launch
    # arguments, so one left out may arrive from another file.
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file(package, name)),
        launch_arguments={k: str(v).lower() if isinstance(v, bool) else str(v)
                          for k, v in args.items()}.items())


def installed(package):
    try:
        get_package_share_directory(package)
    except PackageNotFoundError:
        return False
    return True


def web_options(views, views_assets, tls, host, maps='', exists=os.path.exists):
    """
    Return aav_web's views, HTTPS and host arguments for web.launch.py, and why any is off.

    Each folder (`~` expanded) is passed only when its files are there, so a car without
    them serves the plain page as before (screens in the browser, section 2, R10):
    views needs its index.html; views_assets and maps their folders (and views on); tls
    both aav.pem and aav-key.pem. An empty value turns that one off. host is passed as it is.
    """
    # Every key, empty when off: included files share launch arguments (see include).
    out = {'host': host.strip(), 'views': '', 'views_assets': '', 'maps': '',
           'tls_cert': '', 'tls_key': ''}
    off = []
    views = os.path.expanduser(views.strip()) if views.strip() else ''
    if views and exists(os.path.join(views, 'index.html')):
        out['views'] = views
        assets = os.path.expanduser(views_assets.strip()) if views_assets.strip() else ''
        if assets and exists(assets):
            out['views_assets'] = assets
        elif assets:
            off.append(f'the Views tab has no campus model: no {assets} '
                       '(pixi run campus --to-orin)')
        folder = os.path.expanduser(maps.strip()) if maps.strip() else ''
        if folder and exists(folder):
            out['maps'] = folder
        elif folder:
            off.append(f'the Views tab streams no chunks: no {folder} '
                       '(pixi run campus --to-orin)')
    elif views:
        off.append(f'no Views tab: no {views}/index.html (pixi run web-views --to-orin)')
    tls = os.path.expanduser(tls.strip()) if tls.strip() else ''
    cert, key = os.path.join(tls, 'aav.pem'), os.path.join(tls, 'aav-key.pem')
    if tls and exists(cert) and exists(key):
        out['tls_cert'], out['tls_key'] = cert, key
    elif tls:
        off.append(f'no HTTPS: no {cert} and {key} (pixi run tls --to-orin)')
    return out, off


# Why each part was skipped in this launch (the camera's status says it): part -> why.
SKIPPED = {}
# This computer's platform: a Mac's detector has its runtime linked in (tests set it).
PLATFORM = sys.platform


def skipped(part, why):
    """Warn that a part the machine file asks for can't run here; the rest still starts."""
    get_logger('car.launch.py').warning(f'{part}: not started: {why}')
    SKIPPED[part] = why
    return []


CAMERA_STATUS = '/perception/camera/status'


def camera_words(streaming, stream_why, detector_on, detector_started, detector_why):
    """
    Return (missing, words): whether this machine's cameras see no stop signs, and why.

    None when this machine runs no camera part. The camera stays optional (not proven on
    the car): a missing model, runtime library or decoder never stops the launch, but the
    screens show NO CAMERA in red, so nobody thinks stop signs are being seen.
    """
    if stream_why is not None:
        return True, f'the camera streams did not start: {stream_why}'
    if detector_on and not detector_started:
        return True, f'the detector did not start: {detector_why}'
    if streaming and not detector_started:
        return True, 'the streams only, no detector part here: no stop signs'
    if streaming or detector_started:
        what = ', '.join(streaming) if streaming else 'the detector'
        return False, f'{what}: looking for stop signs'
    return None


def camera_status(machine, missing, words):
    """
    Say, latched and again every 10 s, whether this machine's cameras see stop signs.

    /perception/camera/status, diagnostic_msgs/DiagnosticStatus: name camera, level ERROR
    and "NO CAMERA - why", or OK; hardware_id the machine. The HUD and the web page's
    NODES tab show NO CAMERA in red. level is a byte: YAML's !!binary carries it.
    """
    status = {'level': bytes([2 if missing else 0]), 'name': 'camera',
              'message': ('NO CAMERA - ' if missing else 'OK - ') + words,
              'hardware_id': machine}
    node = 'camera_status_' + re.sub(r'\W', '_', machine)
    return ExecuteProcess(name=node, output='log', cmd=[
        'ros2', 'topic', 'pub', '-n', node, '-r', '0.1',
        '--qos-reliability', 'reliable', '--qos-durability', 'transient_local',
        '--qos-depth', '1', CAMERA_STATUS, 'diagnostic_msgs/msg/DiagnosticStatus',
        yaml.safe_dump(status, default_flow_style=True, width=10000).strip()])


def workspace():
    """Return this repository: Pixi's project folder, or the folder holding colcon's install/."""
    if os.environ.get('PIXI_PROJECT_ROOT'):
        return os.environ['PIXI_PROJECT_ROOT']
    head, found, _ = get_package_share_directory('aav_bringup').partition(
        f'{os.sep}install{os.sep}')
    return head if found else os.getcwd()


def always_record(context, what):
    """Start tools/rolling_record.py: the last minutes of the drive, with this launch's words."""
    return ExecuteProcess(name='rolling_record', output='log', cwd=workspace(), cmd=[
        'python3', os.path.join(workspace(), 'tools', 'rolling_record.py'),
        '--what', what, '--launch', 'car.launch.py',
        '--arguments', json.dumps(dict(context.launch_configurations))])


def load_machine(machine):
    folder = os.path.join(get_package_share_directory('aav_bringup'), 'config', 'machines')
    path = os.path.join(folder, f'{machine}.yaml')
    if not os.path.isfile(path):
        known = sorted(f[:-len('.yaml')] for f in os.listdir(folder) if f.endswith('.yaml'))
        raise RuntimeError(f'machine:={machine}: no such machine file. Pick one of {known}')
    with open(path) as f:
        config = yaml.safe_load(f)
    for what, found, known in (('sections', config, SECTIONS),
                               ('parts', config['parts'], PARTS)):
        unknown = set(found) - set(known)
        if unknown:
            raise RuntimeError(f'{machine}.yaml: unknown {what} {sorted(unknown)}')
    return config


def built(package, program):
    """Return whether a package's program is installed here (lib/<package>/<program>)."""
    try:
        prefix = get_package_prefix(package)
    except PackageNotFoundError:
        return False
    return os.path.isfile(os.path.join(prefix, 'lib', package, program))


def onnxruntime():
    """Return (the libonnxruntime.so the detector would open here, or '', why not)."""
    return vehicle.onnxruntime_library(os.environ, os.path.expanduser('~'), workspace())


def found(program):
    """Return the program's path if this computer has it (an absolute path, or on PATH)."""
    return shutil.which(program)


def arguments(context, machine, package, name, settings, what, fixed=()):
    """
    Return every argument of a launch file, at its own defaults: to pass them all.

    Passing every one means none can leak in from another file. A machine file setting
    the file doesn't take, or one of `fixed` (the car decides those), is an error.
    """
    declared = (PythonLaunchDescriptionSource(launch_file(package, name))
                .get_launch_description(context).get_launch_arguments())
    unknown = set(settings) - ({a.name for a in declared} - set(fixed))
    if unknown:
        raise RuntimeError(f'{machine}.yaml: {what} takes no {sorted(unknown)}')
    return {a.name: perform_substitutions(context, a.default_value) for a in declared
            if a.default_value is not None}


def detector_model(machine, model):
    """
    Return (the model the detector reads here, absolute, None), or (None, why not).

    Why not: no model, no ONNX Runtime library (Linux), or not built.

    A model it can't read (the Python detector's .pth, .pt, .engine) is an error: the
    machine file is wrong, on every computer.
    """
    try:
        models = vehicle.detector_models(model, PLATFORM)
    except ValueError as e:
        raise RuntimeError(f'{machine}.yaml: detector: {e}')
    models = [os.path.join(workspace(), os.path.expanduser(m)) for m in models]
    runtime_why = ''
    if PLATFORM != 'darwin':
        library, where = onnxruntime()
        runtime_why = '' if library else where
    why = vehicle.detector_problem(PLATFORM, built('aav_detector', 'detector'), models,
                                   os.path.exists, runtime_why)
    if why:
        return None, why
    return next(m for m in models if os.path.exists(m)), None


def detector(context, machine, settings, impl, images=(), labels='stop sign'):
    """
    Return (the detector part, and the camera topics it reads); or skip it: ([], []).

    It runs as object_detector_<machine>; a skip says why.

    aav_detector (Rust): RF-DETR, on the Orin through ONNX Runtime (TensorRT, then CUDA,
    then the CPU). images: the streamed cameras' pictures it reads when the machine file
    names none (image, then extra_images). labels: what it keeps, unless the file says.
    """
    if not isinstance(settings, dict):
        raise RuntimeError(f'{machine}.yaml: give the detector settings, such as '
                           f'"detector: {{model: models/rf-detr-nano.onnx}}"')
    defaults = arguments(context, machine, 'aav_detector', 'detector.launch.py', settings,
                         'the detector', fixed=('node_name', 'picture', 'detector_impl'))
    args = {**defaults, 'labels': labels, **settings}
    if str(args['detector']).strip().lower() != 'rfdetr':
        raise RuntimeError(f'{machine}.yaml: detector: {args["detector"]}: the detector runs '
                           f'RF-DETR only ({vehicle.PYTHON_DETECTOR_GONE}, and YOLO with it)')
    if str(args['compressed']).strip().lower() == 'true':
        raise RuntimeError(f'{machine}.yaml: detector: compressed: true: the detector reads '
                           f'raw pictures only ({vehicle.PYTHON_DETECTOR_GONE}, and JPEG '
                           'with it)')
    if images and 'image' not in settings and 'extra_images' not in settings:
        args.update(image=images[0], extra_images=','.join(images[1:]))
    model, why = detector_model(machine, str(args['model']))
    if why:
        return skipped('detector', why), []
    args.update(model=model, picture='', detector_impl=impl,
                node_name='object_detector_' + re.sub(r'\W', '_', machine))
    return [include('aav_detector', 'detector.launch.py', **args)], detector_images(args)


def image_topic(camera):
    return f'/sensors/camera/{camera}/image_raw'


STREAMED = 'front_left,front_right'     # camera_stream.launch.py's own default


def streamed(settings):
    """Return the cameras a machine file's camera_stream settings name (or the default two)."""
    cameras = settings.get('cameras', STREAMED) if isinstance(settings, dict) else STREAMED
    return [c.strip() for c in str(cameras).split(',') if c.strip()]


def detector_images(settings):
    """Return every camera topic the detector part reads, from its machine file settings."""
    settings = settings if isinstance(settings, dict) else {}
    extra = [t.strip() for t in str(settings.get('extra_images', '')).split(',') if t.strip()]
    return [str(settings.get('image', image_topic('front_left'))), *extra]


def stream_labels(obstacles):
    """
    Return the labels the detector keeps: stop signs, and with camera_obstacles its classes.

    stop_sign_watcher needs only stop signs; camera_obstacles needs the road users too.
    """
    labels = ['stop sign']
    if obstacles:
        path = os.path.join(get_package_share_directory('aav_camera_obstacles'), 'config',
                            'camera_obstacles.yaml')
        with open(path) as f:
            classes = yaml.safe_load(f)['camera_obstacles']['ros__parameters']['classes']
        labels += [c for c in classes if c not in labels]
    return ','.join(labels)


# The car decides these: its sources are real, no stream check's time code, no sim clock,
# the node's language from its own camera_stream_impl argument, and whether the streams
# publish their pictures and their own (empty) detections.
STREAM_FIXED = ('source', 'time_code', 'use_sim_time', 'camera_stream_impl',
                'publish_detections')


def camera_streams(context, machine, settings, publish_image, publish_detections, impl):
    """
    Return the camera_stream part and the cameras it streams; or skip it, saying why.

    One camera_stream_<camera> node per camera (aav_camera_stream camera_stream.launch.py,
    Rust), each pulling rtsp://<host>:8554/<camera> from the camera Pi. They run no model:
    the detector part reads their pictures (publish_image), and then they send no
    detections of their own (publish_detections false). Skipped where the decoder program
    is missing.
    """
    if not isinstance(settings, dict) or not settings.get('host'):
        raise RuntimeError(f"{machine}.yaml: give the camera streams' settings, with the "
                           "camera Pi's address, such as "
                           '"camera_stream: {host: 192.168.1.108, decoder: gst-nvidia}"')
    moved = sorted({'detector', 'model', 'device', 'confidence', 'labels'} & set(settings))
    if moved:
        raise RuntimeError(f'{machine}.yaml: camera_stream: {", ".join(moved)}: the streams '
                           'run no model since 17 Dec; the detector part reads their pictures '
                           '(parts: detector: true; detector: {model: ...})')
    defaults = arguments(context, machine, 'aav_camera_stream', 'camera_stream.launch.py',
                         settings, 'camera_stream', fixed=STREAM_FIXED)
    args = {**defaults, 'publish_image': publish_image, **settings,
            'source': 'real', 'time_code': False, 'use_sim_time': False,
            'camera_stream_impl': impl, 'publish_detections': publish_detections}
    cameras = streamed(args)
    if not cameras:
        raise RuntimeError(f'{machine}.yaml: camera_stream streams no cameras')
    args['cameras'] = ','.join(cameras)
    decoder = str(args['decoder'])
    try:
        program = vehicle.decoder_program(decoder, str(args['transport']), str(args['program']))
    except ValueError as e:
        raise RuntimeError(f'{machine}.yaml: camera_stream: {e}')
    if program and not found(program):
        return skipped('camera_stream', f'decoder:={decoder} runs {program}, which this '
                                        "computer lacks (gst-nvidia: the Orin's JetPack "
                                        'GStreamer)'), []
    return [include('aav_camera_stream', 'camera_stream.launch.py', **args)], cameras


def uncalibrated(cameras):
    """Return the streamed cameras with no lens file (aav_camera_stream config/cameras.yaml)."""
    path = os.path.join(get_package_share_directory('aav_camera_stream'), 'config',
                        'cameras.yaml')
    with open(path) as f:
        known = yaml.safe_load(f)['cameras']
    return [c for c in cameras if not (known.get(c) or {}).get('calibration')]


REAR_IMAGE = '/sensors/camera/rear/image_raw'


def watches_behind(settings):
    """Return True if this detector reads the rear camera and keeps people (it sees behind)."""
    if not isinstance(settings, dict):
        return False
    extra = [t.strip() for t in str(settings.get('extra_images', '')).split(',')]
    labels = [t.strip().lower() for t in str(settings.get('labels', 'stop sign')).split(',')
              if t.strip()]
    return REAR_IMAGE in extra and (not labels or 'person' in labels)


POSE_SOURCES = ('gps', 'ndt')
# target:= on the car: the output mux's target. stands: the car on its stands (step 6).
CAR_TARGETS = ('car', 'stands')
# stands_twin:=true: where the real lidar's cloud goes, for lidar_merge (aav_stands).
STANDS_RAW_POINTS = '/sensors/lidar/points_raw'


def check_car_target(word):
    """Return target:= checked: car (today's) or stands (the real car on its stands)."""
    word = word.strip().lower()
    if word not in CAR_TARGETS:
        raise ValueError(f'target:={word}: the car takes car or stands')
    return word


def check_stands_twin(ndt, ndt_ekf, pose_source):
    """
    Refuse what the stands model can't take: NDT on a garage's lidar scan.

    stands_twin:=true turns NDT off (lidar odometry doesn't run on the car at all), so
    ndt:=true, ndt_ekf:=true or pose_source:=ndt typed with it is an error, not a surprise.
    """
    wanted = (('ndt:=true', ndt), ('ndt_ekf:=true', ndt_ekf == 'true'),
              ('pose_source:=ndt', pose_source == 'ndt'))
    asked = [name for name, on in wanted if on]
    if asked:
        raise ValueError(f'stands_twin:=true with {", ".join(asked)}: the stands model '
                         "runs without NDT (the lidar's near points are the garage)")


# Where the output mux keeps a latched STOP, so a restart can't reopen the gate (24 Dec).
LATCH_FILE = '~/.local/state/aav/output-mux-latch'


def io_mux_arguments(target, car, stands_publisher, io_mux_impl):
    """
    Return the arguments for io_mux.launch.py on the car.

    target car: exactly as before. target stands: STANDS only on the car file's stands:
    true slots' topics (none without a car file), and the interlock's one publisher.
    Either way a latched STOP is kept across a restart (the audit's 1.15).
    """
    args = {'target': target, 'source': 'real', 'io_mux_impl': io_mux_impl,
            'latch_file': LATCH_FILE}
    if target == 'stands':
        args['stands_topics'] = ','.join(car_files.stands_topics(car)) if car else ''
        args['stands_publisher'] = stands_publisher.strip()
    return args


def check_pose_source(word):
    """Return pose_source:= checked: gps (today's) or ndt (NDT leads, TODO 210)."""
    word = word.strip().lower()
    if word not in POSE_SOURCES:
        raise ValueError(f'pose_source:={word}: use gps or ndt')
    return word


def check_ndt(ndt, ndt_map, pose_source, lidar):
    """
    Refuse NDT settings the car can't run, saying why (TODO 261).

    ndt:=true needs its map and the lidar; pose_source:=ndt needs both and ndt:=true: with
    no map NDT never fits, and pose_check would lead on the GPS alone while saying NDT.
    """
    if pose_source == 'ndt' and not (ndt and ndt_map):
        raise ValueError('pose_source:=ndt: the car lets NDT lead only with ndt:=true and '
                         "ndt_map:=<the lot's lidar map> (pixi run map-drive). Otherwise "
                         'pose_source:=gps, the default (TODO 210, 261)')
    if ndt and not ndt_map:
        raise ValueError("ndt:=true (or ndt_ekf:=true): give NDT the lot's lidar map, "
                         'ndt_map:=<its .pcd> (pixi run map-drive makes it), or the campus '
                         'tiles (pixi run campus --to-orin: ndt_chunks finds them)')
    if ndt and not lidar:
        raise ValueError('ndt:=true reads the lidar: lidar:=false leaves it nothing')


# The followers the car may run: the MPC alone since 15 Dec (MPPI, its fallback from
# 13 Dec, went: save/mppi-2026-12-15; config/cars/real.yaml's follower slot the same).
CAR_TRACKERS = (vehicle.DEFAULT_TRACKER,)
# The switches a car file's slots set (config/cars/real.yaml; the digital twin, step 2),
# declared empty so one typed by hand wins over the car file; with neither, these.
CAR_FALLBACK = {'tracker': vehicle.DEFAULT_TRACKER, 'ndt_ekf': vehicle.DEFAULT_NDT_EKF,
                'imu': 'true', 'gps': 'true', 'lidar': 'true'}
# The switches a stack sets (config/stacks.yaml; stack:=, default car: ours' picks, Ben,
# 13 Dec "Car = ours"), declared empty so one typed by hand wins; with no stack, these:
# every level's champion, the car as it was before 13 Dec (stack:=best gives the same).
STACK_FALLBACK = {'planner': '',
                  'costmap': vehicle.DEFAULT_COSTMAP, 'navigator': vehicle.DEFAULT_NAVIGATOR,
                  'smoother': vehicle.DEFAULT_SMOOTHER, 'lane_pose': 'false',
                  'costmap_chunks': 'off', 'local_chunks': 'false',
                  'plan_smoothing': 'nav2', 'lane_route': 'false',
                  'lane_graph': DEFAULT_LANE_GRAPH, 'map_correction': 'slow',
                  'behaviour': 'false',
                  'things': 'false', 'kerbs': 'false', 'lane_costs': 'false',
                  'lane_source': DEFAULT_LANE_SOURCE}


class OneStack(Action):
    """Before any node starts: refuse a part that already runs on this computer (5.3)."""

    held = []    # one_stack's locks, open for as long as this launch lives

    def __init__(self, parts, what):
        super().__init__()
        self.parts, self.what = parts, what

    def execute(self, context):
        self.held += one_stack.claim(self.parts, cars.domain_from_env(os.environ), self.what)


def flag_of(context, name):
    """Read a true or false argument as IfCondition reads it."""
    return evaluate_condition_expression(context, [LaunchConfiguration(name)])


def apply_car_file(context, car_file):
    """
    Set every switch of CAR_FALLBACK and STACK_FALLBACK: typed, car file, stack, fallback.

    Highest first: typed by hand, the car file's, the stack's (stack:=, default car), the
    fallback. Written back into the launch configuration, so this file and every file it
    includes read the result. Return (the car file (None without one), what was typed).
    """
    car, car_args = None, {}
    if car_file:
        car = car_files.load(car_file)
        car_args = car_files.arguments(car)
        car_files.check_switches(car_args, CAR_FALLBACK, 'car.launch.py')
    fallback = dict(STACK_FALLBACK, **CAR_FALLBACK)
    typed = {n: context.launch_configurations.get(n, car_files.CHOSEN) for n in fallback}
    stack = (context.launch_configurations.get('stack') or '').strip().lower()
    league = stacks.load()
    context.launch_configurations.update(
        stacks.resolve(league, stack, typed, fallback, car=car_args))
    get_logger('car.launch.py').info(stacks.describe(league, stack))
    return car, typed


def steering_measured(role):
    """
    Return True where a backend publishes the measured steering (/vehicle/steering).

    The CAN spine always does (role spine, actuators:=can); legacy_uart_bridge only with
    legacy.yaml's uplink on (off until the hardware lead confirms the ESP32's TX wire).
    The same rule as the self-test's: watching a topic nobody sends would hold navigation
    for good.
    """
    if role == 'spine':
        return True
    try:
        share = get_package_share_directory('aav_legacy')
    except PackageNotFoundError:
        return False
    with open(os.path.join(share, 'config', 'legacy.yaml')) as f:
        params = yaml.safe_load(f)['legacy_uart_bridge']['ros__parameters']
    return bool(params.get('uplink', False))


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    SKIPPED.clear()
    # place:= (TODO T4): the place a person picked on the web page gives every map of it, and
    # none of another's. First, so every check below judges what will really run.
    maps_folder = arg('web_maps').strip() or places.MAPS
    place, changes, by_hand = places.chosen(arg('place'), context.launch_configurations,
                                            maps_folder)
    context.launch_configurations.update(changes)
    if place:
        get_logger('car.launch.py').info(
            f'place: {place}: ' + ' '.join(f'{k}:={v}' for k, v in changes.items()))
        for typed in by_hand:
            get_logger('car.launch.py').warning(f'place {place}: {typed}, typed by hand, wins')
    # watch:=, trace:= (aav_watch): checked first; off sets nothing.
    watched = watching.from_configurations(context.launch_configurations)

    car_file = arg('car_file').strip()
    the_car, _ = apply_car_file(context, car_file)
    if the_car is not None:
        get_logger('car.launch.py').info(car_files.describe(the_car))
    mux_target = check_car_target(arg('target'))
    # The stands model (the digital twin, step 7): target stands, NDT off, and the stands
    # topics from the car file, else the real car's default file.
    stands_twin = flag_of(context, 'stands_twin')
    if stands_twin:
        check_stands_twin(flag_of(context, 'ndt'), arg('ndt_ekf').strip().lower(),
                          arg('pose_source').strip().lower())
        mux_target = 'stands'
        context.launch_configurations['target'] = 'stands'
        context.launch_configurations['ndt_ekf'] = 'false'
        if the_car is None:
            the_car = car_files.load(car_files.default_path('real'))
    # The car's follower: the MPC (CAR_TRACKERS).
    tracker = vehicle.check_tracker(arg('tracker'))
    if tracker not in CAR_TRACKERS:
        raise ValueError(f'tracker:={tracker}: the car runs {" or ".join(CAR_TRACKERS)} only '
                         '(the other followers are challengers, in the simulator)')

    def flag(name):
        # As IfCondition reads it: true or 1, false or 0; anything else is an error.
        return evaluate_condition_expression(context, [LaunchConfiguration(name)])

    machine = arg('machine')
    config = load_machine(machine)
    parts = config['parts']
    # Who drives the car (docs/can-plan.md): uart, today's wiring, leaves the CAN bus to
    # the sensors (spine_bridge role sensors); can, the KEFC spine (role spine).
    role = bridges.role_for(arg('actuators'))
    if flag('adaptive_brake') and role == 'spine':
        raise ValueError('adaptive_brake:=true: with actuators:=can the spine runs the speed '
                         'loop in its firmware, which has no adaptive brake yet. Use '
                         'actuators:=uart (legacy_uart_bridge, speed_loop.mode pi), or '
                         'adaptive_brake:=false (TODO 258)')
    # Which language each switchable node runs, in one line, so car day can see it
    # (docs/car-day.md, 4f). Checked here, so a typo stops the launch before anything runs.
    impls = {'ego_impl': vehicle.check_ego_impl(arg('ego_impl')),
             'behaviour_impl': vehicle.check_behaviour_impl(arg('behaviour_impl')),
             'watchdog_impl': vehicle.check_watchdog_impl(arg('watchdog_impl')),
             'localization_health_impl': vehicle.check_localization_health_impl(
                 arg('localization_health_impl')),
             'lidar_impl': vehicle.check_lidar_impl(arg('lidar_impl')),
             'things_impl': vehicle.check_things_impl(arg('things_impl')),
             'io_mux_impl': vehicle.check_io_mux_impl(arg('io_mux_impl')),
             'legacy_impl': vehicle.check_legacy_impl(arg('legacy_impl')),
             'rc_impl': vehicle.check_rc_impl(arg('rc_impl')),
             'lane_finder_impl': vehicle.check_lane_finder_impl(arg('lane_finder_impl')),
             'joy_alive_impl': vehicle.check_joy_alive_impl(arg('joy_alive_impl')),
             'stop_sign_impl': vehicle.check_stop_sign_impl(arg('stop_sign_impl')),
             'drive_to_point_impl': vehicle.check_drive_to_point_impl(
                 arg('drive_to_point_impl')),
             'camera_stream_impl': vehicle.check_camera_stream_impl(arg('camera_stream_impl')),
             'detector_impl': vehicle.check_detector_impl(arg('detector_impl')),
             'geofence_impl': vehicle.check_geofence_impl(arg('geofence_impl')),
             'stop_hold_impl': vehicle.check_stop_hold_impl(arg('stop_hold_impl')),
             'goal_leash_impl': vehicle.check_goal_leash_impl(arg('goal_leash_impl')),
             'lane_pose_impl': vehicle.check_lane_pose_impl(arg('lane_pose_impl'))}
    get_logger('car.launch.py').info(
        'languages: ' + ' '.join(f'{k}:={v}' for k, v in impls.items())
        + ' (rust: the only language each has now)')

    # Who's who (the digital twin, step 1): with a car file, a real car only on domain 42.
    # Where ego runs (one announcer per car), also nobody else there, then car_announcer.
    if car_file:
        holder = None
        if parts.get('ego', False):
            from aav_io_mux.domains import car_on
            holder = car_on
        car = cars.check_start(car_file, cars.REAL, cars.domain_from_env(os.environ), holder)
        get_logger('car.launch.py').info(f"car '{car['name']}' ({car_file})")

    # NDT (TODO 261), and NDT leading (pose_source:=ndt, TODO 210): checked on every
    # machine, as each part it touches (the watchdog, the geofence, localization, NDT
    # itself) may run on another.
    pose_source = check_pose_source(arg('pose_source'))
    pose_ndt = pose_source == 'ndt'
    # ndt_ekf:=auto (Ben, 3 Dec: "Yes, default with a map"): NDT into ekf_global only
    # when the launch is given its map and the map is here; never required.
    ndt_map = arg('ndt_map').strip()
    ndt_ekf, ndt_line = vehicle.check_ndt_ekf(
        arg('ndt_ekf'), ndt_map, bool(ndt_map) and os.path.isfile(ndt_map), 'the car',
        '' if flag('lidar') else 'lidar:=false')
    get_logger('car.launch.py').info(ndt_line)
    ndt = flag('ndt') or ndt_ekf
    # NDT's chunks: the campus tiles' link by default, resolved once here (the map
    # joiner); an unapproved folder is refused.
    ndt_chunks = vehicle.car_ndt_chunks(arg('ndt_chunks'), ndt_map) if ndt else ''
    if ndt_chunks:
        get_logger('car.launch.py').info(f'NDT on the tiles: {ndt_chunks}')
    check_ndt(ndt, ndt_map or ndt_chunks, pose_source, flag('lidar'))

    def on(name):
        # A launch argument can switch a part off, wherever the machine file has it.
        return (bool(parts.get(name, False)) and (name != 'gps' or flag('gps'))
                and (name != 'imu' or flag('imu'))
                and (name != 'lidar' or flag('lidar')) and (name != 'ndt' or ndt))

    # The stack's levels the car has one way of doing (ours since Nav2 went), checked.
    vehicle.check_costmap(arg('costmap'))
    vehicle.check_navigator(arg('navigator'))
    vehicle.check_smoother(arg('smoother'))
    # The lane parts (stack car, ours' picks): with the car's lane map, each one picked runs;
    # without it, each falls back to its champion's way, said in one line. Never refused.
    lane_file, no_lane_why = vehicle.car_lane_map(arg('lane_map'))
    picks = {n: arg(n) for n in ('lane_pose', 'lane_route', 'behaviour', 'lane_costs',
                                 'lane_source')}
    lanes, lanes_line = vehicle.car_lane_parts(picks, lane_file, no_lane_why)
    get_logger('car.launch.py').info(lanes_line)
    # The lane layer (lane_graph:=lanemap, the default since 22 Dec: the lane layer plan's
    # step 9): the tiles beside the lane map (~/aav/maps/campus/chunks, pixi run campus
    # --to-orin), read by every lane part. Tiles without one: lanes.yaml, said; never refused.
    lane_graph, lanemap, no_layer_why = lane_layer('', arg('lane_graph'), lane_file)
    if lanemap:
        get_logger('car.launch.py').info(f'the lane layer: {lanemap}')
    elif no_layer_why:
        get_logger('car.launch.py').info(f'no lane layer: {no_layer_why}')
    # The things need the lidar where navigation runs (the cubes come from it): without,
    # the behaviour planner keeps the scan's rule, as before. The kerbs the same
    # (navigation.launch.py leaves them out by itself).
    things = flag('things')
    if things and on('navigation') and not on('lidar'):
        get_logger('car.launch.py').info('things: off here (no lidar where navigation runs)')
        things = False
    # The empty room the things are compared with: the Lab page's, or the picked lab's.
    things_scene = lab_scene(arg('lab')) or (
        places.layers(maps_folder, 'lab').get('scene', '') if place == 'lab' else '')
    # The lane pose reads the lane finder's lines: where this machine streams the front
    # left camera and runs localization, the lane part runs for it.
    lane_pose = lanes['lane_pose'] and on('localization')
    lane_part = on('lane') or (lane_pose and on('camera_stream') and 'front_left' in
                               streamed(config.get('camera_stream')))

    # The detector part first: whether it runs here decides what the streams publish.
    # It reads the streamed cameras' pictures (17 Dec, TODO 2a: the Python streams ran
    # their own detector inside; now the streams publish image_raw, and the Rust detector
    # reads it), unless the machine file names its own images.
    intended = streamed(config.get('camera_stream')) if on('camera_stream') else []
    if on('camera') and 'front_left' in intended:
        raise RuntimeError(f'{machine}.yaml: the camera part (usb_cam) and camera_stream '
                           'both give front_left: pick one')
    run_detector = on('detector')
    started, read = [], []
    if run_detector:
        started, read = detector(context, machine, config.get('detector') or {},
                                 impls['detector_impl'], [image_topic(c) for c in intended],
                                 stream_labels(on('camera_obstacles')))
    reads_streams = [c for c in intended if image_topic(c) in read]
    streams, streaming = [], []
    if on('camera_stream'):
        streams, streaming = camera_streams(
            context, machine, config.get('camera_stream'),
            # The detector, and the lane finder (front left), read the pictures here: no
            # network in between.
            publish_image=bool(reads_streams) or (lane_part and 'front_left' in intended),
            # The detector's boxes only, once it reads every stream: a silent detector is
            # then seen by the watchdog (<camera>_stream), not hidden by the streams' own.
            publish_detections=not (intended and len(reads_streams) == len(intended)),
            impl=impls['camera_stream_impl'])

    # watch:=true, trace:=true: every watched Rust node, the included files' too (aav_watch;
    # the safety locks aren't wired, so they ignore it). The detector and the camera
    # streams, processes, read the same switches in their own launch files.
    actions = [SetParameter(name=name, value=True) for name in watched]
    actions.append(OneStack([name for name in one_stack.PARTS if on(name)], f'car {machine}'))
    if watched:
        get_logger('car.launch.py').info(
            f'watching ROS itself: {":=true ".join(watched)}:=true')
    # The rear camera counts once its detector reads it and keeps people (machine file:
    # detector: {extra_images: /sensors/camera/rear/image_raw, labels: ""}).
    rear_camera = (on('camera_obstacles') and bool(started)
                   and watches_behind(config.get('detector')))
    # Where navigation runs its stop zone: the self-test watches it.
    stop_zone = bool(on('navigation') and (on('radar') or on('lidar') or flag('ghost')
                                           or rear_camera or flag('virtual_things')))
    # The guard, every program judged (Ben, 24 Dec): on the ground only. On stands the lidar
    # sees the garage, and the tests there would never pass. The mux needs its heartbeat.
    guard = stop_zone and mux_target == 'car' and not flag('stands')
    if on('description'):
        actions.append(include('aav_description', 'description.launch.py'))
    if on('mux'):
        # The real car keeps a pressed e-stop across a restart (23 Dec audit 1.3).
        actions.append(include('aav_command_mux', 'mux.launch.py', geofence_lock='true',
                               programs_lock=guard,
                               estop_state_file='~/.local/state/aav/estop'))
        # The sensor watchdog, next to the mux: twist_mux's sensors lock stops navigation and the
        # AI slot when the wheels, the IMU, the GPS or an EKF fail (aav_safety), and when
        # the watchdog itself goes quiet (the lock's 1 s timeout). Navigation and the sensors may
        # run on other machines: it watches their topics over the network. The HUD starts
        # on its own (aav-hud.service), wherever the screen is: its heartbeat says it lives.
        # And each camera stream this machine starts, through its detections; and the lidar
        # where this machine runs its driver (the VLP-16 sends to the Jetson only, which
        # runs the mux too; lidar:=false: none), as the stop zone and costmap need it.
        actions.append(include('aav_safety', 'watchdog.launch.py',
                               inputs='odom,imu,local,global'
                               # NDT leading: the GPS's checks warn only, pose_check's
                               # HOLD stops (TODO 210), as sim.launch.py.
                               + ((',gps_check' if flag('gps') else '') + ',pose_check'
                                  if pose_ndt else (',gps' if flag('gps') else ''))
                               # NDT beside the GPS in ekf_global: apart, they stop the
                               # car (the audit's A19).
                               + (',pose_check' if not pose_ndt and vehicle.ndt_watched(
                                   ndt_ekf, flag('gps')) else '')
                               # The speed and the steering the car really has (audit #1):
                               # ego's speed against the wheels' (a runaway throttle; the
                               # wheels' silence is odom's), and the steering asked against
                               # measured (stuck), where a backend measures it. Silent past
                               # max_age: STOP, as any sensor.
                               + ',speed'
                               + (',steering' if steering_measured(role) else '')
                               + (',hud' if flag('watch_hud') else '')
                               + (',joy' if flag('watch_joy') else '')
                               # The level body's self-check: WARN only (TODO 5c).
                               + (',status_level_body' if flag('level_body') else '')
                               + (',lidar' if on('lidar') else '')
                               + ''.join(f',{c}_stream' for c in streaming),
                               watchdog_impl=impls['watchdog_impl'],
                               # On its stands (target:=stands) the wheels turn while the
                               # car stands still: the interlock's heartbeat pauses the
                               # wheels' cross check, for 0.3 s a beat (as the output mux).
                               **({'stands_topic': '/safety/stands', 'stands_max_age': 0.3}
                                  if mux_target == 'stands' else {})))
        # The goal leash (TODO 116), next to the mux, always: the language driver runs on a
        # laptop and sends goals to drivers here; if its beats stop (the laptop dropped off),
        # its goals are cancelled and the car slows to a stop. Idle until a first beat.
        actions.append(Node(package=vehicle.GOAL_LEASH_IMPLS[impls['goal_leash_impl']],
                            executable='goal_leash', name='goal_leash'))
        # The geofence, next to the mux, always (F6, docs/geofence.md): twist_mux's geofence
        # lock holds every program near the fence's edge, while the global pose can't be
        # trusted, and when the geofence itself goes quiet (the lock's 1 s timeout).
        # The fence is fixed (the start spot, or a site), so a restart finds the car
        # where it is. A site: the argument, else the machine file's.
        site = arg('geofence_site') or (config.get('geofence') or {}).get('site') or ''
        actions.append(include('aav_safety', 'geofence.launch.py',
                               backend='uart' if arg('actuators') == 'uart' else 'spine',
                               radius=arg('geofence_radius'), centre_x=arg('start_x'),
                               centre_y=arg('start_y'), site=site,
                               max_speed=arg('max_speed'), gps=str(flag('gps')).lower(),
                               stands=str(flag('stands') or stands_twin).lower(),
                               off=str(not flag('geofence')).lower(),
                               # The stands model's wheels are the campus's, not the car's.
                               roll_limit='0.0' if stands_twin else '1.0',
                               fix_topic=('/localization/pose_check/fix' if pose_ndt
                                          else '/localization/gps/odom'),
                               geofence_impl=impls['geofence_impl']))
    # The behaviour planner, only where navigation runs with the lidar it looks through. Its
    # road ahead holds navigation in ego: with no writer ego would hold it at 0 for ever.
    behaviour = flag('behaviour') and on('navigation') and on('lidar')
    if flag('behaviour') and on('navigation') and not behaviour:
        skipped('behaviour', 'it needs the lidar here')
    if on('ego'):
        actions.append(include('aav_ego', 'ego.launch.py',
                               road_ahead=behaviour,
                               car_command=str(vehicle.check_car_command(
                                   arg('car_command'))).lower(),
                               ego_impl=impls['ego_impl']))
        # Next to ego: the sensor mux and the output mux. The real backends (spine_bridge,
        # legacy_uart_bridge, on any machine) read only /control/car/actuator_cmd, which
        # carries ego's commands only while every source on the network is REAL.
        # target:=stands (the car on its stands) still sends to /control/car/actuator_cmd.
        actions.append(include('aav_io_mux', 'io_mux.launch.py', **io_mux_arguments(
            mux_target, the_car, arg('stands_publisher'),
            impls['io_mux_impl'])))
        if car_file:
            actions.append(Node(package='aav_parts', executable='car_announcer',
                                name='car_announcer',
                                parameters=[{'car_file': os.path.abspath(car_file)}]))
    if on('teleop'):
        actions.append(include('aav_teleop', 'teleop.launch.py',
                               joy_alive_impl=impls['joy_alive_impl'],
                               joy_teleop=vehicle.check_joy_teleop(arg('joy_teleop'))))
    if on('scripted'):
        actions.append(include('aav_scripted', 'scripted.launch.py'))
    if on('drive_to_point'):
        actions.append(include('aav_drive_to_point', 'drive_to_point.launch.py',
                               drive_to_point_impl=impls['drive_to_point_impl'],
                               drive_by_wheels=arg('drive_by_wheels')))
    # stands_twin: the real IMU and GPS drivers aren't started (the stands model's stand-ins
    # give their topics), and the lidar's cloud goes to lidar_merge first.
    drivers = {'imu': on('imu') and not stands_twin, 'gps': on('gps') and not stands_twin,
               'radar': on('radar'), 'lidar': on('lidar'), 'battery': on('battery')}
    if any(drivers.values()):
        actions.append(include('aav_sensors', 'sensors.launch.py', **drivers,
                               gps_driver=arg('gps_driver'),
                               # The cloud corrected for the car's own motion, where the
                               # local EKF runs beside it (the audit's A21). Never on
                               # stands: there the wheels turn and the car doesn't move.
                               lidar_deskew=(on('localization') and not flag('stands')
                                             and not stands_twin),
                               **({'lidar_points': STANDS_RAW_POINTS} if stands_twin else {})))
    if stands_twin and on('lidar'):
        # The stands model beside the lidar (the Orin; DQ6: it may run a simulation, it
        # draws nothing): the twin, the merge, and the IMU and GPS stand-ins.
        # Its own arguments given in full: start_x and the rest would arrive from this
        # file's (the geofence's start spot), not the campus's place.yaml.
        actions.append(include('aav_stands', 'stands.launch.py', use_sim_time='false',
                               world='', start_x='', start_y='', start_yaw=''))
    for screen, launch_args in (('hud', {'max_speed': arg('max_speed')}),
                                ('map', {'streets': '', 'places': ''})):
        if on(screen):
            if installed('aav_hud'):
                actions.append(include('aav_hud', f'{screen}.launch.py', fullscreen='true',
                                       monitor='', **launch_args))
            else:
                actions += skipped(screen, 'aav_hud is not built here '
                                           '(car_install.sh --screens builds it)')
    if on('web'):
        if installed('aav_hud'):
            extra, off = web_options(arg('web_views'), arg('web_views_assets'),
                                     arg('web_tls'), arg('web_host'), arg('web_maps'))
            for why in off:
                get_logger('car.launch.py').info(f'web: {why}')
            # What this start gives the nodes, for the page to hold against what each says
            # it loaded (/system/maps_loaded).
            scene = things_scene if things and on('navigation') else ''
            asked = {'ndt': (ndt_chunks or ndt_map) if on('ndt') else '',
                     'occupancy': (arg('map') or os.path.join(
                         get_package_share_directory('aav_navigation'), 'maps', 'empty.yaml'))
                     if on('navigation') else '',
                     'amcl': arg('amcl_map') if (flag('amcl') and on('lidar')
                                                 and on('navigation')) else '',
                     'lanes': (lanemap or lanes['lane_map'])
                     if flag('behaviour') and on('navigation')
                     else (lanemap or lane_file) if lane_pose else '',
                     'scene': scene if scene and os.path.isfile(scene) else ''}
            how = 'none' if not place else 'page' if arg('place') == 'page' else 'hand'
            actions.append(include('aav_hud', 'web.launch.py', bind=arg('web_bind'),
                                   port='8780', profile='car', esp32='', domains='42',
                                   use_sim_time='false', lab=lab_dir(arg('lab')),
                                   stands=flag('stands'),
                                   places=workspace() if flag('places') else '',
                                   hall=str(flag('hall')).lower(),
                                   hall_scene=arg('hall_scene'),
                                   # The record strip's last minute before REC: on the car,
                                   # where the sensors are (Places as the home, step 2).
                                   preroll=str(flag('places')).lower(),
                                   place=places.for_the_page(
                                       place, how, asked, by_hand, 'systemd', maps_folder),
                                   **extra))
        else:
            actions += skipped('web', 'aav_hud is not built here '
                                      '(car_install.sh builds its web page)')
        # Recording always on (TODO A63): on the web page's computer, whose KEEP asks for it.
        if flag('places') and arg('always_record') != 'off':
            actions.append(always_record(context, arg('always_record')))
    if on('camera'):
        if installed('usb_cam'):
            actions.append(include('aav_sensors', 'cameras.launch.py',
                                   left='/dev/aav/camera_left', right=''))
        else:
            actions += skipped('camera', 'usb_cam is not installed here (it is Linux only)')
    actions += streams
    actions += started
    # The camera's status (NO CAMERA when its model, runtime library or decoder is missing).
    said = camera_words(
        streaming,
        SKIPPED.get('camera_stream') if on('camera_stream') and not streaming else None,
        run_detector, bool(started), SKIPPED.get('detector', ''))
    if said is not None:
        actions.append(camera_status(machine, *said))
    if on('stop_signs'):
        actions.append(Node(package=vehicle.STOP_SIGN_IMPLS[impls['stop_sign_impl']],
                            executable='stop_sign_watcher', name='stop_sign_watcher'))
        # Its distance needs each camera's focal length, from the stream's CameraInfo.
        blind = uncalibrated(streaming) if streaming else []
        if blind:
            get_logger('car.launch.py').warning(
                f'stop_sign_watcher: {", ".join(blind)}: no calibration, so no CameraInfo: '
                "their stop signs are judged with Gazebo's lens (focal_px 343, 640x360), "
                'wrong at 1280x720. Calibrate them: pixi run calibrate-camera')
    # lidar_group:=true (the default): radar_clusters joins the lidar group in navigation
    # (navigation.launch.py radar_clusters:=true), alone where no lidar node runs.
    lidar_group = flag('lidar_group')
    radar_in_nav = on('radar_clusters') and on('navigation') and lidar_group
    if on('radar_clusters') and not radar_in_nav:
        actions.append(include('aav_radar_clusters', 'radar_clusters.launch.py',
                               mock=False, eps=0.8, minimum_points=15))
    if on('camera_obstacles'):
        config_file = os.path.join(get_package_share_directory('aav_camera_obstacles'),
                                   'config', 'camera_obstacles.yaml')
        parameters = [config_file]
        if streaming:
            # Each stream's lens too: camera_stream publishes it with its detections, once
            # the camera has a calibration. Without one, its boxes can't reach the road.
            with open(config_file) as f:
                topics = yaml.safe_load(f)['camera_obstacles']['ros__parameters'][
                    'camera_info_topics']
            topics += [f'/sensors/camera/{c}/camera_info' for c in streaming
                       if f'/sensors/camera/{c}/camera_info' not in topics]
            parameters.append({'camera_info_topics': topics})
            blind = uncalibrated(streaming)
            if blind:
                get_logger('car.launch.py').warning(
                    f'camera_obstacles: {", ".join(blind)}: no calibration '
                    '(aav_camera_stream config/cameras.yaml), so no lens: those boxes '
                    "won't reach the costmap")
        actions.append(Node(package='aav_camera_obstacles', executable='camera_obstacles',
                            name='camera_obstacles', namespace='/', parameters=parameters))
    if lane_part:
        actions += [include('aav_lane_finder', 'lane_finder.launch.py', debug_image=False,
                            lane_finder_impl=impls['lane_finder_impl'])]
    if on('localization'):
        # NDT leading (pose_source:=ndt, TODO 210): only with NDT and its map (checked
        # above); pose_check (aav_pose_check) then feeds ekf_global, as in the sim.
        actions.append(include('aav_localization', 'localization.launch.py',
                               gps=flag('gps'), pose_source=pose_source,
                               ndt_ekf=str(ndt_ekf).lower(),
                               gps_cov_scale=arg('gps_cov_scale'),
                               lane_pose=str(lane_pose).lower(), lane_map=lane_file,
                               lanemap=lanemap if lane_pose else '',
                               lane_pose_impl=impls['lane_pose_impl'],
                               start_x=arg('start_x'),
                               start_y=arg('start_y'), start_yaw=arg('start_yaw'),
                               start_yaw_sigma=arg('start_yaw_sigma'),
                               localization_health_impl=impls['localization_health_impl']))
        if flag('level_body'):
            # The level body (TODO 5c): the IMU's tilt as two leaf frames; its numbers
            # (the IMU's noise, its lag, the springs) from vehicle.yaml and imu_yahboom.yaml.
            actions.append(Node(package='aav_level_body', executable='level_body',
                                name='level_body'))
    if on('navigation'):
        # Always pass a map: an empty `map` here would override navigation's own default,
        # because included launch files share launch arguments.
        empty_map = os.path.join(get_package_share_directory('aav_navigation'), 'maps',
                                 'empty.yaml')
        # The car backs up only if something here sees behind it (Ben, 22 Oct: "Yes the
        # car can reverse"); the stop zone then watches a box behind the rear bumper.
        reversing = flag('reversing')
        blind = vehicle.blind_behind(reversing, radar=on('radar'), lidar=on('lidar'),
                                     rear_camera=rear_camera)
        if not (on('radar') or on('lidar') or flag('stands') or stands_twin):
            raise ValueError('navigation with no forward sensor (lidar and radar both off): '
                             'nothing would stop it for a person. Start one; with the wheels '
                             'up, stands:=true')
        if blind:
            get_logger('car.launch.py').warning(f'reversing: {blind}')
            reversing = False
        # The local costmap reads the sensors this machine runs. Each is passed, on or
        # off, so none can leak in from another file.
        # Only planners whose paths keep to the turning radius, on real data: ours.
        planner = vehicle.check_planner(arg('planner') or vehicle.default_planner(reversing),
                                        real=True)
        actions.append(include('aav_navigation', 'navigation.launch.py',
                               map=arg('map') or empty_map, radar=on('radar'), planner=planner,
                               lidar=on('lidar'), ghost=flag('ghost'),
                               virtual_things=flag('virtual_things'),
                               voxels=bool(flag('voxels') and on('lidar')),
                               voxels_impl=vehicle.check_voxels_impl(arg('voxels_impl')),
                               lidar_group=str(lidar_group).lower(),
                               nav_group=str(flag('nav_group')).lower(),
                               radar_clusters=str(radar_in_nav).lower(),
                               radar_eps='0.8', radar_minimum_points='15',
                               lidar_impl=impls['lidar_impl'],
                               stop_hold_impl=impls['stop_hold_impl'],
                               things_impl=impls['things_impl'],
                               behaviour_impl=impls['behaviour_impl'],
                               stop_zone=stop_zone,
                               program_zone=guard,
                               camera_obstacles=on('camera_obstacles'),
                               camera_guard=rear_camera,
                               # Ours, since Nav2 went (17 Nov, TODO 184): the only
                               # options; the follower is the MPC.
                               navigator=vehicle.DEFAULT_NAVIGATOR,
                               smoother=vehicle.DEFAULT_SMOOTHER,
                               costmap=vehicle.DEFAULT_COSTMAP,
                               # The stack's picks (stack:=car: ours', Ben, 13 Dec), each
                               # one typed by hand winning; the lane parts' files above.
                               behaviour=str(flag('behaviour')).lower(),
                               things=str(things).lower(),
                               # The real car waits behind what stands in a lane, never
                               # passes into the other lane: the pass trusts 30 m of sight
                               # and has no abort (Ben, 23 Dec; the audit's section 9).
                               go_round='false',
                               things_scene=things_scene,
                               # AMCL beside NDT, a check only (the Hall page, 14 Dec).
                               amcl=str(flag('amcl') and on('lidar')).lower(),
                               amcl_map=(os.path.abspath(os.path.expanduser(arg('amcl_map')))
                                         if arg('amcl_map') else ''),
                               kerbs=str(flag('kerbs')).lower(),
                               lane_map=lanes['lane_map'], map_stops=lanes['map_stops'],
                               lane_route=lanes['lane_route'],
                               lane_graph=lane_graph, lanemap=lanemap,
                               lane_costs=lanes['lane_costs'],
                               lane_source=arg('lane_source'),
                               plan_smoothing=vehicle.check_plan_smoothing(
                                   arg('plan_smoothing')),
                               costmap_chunks=vehicle.car_costmap_chunks(
                                   arg('costmap_chunks'), arg('map') or empty_map),
                               local_chunks=arg('local_chunks'),
                               map_correction=arg('map_correction'),
                               replan_from=vehicle.check_replan_from(arg('replan_from')),
                               goal_snap=vehicle.check_goal_snap(arg('goal_snap')),
                               stop_box_check=str(
                                   arg('stop_box_check').lower() != 'false').lower(),
                               car_command=str(vehicle.check_car_command(
                                   arg('car_command'))).lower(),
                               trajectory=str(arg('trajectory').lower() == 'true').lower(),
                               reference=vehicle.check_reference(arg('reference')),
                               reversing=reversing, tracker=tracker))
        # What this run uses, in words, for the cockpit's Algorithms table (aav_run_info).
        # The car has no trial localizers; its follower is the MPC.
        actions.append(Node(package='aav_run_info', executable='run_info', name='run_info',
                            parameters=[{'profile': f'car {machine}', 'planner': planner,
                                         'tracker': tracker,
                                         'lidar': on('lidar'), 'radar': on('radar'),
                                         'voxels': bool(flag('voxels') and on('lidar')),
                                         'ndt': ndt, 'ndt_ekf': pose_ndt or ndt_ekf,
                                         'virtual_things': flag('virtual_things')}]))
    if on('ndt'):
        # NDT on the lot's lidar map (TODO 261), as sim.launch.py runs it: from the start
        # pose, ndt.yaml's parameters, the whole map or its chunks. On the Orin, where
        # the lidar's packets go. Into ekf_global with ndt_ekf (auto: with its map), or
        # leading with pose_source:=ndt; scored only with ndt_ekf:=false.
        actions.append(include('aav_ndt', 'ndt.launch.py', use_sim_time='false',
                               ndt_map=arg('ndt_map').strip(),
                               ndt_chunks=ndt_chunks,
                               ndt_cubes=arg('ndt_cubes').strip().lower() or 'pcd',
                               ndt_x=arg('start_x'), ndt_y=arg('start_y'),
                               ndt_yaw=arg('start_yaw'), ndt_from_global='false',
                               ndt_min_score='', ndt_min_height='', ndt_site='car'))
    # /spine/arm waits for the boot self-test's READY (TODO 255; the UART car too since 26
    # Dec, the audit's A13). Not on the Motor Pi alone: no IMU or odometry there, so the
    # self-test never says READY; a person on the joystick arms it by looking.
    ready = arg('require_ready').strip().lower()
    if ready not in ('auto', 'true', 'false'):
        raise ValueError(f'require_ready:={ready}: auto, true or false')
    ready = machine != 'motor_pi_alone' if ready == 'auto' else ready == 'true'
    # Exactly one backend: legacy_uart_bridge with actuators:=uart, the CAN spine with can.
    uart, encoder = on('legacy_uart'), on('legacy_encoder')
    if on('spine'):
        bridges.package(arg('bridge'))   # rust or python: refuse anything else now
        if installed('ros2_socketcan'):
            actions.append(include('aav_spine_py', 'spine.launch.py', bridge=arg('bridge'),
                                   role=role, require_ready=ready))
        else:
            actions += skipped('spine', 'ros2_socketcan is not installed here (SocketCAN is '
                                        'Linux only)')
        if encoder:
            skipped('legacy_encoder', 'the CAN wheel nodes give /vehicle/odom here; two '
                                      'publishers would stop the output mux')
            encoder = False
    if uart and role == 'spine':
        skipped('legacy_uart', 'actuators:=can: the CAN spine drives the car, and only one '
                               'backend may')
        uart = False
    if uart or encoder:
        # This car's port and frame (empty: legacy.yaml's), from the machine's own
        # car.env: a fact about one Motor Pi's wiring, or the firmware on its ESP32.
        actions.append(include('aav_legacy', 'legacy.launch.py', uart=uart, encoder=encoder,
                               legacy_impl=impls['legacy_impl'], rc_impl=impls['rc_impl'],
                               adaptive_brake=flag('adaptive_brake'),
                               port=arg('legacy_port'), require_ready=ready,
                               frame_version=arg('frame_version'),
                               full_throttle_speed=arg('full_throttle_speed'),
                               car_command=str(vehicle.check_car_command(
                                   arg('car_command'))).lower()))
    if on('mux'):
        # The boot self-test (TODO 255), next to the mux, as the watchdog: every sensor
        # at its rate (the watchdog's word), every actuator answering, every lock alive,
        # the clocks in step. READY or NOT READY and why; it moves nothing. The actuators:
        # the CAN spine's /vehicle/status (actuators:=can), or with today's UART the
        # bridge's frames going out (it can't hear the ESP32 without the uplink).
        actions.append(include(
            'aav_self_test', 'self_test.launch.py', use_sim_time=False,
            self_test_actuators='status' if role == 'spine' else 'link',
            self_test_locks='watchdog,geofence,output_gate' + (',stop_zone' if stop_zone
                                                               else ''),
            self_test_clocks='imu,odom' + (',gps' if flag('gps') else '')))
    if flag('virtual_things') and not flag('world_peer'):
        raise ValueError('virtual_things:=true needs world_peer:=true')
    if on('navigation') and flag('world_peer'):
        # The peer-to-peer world (aav_peer; docs/designs/2026-12-14_p2p-world.md), off by
        # default and never yet run on the car: world_link sends the car's body to the
        # world domain 101. It takes nothing into the stack (virtual_things is its own
        # switch). Its peers and allow-list come from the car file's world: block.
        world_car = the_car or car_files.load(car_files.default_path('real'))
        actions.append(include(
            'aav_peer', 'world_peer.launch.py', car_kind='real', car_name=world_car['name'],
            colour=world_car['colour'], world='',
            world_peers=','.join(world_car['world']['peers']),
            accept=','.join(world_car['world']['accept']),
            world_range='SUBNET', world_domain='101', sim_bodies='false',
            virtual_things=str(flag('virtual_things')).lower(), use_sim_time='false'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('machine', default_value='all',
                              description='config/machines/<machine>.yaml'),
        DeclareLaunchArgument('car_file', default_value='',
                              description='a car file (the digital twin): check the domain '
                                          '(42) and say who this car is on /system/car; '
                                          'empty: neither, as before'),
        DeclareLaunchArgument('target', default_value='car',
                              description="the output mux's target: car, or stands (the real "
                                          'car on its stands: STANDS on the stands slots of '
                                          'the car file, and the /safety/stands interlock)'),
        DeclareLaunchArgument('require_ready', default_value='auto',
                              description="arming (/spine/arm) waits for the boot self-test's "
                                          'READY: auto (yes, but not on motor_pi_alone), '
                                          'true or false. The refusal says which check fails'),
        DeclareLaunchArgument('virtual_things', default_value='false',
                              description='true (needs world_peer): virtual people and cones '
                                          'from the allow-list into the stack; they only add '
                                          'caution; never yet run on the car'),
        DeclareLaunchArgument('world_peer', default_value='false',
                              description='true: the peer-to-peer world (aav_peer world_link): '
                                          "send the car's body to the world domain 101; "
                                          'untested on the car'),
        DeclareLaunchArgument('stands_twin', default_value='false',
                              description='true: the stands model (aav_stands): the car on '
                                          'its stands drives the campus; target stands, the '
                                          'lidar to /sensors/lidar/points_raw, no IMU or GPS '
                                          'driver, sim_imu and sim_gps, NDT off'),
        DeclareLaunchArgument('stands_publisher', default_value='',
                              description='target:=stands only: the one node trusted on '
                                          '/safety/stands (empty: none, the gate waits)'),
        DeclareLaunchArgument('max_speed', default_value='0.3',
                              description="m/s: ego's cap, walking pace unless you say more "
                                          '(max_speed:=1.0, once the tests say so)'),
        # gps, imu, lidar, ndt_ekf and tracker are a car file's slots: declared empty, so
        # one typed by hand wins over it (CAR_FALLBACK gives the default).
        DeclareLaunchArgument('gps', default_value=car_files.CHOSEN,
                              description='false: no GPS anywhere (odometry only), whatever '
                                          'the machine file says (empty: true)'),
        DeclareLaunchArgument('imu', default_value=car_files.CHOSEN,
                              description='false: no IMU driver anywhere, whatever the '
                                          'machine file says (empty: true)'),
        DeclareLaunchArgument('tracker', default_value=car_files.CHOSEN,
                              description='the path follower: mpc (empty too), the '
                                          'one MPC with its barriers'),
        DeclareLaunchArgument('gps_driver', default_value='ublox',
                              description='ublox (u-blox, Pixi too), nmea (any NMEA receiver) '
                                          'or ublox_dgnss (u-blox F9P, apt only). Tentative '
                                          'until the receiver is known: Q18'),
        DeclareLaunchArgument('place', default_value='page',
                              description='whose maps (docs/car-day.md, "Pick the place"): '
                                          "page (the one picked on the web page's Places tab; "
                                          "nobody picked: every map argument's own default), "
                                          'none, or lab, hall, lot, campus or an area of '
                                          'web_maps. A map typed by hand wins, and is said'),
        DeclareLaunchArgument('map', default_value='',
                              description='Map YAML for navigation (default: the empty map)'),
        # The roof's Velodyne VLP-16 (the 16 Oct audit), where the machine file has the
        # lidar part: its driver, and the costmap reading it. false switches it off everywhere.
        DeclareLaunchArgument('lidar', default_value=car_files.CHOSEN,
                              description='false: no lidar driver, and the costmap without the '
                                          'lidar, whatever the machine file says (empty: '
                                          'true)'),
        # Off unless asked for: a pretend person, for stopping tests on the real car with
        # nothing real to hit (aav_ghost, docs/ghost-obstacles.md). Where navigation runs.
        # A trial (docs/designs/2026-10-30_voxels.md): the cubes instead of the flat scan.
        DeclareLaunchArgument('voxels', default_value='false',
                              description='true (with the lidar): the costmap reads the lidar as '
                                          '0.25 m cubes (aav_voxels) instead of the flat scan'),
        DeclareLaunchArgument('lidar_impl', default_value=vehicle.DEFAULT_LIDAR_IMPL,
                              description='rust (aav_lidar; the Python removed 22 Nov): '
                                          'which lidar_scan flattens the lidar'),
        DeclareLaunchArgument('drive_by_wheels', default_value='false',
                              description='true: also wheels_driver: to a point by counting '
                                          'the wheels alone, no GPS, no map; a person '
                                          'confirms, at most 0.5 m/s'),
        DeclareLaunchArgument('drive_to_point_impl',
                              default_value=vehicle.DEFAULT_DRIVE_TO_POINT_IMPL,
                              description='rust (aav_drive_to_point; the Python '
                                          'removed 22 Nov): which point_driver drives to '
                                          'a point'),
        DeclareLaunchArgument('lane_finder_impl',
                              default_value=vehicle.DEFAULT_LANE_FINDER_IMPL,
                              description='rust (aav_lane_finder; the Python removed '
                                          '22 Nov) or learned (a challenger): which '
                                          'lane_finder finds the lane lines'),
        DeclareLaunchArgument('camera_stream_impl',
                              default_value=vehicle.DEFAULT_CAMERA_STREAM_IMPL,
                              description='rust (aav_camera_stream; the Python removed 17 '
                                          'Dec): which camera_stream pulls each camera Pi '
                                          'stream'),
        DeclareLaunchArgument('detector_impl',
                              default_value=vehicle.DEFAULT_DETECTOR_IMPL,
                              description='rust (aav_detector: Core ML on a Mac; TensorRT, '
                                          'CUDA, then the CPU on the Orin; the Python '
                                          'removed 17 Dec; auto means rust): the detector '
                                          'part'),
        DeclareLaunchArgument('things_impl', default_value=vehicle.DEFAULT_THINGS_IMPL,
                              description='rust (aav_things): which things node tracks '
                                          'the cubes (the Python removed 20 Nov)'),
        DeclareLaunchArgument('lidar_group', default_value='true',
                              description='true: lidar_scan, voxels, things and '
                                          'radar_clusters in one program (aav_lidar_group); '
                                          'false: each its own, as before'),
        DeclareLaunchArgument('nav_group', default_value='true',
                              description='true (the default since 15 Dec): costmap, '
                                          'planner, navigator, smoother and follower in one '
                                          'program (aav_nav_group, TODO 23); false: each '
                                          'its own'),
        DeclareLaunchArgument('voxels_impl', default_value=vehicle.DEFAULT_VOXELS_IMPL,
                              description='rust (aav_voxels; the Python went 15 Dec): the '
                                          'voxels node that cuts the cubes'),
        # Rust on the car too (Ben, 16 Nov). The Python twins went on 20 and 22 Nov; the
        # ESP32's bridge and rc_driver still fall back (legacy_impl, rc_impl).
        DeclareLaunchArgument('ego_impl', default_value=vehicle.DEFAULT_EGO_IMPL,
                              description='rust (aav_ego, ego and look_ahead in one '
                                          'process; the Python removed 22 Nov)'),
        DeclareLaunchArgument('behaviour_impl', default_value=vehicle.DEFAULT_BEHAVIOUR_IMPL,
                              description='rust (aav_behaviour; the Python removed 20 Nov), '
                                          'where navigation runs with behaviour:=true'),
        DeclareLaunchArgument('watchdog_impl', default_value=vehicle.DEFAULT_WATCHDOG_IMPL,
                              description='rust (aav_watchdog; the Python removed 20 Nov): '
                                          'the sensor watchdog'),
        DeclareLaunchArgument('io_mux_impl', default_value=vehicle.DEFAULT_IO_MUX_IMPL,
                              description='rust (aav_io_mux; the Python removed 22 Nov): '
                                          'the sensor mux and the output mux'),
        # Ben, 17 Nov ("Rust tomorrow"): the ESP32's UART bridge and rc_driver too.
        DeclareLaunchArgument('legacy_impl', default_value=vehicle.DEFAULT_LEGACY_IMPL,
                              description='rust (aav_legacy; the Python went 17 Dec): '
                                          'legacy_uart_bridge, actuators:=uart'),
        DeclareLaunchArgument('rc_impl', default_value=vehicle.DEFAULT_RC_IMPL,
                              description='rust (aav_rc; the Python went 15 Dec): rc_driver, '
                                          'beside legacy_uart_bridge'),
        DeclareLaunchArgument('geofence_impl', default_value=vehicle.DEFAULT_GEOFENCE_IMPL,
                              description='rust (aav_safety; the Python removed 20 Nov): '
                                          'the geofence'),
        DeclareLaunchArgument('stop_hold_impl', default_value=vehicle.DEFAULT_STOP_HOLD_IMPL,
                              description='rust (aav_safety; the Python removed 20 Nov): '
                                          'stop_hold, with navigation'),
        DeclareLaunchArgument('goal_leash_impl', default_value=vehicle.DEFAULT_GOAL_LEASH_IMPL,
                              description='rust (aav_safety; the Python removed 20 Nov): '
                                          'the goal leash'),
        DeclareLaunchArgument('joy_alive_impl', default_value=vehicle.DEFAULT_JOY_ALIVE_IMPL,
                              description='rust (aav_joy_alive; the Python removed 20 Nov): '
                                          'joy_alive, between joy_node and teleop_twist_joy'),
        DeclareLaunchArgument('stop_sign_impl', default_value=vehicle.DEFAULT_STOP_SIGN_IMPL,
                              description='rust (aav_stop_sign; the Python removed 22 Nov): '
                                          'stop_sign_watcher, the stop_signs part'),
        DeclareLaunchArgument('localization_health_impl',
                              default_value=vehicle.DEFAULT_LOCALIZATION_HEALTH_IMPL,
                              description='rust (aav_localization_health; the Python '
                                          'removed 20 Nov)'),
        DeclareLaunchArgument('ghost', default_value='false',
                              description='true: a pretend person only navigation sees, placed '
                                          'with pixi run ghost ahead 10 (it only adds)'),
        # The car's fence until the test lot's polygon is surveyed (a TODO for the team):
        # 30 m round where it first stood still. Change it per test card, not in passing.
        DeclareLaunchArgument('geofence_radius', default_value='30.0',
                              description='m: the geofence, a circle round where the car '
                                          'first stands still with a good global pose'),
        DeclareLaunchArgument('geofence_site', default_value='',
                              description="a polygon in aav_safety's config/geofence.yaml "
                                          '(map frame) instead of the circle; empty: the '
                                          "machine file's geofence: site:, else the circle"),
        DeclareLaunchArgument('lab', default_value='',
                              description="The web page's Places tab, Lab (the car on "
                                          "stands): the scene's folder, such as "
                                          'maps/scenes/lab; the things node takes its baked '
                                          'room out. Empty: off'),
        DeclareLaunchArgument('places', default_value='false',
                              description="true: the web page's Places tab, Hall, Lot and "
                                          'Campus (their tools run in this repository)'),
        DeclareLaunchArgument('always_record', default_value='light',
                              choices=['off', 'light', 'lidar'],
                              description='With places:=true, the last 30 minutes are always '
                                          'recorded, at most 4 GB (tools/rolling_record.py; '
                                          'KEEP on the page). light: all but the pictures and '
                                          "the lidar's cloud. The page's own choice wins"),
        DeclareLaunchArgument('hall', default_value='false',
                              description='true: the car is in the hall, on the ground, '
                                          "spotters out: the Hall page's held moves may "
                                          'drive it, very slowly'),
        DeclareLaunchArgument('hall_scene', default_value='hall',
                              description="The hall's scene: maps/scenes/<this>"),
        DeclareLaunchArgument('amcl', default_value='false',
                              description='true: AMCL beside NDT, a check only, on amcl_map '
                                          '(needs the lidar)'),
        DeclareLaunchArgument('amcl_map', default_value='',
                              description="AMCL's 2D map (the hall's ndt/map2d.yaml); empty: "
                                          '/map'),
        DeclareLaunchArgument('stands', default_value='false',
                              description='true: the wheels are off the ground. The '
                                          'geofence opens its lock (no fence), and says so '
                                          'loudly; front wheels that roll 1 m hold every '
                                          'program (MOVED). On the ground: never'),
        DeclareLaunchArgument('geofence', default_value='true',
                              description='false: on the ground with no fence, '
                                          'indoors where there is no GPS (gps:=false needs '
                                          'this or stands). The stop zone and the coasting '
                                          'hold stay'),
        # The safety drivers rely on the HUD (PLAN T9.8): no heartbeat, no navigation.
        DeclareLaunchArgument('web_bind', default_value='0.0.0.0',
                              description="the web part's address: 0.0.0.0, every laptop on "
                                          'the car network; 127.0.0.1, this computer only'),
        DeclareLaunchArgument('web_views', default_value='~/aav/web-views',
                              description="the web page's Views tab: the browser views "
                                          '(pixi run web-views --to-orin), when its '
                                          'index.html is there; empty: off'),
        DeclareLaunchArgument('web_views_assets', default_value='~/aav/maps/campus',
                              description="the Views tab's campus model (pixi run campus "
                                          '--to-orin), when there; empty: none'),
        DeclareLaunchArgument('web_maps', default_value='~/aav/maps',
                              description="the Views tab's maps, streamed chunk by chunk "
                                          '(each map a folder with chunks/), when there; '
                                          'empty: the campus model whole (web_views_assets)'),
        DeclareLaunchArgument('web_tls', default_value='~/.config/aav/tls',
                              description='HTTPS on 8781 beside HTTP, with the team '
                                          'certificate in this folder (pixi run tls '
                                          '--to-orin: aav.pem, aav-key.pem), when both are '
                                          'there; empty: plain HTTP only'),
        DeclareLaunchArgument('web_host', default_value='aav-orin',
                              description='the names the web page answers to beside '
                                          "localhost, the computer's own name and IP "
                                          'addresses (comma-separated)'),
        DeclareLaunchArgument('level_body', default_value='false',
                              description='true, where the machine runs localization: the '
                                          "level body (aav_level_body, TODO 5c): the IMU's "
                                          'tilt as base_link -> body -> body_lidar'),
        DeclareLaunchArgument('watch_hud', default_value='true',
                              description='true: the sensor watchdog stops navigation and the AI '
                                          "slot while the HUD's /hud/heartbeat is missing; "
                                          'false: a session with no HUD screen'),
        DeclareLaunchArgument('watch_joy', default_value='true',
                              description='true: the sensor watchdog stops navigation and the AI '
                                          'slot while the joystick is dead or silent (joy_alive); '
                                          'false: a session with no joystick'),
        # NDT on the car (TODO 261): off unless asked for or given its map (ndt_ekf).
        DeclareLaunchArgument('ndt', default_value='false',
                              description="true: NDT on ndt_map, the lot's lidar map, where "
                                          'the machine file has the ndt part (the Orin)'),
        DeclareLaunchArgument('ndt_map', default_value='',
                              description="NDT's map, a .pcd (pixi run map-drive); needed "
                                          'with ndt:=true'),
        DeclareLaunchArgument('ndt_chunks', default_value='',
                              description='with ndt:=true: a folder of the map in 64 m '
                                          'chunks. Empty: the campus tiles ' +
                                          f'({vehicle.CAR_TILES}/ndt, the approved folder, '
                                          'when there), else the whole ndt_map; off: '
                                          'the whole ndt_map'),
        DeclareLaunchArgument('ndt_cubes', default_value='pcd',
                              description="with ndt_chunks: NDT's cubes from the chunks' "
                                          "points (pcd, the car's default) or the voxel "
                                          "map's baked levels (voxels, the simulator's)"),
        DeclareLaunchArgument('gps_cov_scale', default_value='3.0',
                              description="gps_guard's cov_scale: each GPS pose's "
                                          'sigma times this for ekf_global, not for '
                                          'the checks (1: as navsat says, the default '
                                          'until 26 Dec)'),
        DeclareLaunchArgument('ndt_ekf', default_value=car_files.CHOSEN,
                              description='auto (empty too; on with ndt_map:= given and '
                                          'there, and the lidar: NDT runs and ekf_global '
                                          'takes its pose), true (refused without the map) '
                                          'or false'),
        DeclareLaunchArgument('pose_source', default_value='gps',
                              description="gps (today's) or ndt: NDT leads ekf_global, the "
                                          'GPS checks it; only with ndt:=true and ndt_map'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_yaw', default_value='0.0',
                              description='Heading at start, rad counter-clockwise from east'),
        DeclareLaunchArgument('start_yaw_sigma', default_value='',
                              description="the start heading's doubt, rad (1 sigma): empty, "
                                          "ekf_global.yaml's 0.32; 0.05 when start_yaw was "
                                          'measured (on stands, in the lab)'),
        # On again since 1 Nov (Ben: "reverse and uturn should be in"; off 26 Oct-1 Nov,
        # design review F2). Until the wheel sensors tell direction (H5), the speed's sign
        # is the last command's: wrong only if the car is pushed or rolls back (tests.md
        # 4.24). Only where something sees behind (vehicle.blind_behind); at 0.5 m/s at
        # most. People can always reverse (joystick, keyboard, RC); this is navigation only.
        DeclareLaunchArgument('reversing', default_value='true',
                              description='true: the car may back up, at 0.5 m/s at most, '
                                          'where the lidar watches behind; false: forward '
                                          'only'),
        DeclareLaunchArgument('replan_from', default_value=vehicle.DEFAULT_REPLAN_FROM,
                              description='where the navigator replans the same goal from: '
                                          'path (keep the line, the default since 3 Dec, '
                                          'untested on the car) or car (the fallback)'),
        DeclareLaunchArgument('car_command', default_value='false',
                              description='true: navigation sends its steering angle beside '
                                          'each twist, and ego steers by it (no atan, the '
                                          'wheels turn at a standstill); a challenger, 1 Dec, '
                                          'untested on the car'),
        # The league (config/stacks.yaml): the car runs the car stack, ours' picks (Ben,
        # 13 Dec: "Car = ours"). Each switch below is declared empty, "the stack's
        # choice", so one typed by hand wins over it.
        DeclareLaunchArgument('stack', default_value=stacks.CAR,
                              description="car (the default: ours' picks, Ben 13 Dec), best "
                                          "(every level's champion: the car before 13 Dec) or "
                                          'ours (config/stacks.yaml)'),
        DeclareLaunchArgument('lane_map', default_value='',
                              description='the lanes.yaml the lane parts read (empty: '
                                          f'{vehicle.CAR_LANE_MAP}, where pixi run campus '
                                          '--to-orin copies it; none: no lane map). Without '
                                          "it each lane part falls back to its champion's way"),
        DeclareLaunchArgument('lane_pose_impl', default_value=vehicle.DEFAULT_LANE_POSE_IMPL,
                              description='rust (aav_lane_pose; the Python went 15 Dec)'),
        *[DeclareLaunchArgument(name, default_value=stacks.CHOSEN, description=what)
          for name, what in (
              ('lane_pose', "the stack's choice (car: true, with the lane map): the lane "
                            "finder's offset into ekf_global; false: the EKF without it"),
              ('lane_route', "the stack's choice (car: true, with the lane map): the path "
                             "on the right lane's centre; false: the lattice alone"),
              ('lane_graph', "the stack's choice (car: lanemap, the lane layer in the "
                             'tiles beside the lane map; none there: lanes.yaml, said): '
                             "the lane parts' map"),
              ('behaviour', "the stack's choice (car: true): the behaviour planner and the "
                            'road ahead (stop signs, obstacles, the fence, the goal); false: '
                            'none'),
              ('things', "the stack's choice (car: true, where the lidar is): the things, "
                         'so the behaviour planner holds for what moves'),
              ('kerbs', "the stack's choice (car: true, where the lidar is): the kerbs in "
                        'the local costmap and the stop zone'),
              ('plan_smoothing', "the stack's choice (car: strong; nav2: the planner's "
                                 'smoother as before)'),
              ('costmap_chunks', "the stack's choice (car: auto: the chunks beside map:= "
                                 'if any, else the whole map; off: the whole map)'),
              ('local_chunks', "the stack's choice (car: true): the local costmap's static "
                               'layer from the chunks too, with costmap_chunks'),
              ('map_correction', "the stack's choice (car: slow)"),
              ('lane_costs', "the stack's choice (car: false): the lanes as soft costs"),
              ('lane_source', "the stack's choice (car: map): lane_costs' lanes"))],
        DeclareLaunchArgument('trajectory', default_value=vehicle.DEFAULT_TRAJECTORY,
                              description='true (the default since 3 Dec, untested on the '
                                          'car), with the behaviour planner: '
                                          '/world/trajectory too, the road ahead with a '
                                          'planned speed, acceleration and time; false: none'),
        DeclareLaunchArgument('reference', default_value=vehicle.DEFAULT_REFERENCE,
                              description="the follower's speed: trajectory (the default "
                                          'since 3 Dec, untested on the car: '
                                          "/world/trajectory's planned speed, where one is "
                                          "written; else the path's) or path (the "
                                          'fallback)'),
        DeclareLaunchArgument('joy_teleop', default_value=vehicle.DEFAULT_JOY_TELEOP,
                              description="the joystick's driver: stock (teleop_twist_joy, "
                                          'the default) or ackermann (aav_joy_teleop: the '
                                          "stick the wheels' angle, and /drivers/joy/car_cmd; "
                                          'a challenger, untested on the car)'),
        DeclareLaunchArgument('stop_box_check', default_value='true',
                              description=("the planner keeps the stop zone's box clear on "
                                           'every pose it plans (21 Dec); false: the '
                                           "car's outline only, to measure")),
        DeclareLaunchArgument('goal_snap', default_value=vehicle.DEFAULT_GOAL_SNAP,
                              description="the planner's goal: off (the default) or line (a "
                                          "goal less than one cell beside the car's line "
                                          'planned to the line, a challenger, untested on '
                                          'the car)'),
        DeclareLaunchArgument('planner', default_value='',
                              description=', '.join(vehicle.CAR_PLANNERS) + ': the '
                                          'planner on the car; empty: own (ours, the only '
                                          'one since Nav2 went)'),
        DeclareLaunchArgument('bridge', default_value=bridges.DEFAULT,
                              description='spine_bridge in rust (aav_spine) or python '
                                          '(aav_spine_py), where the machine runs the spine'),
        # One Motor Pi's own wiring and its ESP32's firmware, from its car.env (empty:
        # legacy.yaml's). legacy.launch.py checks them.
        DeclareLaunchArgument('legacy_port', default_value='',
                              description="legacy_uart_bridge's serial port, such as "
                                          "/dev/ttyAMA1 (empty: legacy.yaml's)"),
        # 4 since 26 Dec: the wheel speed goes to the ESP32, so its own speed limit works
        # (with 2 it has none on the ground: the audit's 9 fw 2).
        DeclareLaunchArgument('frame_version', default_value='4',
                              description="legacy_uart_bridge's frame: 4 (the Rust firmware, "
                                          'with the wheel speed), 2, 3, or 1 (the 2025-26 C++) '
                                          "(empty: legacy.yaml's)"),
        DeclareLaunchArgument('full_throttle_speed', default_value='',
                              description="legacy_uart_bridge's open mode: m/s at full "
                                          "throttle, as the ESP32's (empty: legacy.yaml's)"),
        # The adaptive brake on the car (TODO 258): off unless asked for.
        DeclareLaunchArgument('adaptive_brake', default_value='false',
                              description='true: the adaptive brake in legacy_uart_bridge, '
                                          'after its pi speed loop (actuators:=uart, '
                                          'speed_loop.mode pi); never above the brake safe max'),
        # The car's wiring, as Ben described it on 23 Oct (the hardware lead confirms):
        # the ESP32 through the Motor Pi's UART, the Orin's CAN bus for sensors.
        DeclareLaunchArgument('actuators', default_value=bridges.DEFAULT_ACTUATORS,
                              description='uart: legacy_uart_bridge drives (the Motor Pi), '
                                          'the CAN bus is read for sensors only; can: the '
                                          'CAN spine drives. The same on every machine'),
        # Watching ROS itself (aav_watch; docs/designs/2026-12-21_watching-ros.md).
        *[DeclareLaunchArgument(name, default_value=watching.DEFAULTS[name],
                                description=text)
          for name, text in watching.SWITCHES.items()],
        OpaqueFunction(function=launch_setup),
    ])

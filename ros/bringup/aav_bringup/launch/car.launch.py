"""
The real car. One launch file for every machine; a machine file picks the parts.

  ros2 launch aav_bringup car.launch.py machine:=orin
      [gps:=true] [gps_driver:=ublox] [map:=<map yaml>] [start_x:=0] [start_y:=0]
      [start_yaw:=0] [max_speed:=0.3]
      [reversing:=true]   (on since 1 Nov: the car may back up, at 0.5 m/s at most, where
                           the machine runs something that sees behind: the lidar, or
                           camera_obstacles with a detector on the rear camera that keeps
                           people. Without, it stays forward only and says why. Until the
                           wheels tell direction (H5), the speed's sign is the last
                           command's. false: forward only)
      [planner:=]         (empty: own, our planner (aav_planner: Nav2's State Lattice in
                           Rust, our primitives), forward or reversing: the only one on the
                           car since Nav2 went (17 Nov). diffusion (the model draws, the
                           guard checks, ours behind it) only with diffusion_trial)
      [replan_from:=path] (the default since 3 Dec, untested on the car: the navigator's
                           replan for the same goal starts on the old path 2 m ahead of the
                           car, so the follower is pulled back to the line; car, the
                           fallback: from the car, Nav2's way)
      [goal_snap:=off]    (line: a challenger, 29 Nov, untested on the car: the planner plans
                           a goal less than one cell beside the car's line to the line)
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
      [tracker:=mppi_lag] (the path follower: mppi_lag only on the car)
      [joy_teleop:=stock]  (ackermann: a challenger, 1 Dec, untested on the car: our
                           joystick driver, aav_joy_teleop_rs, the stick the wheels' angle,
                           and its car command; teleop.launch.py)
      [diffusion_trial:=false]
                          (true: the diffusion planner's car trial, planner:=diffusion
                           only. ego, the follower and the geofence are held to max_speed, which
                           must then be empty (0.5 m/s) or at most 0.5 m/s
                           (vehicle.DIFFUSION_TRIAL_SPEED); every lock as always.
                           diffusion_provider:=, diffusion_python:= pick the model's engine
                           and Python on the Orin; diffusion_impl:=rust the Rust worker
                           (untested on the Orin: docs/onnx.md). docs/car-day.md, the
                           diffusion trial)
      [lidar:=true]       (false: no lidar anywhere, whatever the machine file says)
      [voxels:=false]     (true: the costmap reads the lidar as 0.25 m cubes, aav_voxels, a trial
                           not yet tried on the car: docs/designs/2026-10-30_voxels.md)
      [voxels_impl:=rust] (python: the same cubes from aav_voxels, the fallback)
      [ego_impl:=rust] [behaviour_impl:=rust] [watchdog_impl:=rust]
      [localization_health_impl:=rust] [lidar_impl:=rust] [things_impl:=rust]
      [io_mux_impl:=rust] [legacy_impl:=rust] [rc_impl:=rust] [lane_finder_impl:=rust]
      [joy_alive_impl:=rust] [stop_sign_impl:=rust] [drive_to_point_impl:=rust]
      [camera_stream_impl:=rust]
      [geofence_impl:=rust] [stop_hold_impl:=rust] [goal_leash_impl:=rust]
                          (Rust on the car since Ben, 16 Nov: aav_ego_rs, aav_behaviour_rs,
                           aav_watchdog_rs, aav_localization_health_rs; since 17 Nov
                           aav_lidar_rs, aav_things_rs, aav_io_mux_rs (both muxes),
                           aav_legacy_rs (legacy_uart_bridge), aav_rc_rs (rc_driver),
                           aav_joy_alive_rs (joy_alive) and aav_stop_sign_rs
                           (stop_sign_watcher); since 18 Nov aav_lane_finder_rs
                           (lane_finder, the lane part), aav_drive_to_point_rs
                           (point_driver) and aav_camera_stream_rs (camera_stream, with
                           detector: none).
                           python: the Python node instead, the same names and topics;
                           one switch each, the fall-back if one misbehaves.
                           docs/car-day.md)
      [ghost:=false]      (true: a pretend person only navigation sees, where it runs, for
                           stopping tests with nothing real to hit: pixi run ghost ahead 10)
      [geofence_radius:=30.0] [geofence_site:=] [stands:=false]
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
                           loudly; gps:=false needs it. docs/geofence.md)
      [gps_cov_scale:=1.0] (gps_guard's cov_scale: each GPS pose's sigma times this for
                           ekf_global; at least 1. 1, the car's default: as navsat says)
      [watch_hud:=true]   (the safety drivers rely on the HUD: the sensor watchdog stops
                           navigation and the AI slot while its /hud/heartbeat is missing. false:
                           a session with no HUD screen, said in the test card)
      [bridge:=rust]      (spine_bridge's language, where the machine runs the spine: rust,
                           aav_spine_bridge; or python, aav_spine's)
      [ndt:=false] [ndt_map:=] [ndt_chunks:=] [ndt_ekf:=auto] [pose_source:=gps]
                          (ndt:=true: NDT on the lot's saved lidar map (aav_ndt, Rust), where
                           the machine file has the ndt part (the Orin, beside the lidar), as
                           sim.launch.py runs it: from the start pose, the same parameters,
                           ndt_chunks:= for the map in chunks. Needs ndt_map:= (pixi run
                           map-drive makes it) and the lidar. Never TF.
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
                           Rust firmware (frame_version:=2), whose open loop says 0.9 m/s at
                           full throttle since 2 Dec (full_throttle_speed:=0.9, the same as
                           its ESP32's). Set in its ~/.config/aav/car.env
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
no GPS driver anywhere, and lidar:=false no lidar. A part that can't run here (no
PyTorch, no model file, no usb_cam, no decoder program) is skipped with a warning.

Parts and what they start:
  description     robot_state_publisher (+ joint_state_publisher): the car's frames
  mux, ego        twist_mux -> /control/cmd_vel -> ego -> /ego/actuator_cmd; with the
                  mux, the sensor watchdog (aav_safety): it stops navigation and the AI slot when
                  a sensor they need fails, or the HUD's screen (watch_hud), and they stop
                  too if it goes quiet; and the geofence (aav_safety): every program stops
                  before the fence's edge, or with no trusted global pose; and the boot
                  self-test (aav_self_test_rs, TODO 255): READY or NOT READY and why, on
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
                  port 8554): one camera_stream_<camera> node each (aav_camera_stream),
                  which decodes, undistorts and runs its own detector ->
                  /perception/detections, with the machine file's host, decoder and model.
                  Where the mux runs too, the sensor watchdog watches each camera's
                  detections (<camera>_stream). The pictures stay inside: image_raw only
                  with the lane part (publish_image). docs/camera-pipeline.md
  detector        YOLO on /sensors/camera/front_left/image_raw -> /perception/detections, as
                  object_detector_<machine>, with the machine file's model. Not for a camera
                  the camera_stream part streams: its own detector replaces this one
                  With either part, camera_status_<machine> (ros2 topic pub) says, latched,
                  on /perception/camera/status whether its cameras look for stop signs:
                  NO CAMERA and why when a model, PyTorch or decoder is missing (the part
                  is skipped, the car still drives); the HUD and the web page show it red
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
                  TODO 264). Off on every machine
  localization    ekf_local, ekf_global, navsat_transform
  navigation      our navigation (Nav2's ports, Nav2 deleted 17 Nov: the map server,
                  costmaps, planner, navigator, mppi_lag, smoother, stop zone) ->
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

The detector runs as `python3 -m aav_detector.detector`, the python3 of the environment that
starts this file: on a laptop, the ml environment's PyTorch (pixi run -e ml car laptop);
on the Orin, JetPack's (docs/perception.md).
"""

import os
import re
import shutil
import subprocess

from aav_description import car_file as car_files, cars, vehicle
from aav_spine import bridges
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import evaluate_condition_expression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import yaml

PARTS = ('description', 'mux', 'ego', 'teleop', 'scripted', 'drive_to_point', 'imu', 'gps',
         'radar', 'lidar', 'battery', 'camera', 'camera_stream', 'detector', 'stop_signs',
         'radar_clusters',
         'camera_obstacles', 'lane', 'localization', 'navigation', 'spine', 'legacy_uart',
         'legacy_encoder', 'ndt', 'hud', 'map', 'web')
# What a machine file holds: the parts, the detector's settings and the camera streams'.
SECTIONS = ('parts', 'detector', 'camera_stream', 'geofence')
# Each model format: what runs it, besides PyTorch and Ultralytics, and how to make it.
FORMATS = {
    '.pth': ([], 'pixi run get models'),
    '.pt': ([], 'pixi run get models'),
    '.mlpackage': (['coremltools'], 'pixi run -e ml python3 tools/export_model.py '
                                    '--format coreml [its .pth or .pt] (on a Mac)'),
    '.engine': (['tensorrt'], 'python3 tools/build_engine.py [its .pth or .pt] (on this '
                              'computer, with the python3 of JetPack)'),
}
# Prints the modules a python3 lacks. find_spec looks without importing: no time at all.
MISSING = ('import importlib.util as u, sys; '
           'print(" ".join(m for m in sys.argv[1:] if not u.find_spec(m)))')


def launch_file(package, name):
    return os.path.join(get_package_share_directory(package), 'launch', name)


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


def skipped(part, why):
    """Warn that a part the machine file asks for can't run here; the rest still starts."""
    get_logger('car.launch.py').warning(f'{part}: not started: {why}')
    SKIPPED[part] = why
    return []


CAMERA_STATUS = '/perception/camera/status'


def camera_words(streaming, stream_kind, stream_why, detector_on, detector_started,
                 detector_why):
    """
    Return (missing, words): whether this machine's cameras see no stop signs, and why.

    None when this machine runs no camera part. The camera stays optional (not proven on
    the car): a missing model, library or decoder never stops the launch, but the screens
    show NO CAMERA in red, so nobody thinks stop signs are being seen.
    """
    if stream_why is not None:
        return True, f'the camera streams did not start: {stream_why}'
    if detector_on and not detector_started:
        return True, f'the detector did not start: {detector_why}'
    if streaming and stream_kind == 'none':
        return True, 'detector: none in camera_stream: the streams only, no stop signs'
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


def lacks(modules):
    """Return the python3 on PATH, which the detector runs in, and the modules it lacks."""
    python = shutil.which('python3') or 'python3'
    return python, subprocess.run([python, '-c', MISSING, *modules],
                                  capture_output=True, text=True).stdout.split()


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


def check_model(machine, kind, model):
    """
    Return (the model file, made absolute, None), or (None, why it can't run here).

    A detector and a model file that don't go together is an error: the machine file is
    wrong, on every computer.
    """
    from aav_detector.boxes import check_detector   # here: only machines with a detector need it
    try:
        model = check_detector(kind, model)
    except ValueError as e:
        raise RuntimeError(f'{machine}.yaml: {e}')
    model = os.path.join(workspace(), os.path.expanduser(model))
    runtime, make = FORMATS.get(os.path.splitext(model)[1], ([], 'docs/perception.md'))
    library = 'rfdetr' if kind.strip().lower() == 'rfdetr' else 'ultralytics'
    python, missing = lacks(['torch', library, *runtime])
    if missing:
        return None, (f'{python} has no {", ".join(missing)}. On a laptop: '
                      f'pixi run -e ml car {machine}. On the Orin: '
                      "JetPack's PyTorch and TensorRT (docs/perception.md)")
    if not os.path.exists(model):
        return None, f'{model} is missing. Make it with {make}'
    return model, None


def detector(context, machine, settings):
    """Return the detector part, as object_detector_<machine>, or why it can't start."""
    if not isinstance(settings, dict):
        raise RuntimeError(f'{machine}.yaml: give the detector settings, such as '
                           f'"detector: {{detector: rfdetr}}"')
    defaults = arguments(context, machine, 'aav_detector', 'detector.launch.py', settings,
                         'the detector', fixed=('node_name', 'picture'))
    args = {**defaults, 'labels': 'stop sign', **settings}
    model, why = check_model(machine, str(args['detector']), str(args['model']))
    if why:
        return skipped('detector', why)
    args.update(model=model, picture='',
                node_name='object_detector_' + re.sub(r'\W', '_', machine))
    return [include('aav_detector', 'detector.launch.py', **args)]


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
    Return the labels the streams keep: stop signs, and with camera_obstacles its classes.

    The car's detector part keeps stop signs only, for stop_sign_watcher; camera_obstacles
    needs the road users too.
    """
    labels = ['stop sign']
    if obstacles:
        path = os.path.join(get_package_share_directory('aav_detector'), 'config',
                            'camera_obstacles.yaml')
        with open(path) as f:
            classes = yaml.safe_load(f)['camera_obstacles']['ros__parameters']['classes']
        labels += [c for c in classes if c not in labels]
    return ','.join(labels)


# The car decides these: its sources are real, no stream check's time code, no sim clock,
# and the node's language from its own camera_stream_impl argument.
STREAM_FIXED = ('source', 'time_code', 'use_sim_time', 'camera_stream_impl')


def camera_streams(context, machine, settings, labels, publish_image, impl):
    """
    Return the camera_stream part and the cameras it streams; or skip it, saying why.

    One camera_stream_<camera> node per camera (aav_camera_stream camera_stream.launch.py),
    each pulling rtsp://<host>:8554/<camera> from the camera Pi and running its own
    detector. Skipped, like the detector part, where the decoder program, PyTorch or the
    model file is missing: a stream without its detector would look healthy and see no
    stop signs. detector: none in the machine file runs the streams without, on purpose.
    impl (camera_stream_impl:=) picks the node's language; with a detector the Python
    one runs (vehicle.camera_stream_runs).
    """
    if not isinstance(settings, dict) or not settings.get('host'):
        raise RuntimeError(f"{machine}.yaml: give the camera streams' settings, with the "
                           "camera Pi's address, such as "
                           '"camera_stream: {host: 192.168.1.108, decoder: gst-nvidia}"')
    defaults = arguments(context, machine, 'aav_camera_stream', 'camera_stream.launch.py',
                         settings, 'camera_stream', fixed=STREAM_FIXED)
    args = {**defaults, 'labels': labels, 'publish_image': publish_image, **settings,
            'source': 'real', 'time_code': False, 'use_sim_time': False,
            'camera_stream_impl': impl}
    cameras = streamed(args)
    if not cameras:
        raise RuntimeError(f'{machine}.yaml: camera_stream streams no cameras')
    args['cameras'] = ','.join(cameras)
    decoder = str(args['decoder'])
    if decoder != 'opencv':
        from aav_camera_stream import decoders   # only machines with the streams need it
        try:
            decoders.check(decoder, str(args['transport']))
            # auto always finds one (at worst Pixi's ffmpeg); the node picks it.
            program = '' if decoder == 'auto' else decoders.command(
                decoder, 'rtsp://pi/camera', 2, 2, str(args['transport']),
                decoders.choose(decoder, str(args['program']), workspace()).program,
                str(args['pipeline']), str(args['hwaccel']))[0]
        except ValueError as e:
            raise RuntimeError(f'{machine}.yaml: camera_stream: {e}')
        if program and not found(program):
            return skipped('camera_stream', f'decoder:={decoder} runs {program}, which this '
                                            "computer lacks (gst-nvidia: the Orin's JetPack "
                                            'GStreamer)'), []
    kind = str(args['detector']).strip().lower()
    if kind != 'none':
        model, why = check_model(machine, kind, str(args['model']))
        if why:
            return skipped('camera_stream', why + '. Or detector: none in camera_stream: '
                                                  'the streams and previews only, no stop '
                                                  'signs'), []
        args['model'] = model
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


def io_mux_arguments(target, car, stands_publisher, io_mux_impl):
    """
    Return the arguments for io_mux.launch.py on the car.

    target car: exactly as before. target stands: STANDS only on the car file's stands:
    true slots' topics (none without a car file), and the interlock's one publisher.
    """
    args = {'target': target, 'source': 'real', 'io_mux_impl': io_mux_impl}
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
                         'ndt_map:=<its .pcd> '
                         '(pixi run map-drive makes it)')
    if ndt and not lidar:
        raise ValueError('ndt:=true reads the lidar: lidar:=false leaves it nothing')


# The switches a car file's slots set (config/cars/real.yaml; the digital twin, step 2),
# declared empty so one typed by hand wins over the car file; with neither, these.
CAR_FALLBACK = {'tracker': vehicle.DEFAULT_TRACKER, 'ndt_ekf': vehicle.DEFAULT_NDT_EKF,
                'imu': 'true', 'gps': 'true', 'lidar': 'true'}


def flag_of(context, name):
    """Read a true or false argument as IfCondition reads it."""
    return evaluate_condition_expression(context, [LaunchConfiguration(name)])


def apply_car_file(context, car_file):
    """
    Set each of CAR_FALLBACK's switches: typed, else the car file's, else its fallback.

    Written back into the launch configuration, so this file and every file it includes
    read the result. Return the car file (None without one).
    """
    car, car_args = None, {}
    if car_file:
        car = car_files.load(car_file)
        car_args = car_files.arguments(car)
        car_files.check_switches(car_args, CAR_FALLBACK, 'car.launch.py')
    typed = {n: LaunchConfiguration(n).perform(context) for n in CAR_FALLBACK}
    context.launch_configurations.update(car_files.resolve(typed, car_args, CAR_FALLBACK))
    return car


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

    car_file = arg('car_file').strip()
    the_car = apply_car_file(context, car_file)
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
    # The car has no trial followers: mppi_lag only (the champion).
    tracker = vehicle.check_tracker(arg('tracker'))
    if tracker != vehicle.DEFAULT_TRACKER:
        raise ValueError(f'tracker:={tracker}: the car runs {vehicle.DEFAULT_TRACKER} only '
                         '(the other followers are challengers, in the simulator)')

    def flag(name):
        # As IfCondition reads it: true or 1, false or 0; anything else is an error.
        return evaluate_condition_expression(context, [LaunchConfiguration(name)])

    machine = arg('machine')
    config = load_machine(machine)
    parts = config['parts']
    # The diffusion planner's car trial: only with diffusion_trial:=true, and then the
    # whole car is held to its speed before anything starts. The included files share
    # this launch configuration: ego's cap, the geofence's and the follower's top speed.
    trial = flag('diffusion_trial')
    if trial:
        context.launch_configurations['planner'] = vehicle.check_planner(
            arg('planner') or 'diffusion', real=True, trial=True)
        context.launch_configurations['max_speed'] = (
            f'{vehicle.diffusion_trial_speed(arg("max_speed")):g}')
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
             'geofence_impl': vehicle.check_geofence_impl(arg('geofence_impl')),
             'stop_hold_impl': vehicle.check_stop_hold_impl(arg('stop_hold_impl')),
             'goal_leash_impl': vehicle.check_goal_leash_impl(arg('goal_leash_impl'))}
    get_logger('car.launch.py').info(
        'languages: ' + ' '.join(f'{k}:={v}' for k, v in impls.items())
        + ' (any of them :=python falls back)')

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
    check_ndt(ndt, ndt_map, pose_source, flag('lidar'))

    def on(name):
        # A launch argument can switch a part off, wherever the machine file has it.
        return (bool(parts.get(name, False)) and (name != 'gps' or flag('gps'))
                and (name != 'imu' or flag('imu'))
                and (name != 'lidar' or flag('lidar')) and (name != 'ndt' or ndt))

    # The camera streams first: what they stream decides the detector part and what the
    # sensor watchdog watches. The detector part reads image_raw, which the streams keep
    # inside: so for a streamed camera the stream's own detector replaces it.
    streams, streaming = [], []
    intended = streamed(config.get('camera_stream')) if on('camera_stream') else []
    if on('camera_stream'):
        if on('camera') and 'front_left' in intended:
            raise RuntimeError(f'{machine}.yaml: the camera part (usb_cam) and camera_stream '
                               'both give front_left: pick one')
        streams, streaming = camera_streams(
            context, machine, config.get('camera_stream'),
            stream_labels(on('camera_obstacles')),
            # The lane finder reads the front left picture, here: no network in between.
            publish_image=on('lane') and 'front_left' in intended,
            impl=impls['camera_stream_impl'])
    run_detector = on('detector')
    if run_detector and intended:
        images = detector_images(config.get('detector'))
        taken = [i for i in images if i in {image_topic(c) for c in intended}]
        if taken == images:
            skipped('detector', 'the camera_stream part runs the detector for '
                                f'{", ".join(intended)}, in its own nodes')
            run_detector = False
        elif taken:
            raise RuntimeError(f'{machine}.yaml: the detector reads {", ".join(taken)}, '
                               'which camera_stream keeps inside: set its image and '
                               'extra_images to the other cameras only')

    actions = []
    stop_zone = False   # where navigation runs its stop zone: the self-test watches it
    if on('description'):
        actions.append(include('aav_description', 'description.launch.py'))
    if on('mux'):
        actions.append(include('aav_command_mux', 'mux.launch.py', geofence_lock='true'))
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
                               # The speed and the steering the car really has (audit #1):
                               # ego's speed against the wheels' (a runaway throttle; the
                               # wheels' silence is odom's), and the steering asked against
                               # measured (stuck), where a backend measures it. Silent past
                               # max_age: STOP, as any sensor.
                               + ',speed'
                               + (',steering' if steering_measured(role) else '')
                               + (',hud' if flag('watch_hud') else '')
                               + (',lidar' if on('lidar') else '')
                               + ''.join(f',{c}_stream' for c in streaming),
                               watchdog_impl=impls['watchdog_impl']))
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
                               drive_to_point_impl=impls['drive_to_point_impl']))
    # stands_twin: the real IMU and GPS drivers aren't started (the stands model's stand-ins
    # give their topics), and the lidar's cloud goes to lidar_merge first.
    drivers = {'imu': on('imu') and not stands_twin, 'gps': on('gps') and not stands_twin,
               'radar': on('radar'), 'lidar': on('lidar'), 'battery': on('battery')}
    if any(drivers.values()):
        actions.append(include('aav_sensors', 'sensors.launch.py', **drivers,
                               gps_driver=arg('gps_driver'),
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
            actions.append(include('aav_hud', 'web.launch.py', bind=arg('web_bind'),
                                   port='8780', profile='car', esp32='', domains='42',
                                   use_sim_time='false', **extra))
        else:
            actions += skipped('web', 'aav_hud is not built here '
                                      '(car_install.sh builds its web page)')
    if on('camera'):
        if installed('usb_cam'):
            actions.append(include('aav_sensors', 'cameras.launch.py',
                                   left='/dev/aav/camera_left', right=''))
        else:
            actions += skipped('camera', 'usb_cam is not installed here (it is Linux only)')
    actions += streams
    started = []
    if run_detector:
        started = detector(context, machine, config.get('detector') or {})
        actions += started
    # The camera's status (NO CAMERA when its model, library or decoder is missing).
    stream_settings = config.get('camera_stream')
    stream_kind = (str(stream_settings.get('detector', 'rfdetr'))
                   if isinstance(stream_settings, dict) else 'rfdetr')
    said = camera_words(
        streaming, stream_kind.strip().lower(),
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
    if on('radar_clusters'):
        actions.append(include('aav_radar_clusters', 'radar_clusters.launch.py',
                               mock=False, eps=0.8, minimum_points=15))
    if on('camera_obstacles'):
        config_file = os.path.join(get_package_share_directory('aav_detector'), 'config',
                                   'camera_obstacles.yaml')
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
        actions.append(Node(package='aav_detector', executable='camera_obstacles',
                            name='camera_obstacles', parameters=parameters))
    if on('lane'):
        actions += [include('aav_lane_finder', 'lane_finder.launch.py', debug_image=False,
                            lane_finder_impl=impls['lane_finder_impl'])]
    if on('localization'):
        # NDT leading (pose_source:=ndt, TODO 210): only with NDT and its map (checked
        # above); pose_check (aav_pose_check) then feeds ekf_global, as in the sim.
        actions.append(include('aav_localization', 'localization.launch.py',
                               gps=flag('gps'), pose_source=pose_source,
                               ndt_ekf=str(ndt_ekf).lower(),
                               gps_cov_scale=arg('gps_cov_scale'),
                               start_x=arg('start_x'),
                               start_y=arg('start_y'), start_yaw=arg('start_yaw'),
                               localization_health_impl=impls['localization_health_impl']))
    if on('navigation'):
        # Always pass a map: an empty `map` here would override navigation's own default,
        # because included launch files share launch arguments.
        empty_map = os.path.join(get_package_share_directory('aav_navigation'), 'maps',
                                 'empty.yaml')
        # The car backs up only if something here sees behind it (Ben, 22 Oct: "Yes the
        # car can reverse"); the stop zone then watches a box behind the rear bumper.
        reversing = flag('reversing')
        # The rear camera counts once its detector reads it and keeps people (machine file:
        # detector: {extra_images: /sensors/camera/rear/image_raw, labels: ""}).
        rear_camera = (on('camera_obstacles') and run_detector
                       and watches_behind(config.get('detector')))
        blind = vehicle.blind_behind(reversing, radar=on('radar'), lidar=on('lidar'),
                                     rear_camera=rear_camera)
        stop_zone = on('radar') or on('lidar') or flag('ghost') or rear_camera
        if blind:
            get_logger('car.launch.py').warning(f'reversing: {blind}')
            reversing = False
        # The local costmap reads the sensors this machine runs. Each is passed, on or
        # off, so none can leak in from another file.
        # Only planners whose paths keep to the turning radius, on real data: ours.
        planner = vehicle.check_planner(arg('planner') or vehicle.default_planner(reversing),
                                        real=True, trial=trial)
        trial_args = ({'max_speed': arg('max_speed'),
                       'diffusion_provider': arg('diffusion_provider'),
                       'diffusion_python': arg('diffusion_python'),
                       'diffusion_impl': vehicle.check_diffusion_impl(
                           arg('diffusion_impl'))} if trial else {})
        actions.append(include('aav_navigation', 'navigation.launch.py', **trial_args,
                               map=arg('map') or empty_map, radar=on('radar'), planner=planner,
                               lidar=on('lidar'), ghost=flag('ghost'),
                               voxels=bool(flag('voxels') and on('lidar')),
                               voxels_impl=vehicle.check_voxels_impl(arg('voxels_impl')),
                               lidar_impl=impls['lidar_impl'],
                               stop_hold_impl=impls['stop_hold_impl'],
                               things_impl=impls['things_impl'],
                               behaviour=behaviour, things=behaviour,
                               behaviour_impl=impls['behaviour_impl'],
                               stop_zone=stop_zone,
                               camera_obstacles=on('camera_obstacles'),
                               camera_guard=rear_camera,
                               # Ours, since Nav2 went (17 Nov, TODO 184): the champions,
                               # the only options; the follower is mppi_lag (the default).
                               navigator=vehicle.DEFAULT_NAVIGATOR,
                               smoother=vehicle.DEFAULT_SMOOTHER,
                               costmap=vehicle.DEFAULT_COSTMAP,
                               replan_from=vehicle.check_replan_from(arg('replan_from')),
                               goal_snap=vehicle.check_goal_snap(arg('goal_snap')),
                               car_command=str(vehicle.check_car_command(
                                   arg('car_command'))).lower(),
                               trajectory=str(arg('trajectory').lower() == 'true').lower(),
                               reference=vehicle.check_reference(arg('reference')),
                               reversing=reversing, tracker=tracker))
        # What this run uses, in words, for the cockpit's Algorithms table (aav_run_info).
        # The car has no trial localizers and no trial trackers: mppi_lag, the champion.
        actions.append(Node(package='aav_run_info', executable='run_info', name='run_info',
                            parameters=[{'profile': f'car {machine}', 'planner': planner,
                                         'controller': vehicle.DEFAULT_CONTROLLER,
                                         'tracker': tracker,
                                         'lidar': on('lidar'), 'radar': on('radar'),
                                         'voxels': bool(flag('voxels') and on('lidar')),
                                         'ndt': ndt, 'ndt_ekf': pose_ndt or ndt_ekf}]))
    if on('ndt'):
        # NDT on the lot's lidar map (TODO 261), as sim.launch.py runs it: from the start
        # pose, ndt.yaml's parameters, the whole map or its chunks. On the Orin, where
        # the lidar's packets go. Into ekf_global with ndt_ekf (auto: with its map), or
        # leading with pose_source:=ndt; scored only with ndt_ekf:=false.
        actions.append(include('aav_ndt', 'ndt.launch.py', use_sim_time='false',
                               ndt_map=arg('ndt_map').strip(),
                               ndt_chunks=arg('ndt_chunks').strip(),
                               ndt_x=arg('start_x'), ndt_y=arg('start_y'),
                               ndt_yaw=arg('start_yaw'), ndt_from_global='false',
                               ndt_min_score='', ndt_min_height=''))
    # Exactly one backend: legacy_uart_bridge with actuators:=uart, the CAN spine with can.
    uart, encoder = on('legacy_uart'), on('legacy_encoder')
    if on('spine'):
        bridges.package(arg('bridge'))   # rust or python: refuse anything else now
        if installed('ros2_socketcan'):
            # On the car, /spine/arm waits for the boot self-test's READY (TODO 255).
            actions.append(include('aav_spine', 'spine.launch.py', bridge=arg('bridge'),
                                   role=role, require_ready=True))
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
                               port=arg('legacy_port'),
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
            'aav_self_test_rs', 'self_test.launch.py', use_sim_time=False,
            self_test_actuators='status' if role == 'spine' else 'link',
            self_test_locks='watchdog,geofence,output_gate' + (',stop_zone' if stop_zone
                                                               else ''),
            self_test_clocks='imu,odom' + (',gps' if flag('gps') else '')))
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
        DeclareLaunchArgument('stands_twin', default_value='false',
                              description='true: the stands model (aav_stands): the car on '
                                          'its stands drives the campus; target stands, the '
                                          'lidar to /sensors/lidar/points_raw, no IMU or GPS '
                                          'driver, sim_imu and sim_gps, NDT off'),
        DeclareLaunchArgument('stands_publisher', default_value='',
                              description='target:=stands only: the one node trusted on '
                                          '/safety/stands (empty: none, the gate waits)'),
        DeclareLaunchArgument('max_speed', default_value='',
                              description='m/s: cap ego below config/ego.yaml (a first drive on '
                                          'stands: max_speed:=0.3); empty keeps ego.yaml'),
        DeclareLaunchArgument('diffusion_trial', default_value='false',
                              description='true: the diffusion planner on the car, a trial '
                                          '(planner:=diffusion only), at max_speed 0.5 m/s '
                                          'at most (empty: 0.5). docs/car-day.md'),
        DeclareLaunchArgument('diffusion_provider', default_value='CPUExecutionProvider',
                              description="with diffusion_trial: ONNX Runtime's engine "
                                          '(TensorrtExecutionProvider, CUDAExecutionProvider '
                                          'on the Orin; the CPU if they fail)'),
        DeclareLaunchArgument('diffusion_impl', default_value=vehicle.DEFAULT_DIFFUSION_IMPL,
                              description="with diffusion_trial: the model's worker: python "
                                          '(worker.py) or rust (aav_diffusion_rs; untested '
                                          'on the Orin: docs/onnx.md)'),
        DeclareLaunchArgument('diffusion_python', default_value='',
                              description="with diffusion_trial: the model worker's Python "
                                          "(empty: Pixi's learn environment; on the Orin, "
                                          "one with JetPack's ONNX Runtime for the GPU)"),
        # gps, imu, lidar, ndt_ekf and tracker are a car file's slots: declared empty, so
        # one typed by hand wins over it (CAR_FALLBACK gives the default).
        DeclareLaunchArgument('gps', default_value=car_files.CHOSEN,
                              description='false: no GPS anywhere (odometry only), whatever '
                                          'the machine file says (empty: true)'),
        DeclareLaunchArgument('imu', default_value=car_files.CHOSEN,
                              description='false: no IMU driver anywhere, whatever the '
                                          'machine file says (empty: true)'),
        DeclareLaunchArgument('tracker', default_value=car_files.CHOSEN,
                              description='the path follower: mppi_lag (empty too), the '
                                          'only one on the car'),
        DeclareLaunchArgument('gps_driver', default_value='ublox',
                              description='ublox (u-blox, Pixi too), nmea (any NMEA receiver) '
                                          'or ublox_dgnss (u-blox F9P, apt only). Tentative '
                                          'until the receiver is known: Q18'),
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
                              description='rust (aav_lidar_rs; the Python removed 22 Nov): '
                                          'which lidar_scan flattens the lidar'),
        DeclareLaunchArgument('drive_to_point_impl',
                              default_value=vehicle.DEFAULT_DRIVE_TO_POINT_IMPL,
                              description='rust (aav_drive_to_point_rs; the Python '
                                          'removed 22 Nov): which point_driver drives to '
                                          'a point'),
        DeclareLaunchArgument('lane_finder_impl',
                              default_value=vehicle.DEFAULT_LANE_FINDER_IMPL,
                              description='rust (aav_lane_finder_rs; the Python removed '
                                          '22 Nov) or learned (a challenger): which '
                                          'lane_finder finds the lane lines'),
        DeclareLaunchArgument('camera_stream_impl',
                              default_value=vehicle.DEFAULT_CAMERA_STREAM_IMPL,
                              description='rust or python: which camera_stream pulls each '
                                          'camera Pi stream (aav_camera_stream_rs, or '
                                          'aav_camera_stream); a detector runs the Python one'),
        DeclareLaunchArgument('things_impl', default_value=vehicle.DEFAULT_THINGS_IMPL,
                              description='rust (aav_things_rs): which things node tracks '
                                          'the cubes (the Python removed 20 Nov)'),
        DeclareLaunchArgument('voxels_impl', default_value=vehicle.DEFAULT_VOXELS_IMPL,
                              description='python or rust: which voxels node cuts the '
                                          'cubes (aav_voxels, or aav_voxels_rs)'),
        # Rust on the car too (Ben, 16 Nov). The Python twins went on 20 and 22 Nov; the
        # ESP32's bridge and rc_driver still fall back (legacy_impl, rc_impl).
        DeclareLaunchArgument('ego_impl', default_value=vehicle.DEFAULT_EGO_IMPL,
                              description='rust (aav_ego_rs, ego and look_ahead in one '
                                          'process; the Python removed 22 Nov)'),
        DeclareLaunchArgument('behaviour_impl', default_value=vehicle.DEFAULT_BEHAVIOUR_IMPL,
                              description='rust (aav_behaviour_rs; the Python removed 20 Nov), '
                                          'where navigation runs with behaviour:=true'),
        DeclareLaunchArgument('watchdog_impl', default_value=vehicle.DEFAULT_WATCHDOG_IMPL,
                              description='rust (aav_watchdog_rs; the Python removed 20 Nov): '
                                          'the sensor watchdog'),
        DeclareLaunchArgument('io_mux_impl', default_value=vehicle.DEFAULT_IO_MUX_IMPL,
                              description='rust (aav_io_mux_rs; the Python removed 22 Nov): '
                                          'the sensor mux and the output mux'),
        # Ben, 17 Nov ("Rust tomorrow"): the ESP32's UART bridge and rc_driver too.
        DeclareLaunchArgument('legacy_impl', default_value=vehicle.DEFAULT_LEGACY_IMPL,
                              description='rust (aav_legacy_rs) or python (aav_legacy): '
                                          'legacy_uart_bridge, actuators:=uart'),
        DeclareLaunchArgument('rc_impl', default_value=vehicle.DEFAULT_RC_IMPL,
                              description='rust (aav_rc_rs) or python (aav_rc): rc_driver, '
                                          'beside legacy_uart_bridge'),
        DeclareLaunchArgument('geofence_impl', default_value=vehicle.DEFAULT_GEOFENCE_IMPL,
                              description='rust (aav_safety_rs; the Python removed 20 Nov): '
                                          'the geofence'),
        DeclareLaunchArgument('stop_hold_impl', default_value=vehicle.DEFAULT_STOP_HOLD_IMPL,
                              description='rust (aav_safety_rs; the Python removed 20 Nov): '
                                          'stop_hold, with navigation'),
        DeclareLaunchArgument('goal_leash_impl', default_value=vehicle.DEFAULT_GOAL_LEASH_IMPL,
                              description='rust (aav_safety_rs; the Python removed 20 Nov): '
                                          'the goal leash'),
        DeclareLaunchArgument('joy_alive_impl', default_value=vehicle.DEFAULT_JOY_ALIVE_IMPL,
                              description='rust (aav_joy_alive_rs; the Python removed 20 Nov): '
                                          'joy_alive, between joy_node and teleop_twist_joy'),
        DeclareLaunchArgument('stop_sign_impl', default_value=vehicle.DEFAULT_STOP_SIGN_IMPL,
                              description='rust (aav_stop_sign_rs; the Python removed 22 Nov): '
                                          'stop_sign_watcher, the stop_signs part'),
        DeclareLaunchArgument('localization_health_impl',
                              default_value=vehicle.DEFAULT_LOCALIZATION_HEALTH_IMPL,
                              description='rust (aav_localization_health_rs; the Python '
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
        DeclareLaunchArgument('stands', default_value='false',
                              description='true: the wheels are off the ground. The '
                                          'geofence opens its lock (no fence), and says so '
                                          'loudly. Needed with gps:=false'),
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
        DeclareLaunchArgument('watch_hud', default_value='true',
                              description='true: the sensor watchdog stops navigation and the AI '
                                          "slot while the HUD's /hud/heartbeat is missing; "
                                          'false: a session with no HUD screen'),
        # NDT on the car (TODO 261): off unless asked for or given its map (ndt_ekf).
        DeclareLaunchArgument('ndt', default_value='false',
                              description="true: NDT on ndt_map, the lot's lidar map, where "
                                          'the machine file has the ndt part (the Orin)'),
        DeclareLaunchArgument('ndt_map', default_value='',
                              description="NDT's map, a .pcd (pixi run map-drive); needed "
                                          'with ndt:=true'),
        DeclareLaunchArgument('ndt_chunks', default_value='',
                              description='with ndt:=true: a folder of the map in 64 m '
                                          'chunks (empty: the whole ndt_map)'),
        DeclareLaunchArgument('gps_cov_scale', default_value='1.0',
                              description="gps_guard's cov_scale: each GPS pose's "
                                          'sigma times this for ekf_global (1: as '
                                          "navsat says; the GPS drift league's C: 3)"),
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
                                          'mppi_lag or mpc_lag_rs only, untested on the car'),
        DeclareLaunchArgument('behaviour', default_value='false',
                              description='true: the behaviour planner and the tracked things '
                                          'with navigation: slows for what is ahead and says '
                                          'why; it only ever slows (untested on the car)'),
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
                                          'the default) or ackermann (aav_joy_teleop_rs: the '
                                          "stick the wheels' angle, and /drivers/joy/car_cmd; "
                                          'a challenger, untested on the car)'),
        DeclareLaunchArgument('goal_snap', default_value=vehicle.DEFAULT_GOAL_SNAP,
                              description="the planner's goal: off (the default) or line (a "
                                          "goal less than one cell beside the car's line "
                                          'planned to the line, a challenger, untested on '
                                          'the car)'),
        DeclareLaunchArgument('planner', default_value='',
                              description=', '.join(vehicle.CAR_PLANNERS) + ': the '
                                          'planner on the car; empty: own (ours, the only '
                                          'one since Nav2 went); diffusion only with '
                                          'diffusion_trial'),
        DeclareLaunchArgument('bridge', default_value=bridges.DEFAULT,
                              description='spine_bridge in rust (aav_spine_bridge) or python '
                                          '(aav_spine), where the machine runs the spine'),
        # One Motor Pi's own wiring and its ESP32's firmware, from its car.env (empty:
        # legacy.yaml's). legacy.launch.py checks them.
        DeclareLaunchArgument('legacy_port', default_value='',
                              description="legacy_uart_bridge's serial port, such as "
                                          "/dev/ttyAMA1 (empty: legacy.yaml's)"),
        DeclareLaunchArgument('frame_version', default_value='',
                              description="legacy_uart_bridge's frame: 1 (the 2025-26 C++), "
                                          "2 or 3 (the Rust firmware) (empty: legacy.yaml's)"),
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
        OpaqueFunction(function=launch_setup),
    ])

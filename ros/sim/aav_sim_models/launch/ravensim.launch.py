"""
Ravensim as the car: the world, the car, its sensors, the adapter and the cameras.

  ros2 launch aav_sim_models ravensim.launch.py [world:=empty|test_lot|road|campus]
      [obstacle:=false] [start_x:=0.0] [start_y:=0.0] [start_yaw:=0.0] [lidar:=true]
      [radar:=true] [cameras:=true] [chase_camera:=true] [camera_lockstep:=auto]
      [graphics:=auto] [season:=auto] [sun_time:=] [gps_part:=real] [imu_part:=sim]
      [keeper_slots:=] [gps_announce_delay:=0.0] [sensor_noise:=plain] [car_file:=]
      [wheels_part:=sim]
      [imu_model.<key>:=] [gps_model.<key>:=]
      [actuator_model:=true] [actuators:=] [payload:=0] [adaptive_brake:=false]
      [faults:=false] [spine:=false] [arm:=true] [rc_pad:=false] [rc_pad_mode:=high]
      [esp32:=false] [esp32_loop:=pi] [esp32_impl:=rust] [esp32_status_port:=8766]
      [esp32_arm:=itself]
      [bridge:=rust|python]
      [legacy_impl:=rust]

Ravensim is our own simulator (aav_simulator, Rust; docs/own-simulator.md). It reads the
world file (worlds/*.sdf, model:// from models/), moves the car, casts the lidar's and
radar's rays, and publishes the car's raw streams; the nodes here turn them into the real
car's topics:

  /control/sim/actuator_cmd ──> sim_adapter ──> /vehicle/sim/cmd_vel ──> simulator (the car)
                       (the actuator model: vehicle.yaml's actuators:, unless
                        actuator_model:=false)
  simulator ──> /vehicle/sim/odom, imu, navsat ──> sim_adapter, sim_imu, sim_gps
                ──> /vehicle/odom, /sensors/imu/data_raw, /sensors/gps/fix, /vehicle/status
  simulator ──> /joint_states, /clock, /vehicle/sim/truth (where the car really is, for checks)
  simulator ──> /vehicle/sim/radar/points ──> sim_radar ──> /sensors/radar/points
  simulator ──> /sensors/lidar/points (lidar_link), with lidar:=true

The cameras are their own program (aav_sim_cameras, Bevy, offscreen): they draw the same
world file where /vehicle/sim/truth puts the car, on the camera topics (the chase camera
too). No window. cameras:=false leaves them out, so a computer with no GPU runs it.

camera_lockstep:=auto (the default) holds the simulated clock at each camera's due time
until its picture is out, when tools/software_gl.sh draws them (Mesa's lavapipe, no GPU:
too slow for real time). The world then runs slower than real time, and every camera gets
its full rate in sim time. true or false sets it either way.

spine:=true puts the spine in the loop (docs/history/full-simulation.md step 4): the car's own
spine_bridge takes ego's commands instead of sim_adapter, and spine_sim (car:=ravensim)
runs the spine's firmware logic (spine-core) on its CAN frames,
on the simulated clock:

  /control/sim/actuator_cmd ──> spine_bridge ──> /can/tx ──> spine_sim (the spine's logic)
  spine_sim ──> /vehicle/sim/spine_outputs ──> sim_adapter (the actuator model) ──> Ravensim
  sim_adapter ──> /vehicle/sim/wheels, /vehicle/sim/steering ──> spine_sim
  spine_sim ──> /can/rx ──> spine_bridge ──> /vehicle/odom, status, steering, wheels...

rc_pad:=true (with spine:=true) fits the spine an RC receiver, as on the ESP32, and a
PS4 gamepad plays the FS-i6X (aav_spine_sim's rc_pad, 23 Nov): joy's game_controller_node
reads it, rc_pad turns it into the receiver's channels on /vehicle/bench/rc_channels, and
spine_sim decodes them as the board does, so the firmware's RC rules drive Ravensim's car.
rc_pad_mode:= is where its mode switch starts: high (manual, RC direct) or low (normal: the
right stick up hands the car to the computer, which the 12 s arm_when_open has armed).

esp32:=true puts today's car in the loop instead: the car's own legacy_uart_bridge takes
ego's commands, and sim_esp32 stands in for the ESP32: aav_spine_sim's virtual_esp32,
the Rust firmware's own logic (the spine's 100 ms watchdog, LIMP), over a local TCP socket
in place of the serial wire. esp32_loop:= is the bridge's speed_loop.mode: pi
(feed-forward plus PI on the wheel speed, the default here) or open (the 2025-26 mapping):

  /control/sim/actuator_cmd ──> legacy_uart_bridge ──TCP──> sim_esp32 (the firmware)
  sim_esp32 ──> /vehicle/sim/esp32_outputs ──> sim_adapter (the actuator model)
  sim_adapter ──> /vehicle/odom (the wheel speed, as the car's wheel sensors) ──> the bridge

esp32_sim_speed:= (sim.launch.py's sim_speed:=, which ego drives up to) moves the
firmware's 1.0 m/s cap, the one its overspeed rule trips 0.25 past, to that speed: with
the firmware's own cap, a course at 1.5 m/s braked at 1.25 again and again (18 Dec).

Its page at http://127.0.0.1:8766/bench has Controls, Measure and Tests (web screens
step 4). esp32_impl:= takes only rust (17 Dec: the 2025-26 C++ in Python went, kept at
save/sim-esp32-py-2026-12-17); it stays as the hook for another stand-in.

In the sim the bridge's no-timeout lock is lifted (allow_programs_without_timeout), so
programs drive as on a supervised stand: there is no car to run away.

Still one backend: spine_bridge alone reads ego's commands (/control/sim/actuator_cmd,
from the output mux); bridge:= picks its language, rust (aav_spine, the default)
or python (aav_spine_py). arm:=true (the default) arms the spine 12 s after start-up, as
the bench does, once the output mux says OPEN (aav_spine's arm_when_open:
spine_bridge refuses while the safety gate is shut); /spine/arm arms it again after a stop. The
hardware e-stop and driver faults are the bench's: /vehicle/bench/hw_estop and
/vehicle/bench/driver_faults.

A world renders the sensors (cameras, lidar, radar stand-in) where it says so
(worlds.has_sensors). chase_camera:=true, the default, adds the camera behind and above
the car, for the developer window's scene (pixi run ravensim), and its JPEG:

  sim_cameras ──> /vehicle/sim/chase_camera/image_raw (640 x 360, 10 Hz)
              ──chase_jpeg──> /vehicle/sim/chase_camera/compressed (JPEG)

lidar:=false drops the roof lidar; radar:=false leaves out /sensors/radar/points.

body_springs:=true puts the body on springs (vehicle.yaml's body_springs:, every number
GUESS): braking dips the nose, a turn leans the body out, a kerb lifts it, and the lidar's
and IMU's mast swings on it. body_springs:=<a vehicle file> rides that file's springs
instead, while every driver still reads vehicle.yaml (RUN ALL's hidden car). The lidar,
radar, IMU and GPS ride the sprung body; the cameras draw from /vehicle/sim/sprung. The
truth stays base_link on the ground. Off by default: a flat body, today's streams exactly
(docs/vehicle-model.md, "The body on springs").

sensor_noise:=plain (the default) is today's sensor noise, exactly. sensor_noise:=measured
gives each sensor its car file's component (physics and sensor parts, step 1;
docs/designs/2026-12-06_physics-and-sensor-parts.md): today the IMU's model
(config/sensors/imu_yahboom.yaml, measured in T6.5; its start biases GUESSES), rate
(200 Hz), seed and mount error, from car_file:= (empty: the default virtual car's,
config/cars/virtual.yaml).
imu_model.<key>:=<number> (gyro_white, accel_bias_walk...) typed by hand wins over the
car file and the model file (aav_description car_file.py sensor_params). Since step 2 the
GPS's too (config/sensors/zed_f9r.yaml, GUESS until an RTK drive): a slow drift, and
near the world's buildings jumps and no fix, with a covariance that grows with them;
gps_model.<key>:=<number> (white, drift_sigma, multipath_rate...) typed by hand wins.

gps_part:=world is a perfect GPS: sim_gps adds no noise, and Ravensim none either
(simulator's gps_noise false, plain or measured). Set when this launch starts: the parts
keeper swapping the GPS to world later turns off only sim_gps's.

faults:=true routes the front left camera's picture through sim_camera_relay, and the
roof lidar's cloud through sim_lidar_relay (the simulator's /sensors/lidar/points remapped
to /vehicle/sim/lidar/points), so fault.camera and fault.lidar can freeze or stop them
(faults.py); the other sensors' faults work without it.

stands_twin:=true: the virtual check of the stands model (aav_stands, the digital twin,
step 7): this car stands on its stands and plays the real one. Its body's truth, IMU and
GPS move to /vehicle/sim/body/*, its lidar to /sensors/lidar/points_raw; sim_imu and
sim_gps aren't started here (aav_stands' stands.launch.py starts them on the twin's);
sim_adapter takes /control/car/actuator_cmd (the output mux's target stands) and
announces everything STANDS. Not with spine, esp32 or faults.

obstacle:=true puts the bench's 1 m box in the car's lane, 15 m ahead. start_y and
start_yaw put the car this far left of the world's origin, turned this far left of east
(the EKFs still start at the origin, facing east, as on the bench).

Everything else (sensors filter, localization, our planner, mux, ego) runs as on the car,
with use_sim_time:=true. aav_bringup sim.launch.py starts the lot.
"""


import os
import platform

from aav_description import car_file, cars, vehicle
from aav_sim_models import faults, worlds
from aav_spine_py import bridges
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetLaunchConfiguration, TimerAction)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import yaml

# esp32_impl:= with esp32:=true: the Rust firmware (aav_spine_sim's virtual_esp32), the only
# stand-in since 17 Dec (Ben: "Rust ESP32 default"; the C++ in Python at
# save/sim-esp32-py-2026-12-17).
ESP32_IMPLS = ('rust',)


def flag(context, name):
    return LaunchConfiguration(name).perform(context).lower() == 'true'


def is_real(context, name):
    """Return whether a sensor's switch asks for the real one (lidar:=real)."""
    return LaunchConfiguration(name).perform(context).strip().lower() == 'real'


def spine_in_the_loop(context, v, sim_time):
    """spine_bridge and spine_sim: the car's CAN path, and the spine's own logic."""
    spine_share = FindPackageShare('aav_spine_py').perform(context)
    actions = [
        Node(package=bridges.package(LaunchConfiguration('bridge').perform(context)),
             executable=bridges.EXECUTABLE, name='spine_bridge', namespace='/',
             parameters=[os.path.join(spine_share, 'config', 'spine.yaml'),
                         vehicle.spine_params(v),
                         # /system/source: everything under it is the simulator's.
                         {'source': 'sim'}, sim_time]),
        Node(package='aav_spine_sim', executable='spine_sim', name='spine_sim',
             namespace='/',
             parameters=[{'car': 'ravensim', 'wheelbase': float(v['wheelbase']),
                          'speed_loop': LaunchConfiguration('speed_loop').perform(context),
                          'track': float(v['track']),
                          'wheel_radius': float(v['wheel_diameter']) / 2,
                          'max_steering': float(v['max_steering_angle']),
                          'rc': flag(context, 'rc_pad')}, sim_time]),
    ]
    if flag(context, 'rc_pad'):
        # A gamepad as the FS-i6X and its receiver. rc_pad times the gamepad on this
        # computer's clock (a receiver doesn't wait for the simulated one); spine_sim times
        # the receiver's silence on the simulated clock, as the board does on its own.
        actions += [
            Node(package='joy', executable='game_controller_node', name='rc_pad_joy',
                 remappings=[('joy', '/drivers/rc_pad/joy'),
                             ('joy/set_feedback', '/drivers/rc_pad/joy/set_feedback')],
                 parameters=[sim_time]),
            Node(package='aav_spine_sim', executable='rc_pad', name='rc_pad',
                 namespace='/', output='screen',
                 parameters=[{'mode_start': LaunchConfiguration('rc_pad_mode')
                              .perform(context)}, sim_time]),
        ]
    if flag(context, 'arm'):
        # Once the safety gate is OPEN: spine_bridge refuses before. On a steady clock,
        # not the simulated one.
        actions.append(TimerAction(period=12.0, actions=[Node(
            package=vehicle.ARM_WHEN_OPEN_IMPLS[vehicle.check_arm_when_open_impl(
                LaunchConfiguration('arm_when_open_impl').perform(context))],
            executable='arm_when_open', name='arm_when_open',
            output='screen')]))
    return actions


def esp32_in_the_loop(context, car, sim_time):
    """legacy_uart_bridge and sim_esp32: today's UART path, and the Rust firmware's logic."""
    legacy_share = FindPackageShare('aav_legacy').perform(context)
    config = os.path.join(legacy_share, 'config', 'legacy.yaml')
    with open(config) as f:
        legacy = yaml.safe_load(f)['legacy_uart_bridge']['ros__parameters']
    v = car['vehicle']
    # One port per ROS domain, so two runs on one machine don't meet.
    port = 47000 + int(os.environ.get('ROS_DOMAIN_ID', '0'))
    steering = {'max_steering_angle': float(v['max_steering_angle']),
                'steering_sign': float(legacy['steering_sign'])}
    # The speed loop's car model (speed_loop.mode: pi): vehicle.yaml's actuators:, and the
    # free wheels' on stands (speed_loop.stands_gain = mass / free_wheel_mass).
    model = vehicle.speed_loop_model(car)
    # Its page and /ws: 8766, as the board's stand-in always was; another for a second run
    # on one computer.
    status_port = int(LaunchConfiguration('esp32_status_port').perform(context))
    # The Rust firmware's logic (aav_spine_sim), as node sim_esp32. The frames the bridge
    # sends (1 here, below), and Ravensim's measurements. One dict (a Rust node's launch
    # values in one source: docs/languages.md). The bridge's steering_sign, so the car
    # turns the way the bridge means (TODO 10a: without it every course went in loops).
    esp32 = Node(package='aav_spine_sim', executable='virtual_esp32', name='sim_esp32',
                 parameters=[{'port': port, 'status_port': status_port,
                              'frame_version': 1,
                              'steering_sign': steering['steering_sign'],
                              # ego's top speed here (sim_speed:=): the firmware's cap
                              # follows it, or its overspeed rule brakes the car at 1.25.
                              'sim_max_speed': float(LaunchConfiguration(
                                  'esp32_sim_speed').perform(context) or 0.0),
                              **sim_time}])
    return [
        esp32,
        # One dict, legacy.yaml's values first: a parameter file's node-specific values
        # would beat any dict given beside it (launch_ros sends dicts as /**).
        # legacy_impl:= picks its language: rust (aav_legacy, the default) or python.
        Node(package=vehicle.LEGACY_IMPLS[vehicle.check_legacy_impl(
                 LaunchConfiguration('legacy_impl').perform(context))],
             executable='legacy_uart_bridge', name='legacy_uart_bridge',
             parameters=[{**legacy, **steering, **model,
                          'port': f'socket://127.0.0.1:{port}', 'source': 'sim',
                          'frame_version': 1, 'allow_programs_without_timeout': True,
                          # person: the real car's ARM (/spine/arm); itself: no person here.
                          'arm_by': LaunchConfiguration('esp32_arm').perform(context),
                          'speed_loop.mode': LaunchConfiguration('esp32_loop').perform(context),
                          **sim_time}],
             remappings=[('control/car/actuator_cmd', 'control/sim/actuator_cmd'),
                         ('control/car/heartbeat', 'control/sim/heartbeat')]),
    ]


def chase_jpeg(sim_time):
    """Return the chase camera's JPEG for the developer window's scene (republish)."""
    raw = '/vehicle/sim/chase_camera/image_raw'
    jpeg = '/vehicle/sim/chase_camera'
    return [
        Node(package='image_transport', executable='republish', name='chase_jpeg',
             parameters=[sim_time, {'in_transport': 'raw', 'out_transport': 'compressed'}],
             # Its compressed publisher's name isn't remapped with "out": name both.
             remappings=[('in', raw), ('out', jpeg), ('out/compressed', f'{jpeg}/compressed')]),
    ]


def model_paths(share):
    """model://: aav_sim_models's models first, then GZ_SIM_RESOURCE_PATH (SDF's own)."""
    return [os.path.join(share, 'models')] + [
        p for p in os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep) if p]


def cameras_process(share, world, chase, relay, looks, time_of_year, sun, slot=(),
                    sprung=False, only_chase=False):
    """
    Ravensim's cameras (aav_sim_cameras): the world file, drawn where the car is.

    only_chase: the chase camera alone (cameras:=chase).

    slot: the car file's camera slot's arguments (car_file.camera_args; measured only).
    sprung: drawn from the sprung body (body_springs:=true), not base_link.
    """
    cmd = worlds.sim_cameras_command(worlds.repo_root(__file__), world, model_paths(share),
                                     chase=chase,
                                     relay=faults.CAMERA_RELAYED if relay else '',
                                     looks=looks, time_of_year=time_of_year, sun=sun,
                                     # The car file's slot names the car's cameras: none
                                     # here with the chase camera alone.
                                     extra=() if only_chase else slot, sprung=sprung,
                                     only_chase=only_chase)
    env = worlds.sim_cameras_env(os.environ, platform.system())
    return ExecuteProcess(cmd=cmd, name='sim_cameras', output='screen',
                          additional_env=env or None)


# stands_twin:=true: where the simulator's own body readings go, out of the stands
# model's way (the twin publishes /vehicle/sim/truth, imu and navsat).
STANDS_BODY = [('vehicle/sim/truth', 'vehicle/sim/body/truth'),
               ('vehicle/sim/imu', 'vehicle/sim/body/imu'),
               ('vehicle/sim/navsat', 'vehicle/sim/body/navsat'),
               ('sensors/lidar/points', '/sensors/lidar/points_raw')]


def simulator_gps(gps_part):
    """Return simulator's GPS switch for gps_part:= ({} for real and off: today's)."""
    return {'gps_noise': False} if gps_part == 'world' else {}


def body_springs(context, stands=False):
    """
    Return simulator's body_springs: the vehicle file whose body_springs: it rides, or ''.

    true: vehicle.yaml's. A path to a file: that file's, a car with other springs than the
    one every driver reads (RUN ALL's hidden car, tools/run_all.py). false: none.
    """
    value = LaunchConfiguration('body_springs').perform(context).strip()
    if stands or value.lower() in ('', 'false'):
        return ''
    if value.lower() == 'true':
        return vehicle.config_path()
    if not os.path.isfile(value):
        raise RuntimeError(f'body_springs:={value}: true, false or a vehicle file')
    return value


def simulator_node(context, share, world, car, lidar, radar, lockstep, lidar_relay=False,
                   stands=False, sensors=None):
    """
    Ravensim itself (aav_simulator): the world, the car, its rays and its clock.

    sensors: the sensor components' parameters (car_file.sensor_params): plain's alone,
    {'sensor_noise': 'plain'}, unless given.
    """
    v = car['vehicle']
    mounts = car['sensors']

    def mount(link, part):
        return [float(n) for n in mounts[link][part]]

    models = model_paths(share)
    start = {k: float(LaunchConfiguration(k).perform(context))
             for k in ('start_x', 'start_y', 'start_yaw')}
    x, y = worlds.OBSTACLE
    # faults:=true: the lidar's cloud goes to sim_lidar_relay first, which passes it on
    # through fault.lidar (TODO 246).
    remap = [(faults.LIDAR, faults.LIDAR_RELAYED)] if lidar_relay else []
    if stands:
        remap = STANDS_BODY
    return Node(package='aav_simulator', executable='simulator', name='simulator',
                output='screen', remappings=remap,
                parameters=[{'world': world, 'models': ':'.join(models), **start,
                             'clock_hz': float(LaunchConfiguration('clock_hz').perform(context)),
                             'real_time_factor': float(
                                 LaunchConfiguration('real_time_factor').perform(context)),
                             # TODO 179: noisy, slipping wheels, seeded; off by default.
                             'seed': int(LaunchConfiguration('noise_seed').perform(context)),
                             'wheel_noise': float(
                                 LaunchConfiguration('wheel_noise').perform(context)),
                             'wheel_slip': float(
                                 LaunchConfiguration('wheel_slip').perform(context)),
                             # The car on stands (TODO 272): from the start, or by
                             # /vehicle/sim/set_jacks while it runs.
                             'on_stands': flag(context, 'on_stands') or stands,
                             # The body on springs: vehicle.yaml's body_springs: (off by
                             # default: a flat body, today's streams exactly).
                             'body_springs': body_springs(context, stands),
                             'speed_wheels': LaunchConfiguration('speed_wheels').perform(
                                 context),
                             'wheelbase': float(v['wheelbase']), 'track': float(v['track']),
                             # The outline it collides with: vehicle.yaml's body, not the
                             # node's 2.0 x 1.0 m with a 0.20 m overhang (audit 23 Dec:
                             # reversing, the real bumper is 0.20 m further back).
                             'body_length': float(v['body']['length']),
                             'body_width': float(v['body']['width']),
                             'rear_overhang': float(v['body']['rear_overhang']),
                             'wheel_radius': float(v['wheel_diameter']) / 2.0,
                             'max_steering': float(v['max_steering_angle']),
                             'imu_xyz': mount('imu_link', 'xyz'),
                             'imu_rpy': mount('imu_link', 'rpy'),
                             'gps_xyz': mount('gps_link', 'xyz'),
                             'lidar_xyz': mount('lidar_link', 'xyz'),
                             'lidar_rpy': mount('lidar_link', 'rpy'),
                             'radar_xyz': mount('radar_link', 'xyz'),
                             'radar_rpy': mount('radar_link', 'rpy'),
                             'lidar': lidar, 'radar': radar,
                             'obstacle': flag(context, 'obstacle'),
                             'obstacle_x': x, 'obstacle_y': y,
                             'obstacle_model': os.path.join(share, 'models', 'obstacle',
                                                            'model.sdf'),
                             # Software rendering: the clock waits for each picture.
                             'camera_lockstep': lockstep,
                             # Physics and sensor parts, step 1: plain, or the car
                             # file's sensor components.
                             **(sensors or {'sensor_noise': 'plain'}),
                             # gps_part:=world: no GPS noise in Ravensim either (step 2).
                             **simulator_gps(LaunchConfiguration('gps_part').perform(
                                 context).strip().lower())}])


def launch_setup(context):
    share = FindPackageShare('aav_sim_models').perform(context)
    world = worlds.world_file(share, LaunchConfiguration('world').perform(context))
    sensors = worlds.has_sensors(world)
    # Cameras where the world renders sensors (aav_sim_cameras, Bevy). cameras:=false:
    # none at all, so a computer with no GPU runs Ravensim (M2).
    # cameras:=chase: the chase camera alone (the car's own cameras off).
    chase_only = LaunchConfiguration('cameras').perform(context).lower() == 'chase'
    # cameras:=real, lidar:=real: Ravensim's own still run, but through real_camera and
    # real_lidar (part_real_sensors.launch.py, sim.launch.py), which add the real ones.
    real_camera = is_real(context, 'cameras')
    real_lidar = is_real(context, 'lidar')
    if (real_camera or real_lidar) and (flag(context, 'faults')
                                        or flag(context, 'stands_twin')):
        raise ValueError('lidar:=real and cameras:=real: not with faults:=true or '
                         'stands_twin:=true (each takes the same place)')
    cameras = sensors and (flag(context, 'cameras') or chase_only or real_camera)
    lockstep = cameras and worlds.camera_lockstep(
        LaunchConfiguration('camera_lockstep').perform(context), os.environ)
    looks = worlds.graphics(LaunchConfiguration('graphics').perform(context))
    time_of_year = worlds.season(LaunchConfiguration('season').perform(context))
    sun = worlds.sun_time(LaunchConfiguration('sun_time').perform(context))
    # The lidar only where the world renders it: elsewhere it would publish nothing.
    lidar = sensors and (flag(context, 'lidar') or real_lidar)
    chase = cameras and (chase_only or flag(context, 'chase_camera'))
    radar = sensors and flag(context, 'radar')
    relay = cameras and not chase_only and flag(context, 'faults')
    lidar_relay = lidar and flag(context, 'faults')
    spine = flag(context, 'spine')
    esp32 = flag(context, 'esp32')
    if spine and esp32:
        raise ValueError('spine:=true and esp32:=true are two backends: pick one')
    if flag(context, 'rc_pad') and not spine:
        raise ValueError('rc_pad:=true is an RC receiver on the spine: add spine:=true')
    if LaunchConfiguration('rc_pad_mode').perform(context) not in ('high', 'low'):
        raise ValueError('rc_pad_mode:= is high (manual) or low (normal)')
    if (spine or esp32) and not flag(context, 'actuator_model'):
        raise ValueError('spine:=true and esp32:=true drive the actuator model: '
                         'leave actuator_model:=true')
    if LaunchConfiguration('esp32_loop').perform(context) not in ('pi', 'open'):
        raise ValueError('esp32_loop: pi or open')
    if LaunchConfiguration('esp32_arm').perform(context) not in ('itself', 'person'):
        raise ValueError('esp32_arm: itself or person')
    if LaunchConfiguration('esp32_impl').perform(context) not in ESP32_IMPLS:
        raise ValueError('esp32_impl: rust (the Rust firmware; the 2025-26 C++ in Python '
                         'went on 17 Dec)')
    stands = flag(context, 'stands_twin')
    if stands and (spine or esp32 or flag(context, 'faults')):
        raise ValueError('stands_twin:=true: the actuator model plays the car on its stands '
                         'alone (spine:=false esp32:=false faults:=false)')
    car = vehicle.load()
    v = car['vehicle']
    sim_time = {'use_sim_time': True}
    noise, imu_model, camera_slot = sensor_components(context)
    actions = [
        simulator_node(context, share, world, car, lidar, radar, lockstep,
                       lidar_relay or real_lidar, stands, noise),
        IncludeLaunchDescription(
            os.path.join(FindPackageShare('aav_description').perform(context), 'launch',
                         'description.launch.py'),
            launch_arguments={'use_sim_time': 'true',
                              'joint_state_publisher': 'false'}.items()),
        # Rust (aav_sim_nodes, 17 Dec). namespace='/': rclrs takes the second parameter
        # dict only for a node with a namespace (tools/tests/test_rust_launch_params.py).
        Node(package='aav_sim_nodes', executable='sim_adapter', name='sim_adapter',
             namespace='/',
             parameters=[{'wheelbase': float(v['wheelbase']), 'rendered': sensors,
                          'cameras': cameras,
                          'radar': radar, 'lidar': lidar,
                          'wheel_radius': float(v['wheel_diameter']) / 2.0,
                          'actuator_model': flag(context, 'actuator_model'),
                          'speed_loop': LaunchConfiguration('speed_loop').perform(context),
                          'payload': float(LaunchConfiguration('payload').perform(context)),
                          'adaptive_brake': flag(context, 'adaptive_brake'),
                          'lag_scale': float(LaunchConfiguration('lag_scale').perform(context)),
                          'free_wheel_mass': float(
                              LaunchConfiguration('free_wheel_mass').perform(context)),
                          'odometry': LaunchConfiguration('odometry').perform(context),
                          'actuators': LaunchConfiguration('actuators').perform(context),
                          'spine': spine, 'esp32': esp32,
                          'source': 'stands' if stands else 'sim'}, sim_time],
             remappings=[('control/sim/actuator_cmd', 'control/car/actuator_cmd')]
             if stands else []),
    ]
    if not stands:
        actions += [
            # Each sensor in a process of its own, as on the car: none waits behind another.
            # The IMU is a car file's slot (physics and sensor parts, step 1): its own launch
            # file, which the parts keeper can start alone. imu_part:=sim is sim_imu as
            # before; under sensor_noise:=measured its covariances come from the model.
            imu_part(context, share, imu_model),
            # The GPS is a car file's slot (the digital twin, step 2): its own launch file,
            # which the parts keeper (step 3) can start alone. gps_part:=real is sim_gps
            # as before.
            gps_part(context, share),
        ]
    if radar:
        actions.append(Node(package='aav_sim_nodes', executable='sim_radar',
                            name='sim_radar', parameters=[sim_time]))
    if relay:
        actions.append(Node(package='aav_sim_nodes', executable='sim_camera_relay',
                            name='sim_camera_relay', parameters=[sim_time]))
    if lidar_relay:
        actions.append(Node(package='aav_sim_nodes', executable='sim_lidar_relay',
                            name='sim_lidar_relay', parameters=[sim_time]))
    if spine:
        actions += spine_in_the_loop(context, v, sim_time)
    if esp32:
        actions += esp32_in_the_loop(context, car, sim_time)
    if cameras:
        # The pictures straight onto the camera topics (the radar's rays are the
        # simulator's own).
        actions.append(cameras_process(share, world, chase, relay or real_camera, looks,
                                       time_of_year, sun, camera_slot,
                                       sprung=bool(body_springs(context, stands)),
                                       only_chase=chase_only))
    if chase:
        # The cameras publish the chase picture: only its JPEG for the developer window here.
        actions += chase_jpeg(sim_time)
    return actions


def sensor_components(context):
    """
    Return simulator's sensor parameters, sim_imu's model arguments (step 1) and sim_cameras'.

    sensor_noise:=plain: ({'sensor_noise': 'plain'}, {}, []), and no car file read: today's.
    measured: from car_file:= (empty: the default virtual car's) and imu_model.<key>:=,
    gps_model.<key>:= typed by hand (car_file.sensor_params, imu_relay_params, camera_args).
    """
    profile = car_file.check_profile(LaunchConfiguration('sensor_noise').perform(context))
    if profile == 'plain':
        return car_file.sensor_params({}, profile), {}, []
    path = LaunchConfiguration('car_file').perform(context).strip()
    the_car = car_file.load(path or car_file.default_path(cars.VIRTUAL))
    typed = car_file.typed_imu_model(context.launch_configurations)
    typed_gps = car_file.typed_gps_model(context.launch_configurations)
    # RavenBody step 4: the lidar's, radar's and wheels' components too; the wheels' count
    # is vehicle.yaml's. wheels_part:=ideal (typed, or the car file's): perfect wheels.
    counts = int(vehicle.load()['vehicle']['encoder_counts_per_rev'])
    sensors = car_file.sensor_params(the_car, profile, typed, typed_gps, counts)
    if LaunchConfiguration('wheels_part').perform(context).strip() == car_file.WHEELS_IDEAL:
        sensors = {k: v for k, v in sensors.items() if not k.startswith('wheels_')}
    print(f'[ravensim.launch.py] sensor_noise:=measured: {sensors}', flush=True)
    # RavenBody step 9: the cameras' rates and mount errors, for sim_cameras.
    slot = car_file.camera_args(the_car)
    return sensors, car_file.imu_relay_params(the_car, profile, typed), slot


def imu_part(context, share, model):
    """
    Return the IMU part's launch file, included, or its arguments kept for the keeper.

    model: sim_imu's model arguments (empty under plain: today's covariances).
    """
    arguments = {'imu_part': LaunchConfiguration('imu_part').perform(context),
                 'use_sim_time': 'true', **model}
    if car_file.left_to_keeper('imu', LaunchConfiguration(car_file.KEEPER_SWITCH)
                               .perform(context)):
        return SetLaunchConfiguration(car_file.keeper_key('imu'),
                                      car_file.keeper_text(arguments))
    return IncludeLaunchDescription(os.path.join(share, 'launch', 'part_imu.launch.py'),
                                    launch_arguments=arguments.items())


def gps_part(context, share):
    """
    Return the GPS part's launch file, included, or its arguments kept for the keeper.

    With keeper_slots naming gps, the parts keeper starts it itself (the digital twin,
    step 3).
    """
    arguments = {'gps_part': LaunchConfiguration('gps_part').perform(context),
                 'use_sim_time': 'true',
                 'gps_announce_delay': LaunchConfiguration('gps_announce_delay')
                 .perform(context)}
    if car_file.left_to_keeper('gps', LaunchConfiguration(car_file.KEEPER_SWITCH)
                               .perform(context)):
        return SetLaunchConfiguration(car_file.keeper_key('gps'),
                                      car_file.keeper_text(arguments))
    return IncludeLaunchDescription(os.path.join(share, 'launch', 'part_gps.launch.py'),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty',
                              description='empty, test_lot, road or campus (pixi run campus)'),
        DeclareLaunchArgument('gps_part', default_value='real',
                              description='the GPS part (part_gps.launch.py): real (sim_gps '
                                          'as always), world (no noise) or off'),
        DeclareLaunchArgument('gps_announce_delay', default_value='0.0',
                              description='s before sim_gps announces itself (a test)'),
        DeclareLaunchArgument('imu_part', default_value='sim',
                              description='the IMU part (part_imu.launch.py): sim (sim_imu '
                                          'as always) or off (no IMU)'),
        DeclareLaunchArgument('sensor_noise', default_value='plain',
                              description="plain (today's sensor noise, exactly) or "
                                          "measured (the car file's sensor components)"),
        DeclareLaunchArgument('car_file', default_value='',
                              description='the car file whose sensor components '
                                          'sensor_noise:=measured reads (empty: the '
                                          'default virtual car)'),
        DeclareLaunchArgument(car_file.KEEPER_SWITCH, default_value='',
                              description='slots the parts keeper starts itself (gps, imu): '
                                          'their launch file left out (sim.launch.py '
                                          'keeper:=true)'),
        DeclareLaunchArgument('obstacle', default_value='false',
                              description="the bench's 1 m box in the car's lane, 15 m ahead"),
        DeclareLaunchArgument('start_x', default_value='0.0',
                              description='m: start the car this far ahead (east) of the '
                                          "world's origin"),
        DeclareLaunchArgument('start_y', default_value='0.0',
                              description='m: start the car this far left (north) of the '
                                          "world's origin"),
        DeclareLaunchArgument('start_yaw', default_value='0.0',
                              description='rad: start the car turned this far left of east'),
        DeclareLaunchArgument('wheels_part', default_value='sim',
                              description='the wheels (RavenBody step 4): sim (under '
                                          "sensor_noise:=measured the car file's encoder "
                                          'and slip) or ideal (perfect wheels)'),
        DeclareLaunchArgument('lidar', default_value='true',
                              description='a simulated 16-beam roof lidar, on '
                                          '/sensors/lidar/points (world:=road)'),
        DeclareLaunchArgument('cameras', default_value='true',
                              description='false: no cameras (no picture, no chase camera); '
                              'chase: the chase camera alone; '
                              'so Ravensim runs without a GPU; the lidar and radar stay'),
        DeclareLaunchArgument('camera_lockstep', default_value='auto',
                              description='hold the clock at each picture until it is out: '
                                          'auto (when tools/software_gl.sh draws them, no '
                                          'GPU), true or false'),
        DeclareLaunchArgument('graphics', default_value='auto',
                              description='how much the cameras draw: pretty (grain, sky, '
                                          'haze, grass blades, the season), simple (plain '
                                          'colours, as Gazebo), or auto (pretty on a GPU, '
                                          'simple in software). Tests pin simple'),
        DeclareLaunchArgument('season', default_value='auto',
                              description="the pretty pictures' season: christmas (snow, "
                                          'lights on the trees), none, or auto (Christmas '
                                          'from 25 Nov to 6 Jan). Tests pin none'),
        DeclareLaunchArgument('sun_time', default_value='',
                              description="the pretty pictures' sun: where it is over "
                                          'Carleton at this Ottawa local time, such as '
                                          "2026-06-21T17:30; empty: the world's own sun"),
        DeclareLaunchArgument('chase_camera', default_value='true',
                              description='a camera behind and above the car, for '
                                          "the developer window's scene, as "
                                          '/vehicle/sim/chase_camera/compressed '
                                          '(worlds that render sensors)'),
        DeclareLaunchArgument('radar', default_value='true',
                              description='pass the radar stand-in on, as '
                                          '/sensors/radar/points (world:=road)'),
        DeclareLaunchArgument('actuator_model', default_value='true',
                              description="the actuators as vehicle.yaml's actuators: say "
                                          '(sim_adapter); false: the old instant car'),
        DeclareLaunchArgument('speed_loop', default_value='default',
                              description="the speed loop's profile: default (today's gains)"
                                          ', smooth (TODO 27) or lqi (TODO 3); in '
                                          'the actuator model, or spine_sim with spine:=true'),
        DeclareLaunchArgument('payload', default_value='0',
                              description='kg aboard the modelled car (people, cargo): it '
                                          'speeds up and brakes less. Live: sim_adapter '
                                          'payload'),
        DeclareLaunchArgument('adaptive_brake', default_value='false',
                              description='true: the adaptive brake after the actuator '
                                          "model's speed loop (docs/stopping.md); not with "
                                          'spine or esp32'),
        DeclareLaunchArgument('odometry', default_value='exact',
                              description="exact, or car: the front wheels' mean, no sign, "
                                          'no turn rate'),
        DeclareLaunchArgument('actuators', default_value='',
                              description="the car's own actuator numbers over vehicle.yaml's"
                                          ', "throttle_lag=0.3,drag=0.2": a known car to '
                                          'measure (car-test --hallway --sim); the drivers '
                                          'keep vehicle.yaml'),
        DeclareLaunchArgument('stands_twin', default_value='false',
                              description='true: the virtual check of the stands model: this '
                                          'car on its stands plays the real one (its body '
                                          'on /vehicle/sim/body/*, its lidar on '
                                          '/sensors/lidar/points_raw, all STANDS)'),
        DeclareLaunchArgument('on_stands', default_value='false',
                              description='true: the car starts on stands (on jacks): the '
                                          'rear wheels spin, the car stays put; pixi run '
                                          'jacks down lowers it'),
        DeclareLaunchArgument('speed_wheels', default_value='rear',
                              choices=['rear', 'front'],
                              description='the wheels the odometry reads. rear: the driven '
                                          "ones, the car the stands test needs; front: today's"
                                          ' car (vehicle.yaml speed_wheels), 0 on stands'),
        DeclareLaunchArgument('free_wheel_mass',
                              default_value=str(vehicle.load()['vehicle']['free_wheel_mass']),
                              description='kg the motor moves with the car on stands (the '
                                          'spinning parts, as if on the tyres): a GUESS'),
        DeclareLaunchArgument('lag_scale', default_value='1.0',
                              description="the actuator model's throttle, brake and steering "
                                          'lags times this (a robustness test)'),
        DeclareLaunchArgument('faults', default_value='false',
                              description='true: the front left picture goes through '
                                          'sim_camera_relay, and the lidar through '
                                          'sim_lidar_relay, so fault.camera and fault.lidar '
                                          'can freeze or stop them'),
        DeclareLaunchArgument('spine', default_value='false',
                              description='the spine in the loop: spine_bridge, CAN frames '
                                          "and spine_sim, the spine's own logic, in front "
                                          'of the actuator model'),
        DeclareLaunchArgument('esp32', default_value='false',
                              description="today's car in the loop: legacy_uart_bridge and "
                                          'sim_esp32, the Rust firmware standing in'),
        DeclareLaunchArgument('esp32_arm', default_value='itself',
                              description='with esp32:=true: who arms the bridge: itself, or '
                                          'person (as on the car: pixi run arm --sim)'),
        DeclareLaunchArgument('esp32_impl', default_value='rust',
                              description='with esp32:=true: which ESP32 stands in: rust '
                                          "only (virtual_esp32, the Rust firmware's own, with "
                                          'the bench on its page)'),
        DeclareLaunchArgument('esp32_status_port', default_value='8766',
                              description="with esp32:=true: the ESP32 stand-in's page and "
                                          '/ws on 127.0.0.1 (0: off); another for a second '
                                          'run on this computer'),
        DeclareLaunchArgument('esp32_sim_speed', default_value='',
                              description="with esp32:=true: the simulator's top speed "
                                          "(m/s, sim.launch.py's sim_speed:=); the "
                                          "firmware's cap follows it. Empty: its own, "
                                          '1.0 m/s'),
        DeclareLaunchArgument('esp32_loop', default_value='pi',
                              description="with esp32:=true: the bridge's speed_loop.mode, "
                                          'pi or open'),
        DeclareLaunchArgument('arm_when_open_impl',
                              default_value=vehicle.DEFAULT_ARM_WHEN_OPEN_IMPL,
                              description='rust: arm_when_open, which arms the spine '
                                          "(aav_spine's; the Python removed 22 Nov)"),
        DeclareLaunchArgument('arm', default_value='true',
                              description='with spine:=true: arm the spine after 12 s'),
        DeclareLaunchArgument('rc_pad', default_value='false',
                              description='with spine:=true: an RC receiver on the spine, '
                                          'and a PS4 gamepad as the FS-i6X (rc_pad)'),
        DeclareLaunchArgument('rc_pad_mode', default_value='high',
                              description="with rc_pad:=true: the mode switch's start, "
                                          'high (manual) or low (normal)'),
        DeclareLaunchArgument('legacy_impl', default_value=vehicle.DEFAULT_LEGACY_IMPL,
                              description='with esp32:=true: legacy_uart_bridge in rust '
                                          '(aav_legacy, the only one)'),
        DeclareLaunchArgument('bridge', default_value=bridges.DEFAULT,
                              description='with spine:=true: spine_bridge in rust '
                                          '(aav_spine) or python (aav_spine_py)'),
        DeclareLaunchArgument('noise_seed', default_value='1',
                              description='the sensors noise seed; the same '
                                          'seed, the same streams'),
        DeclareLaunchArgument('wheel_noise', default_value='0',
                              description='m/s of noise on each wheel speed '
                                          'reading (0: off); the odometry then drifts'),
        DeclareLaunchArgument('wheel_slip', default_value='0',
                              description='the wheels read this fraction more '
                                          'than the ground moved (0.02: 2 % too far; 0: off)'),
        DeclareLaunchArgument('body_springs', default_value='false',
                              description='true: the body on springs (vehicle.yaml '
                                          'body_springs:): braking, speeding up and turning '
                                          'pitch and roll the lidar, radar, IMU, GPS and '
                                          'cameras; a vehicle file: its springs instead '
                                          '(a hidden car); false: a flat body, as before'),
        DeclareLaunchArgument('clock_hz', default_value='1000',
                              description='/clock a second (1000). '
                                          'Every node on sim time wakes for each one: 250 '
                                          'is lighter, timers then step in 4 ms'),
        DeclareLaunchArgument('real_time_factor', default_value='1.0',
                              description='simulated seconds per wall second (1.0; 0: as '
                                          'fast as it can). Several virtual cars on one '
                                          'computer keep 1.0 (pixi run virtualcars)'),
        OpaqueFunction(function=launch_setup),
    ])

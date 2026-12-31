"""
Ravensim's Rust nodes as processes: each one's topics, fields, QoS and /system/source.

Each test starts one binary with its parameters on a ROS domain of its own, feeds it what
the simulator would, and reads what comes out, as the Python nodes' callers did. Needs
the workspace built and sourced: `colcon test` runs it.
"""

import math
import os
import signal
import subprocess
import time

import pytest

try:
    from aav_interfaces.msg import DataSource, SensorSource
    from ament_index_python.packages import get_package_prefix
    import rclpy
    from rclpy.qos import (DurabilityPolicy, qos_profile_sensor_data, QoSProfile,
                           ReliabilityPolicy)
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import (BatteryState, CameraInfo, Image, Imu, NavSatFix, NavSatStatus,
                                 PointCloud2, PointField)
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from geometry_msgs.msg import TwistWithCovarianceStamped
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

LATCHED = None if rclpy is None else QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL)
SENSOR_DATA = None if rclpy is None else qos_profile_sensor_data


@pytest.fixture(scope='module')
def ros():
    domain = os.environ.get('AAV_TEST_DOMAIN') or str(190 + os.getpid() % 10)
    os.environ.update(ROS_DOMAIN_ID=domain, ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    rclpy.init()
    node = rclpy.create_node('sim_nodes_test')
    yield node
    node.destroy_node()
    rclpy.shutdown()


class Running:
    """One of the package's binaries, started in its own process group."""

    def __init__(self, name, **params):
        exe = os.path.join(get_package_prefix('aav_sim_nodes'), 'lib', 'aav_sim_nodes', name)
        args = [exe, '--ros-args']
        for key, value in params.items():
            args += ['-p', f'{key}:={value}']
        self.proc = subprocess.Popen(args, start_new_session=True, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT)

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.stop()

    def stop(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.wait()
        return self.proc.stdout.read().decode(errors='replace')


def spin_until(ros, done, seconds=10.0, each=None):
    """Spin until done() (calling each() between spins); return done()."""
    end = time.monotonic() + seconds
    while not done() and time.monotonic() < end:
        if each is not None:
            each()
        rclpy.spin_once(ros, timeout_sec=0.05)
    return done()


def sources_from(ros, announcer, seconds=10.0):
    """Return the announcer's latched /system/source message."""
    got = []
    sub = ros.create_subscription(
        DataSource, '/system/source',
        lambda m: got.append(m) if m.announcer == announcer else None, LATCHED)
    spin_until(ros, lambda: got, seconds)
    ros.destroy_subscription(sub)
    assert got, f'{announcer} announced nothing'
    return got[-1]


def test_mock_battery_drains_and_says_bench(ros):
    states = []
    sub = ros.create_subscription(BatteryState, '/vehicle/battery', states.append, 10)
    with Running('mock_battery', full_voltage=50.0, empty_voltage=40.0, hours=1.0):
        assert spin_until(ros, lambda: len(states) >= 2), 'no battery'
        msg = states[-1]
        assert msg.header.frame_id == 'base_link'
        assert 49.9 < msg.voltage <= 50.0
        assert math.isclose(msg.percentage, (msg.voltage - 40.0) / 10.0, rel_tol=1e-5)
        assert math.isnan(msg.current) and math.isnan(msg.capacity) and msg.present
        assert msg.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        said = sources_from(ros, 'mock_battery')
        assert [(s.name, s.topic, s.source) for s in said.sensors] == [
            ('battery', '/vehicle/battery', SensorSource.BENCH)]
    ros.destroy_subscription(sub)


def test_a_stand_in_never_says_real():
    with Running('mock_battery', source='real') as node:
        node.proc.wait(10)
        assert node.proc.returncode not in (0, None)
        assert 'bench or sim' in node.stop()


def param_set(node, name, value):
    """`ros2 param set`: its output (Set parameter successful, or why not)."""
    out = subprocess.run(['ros2', 'param', 'set', f'/{node}', name, value],
                         capture_output=True, text=True, timeout=30)
    return out.stdout + out.stderr


def cloud(fields, points, stamp=None):
    header = Header(frame_id='lidar_link')
    if stamp is not None:
        header.stamp = stamp
    pf = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
          for i, n in enumerate(fields)]
    return point_cloud2.create_cloud(header, pf, points)


def odometry(speed, yaw=0.0, turn=0.0):
    msg = Odometry()
    msg.twist.twist.linear.x = speed
    msg.twist.twist.angular.z = turn
    msg.pose.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)
    return msg


def test_sim_radar_keeps_the_hits_as_the_ti_radar(ros):
    got = []
    sub = ros.create_subscription(PointCloud2, '/sensors/radar/points', got.append, SENSOR_DATA)
    radar = ros.create_publisher(PointCloud2, '/vehicle/sim/radar/points', SENSOR_DATA)
    odom = ros.create_publisher(Odometry, '/vehicle/sim/odom', 10)
    inf = math.inf
    rays = cloud(('x', 'y', 'z', 'intensity', 'ring', 'speed'),
                 [(4.0, 0.0, 0.0, 9.0, 0.0, -0.5), (inf, inf, inf, 0.0, 0.0, 0.0),
                  (3.0, 4.0, 0.0, 9.0, 0.0, 0.0), (9.0, 0.0, 0.0, 9.0, 0.0, 0.0)])
    with Running('sim_radar'):
        def feed():
            odom.publish(odometry(1.0))
            radar.publish(rays)
        assert spin_until(ros, lambda: got, each=feed), 'no radar'
        spin_until(ros, lambda: False, 0.3, each=feed)
        msg = got[-1]
        assert msg.header.frame_id == 'radar_link'
        assert [f.name for f in msg.fields] == ['x', 'y', 'z', 'intensity', 'velocity']
        points = list(point_cloud2.read_points(msg))
        assert len(points) == 2
        assert [round(float(p[4]), 4) for p in points] == [-1.5, -0.6]
        assert all(p[3] == 1.0 for p in points)
        assert 'Set parameter successful' in param_set('sim_radar', 'fault.radar', 'stop')
        assert 'nan' in param_set('sim_radar', 'fault.radar', 'nan')
        spin_until(ros, lambda: False, 0.5, each=feed)
        count = len(got)
        spin_until(ros, lambda: False, 1.0, each=feed)
        assert len(got) == count, 'a stopped radar still sends'
    ros.destroy_subscription(sub)
    ros.destroy_publisher(radar)
    ros.destroy_publisher(odom)


def test_sim_lidar_relay_passes_on_and_freezes_with_fresh_stamps(ros):
    got = []
    sub = ros.create_subscription(PointCloud2, '/sensors/lidar/points', got.append, 10)
    lidar = ros.create_publisher(PointCloud2, '/vehicle/sim/lidar/points', 10)
    first = cloud(('x', 'y', 'z'), [(1.0, 2.0, 3.0)])
    with Running('sim_lidar_relay'):
        assert spin_until(ros, lambda: got, each=lambda: lidar.publish(first)), 'no lidar'
        assert list(point_cloud2.read_points(got[-1]))[0][0] == 1.0
        assert 'successful' in param_set('sim_lidar_relay', 'fault.lidar', 'freeze')
        later = cloud(('x', 'y', 'z'), [(7.0, 0.0, 0.0)])
        later.header.stamp.sec = 42
        # One of the first may still be on its way: wait for one stamped as the later ones.
        assert spin_until(ros, lambda: got and got[-1].header.stamp.sec == 42,
                          each=lambda: lidar.publish(later)), 'no fresh stamp'
        assert list(point_cloud2.read_points(got[-1]))[0][0] == 1.0
    ros.destroy_subscription(sub)
    ros.destroy_publisher(lidar)


def navsat_fix(latitude=45.0, covariance_type=0, status=-1):
    msg = NavSatFix()
    msg.header.stamp.sec = 100
    msg.latitude, msg.longitude, msg.altitude = latitude, -75.0, 70.0
    msg.status.status = status
    msg.position_covariance_type = covariance_type
    return msg


def test_sim_gps_says_fix_with_its_covariance_and_a_velocity(ros):
    fixes, speeds = [], []
    subs = [ros.create_subscription(NavSatFix, '/sensors/gps/fix', fixes.append, 10),
            ros.create_subscription(TwistWithCovarianceStamped, '/sensors/gps/fix_velocity',
                                    speeds.append, 10)]
    navsat = ros.create_publisher(NavSatFix, '/vehicle/sim/navsat', 10)
    truth = ros.create_publisher(Odometry, '/vehicle/sim/truth', 10)
    with Running('sim_gps', gps_speed_stddev=0.0, antenna_x=0.8):
        def feed():
            truth.publish(odometry(1.0, yaw=0.0, turn=0.5))
            navsat.publish(navsat_fix())
        assert spin_until(ros, lambda: fixes and speeds, each=feed), 'no fix or velocity'
        fix = fixes[-1]
        assert fix.header.frame_id == 'gps_link' and fix.status.status == NavSatStatus.STATUS_FIX
        assert list(fix.position_covariance) == [0.25, 0, 0, 0, 0.25, 0, 0, 0, 1.0]
        assert fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        v = speeds[-1].twist
        assert (round(v.twist.linear.x, 6), round(v.twist.linear.y, 6)) == (1.0, 0.4)
        assert v.covariance[21] == -1.0
        said = sources_from(ros, 'sim_gps')
        assert [(s.name, s.topic, s.source) for s in said.sensors] == [
            ('gps', '/sensors/gps/fix', SensorSource.SIM)]

        assert 'successful' in param_set('sim_gps', 'fault.gps', 'jump')
        fixes.clear()
        spin_until(ros, lambda: False, 0.5, each=feed)
        speeds.clear()
        assert spin_until(ros, lambda: len(fixes) > 3, each=feed)
        assert math.isclose((fixes[-1].latitude - 45.0) * 111195.0, 20.0, rel_tol=1e-6)
        assert not speeds, 'a jumping GPS still sends a velocity'
        # A measured fix keeps its own status and covariance.
        assert 'successful' in param_set('sim_gps', 'fault.gps', 'ok')
        fixes.clear()
        assert spin_until(ros, lambda: fixes and fixes[-1].status.status == -1,
                          each=lambda: navsat.publish(navsat_fix(covariance_type=2)))
    for sub in subs:
        ros.destroy_subscription(sub)
    ros.destroy_publisher(navsat)
    ros.destroy_publisher(truth)


def test_sim_imu_reads_like_the_cars(ros):
    got = []
    sub = ros.create_subscription(Imu, '/sensors/imu/data_raw', got.append, 10)
    imu = ros.create_publisher(Imu, '/vehicle/sim/imu', 10)
    raw = Imu()
    raw.angular_velocity.z = 0.1
    raw.linear_acceleration.x = 0.5
    raw.orientation.w = 0.7
    raw.orientation.z = 0.7
    with Running('sim_imu', model_file='imu_yahboom', source='stands'):
        assert spin_until(ros, lambda: got, each=lambda: imu.publish(raw)), 'no IMU'
        msg = got[-1]
        assert msg.header.frame_id == 'imu_link'
        assert (msg.orientation.z, msg.orientation.w) == (0.0, 1.0)
        assert msg.orientation_covariance[0] == -1.0
        assert math.isclose(msg.angular_velocity_covariance[4],
                            6.6e-05 ** 2 * 200 + 0.002 ** 2, rel_tol=1e-9)  # T6.5's measured white
        assert math.isclose(msg.linear_acceleration_covariance[8],
                            5.0e-04 ** 2 * 200 + 0.05 ** 2, rel_tol=1e-9)
        assert msg.linear_acceleration.x == 0.5
        assert 'successful' in param_set('sim_imu', 'gyro_bias', '0.25')
        got.clear()
        assert spin_until(ros, lambda: got and math.isclose(got[-1].angular_velocity.z, 0.35),
                          each=lambda: imu.publish(raw))
        said = sources_from(ros, 'sim_imu')
        assert [(s.name, s.source) for s in said.sensors] == [('imu', SensorSource.STANDS)]
        assert 'successful' in param_set('sim_imu', 'fault.imu', 'nan')
        got.clear()
        assert spin_until(ros, lambda: got and math.isnan(got[-1].angular_velocity.z),
                          each=lambda: imu.publish(raw))
    ros.destroy_subscription(sub)
    ros.destroy_publisher(imu)


def test_sim_adapter_drives_the_model_and_reports_the_wheels(ros):
    from ackermann_msgs.msg import AckermannDriveStamped
    from aav_interfaces.msg import ActuatorState, VehicleStatus, WheelSpeeds
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import JointState
    seen = {k: [] for k in ('cmd', 'odom', 'status', 'steer', 'brake', 'wheels')}
    subs = [ros.create_subscription(t, n, seen[k].append, 10) for k, t, n in (
        ('cmd', Twist, '/vehicle/sim/cmd_vel'), ('odom', Odometry, '/vehicle/odom'),
        ('status', VehicleStatus, '/vehicle/status'),
        ('steer', ActuatorState, '/vehicle/steering'),
        ('brake', ActuatorState, '/vehicle/brake'),
        ('wheels', WheelSpeeds, '/vehicle/wheels'))]
    drive = ros.create_publisher(AckermannDriveStamped, '/control/sim/actuator_cmd', 10)
    sim_odom = ros.create_publisher(Odometry, '/vehicle/sim/odom', 10)
    joints = ros.create_publisher(JointState, '/joint_states', 10)
    ask = AckermannDriveStamped()
    ask.drive.speed = 1.0
    ask.drive.steering_angle = 0.2
    spin = JointState(name=['front_left_wheel_joint', 'rear_right_wheel_joint'],
                      velocity=[2.0, 4.0])

    def feed():
        drive.publish(ask)
        sim_odom.publish(odometry(0.0, turn=0.1))
        joints.publish(spin)

    with Running('sim_adapter', wheel_radius=0.15, radar='true') as node:
        # The speed loop pushes; the steering motor turns toward 0.2 rad.
        assert spin_until(ros, lambda: seen['cmd'] and seen['cmd'][-1].linear.x > 0.05,
                          seconds=15.0, each=feed), node.stop()
        assert seen['steer'][-1].command == pytest.approx(0.2)
        assert 0.0 < seen['steer'][-1].measured <= 0.2 + 1e-6
        assert seen['brake'][-1].header.frame_id == 'base_link'
        odom = seen['odom'][-1]
        assert (odom.header.frame_id, odom.child_frame_id) == ('odom', 'base_link')
        # Standing still: nearly certain in x and yaw.
        assert odom.twist.covariance[0] == 1e-6 and odom.twist.covariance[14] == 1e3
        assert odom.pose.covariance[0] == 1e3 and odom.pose.covariance[1] == 0.0
        status = seen['status'][-1]
        assert status.mode == VehicleStatus.MODE_COMPUTER and status.armed
        w = seen['wheels'][-1]
        assert (w.front_left, w.rear_right) == (pytest.approx(0.3), pytest.approx(0.6))
        assert math.isnan(w.front_right) and w.direction_measured
        said = sources_from(ros, 'sim_adapter')
        names = [s.name for s in said.sensors]
        assert 'odometry' in names or 'wheels' in names, names
        assert all(s.source == SensorSource.SIM for s in said.sensors)
        # The wheels' fault: both streams.
        assert 'successful' in param_set('sim_adapter', 'fault.odom', 'nan')
        seen['odom'].clear()
        seen['wheels'].clear()
        assert spin_until(ros, lambda: seen['odom'] and seen['wheels']
                          and math.isnan(seen['odom'][-1].twist.twist.linear.x)
                          and math.isnan(seen['wheels'][-1].rear_right), each=feed)
        # Checked when set.
        assert 'successful' not in param_set('sim_adapter', 'fault.steer', 'weak')
        assert 'successful' not in param_set('sim_adapter', 'payload', '2000.0')
        assert 'successful' in param_set('sim_adapter', 'payload', '90')
        # Stale commands: the speed loop brakes to 0.
        seen['brake'].clear()
        assert spin_until(ros, lambda: seen['brake'] and seen['brake'][-1].command > 0.0,
                          seconds=5.0, each=lambda: sim_odom.publish(odometry(0.5)))
    for s in subs:
        ros.destroy_subscription(s)
    for p in (drive, sim_odom, joints):
        ros.destroy_publisher(p)


def test_sim_adapter_refuses_two_backends():
    with Running('sim_adapter', spine='true', esp32='true') as node:
        node.proc.wait(10)
        assert node.proc.returncode not in (0, None)
        assert 'pick one' in node.stop()


def cloud_of(points, frame='lidar_link', stamp=0):
    header = Header(frame_id=frame)
    header.stamp.sec = stamp
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
    return point_cloud2.create_cloud(header, fields, [(*p, 1.0) for p in points])


def test_real_lidar_adds_what_stands_in_front_and_stops_when_silent(ros):
    clouds = []
    subs = [ros.create_subscription(PointCloud2, '/sensors/lidar/points', clouds.append, 10)]
    sim = ros.create_publisher(PointCloud2, '/vehicle/sim/lidar/points', 10)
    real = ros.create_publisher(PointCloud2, '/vehicle/sim/real/lidar/points', 1)
    wall_ahead, wall_beside = (20.0, 0.0, 0.0), (0.0, 20.0, 0.0)
    person, room_wall = (3.0, 0.0, 0.0), (8.0, 0.0, 0.0)
    scan = cloud_of([wall_ahead, wall_beside, (math.inf, 0.0, 0.0)], stamp=77)
    with Running('real_lidar', height=1.5, lidar_xyz='[0.5,0.0,1.5]', max_age=0.5):
        # The real one hasn't spoken: nothing goes on, so the watchdog holds the car.
        assert not spin_until(ros, lambda: clouds, 2.0, lambda: sim.publish(scan))

        def both():
            real.publish(cloud_of([person, room_wall]))
            sim.publish(scan)
        assert spin_until(ros, lambda: clouds, 10.0, both), 'no cloud'
        got = clouds[-1]
        assert got.header.stamp.sec == 77 and got.header.frame_id == 'lidar_link'
        points = {tuple(round(float(v), 2) for v in p) for p in
                  point_cloud2.read_points(got, field_names=('x', 'y', 'z')).tolist()}
        # The person, and the wall beside; the wall behind the person is hidden.
        assert points == {person, wall_beside}
        # Unplugged: silence again.
        spin_until(ros, lambda: False, 0.8)
        clouds.clear()
        assert not spin_until(ros, lambda: clouds, 1.5, lambda: sim.publish(scan))
    for sub in subs:
        ros.destroy_subscription(sub)


def test_real_camera_takes_the_virtual_ones_stamp_and_size(ros):
    pictures = []
    sub = ros.create_subscription(Image, '/sensors/camera/front_left/image_raw',
                                  pictures.append, 1)
    sim = ros.create_publisher(Image, '/vehicle/sim/camera/front_left/image_raw', 1)
    real = ros.create_publisher(Image, '/vehicle/sim/real/camera/front_left/image_raw', 1)
    info = ros.create_publisher(CameraInfo, '/sensors/camera/front_left/camera_info', 10)
    lens = CameraInfo(width=64, height=36)
    lens.k = [34.3, 0.0, 32.0, 0.0, 34.3, 18.0, 0.0, 0.0, 1.0]
    drawn = Image(width=64, height=36, step=192, encoding='rgb8', data=bytes(64 * 36 * 3))
    drawn.header.frame_id, drawn.header.stamp.sec = 'camera_left_link', 55
    blue = Image(width=128, height=72, step=384, encoding='bgr8',
                 data=bytes([250, 0, 0]) * (128 * 72))

    def each():
        info.publish(lens)
        real.publish(blue)
        sim.publish(drawn)
    with Running('real_camera', view=1.2):
        assert spin_until(ros, lambda: pictures, 10.0, each), 'no picture'
    got = pictures[-1]
    assert (got.width, got.height, got.encoding) == (64, 36, 'rgb8')
    assert got.header.stamp.sec == 55 and got.header.frame_id == 'camera_left_link'
    middle = (18 * 64 + 32) * 3
    assert list(got.data[middle:middle + 3]) == [0, 0, 250]
    ros.destroy_subscription(sub)

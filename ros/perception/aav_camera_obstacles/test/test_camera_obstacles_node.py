"""
The camera_obstacles process: a person's box becomes points on the road.

It starts the built node on its own ROS domain, on this computer only, gives it the bench
camera's lens (CameraInfo), its place on the car (a static TF: 1.8 m ahead, 1.2 m up,
level) and a person 0.5 m wide 10 m ahead of the camera, as the detector would. The
points must lie 11.8 m ahead of base_link, 0.25 m either side; a stop sign's box must add
none. Then a clean exit on Ctrl-C. Needs the workspace built and sourced: `colcon test`.
"""

import os
import signal
import struct
import subprocess
import time

import pytest

try:
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import TransformStamped
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, PointCloud2
    from tf2_msgs.msg import TFMessage
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
except ImportError:
    rclpy = None

pytestmark = pytest.mark.skipif(rclpy is None, reason='needs ROS sourced: colcon test')

FRAME = 'camera_front_left_link'
REAR = 'camera_rear_link'
FX, CX, CY = 343.0, 320.0, 180.0


def stop(node):
    if node.poll() is None:
        os.killpg(node.pid, signal.SIGINT)
        try:
            return node.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(node.pid, signal.SIGKILL)
            node.wait()
    return None


def box(label, cx, cy, w, h):
    d = Detection2D()
    d.bbox.center.position.x, d.bbox.center.position.y = cx, cy
    d.bbox.size_x, d.bbox.size_y = w, h
    hyp = ObjectHypothesisWithPose()
    hyp.hypothesis.class_id, hyp.hypothesis.score = label, 0.9
    d.results.append(hyp)
    return d


def points(cloud):
    return [struct.unpack_from('<fff', bytes(cloud.data), i * 12)[:2]
            for i in range(cloud.width)]


def test_a_person_becomes_points_on_the_road():
    domain = int(os.environ.get('AAV_TEST_DOMAIN') or 200 + (os.getpid() + 3) % 20)
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    exe = os.path.join(get_package_prefix('aav_camera_obstacles'), 'lib',
                       'aav_camera_obstacles', 'camera_obstacles')
    node = subprocess.Popen(
        [exe, '--ros-args', '-p',
         'camera_info_topics:=[/sensors/camera/front_left/camera_info]'],
        env=env, start_new_session=True)
    rclpy.init(domain_id=domain)
    try:
        ros = rclpy.create_node('camera_obstacles_test')
        got = []
        ros.create_subscription(PointCloud2, '/perception/camera_obstacles', got.append, 10)
        rear = []
        ros.create_subscription(PointCloud2, '/perception/camera_obstacles/rear', rear.append, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        tf = ros.create_publisher(TFMessage, '/tf_static', latched)
        info = ros.create_publisher(CameraInfo, '/sensors/camera/front_left/camera_info', 10)
        boxes = ros.create_publisher(Detection2DArray, '/perception/detections', 10)
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'base_link', FRAME
        t.transform.translation.x, t.transform.translation.z = 1.8, 1.2
        t.transform.rotation.w = 1.0
        back = TransformStamped()
        back.header.frame_id, back.child_frame_id = 'base_link', REAR
        back.transform.translation.z = 1.2
        back.transform.rotation.z = 1.0       # it looks behind
        tf.publish(TFMessage(transforms=[t, back]))
        lens = CameraInfo(width=640, height=360)
        lens.header.frame_id = FRAME
        lens.k = [FX, 0.0, CX, 0.0, FX, CY, 0.0, 0.0, 1.0]
        # A person 0.5 m wide, feet 10 m ahead of the camera; a stop sign beside them.
        width, bottom = FX * 0.5 / 10.0, CY + FX * 1.2 / 10.0
        msg = Detection2DArray()
        msg.header.frame_id = FRAME
        msg.detections = [box('person', CX, bottom - 40.0, width, 80.0),
                          box('stop sign', CX + 100.0, bottom - 40.0, 30.0, 80.0)]
        start = time.monotonic()
        while time.monotonic() - start < 30 and not any(c.width for c in got):
            assert node.poll() is None, 'camera_obstacles stopped'
            info.publish(lens)
            msg.header.stamp = ros.get_clock().now().to_msg()
            boxes.publish(msg)
            rclpy.spin_once(ros, timeout_sec=0.2)
        clouds = [c for c in got if c.width]
        assert clouds, 'no points from camera_obstacles'
        cloud = clouds[-1]
        assert cloud.header.frame_id == 'base_link' and cloud.point_step == 12
        found = points(cloud)
        assert len(found) == 6, found                     # the person only, 0.1 m apart
        assert all(abs(x - 11.8) < 1e-3 for x, _ in found)
        assert abs(found[0][1] - 0.25) < 1e-3 and abs(found[-1][1] + 0.25) < 1e-3
        # The front camera alone: the rear's own topic stays silent, so the stop zone knows.
        assert not rear
        # The rear camera sees nobody: an empty cloud each picture, not silence.
        empty, lens.header.frame_id = Detection2DArray(), REAR
        empty.header.frame_id = REAR
        start = time.monotonic()
        while time.monotonic() - start < 30 and not rear:
            info.publish(lens)
            empty.header.stamp = ros.get_clock().now().to_msg()
            boxes.publish(empty)
            rclpy.spin_once(ros, timeout_sec=0.2)
        assert rear and rear[-1].width == 0
        assert stop(node) == 0
    finally:
        stop(node)
        rclpy.try_shutdown()

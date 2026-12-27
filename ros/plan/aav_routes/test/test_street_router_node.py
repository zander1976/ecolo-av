"""
Test the Rust street_router process, with a fake router, navsat_transform and navigator.

A destination in, the route out, then sent to the navigator only when asked. The router
is a fake over HTTP. (The Python node's test, 17 Dec: the same cases, now against the
Rust process; the Python node is at the tag save/street-router-py-2026-12-17.)

Needs ROS sourced: `colcon test` runs it. It stays on this computer, on a domain of its
own (it uses absolute names). Before, on GitHub's Macs it reached the network and never
ended (TODO 42): stopping Cyclone DDS, the last node joins the thread that reads
multicast, which waits for a packet the computer sends itself, and that one never came.
"""

from http.server import BaseHTTPRequestHandler, HTTPServer
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import threading
import time

import pytest

# Not pytest.importorskip: ROS's launch_testing plugin then skips the whole folder.
try:
    from ament_index_python.packages import get_package_prefix
    from ament_index_python.resources import has_resource
    from geographic_msgs.msg import GeoPath, GeoPointStamped
    from nav2_msgs.action import FollowGPSWaypoints
    from nav_msgs.msg import Path as PathMsg
    import rclpy
    from rclpy.action import ActionServer
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from robot_localization.srv import FromLL
    from sensor_msgs.msg import NavSatFix
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
except ImportError:
    rclpy = None
from aav_routes import campus_graph as cg  # noqa: I100
from test_campus_graph import ll, write_osm  # noqa: I100 (this folder's own test)

# Pixi's Jazzy alone (bare tools/test.sh) has no aav_routes: it needs the workspace sourced.
pytestmark = pytest.mark.skipif(
    rclpy is None or not has_resource('packages', 'aav_routes'),
    reason='needs the workspace sourced: colcon test')

ANSWER = (Path(__file__).resolve().parent / 'fixtures'
          / 'valhalla_carleton_lansdowne.json').read_bytes()
CARLETON = (45.3876, -75.6960)
LANSDOWNE = (45.3983, -75.6838)


class FakeRouter(BaseHTTPRequestHandler):
    """Valhalla's /route, answering with the recorded route whatever is asked."""

    asked = []

    def do_POST(self):     # http.server's name
        FakeRouter.asked.append(json.loads(self.rfile.read(int(self.headers['Content-Length']))))
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.end_headers()
        self.wfile.write(ANSWER)

    def log_message(self, *args):
        pass


@pytest.fixture
def router():
    server = HTTPServer(('127.0.0.1', 0), FakeRouter)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    FakeRouter.asked = []
    yield f'http://127.0.0.1:{server.server_port}'
    server.shutdown()


class Ros:
    """The Rust street_router as a process, and a fake car (fix, /fromLL, navigator) here."""

    def __init__(self, **params):
        domain = os.environ.get('AAV_TEST_DOMAIN') or str(random.randint(150, 230))
        os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', ROS_DOMAIN_ID=domain)
        exe = os.path.join(get_package_prefix('aav_routes'), 'lib', 'aav_routes',
                           'street_router')
        args = [exe, '--ros-args']
        for k, v in params.items():
            args += ['-p', f'{k}:={v}']
        self.process = subprocess.Popen(args, env=dict(os.environ), start_new_session=True,
                                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        rclpy.init(domain_id=int(domain))
        self.car = rclpy.create_node('fake_car')
        group = ReentrantCallbackGroup()
        self.car.create_service(FromLL, '/fromLL', self.from_ll, callback_group=group)
        self.goals = []
        ActionServer(self.car, FollowGPSWaypoints, '/follow_gps_waypoints', self.execute,
                     callback_group=group)
        self.fix = self.car.create_publisher(NavSatFix, '/localization/gps/fix', 10)
        self.fixing = False     # send_fix(): a fix at 10 Hz from then on, as a GPS does
        self.at = CARLETON      # where the fix says the car is
        self.car.create_timer(0.1, self.tick, callback_group=group)
        self.dest = self.car.create_publisher(GeoPointStamped,
                                              '/drivers/nav/route/destination', 10)
        self.place = self.car.create_publisher(String, '/drivers/nav/route/place', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.got = {'status': [], 'waypoints': [], 'path': []}
        for name, kind in (('status', String), ('waypoints', GeoPath), ('path', PathMsg)):
            self.car.create_subscription(kind, f'/drivers/nav/route/{name}',
                                         self.got[name].append, latched)
        self.follow = self.car.create_client(Trigger, '/drivers/nav/route/follow')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.car)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def from_ll(self, request, response):
        # A pretend map: 1 m per micro-degree, enough to see the order kept.
        response.map_point.x = (request.ll_point.longitude - CARLETON[1]) * 1e5
        response.map_point.y = (request.ll_point.latitude - CARLETON[0]) * 1e5
        return response

    def execute(self, handle):
        self.goals.append(handle.request)
        handle.succeed()
        return FollowGPSWaypoints.Result()

    def send_fix(self):
        self.fixing = True

    def tick(self):
        if self.fixing:
            msg = NavSatFix()
            msg.latitude, msg.longitude = self.at
            self.fix.publish(msg)

    def go_to(self, lat_lon):
        msg = GeoPointStamped()
        msg.position.latitude, msg.position.longitude = lat_lon
        self.dest.publish(msg)

    def wait(self, check, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if check():
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self.executor.shutdown()
        self.car.destroy_node()
        rclpy.try_shutdown()
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait()
        log = self.process.stdout.read().decode(errors='replace')
        assert self.process.returncode in (0, -signal.SIGINT), log


def test_a_destination_becomes_a_route_and_goes_to_nav2_only_when_asked(router):
    ros = Ros(router_url=router)
    try:
        assert ros.wait(lambda: ros.fix.get_subscription_count() > 0
                        and ros.dest.get_subscription_count() > 0)
        ros.send_fix()
        time.sleep(0.3)
        ros.go_to(LANSDOWNE)
        # The status comes last.
        assert ros.wait(lambda: any(m.data.startswith('route: 1.99 km')
                                    for m in ros.got['status']))
        # The router was asked from the car to the destination, in OSRM's JSON.
        [asked] = FakeRouter.asked
        assert asked['format'] == 'osrm'
        assert asked['locations'] == [{'lat': CARLETON[0], 'lon': CARLETON[1]},
                                      {'lat': LANSDOWNE[0], 'lon': LANSDOWNE[1]}]
        waypoints = ros.got['waypoints'][-1].poses
        assert 60 <= len(waypoints) <= 200
        end = waypoints[-1].pose.position
        assert (end.latitude, end.longitude) == pytest.approx((45.397983, -75.684669))
        path = ros.got['path'][-1]
        assert path.header.frame_id == 'map' and len(path.poses) > 10
        # Nothing went to Nav2 by itself.
        time.sleep(0.3)
        assert ros.goals == []
        assert ros.follow.wait_for_service(timeout_sec=5.0)
        future = ros.follow.call_async(Trigger.Request())
        assert ros.wait(future.done)
        assert future.result().success
        assert ros.wait(lambda: ros.goals)
        assert len(ros.goals[0].gps_poses) == len(waypoints)
    finally:
        ros.close()


def test_no_fix_no_route(router):
    ros = Ros(router_url=router)
    try:
        # Asked again until it answers: we can see the node before it listens to us, and a
        # destination sent then is lost (CI's ARM, 27 Dec).
        def answered():
            ros.go_to(LANSDOWNE)
            return ros.wait(lambda: any('no recent GPS fix' in m.data
                                        for m in ros.got['status']), timeout=0.5)
        assert ros.wait(answered)
        assert FakeRouter.asked == [] and ros.got['waypoints'] == []
    finally:
        ros.close()


def test_no_router_says_how_to_start_it():
    ros = Ros(router_url='http://127.0.0.1:9', timeout=1.0)    # port 9: nobody
    try:
        assert ros.wait(lambda: ros.fix.get_subscription_count() > 0
                        and ros.dest.get_subscription_count() > 0)
        ros.send_fix()
        time.sleep(0.3)
        ros.go_to(LANSDOWNE)
        assert ros.wait(lambda: any('pixi run -e routes router' in m.data
                                    for m in ros.got['status']))
    finally:
        ros.close()


def test_too_long_is_refused(router):
    ros = Ros(router_url=router, max_length=1000.0)
    try:
        assert ros.wait(lambda: ros.fix.get_subscription_count() > 0
                        and ros.dest.get_subscription_count() > 0)
        ros.send_fix()
        time.sleep(0.3)
        ros.go_to(LANSDOWNE)
        assert ros.wait(lambda: any('longer than max_length' in m.data
                                    for m in ros.got['status']))
        assert ros.got['waypoints'] == []
    finally:
        ros.close()


def test_campus_a_place_by_name(tmp_path):
    write_osm(tmp_path / 'tiny.osm')
    (tmp_path / 'site.yaml').write_text('datum: [45.386, -75.696]\nosm: tiny.osm\n')
    ros = Ros(router='campus', site_file=str(tmp_path / 'site.yaml'), root=str(tmp_path),
              speed=2.0)
    campus = cg.Campus(tmp_path / 'site.yaml', tmp_path)     # the Python's, the yardstick
    try:
        assert ros.wait(lambda: ros.fix.get_subscription_count() > 0
                        and ros.place.get_subscription_count() > 0)
        assert ros.wait(lambda: any('the campus: 6 road corners' in m.data
                                    for m in ros.got['status']))
        ros.at = ll(0, 95)      # beside D
        ros.send_fix()
        time.sleep(0.3)
        ros.place.publish(String(data='nobody'))
        assert ros.wait(lambda: any('no place called' in m.data for m in ros.got['status']))
        ros.place.publish(String(data='minto'))
        assert ros.wait(lambda: any(m.data.startswith('to Minto Hall: route: ')
                                    and 'this car at 2 m/s' in m.data
                                    for m in ros.got['status']))
        # It ends on the road nearest Minto Hall's middle.
        minto = campus.find('Minto Hall')
        snap = campus.graph.snap((minto.lat, minto.lon))
        end = ros.got['waypoints'][-1].poses[-1].pose.position
        assert (end.latitude, end.longitude) == pytest.approx((snap.lat, snap.lon), abs=1e-6)
        assert ros.goals == []
    finally:
        ros.close()

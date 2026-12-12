"""ekf_views: the layout covers proposal 9.4; the checks catch units and signs (no ROS)."""

import math
from pathlib import Path
from types import SimpleNamespace as NS

import ekf_views_core as core
import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
VIEWS = yaml.safe_load((ROOT / 'tools' / 'ekf_views.yaml').read_text())['views']
CONTRACT = yaml.safe_load((ROOT / 'docs' / 'interfaces.yaml').read_text())


def hdr(t, frame):
    return NS(stamp=NS(sec=int(t), nanosec=int(round((t % 1) * 1e9))), frame_id=frame)


def odom(t, frame, child, vx, wz, x=0.0, y=0.0):
    zeros = [0.0] * 36
    return NS(header=hdr(t, frame), child_frame_id=child,
              pose=NS(pose=NS(position=NS(x=x, y=y, z=0.0),
                              orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0)), covariance=zeros),
              twist=NS(twist=NS(linear=NS(x=vx, y=0.0, z=0.0), angular=NS(x=0.0, y=0.0, z=wz)),
                       covariance=[0.01] + zeros[1:]))


def imu(t, wz, ax=0.0):
    return NS(header=hdr(t, 'imu_link'), angular_velocity=NS(x=0.0, y=0.0, z=wz),
              linear_acceleration=NS(x=ax, y=0.0, z=9.81),
              angular_velocity_covariance=[0.0] * 8 + [6.25e-6])


def wheels(t, fl, fr):
    return NS(header=hdr(t, 'base_link'), front_left=fl, front_right=fr)


def drive(sign=1.0, scale=1.0, wheels_on=True):
    """Return a Series of a made-up drive: speed and turn vary; the IMU's yaw rate x sign."""
    rec = core.Series(core.wanted(VIEWS))
    for k in range(600):
        t = 1000.0 + k * 0.05
        v = 1.0 + 0.5 * math.sin(k / 40)
        w = 0.3 * math.sin(k / 25)
        rec.add('/sensors/imu/data', imu(t, sign * scale * w), 0)
        rec.add('/localization/odom/local', odom(t, 'odom', 'base_link', v, w), 0)
        rec.add('/vehicle/odom', odom(t, 'odom', 'base_link', v, w), 0)
        if wheels_on:
            rec.add('/vehicle/wheels', wheels(t, v * 1.01, v * 0.99), 0)
    return rec.finish()


def verdicts(rows):
    return {(name, text.split(':')[0]): v for name, v, text in rows}


def test_every_topic_in_the_layout_is_in_the_contract():
    topics = set(CONTRACT['topics']) if 'topics' in CONTRACT else set(CONTRACT)
    used = set(core.wanted(VIEWS))
    assert used <= topics, used - topics


def test_both_views_answer_every_ask_of_9_4():
    # Proposal 9.4: both wheel speeds, the IMU's yaw rate and acceleration, the filter's
    # speed, yaw rate, path and uncertainty, whether each input arrives; the global view
    # also the GPS fixes on the map beside the estimate.
    assert set(VIEWS) == {'local', 'global'}
    for name, view in VIEWS.items():
        ekf = core.EKF[name]
        shown = {(s['topic'], s['field']) for p in view['panels'] for s in p['series']}
        mapped = {s['topic'] for s in view['map']['series']}
        assert {('/vehicle/wheels', 'front_left'), ('/vehicle/wheels', 'front_right'),
                ('/sensors/imu/data', 'angular_velocity.z'),
                ('/sensors/imu/data', 'linear_acceleration.x'),
                (ekf, 'twist.twist.linear.x'), (ekf, 'twist.twist.angular.z')} <= shown, name
        assert ekf in mapped, name
        assert any(t == ekf and f.startswith('sqrt(') for t, f in shown), name
        assert {'/sensors/imu/data', '/vehicle/odom'} <= {
            t for t, f in shown if f == 'interval'}, name
    assert '/localization/gps/odom' in {s['topic'] for s in VIEWS['global']['map']['series']}


def test_fields():
    m = odom(5.0, 'odom', 'base_link', 1.5, -0.2)
    assert core.value(m, 'twist.twist.linear.x') == 1.5
    assert core.value(m, 'sqrt(twist.covariance[0])') == pytest.approx(0.1)
    q = NS(x=0.0, y=0.0, z=math.sin(0.25), w=math.cos(0.25))
    assert core.value(NS(o=q), 'yaw(o)') == pytest.approx(0.5)
    assert core.value(NS(v=NS(x=3.0, y=4.0)), '|v|') == 5.0
    assert core.value(NS(c=[-1.0]), 'sqrt(c[0])') != core.value(NS(c=[-1.0]), 'sqrt(c[0])')


def test_stamps():
    assert core.stamp(odom(12.5, 'odom', '', 0, 0), 0) == pytest.approx(12.5)
    assert core.stamp(odom(0.0, 'odom', '', 0, 0), 0) is None          # a zero stamp
    assert core.stamp(NS(data=1), 3_000_000_000) == 3.0                 # no header: log time


def test_a_right_drive_passes():
    res = core.run_checks(VIEWS, drive())
    local = verdicts(res['local'])
    assert local[('yaw rate', 'EKF against IMU')] == 'PASS'
    assert local[('speed', 'EKF against wheel odometry')] == 'PASS'
    assert local[('wheels', 'front_left against the EKF speed')] == 'PASS'
    assert local[('wheels', 'front_right against the EKF speed')] == 'PASS'
    assert local[('frames', '/localization/odom/local')] == 'PASS'


def test_a_flipped_or_wrong_unit_imu_fails():
    assert verdicts(core.run_checks(VIEWS, drive(sign=-1.0))['local'])[
        ('yaw rate', 'EKF against IMU')] == 'FAIL'
    deg = verdicts(core.run_checks(VIEWS, drive(scale=180 / math.pi))['local'])  # deg/s
    assert deg[('yaw rate', 'EKF against IMU')] == 'FAIL'


def test_absent_inputs_are_n_a_never_skipped():
    res = core.run_checks(VIEWS, drive(wheels_on=False))
    local = verdicts(res['local'])
    assert local[('wheels', '/vehicle/wheels absent (no wheel speeds)')] == 'N/A'
    glob = verdicts(res['global'])
    assert glob[('yaw rate', 'a topic is absent')] == 'N/A'           # no global EKF
    assert glob[('GPS fixes', 'a topic is absent')] == 'N/A'


def test_a_wrong_frame_fails():
    rec = core.Series(core.wanted(VIEWS))
    rec.add('/localization/odom/local', odom(1.0, 'map', 'base_link', 0, 0), 0)
    rec.finish()
    assert verdicts(core.check('frames', 'local', rec))[
        ('frames', '/localization/odom/local')] == 'FAIL'


def test_intervals_and_distance_to_the_estimate():
    rec = core.Series(core.wanted(VIEWS))
    for k in range(10):
        rec.add('/localization/gps/odom', odom(10 + k, 'map', '', 0, 0, x=k + 3.0, y=4.0), 0)
        rec.add('/localization/odom/global', odom(10 + k, 'map', 'base_link', 0, 0, x=k), 0)
    rec.finish()
    t, gap = rec.series('/localization/gps/odom', 'interval')
    assert np.allclose(gap, 1.0) and t[0] == pytest.approx(1.0)
    _, d = rec.series('/localization/gps/odom', 'dist_to(/localization/odom/global)')
    assert np.allclose(d, 5.0)


def test_zero_stamps_are_counted_and_left_out():
    rec = core.Series(core.wanted(VIEWS))
    rec.add('/sensors/imu/data', imu(0.0, 0.1), 0)
    rec.add('/sensors/imu/data', imu(2.0, 0.1), 0)
    rec.finish()
    assert rec.zero == {'/sensors/imu/data': 1}
    assert len(rec.data['/sensors/imu/data']['t']) == 1

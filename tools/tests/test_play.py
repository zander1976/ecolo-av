"""tools/play.py: a recorded drive is played without its commands (no ROS)."""

from argparse import Namespace

import play
import pytest

BAG = ['/sensors/gps/fix', '/sensors/imu/data_raw', '/vehicle/odom', '/tf_static', '/tf',
       '/safety/estop', '/safety/estop/state', '/control/car/actuator_cmd',
       '/control/car/heartbeat', '/ego/actuator_cmd', '/drivers/nav/cmd_vel', '/cmd_vel_nav',
       '/goal_pose', '/can/tx', '/system/source', '/perception/detections', '/clock']


def test_only_measurements_are_played():
    assert play.choose(BAG) == ['/sensors/gps/fix', '/sensors/imu/data_raw', '/tf_static',
                                '/vehicle/odom']
    assert '/perception/detections' in play.choose(BAG, ['/perception'])


@pytest.mark.parametrize('topic', ['/', '/safety', '/safety/estop', '/control/cmd_vel',
                                   '/ego/actuator_cmd', '/drivers', '/cmd_vel_nav', '/can/tx'])
def test_a_command_is_refused_even_when_asked_for(topic):
    with pytest.raises(ValueError, match='never played'):
        play.choose(BAG, [topic])


def test_a_topic_the_bag_lacks_is_an_error():
    with pytest.raises(ValueError, match='not in the bag'):
        play.choose(BAG, ['/world'])


def test_the_bags_own_clock_or_a_new_one():
    args = Namespace(rate=1.0, start_offset=0.0, loop=False)
    own = play.command('b', BAG, ['/vehicle/odom'], args)
    assert '/clock' in own and '--clock' not in own
    assert '--clock' in play.command('b', ['/vehicle/odom'], ['/vehicle/odom'], args)


def test_a_drives_folder_holds_its_bag(tmp_path):
    assert play.bag_dir(tmp_path) == tmp_path
    (tmp_path / 'bag').mkdir()
    (tmp_path / 'bag' / 'metadata.yaml').write_text('')
    assert play.bag_dir(tmp_path) == tmp_path / 'bag'

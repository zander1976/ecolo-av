"""Check spine_bridge's role on the CAN bus, from the car's wiring."""

from aav_description import spine_roles
import pytest


def test_the_car_as_wired_today_reads_can_for_sensors_only():
    # Ben, 23 Oct: the ESP32 is driven through the Motor Pi; the Orin's CAN has sensors.
    assert spine_roles.DEFAULT_ACTUATORS == 'uart'
    assert spine_roles.role_for('uart') == 'sensors'
    assert spine_roles.role_for(' CAN ') == 'spine'
    with pytest.raises(ValueError, match='actuators:=pwm'):
        spine_roles.role_for('pwm')


def test_the_roles():
    assert spine_roles.ROLES[0] == 'spine'   # the node's own default: the bench
    assert set(spine_roles.ACTUATORS.values()) == set(spine_roles.ROLES)
    assert spine_roles.check_role('sensors') == 'sensors'
    with pytest.raises(ValueError, match='role:=drive'):
        spine_roles.check_role('drive')

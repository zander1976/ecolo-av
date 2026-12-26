"""The hidden car: the same for a seed, inside its spread, off unless asked."""

from _source_tree import ROOT
import hidden_car
import pytest
import yaml

VEHICLE = ROOT / 'ros/bringup/aav_description/config/vehicle.yaml'


def told():
    return yaml.safe_load(VEHICLE.read_text())['actuators']


def test_a_seed_is_one_car_and_another_seed_another():
    assert hidden_car.draw(told(), 7) == hidden_car.draw(told(), 7)
    assert hidden_car.draw(told(), 7) != hidden_car.draw(told(), 8)


def test_every_number_stays_in_its_spread():
    guess = told()
    for seed in range(50):
        for name, value in hidden_car.draw(guess, seed).items():
            how, low, high = hidden_car.SPREAD[name]
            unit = float(guess[name]) if how == 'x' else 1.0
            assert low * unit - 1e-4 <= value <= high * unit + 1e-4, name


def test_off_unless_asked_and_a_seed_is_repeated(capsys):
    assert hidden_car.launch_args(told(), {}) == []
    first = hidden_car.launch_args(told(), {'AAV_HIDDEN_CAR': '12'})
    assert first == hidden_car.launch_args(told(), {'AAV_HIDDEN_CAR': '12'})
    assert first[0].startswith('actuators:=max_accel=')
    assert 'hidden car 12' in capsys.readouterr().out
    assert hidden_car.launch_args(told(), {'AAV_HIDDEN_CAR': 'draw'})
    with pytest.raises(SystemExit):
        hidden_car.launch_args(told(), {'AAV_HIDDEN_CAR': 'yes'})

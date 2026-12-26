"""run_noise: each scored run draws its own noise, says the seed, and can repeat it."""

import pytest
import run_noise


def test_a_run_draws_its_own_seed_and_says_it(capsys):
    args = run_noise.launch_args({}, draw=lambda low, high: 417)
    assert args == ['sensor_noise:=measured', 'noise_seed:=417']
    assert 'AAV_NOISE_SEED=417' in capsys.readouterr().out
    assert len({run_noise.launch_args({})[1] for _ in range(8)}) > 1


def test_a_seed_and_the_plain_noise_can_be_asked_for():
    assert run_noise.launch_args({'AAV_NOISE_SEED': '7', 'AAV_SENSOR_NOISE': 'plain'}) == [
        'sensor_noise:=plain', 'noise_seed:=7']
    with pytest.raises(SystemExit):
        run_noise.launch_args({'AAV_NOISE_SEED': 'lucky'})
    with pytest.raises(SystemExit):
        run_noise.launch_args({'AAV_SENSOR_NOISE': 'none'})

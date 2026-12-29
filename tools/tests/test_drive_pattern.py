"""tools/drive_pattern.py's numbers, and tools/one_goal.py's ending. No ROS."""

from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import drive_pattern  # noqa: E402, I100
import one_goal  # noqa: E402, I100


def test_the_ramps_take_the_seconds_asked():
    args = drive_pattern.parse(['--speed', '1.5', '--up', '5', '--hold', '10', '--down', '3'])
    assert drive_pattern.pattern(args) == pytest.approx((1.5, 0.3, 0.5, 10.0, 0.0))


@pytest.mark.parametrize('speed,metres', [(1.0, 10.0), (3.0, 100.0), (3.0, 1.0)])
def test_metres_are_the_whole_way_ramps_too(speed, metres):
    args = drive_pattern.parse(['--speed', str(speed), '--metres', str(metres)])
    v, up, down, hold, held = drive_pattern.pattern(args)
    assert v <= speed and hold == 0.0 and held > 0
    assert v * v / 2 / up + v * v / 2 / down + held == pytest.approx(metres)


@pytest.mark.parametrize('words', [[], ['--speed', '0'], ['--speed', 'nan'],
                                   ['--speed', '1', '--up', '0'],
                                   ['--speed', '1', '--hold', '-1'],
                                   ['--speed', '1', '--metres', '0']])
def test_nonsense_is_refused(words):
    with pytest.raises(SystemExit):
        drive_pattern.parse(words)


class Later:
    """A future that is done after some looks."""

    def __init__(self, value, looks=0):
        self.value, self.looks = value, looks

    def done(self):
        self.looks -= 1
        return self.looks < 0

    def result(self):
        return self.value


def a_goal(monkeypatch, answer_after, stop_at_once):
    """Return a OneGoal with a pretend driver, and what it was asked."""
    asked = []
    ended = Later(SimpleNamespace(status=5), 10 ** 9)

    def cancel():
        asked.append('cancel')
        ended.looks = 3
        return Later(None)
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: ended,
                             cancel_goal_async=cancel)
    goal = one_goal.OneGoal.__new__(one_goal.OneGoal)
    goal.stopped, goal.node = False, None

    def send(_goal, feedback_callback=None):
        asked.append('send')
        goal.stopped = stop_at_once
        return Later(handle, answer_after)
    goal._client = SimpleNamespace(send_goal_async=send)
    monkeypatch.setitem(sys.modules, 'rclpy', SimpleNamespace(spin_once=lambda *a, **k: None))
    return goal, asked


def test_stopped_before_the_answer_it_still_cancels_and_waits(monkeypatch, capsys):
    goal, asked = a_goal(monkeypatch, answer_after=20, stop_at_once=True)
    assert goal.run(None, within=5.0) is None
    assert asked == ['send', 'cancel']
    assert 'it has let go' in capsys.readouterr().out


def test_too_long_is_cancelled_too(monkeypatch, capsys):
    goal, asked = a_goal(monkeypatch, answer_after=0, stop_at_once=False)
    assert goal.run(None, within=0.05) is None
    assert asked == ['send', 'cancel']
    assert 'not done in' in capsys.readouterr().out


def test_stopped_before_it_was_sent_nothing_is_sent(monkeypatch):
    goal, asked = a_goal(monkeypatch, answer_after=0, stop_at_once=False)
    goal.stopped = True
    assert goal.run(None, within=1.0) is None and asked == []

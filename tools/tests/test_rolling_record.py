"""The recording that is always on: what it deletes, what KEEP keeps, when it makes room."""

import json
import os
from pathlib import Path
import sys
import time

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import rolling_record as rr  # noqa: E402

GB = rr.GB


def files(*ages, size=100):
    return [(f'f{a}', size, 10_000 - a) for a in ages]


def test_the_old_go_and_the_one_being_written_stays():
    old = rr.to_delete(files(0, 60, 1800, 1861, 4000), 10_000, 30, GB, 100 * GB)
    assert old == ['f4000', 'f1861']
    assert rr.to_delete(files(9000), 10_000, 5, GB, 0, writing='f9000') == []


def test_the_newest_is_the_highest_number():
    # A split's old file is written again as it closes, after the new one opened.
    assert rr.number(Path('a/2026-12-29_035834_10.mcap')) == 10 > rr.number(Path('a/x_9.mcap'))


def test_never_more_than_its_share_nor_past_the_floor():
    assert rr.to_delete(files(0, 60, 120, 180), 10_000, 30, 250, 100 * GB) == ['f180', 'f120']
    # Under the floor by one file: one goes, no more.
    assert rr.to_delete(files(0, 60, 120), 10_000, 30, GB, rr.FLOOR - 50) == ['f120']
    assert not rr.may_run(rr.FLOOR - 1, True) and rr.may_run(rr.FLOOR, True)
    assert not rr.may_run(rr.FLOOR, False), 'a paused one waits for more room'
    assert not rr.may_run(None, True), 'unknown is no'


def test_its_floor_is_above_recs():
    text = (rr.Path(rr.__file__).parent.parent
            / 'ros/hud/aav_hud/crates/web-app/src/record.rs').read_text()
    assert 'pub const FLOOR: u64 = 20 * 1_000_000_000;' in text and rr.FLOOR > 20 * GB


def test_a_page_can_set_only_what_is_offered():
    assert rr.settings_of({'what': 'lidar', 'minutes': 5}, ('light', 30)) == ('lidar', 5)
    assert rr.settings_of({'what': 'rm', 'minutes': 9999}, ('light', 30)) == ('light', 30)
    assert rr.settings_of(None, ('off', 5)) == ('off', 5)


# A recorder: a new file every 0.3 s, as record.sh --rolling makes one a minute.
RECORDER = """
import pathlib, sys, time
d = pathlib.Path(sys.argv[1]); d.mkdir()
for n in range(1000):
    f = d / f'{d.name}_{n}.mcap'
    for _ in range(6):
        with open(f, 'a') as o: o.write('x' * 10)
        time.sleep(0.05)
"""


@pytest.fixture
def rolling(tmp_path, monkeypatch):
    monkeypatch.setattr(rr.shutil, 'disk_usage', lambda _: type('U', (), {'free': room[0]}))
    monkeypatch.setattr(rr.Rolling, 'index', lambda *_: None)
    room = [100 * GB]
    r = rr.Rolling(tmp_path, ('light', 30), 'commit: "abc"\n',
                   lambda what, folder: [sys.executable, '-c', RECORDER, str(folder)])
    r.room, r.started = room, []
    start = r.start
    monkeypatch.setattr(r, 'start', lambda what: (r.started.append(what), start(what)))
    yield r
    r.stop()


def until(r, done, seconds=8.0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        r.look()
        if done():
            return
        time.sleep(0.02)
    raise AssertionError(r.said)


def ask(r, **said):
    r.asks.joinpath(f'{time.monotonic_ns()}.json').write_text(json.dumps(said))


def test_keep_takes_the_minute_being_written_and_costs_no_disk(rolling, tmp_path):
    until(rolling, lambda: len(rolling.files()) >= 3)
    writing = rolling.newest()
    ask(rolling, do='keep', place='test_track', words='hit\nthe "cone"')
    rolling.look()
    assert rolling.last is None, 'the minute has not ended'
    until(rolling, lambda: rolling.last)
    bag = tmp_path / 'bags' / rolling.last
    kept = sorted(bag.glob('*.mcap'))
    assert len(kept) >= 3 and bag.name.endswith('_kept-test-track')
    assert any(os.path.samefile(k, writing) for k in kept), 'and what came just after'
    said = (bag / 'recording.yaml').read_text()
    assert 'place: test_track' in said and 'hit the \\"cone\\"' in said
    assert 'commit' in next(bag.glob('about-*.yaml')).read_text()
    # Deleted from the rolling one, still in the bag.
    writing.unlink()
    assert all(k.stat().st_size for k in kept)
    status = json.loads((rolling.home / 'status.json').read_text())
    assert status['doing'] == 'light' and status['last'] == rolling.last


def test_off_and_a_full_disk_stop_it_and_it_comes_back(rolling):
    until(rolling, lambda: rolling.files())
    ask(rolling, do='set', what='off', minutes=5)
    until(rolling, lambda: rolling.proc is None)
    assert json.loads((rolling.home / 'settings.json').read_text()) == {
        'what': 'off', 'minutes': 5}
    ask(rolling, do='set', what='light', minutes=5)
    until(rolling, lambda: rolling.proc)
    rolling.room[0] = rr.FLOOR - 1
    until(rolling, lambda: rolling.proc is None)
    assert 'nearly full' in rolling.said


def test_the_cloud_is_written_once_while_a_real_recording_runs(rolling, tmp_path):
    ask(rolling, do='set', what='lidar', minutes=5)
    until(rolling, lambda: rolling.doing == 'lidar')
    folder = tmp_path / 'bags' / '.recording'
    folder.mkdir()
    # record.sh's note: a process with "record" in its command.
    child = rr.subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)  # record'])
    (folder / str(child.pid)).touch()
    print('CHILD', child.pid, list(folder.iterdir()), flush=True)
    try:
        until(rolling, lambda: rolling.doing == 'light')
    finally:
        child.kill()
        child.wait()
    until(rolling, lambda: rolling.doing == 'lidar')
    assert not list(folder.iterdir()), 'its note is tidied away'


def test_a_recorder_that_cannot_start_is_not_tried_twice_a_second(rolling):
    rolling.command = lambda what, folder: [sys.executable, '-c', 'raise SystemExit(2)']
    until(rolling, lambda: 'ended by itself' in rolling.said)
    for _ in range(20):
        rolling.look()
        time.sleep(0.02)
    assert len(rolling.started) == 1


def test_about_says_the_commit_and_every_argument():
    text = rr.about_yaml(rr.Path(rr.__file__).parent.parent, 'car.launch.py',
                         {'ndt': 'true', 'machine': 'orin'})
    assert text.startswith('commit: "') and 'unknown' not in text.splitlines()[0]
    assert '  machine: "orin"\n  ndt: "true"\n' in text


def test_record_sh_leaves_both_heavy_ones_to_the_setting():
    text = (rr.Path(rr.__file__).parent / 'record.sh').read_text()
    light = text[text.index('light=('):text.index('\n)\n')]
    assert '/sensors/lidar/points' not in light and 'image_raw' not in light
    assert f'--max-bag-duration {rr.SPLIT} ' in text

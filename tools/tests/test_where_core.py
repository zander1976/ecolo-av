"""where_core: the stops, the marks matched, each way's error whatever its zero and turn."""

import math
import os

import pytest

import where_core as c

HERE = os.path.dirname(os.path.abspath(__file__))
SQUARE = [c.Mark('start', 0, 0), c.Mark('1', 10, 0), c.Mark('2', 10, 10), c.Mark('3', 0, 10)]


def drive(marks, stand=10.0, speed=1.0, rate=10):
    """Return the true (t, x, y) and the wheel speed of a car that stands on each mark."""
    track, speeds, t = [], [], 0.0
    for a, b in zip(marks, [*marks[1:], None]):
        for _ in range(int(stand * rate)):
            track.append((t, a.x, a.y))
            speeds.append((t, 0.0))
            t += 1 / rate
        if b is None:
            break
        n = int(math.hypot(b.x - a.x, b.y - a.y) / speed * rate)
        for i in range(n):
            f = i / n
            track.append((t, a.x + f * (b.x - a.x), a.y + f * (b.y - a.y)))
            speeds.append((t, speed))
            t += 1 / rate
    return track, speeds


def way(track, turn=0.0, zero=(0, 0), off=lambda t, x, y: (x, y), yaw=0.0, sigma=0.1):
    """Return the poses of a way in its own frame: another zero, another direction."""
    k, s = math.cos(turn), math.sin(turn)
    poses = []
    for t, x, y in track:
        x, y = off(t, x, y)
        poses.append(c.Pose(t, zero[0] + k * x - s * y, zero[1] + s * x + k * y,
                            turn + yaw, sigma))
    return poses


def test_the_stops_are_found_and_a_short_one_is_not():
    track, speeds = drive(SQUARE)
    stops = c.find_stops(speeds)
    assert [round(s.driven) for s in stops] == [0, 10, 20, 30]
    assert stops[1].end - stops[1].start == pytest.approx(9.9)
    assert not c.find_stops(drive(SQUARE, stand=3.0)[1])


def test_a_nudge_is_one_stop_and_a_silence_is_not_standing():
    speeds = [(i / 10, 0.1 if i in (40, 41) else 0.0) for i in range(100)]
    assert len(c.find_stops(speeds)) == 1
    gap = [(i / 10, 0.0) for i in range(30)] + [(60 + i / 10, 0.0) for i in range(30)]
    assert c.find_stops(gap) == [], 'a recording with a hole: nobody knows if it stood'


@pytest.mark.parametrize('turn', ['fit', 'heading'])
def test_another_zero_and_direction_is_no_error(turn):
    track, speeds = drive(SQUARE)
    visits = c.match(SQUARE, c.find_stops(speeds))
    w = c.score('GPS', way(track, 2.1, (500, -90)), visits, turn)
    assert w.worst().error == pytest.approx(0, abs=1e-6)
    assert len(w.misses) == 3 and not w.missing


def test_the_worst_mark_and_what_it_said_of_itself():
    track, speeds = drive(SQUARE)
    visits = c.match(SQUARE, c.find_stops(speeds))

    def jump(t, x, y):          # 2 m off, only on mark 2
        return (x + 2, y) if (x, y) == (10, 10) else (x, y)

    w = c.score('GPS', way(track, 0.3, off=jump), visits, 'heading')
    assert w.worst().mark == '2'
    assert w.worst().error == pytest.approx(2.0)
    text = c.report('x', visits, [w], [], 'heading', 0.0)
    assert 'sure and wrong' in text and '2.00 m' in text


def test_a_short_wheel_gives_its_error_per_ten_metres():
    line = [c.Mark('start', 0, 0), c.Mark('10', 10, 0), c.Mark('20', 20, 0)]
    track, speeds = drive(line)
    visits = c.match(line, c.find_stops(speeds))
    w = c.score('Wheels and gyro', way(track, off=lambda t, x, y: (0.97 * x, y)), visits)
    assert w.per_ten_metres() == pytest.approx(0.3, rel=0.02)


def test_the_best_turn_hides_a_pull_on_a_straight_line_and_the_report_says_so():
    line = [c.Mark('start', 0, 0), c.Mark('10', 10, 0), c.Mark('20', 20, 0)]
    track, speeds = drive(line)
    visits = c.match(line, c.find_stops(speeds))
    pulls = way(track, off=lambda t, x, y: (x, 0.05 * x))
    assert c.score('w', pulls, visits, 'fit').worst().error < 0.03
    assert c.score('w', pulls, visits, 'heading').worst().error == pytest.approx(1.0)
    fit = c.score('w', pulls, visits, 'fit')
    assert 'one straight line' in c.report('x', visits, [fit], [], 'fit', 0.0)
    assert not c.in_a_line(SQUARE)


def test_gps_has_no_heading_and_takes_the_mixs():
    track, speeds = drive(SQUARE)
    visits = c.match(SQUARE, c.find_stops(speeds))
    mix = way(track, 1.0)
    gps = [c.Pose(p.t, p.x, p.y) for p in mix]
    assert c.score('GPS', gps, visits, 'heading', mix).worst().error == pytest.approx(0, abs=1e-6)
    lost = c.score('GPS', gps, visits, 'heading')
    assert lost.worst() is None and lost.missing


def test_a_way_never_heard_or_silent_on_a_mark_is_said():
    track, speeds = drive(SQUARE)
    visits = c.match(SQUARE, c.find_stops(speeds))
    quiet = [p for p in way(track) if not (visits[1].stop.start <= p.t <= visits[1].stop.end)]
    w = c.score("The lidar's map", quiet, visits)
    assert w.missing == ['1'] and len(w.misses) == 2
    text = c.report('x', visits, [w, c.score('GPS', [], visits)], [], 'fit', 0.0)
    assert 'never recorded' in text and '**not heard**' in text


def test_a_way_silent_at_the_start_counts_from_the_first_mark_it_knew():
    track, speeds = drive(SQUARE)
    visits = c.match(SQUARE, c.find_stops(speeds))
    late = [p for p in way(track) if p.t > visits[0].stop.end]
    w = c.score("The lidar's map", late, visits)
    assert w.zero == '1' and w.missing == ['start'] and len(w.misses) == 2
    assert 'its zero' in c.report('x', visits, [w], [], 'fit', 0.0)


def test_the_counts_must_agree_and_the_message_lists_the_stops():
    stops = c.find_stops(drive(SQUARE)[1])
    with pytest.raises(c.MarksError, match='3 marks, but the car stood still 4 times') as e:
        c.match(SQUARE[:3], stops)
    assert 'stop 4:' in str(e.value)


def test_laps_with_and_without_the_last_stop_on_the_start_mark():
    for end in ([], [SQUARE[0]]):
        stops = c.find_stops(drive([*SQUARE, *SQUARE, *end])[1])
        visits = c.match(SQUARE, stops, laps=2)
        assert len(visits) == 8 + len(end)
        assert (visits[4].mark.name, visits[4].lap) == ('start', 2)


def test_a_mark_may_say_its_stop_or_its_time():
    stops = c.find_stops(drive(SQUARE)[1])
    by_stop = [c.Mark('start', 0, 0, stop=1), c.Mark('3', 0, 10, stop=4)]
    assert [v.stop for v in c.match(by_stop, stops)] == [stops[0], stops[3]]
    by_time = [c.Mark('start', 0, 0, time=5.0), c.Mark('1', 10, 0, time=25.0)]
    assert [v.stop for v in c.match(by_time, stops)] == stops[:2]
    for wrong in (c.Mark('1', 10, 0, stop=9), c.Mark('1', 10, 0, time=15.0),
                  c.Mark('1', 10, 0), c.Mark('1', 10, 0, stop=1)):
        with pytest.raises(c.MarksError):
            c.match([c.Mark('start', 0, 0, stop=1), wrong], stops)


def test_the_example_file_reads_and_nonsense_does_not():
    with open(os.path.join(HERE, '..', 'examples', 'tape-marks.csv'), encoding='utf-8') as f:
        marks = c.read_marks(f.read())
    assert marks[0] == c.Mark('start', 0.0, 0.0) and len(marks) == 6
    for text in ('', 'a,b\n1,2', 'mark,x,y\nstart,0,0', 'mark,x,y\nstart,0,0\n1,ten,0',
                 'mark,x,y\nstart,0,0\n1,nan,0'):
        with pytest.raises(c.MarksError):
            c.read_marks(text)


def test_the_picture_and_the_numbers_hold_every_way():
    track, speeds = drive(SQUARE)
    visits = c.match(SQUARE, c.find_stops(speeds))
    ways = [c.score(n, way(track), visits) for n in ('Wheels and gyro', 'GPS')]
    picture = c.svg(visits, ways)
    assert picture.count('<circle') == 2 * 3 + 2 and '10 m' in picture
    got = c.as_json('x', visits, ways, 'fit', 0.0)
    assert [w['name'] for w in got['ways']] == ['Wheels and gyro', 'GPS']
    assert len(got['ways'][0]['marks']) == 3

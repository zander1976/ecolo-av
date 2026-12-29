"""
Which way of knowing where we are is best, against a tape measure: the sums, no ROS.

The car stops on tape marks. Each way of knowing (the wheels, GPS, the lidar's map, the
mix) says where it was at each stop. They don't share a zero or a direction, so nothing
here compares places: it compares **how far each says the car moved from the start mark**.

    marks (the tape) ──┐
                       ├─ stops found, one a mark ─ each way's move from the start ─ errors
    a recording ───────┘

How each way is turned to match the marks:

  fit      by the one angle that fits the marks best. Hides: a heading that was wrong by
           the same amount all along
  heading  by the way the car itself said it faced on the start mark. Hides nothing, but
           the car must have stood exactly along the marks' x: 1 degree is 17 cm at 10 m

tools/where_score.py reads the recording and writes the report. Tests:
tools/tests/test_where_core.py.
"""

import bisect
from dataclasses import dataclass, field
import math
import statistics
from typing import Dict, List, Optional, Sequence, Tuple

STILL = 0.03        # m/s: under this the car stands
MIN_STOP = 5.0      # s
SETTLE = 1.0        # s after stopping: the filters settle
BLIP = 0.5          # s of movement inside a stop that is still one stop (somebody leaned on it)
SAME_PLACE = 0.3    # m: a stop where the car went nowhere since the last is the same stop


class MarksError(ValueError):
    """The marks and the recording don't fit together; the message says how."""


@dataclass(frozen=True)
class Mark:
    """One tape mark: metres from the start; and which stop it was, if somebody said."""

    name: str
    x: float
    y: float
    stop: Optional[int] = None      # 1 is the first
    time: Optional[float] = None    # s into the recording


@dataclass(frozen=True)
class Stop:
    """The car stood from start to end (s), having driven so many metres before it."""

    start: float
    end: float
    driven: float


@dataclass(frozen=True)
class Pose:
    """What one way said: s, m, m, rad (None: it can't say), and how sure it said it was."""

    t: float
    x: float
    y: float
    yaw: Optional[float] = None
    sigma: Optional[float] = None   # m


@dataclass(frozen=True)
class Seen:
    """One way at one mark: where, how much it wandered standing still, how sure."""

    x: float
    y: float
    wander: float
    yaw: Optional[float]
    sigma: Optional[float]


@dataclass(frozen=True)
class Miss:
    """One way's error at one mark, m: how far off, and the parts along the marks' x and y."""

    mark: str
    lap: int
    time: float
    driven: float
    error: float
    dx: float
    dy: float
    wander: float
    sigma: Optional[float]


@dataclass
class Way:
    """One way of knowing, scored."""

    name: str
    heard: int = 0
    turned: Optional[float] = None      # rad
    zero: str = ''                      # the mark its moves are counted from
    misses: List[Miss] = field(default_factory=list)
    missing: List[str] = field(default_factory=list)

    def worst(self) -> Optional[Miss]:
        return max(self.misses, key=lambda m: m.error, default=None)

    def average(self) -> Optional[float]:
        return statistics.fmean(m.error for m in self.misses) if self.misses else None

    def per_ten_metres(self) -> Optional[float]:
        """Return the error (m) for 10 m driven, at the last mark: only wheels grow so."""
        far = [m for m in self.misses if m.driven >= 2.0]
        return far[-1].error / far[-1].driven * 10.0 if far else None


# --- the marks -------------------------------------------------------------------------

def read_marks(text: str) -> List[Mark]:
    """Return the marks of a CSV: mark,x,y and maybe stop or time; # starts a comment."""
    lines = [ln.strip() for ln in text.splitlines()]
    lines = [ln for ln in lines if ln and not ln.startswith('#')]
    if not lines:
        raise MarksError('no marks in the file')
    names = [n.strip() for n in lines[0].split(',')]
    if not {'mark', 'x', 'y'} <= set(names):
        raise MarksError(f'the first line must be "mark,x,y", not "{lines[0]}"')
    marks = []
    for ln in lines[1:]:
        row = dict(zip(names, (c.strip() for c in ln.split(','))))
        try:
            x, y = float(row['x']), float(row['y'])
            stop = int(row['stop']) if row.get('stop') else None
            time = float(row['time']) if row.get('time') else None
        except (KeyError, ValueError) as e:
            raise MarksError(f'"{ln}": not a mark and two numbers in metres') from e
        if not (math.isfinite(x) and math.isfinite(y)):
            raise MarksError(f'"{ln}": not a mark and two numbers in metres')
        marks.append(Mark(row['mark'], x, y, stop, time))
    if len(marks) < 2:
        raise MarksError('two marks at least: the start, and one more')
    return marks


# --- the stops -------------------------------------------------------------------------

def find_stops(speeds: Sequence[Tuple[float, float]], still=STILL, min_stop=MIN_STOP,
               same_place=SAME_PLACE) -> List[Stop]:
    """Return when the car stood, from its wheel speed as (s, m/s); a gap isn't standing."""
    runs, driven, begun, began_at, last = [], 0.0, None, 0.0, None
    for t, v in speeds:
        gap = last is not None and t - last > 1.0
        if last is not None and not gap:
            driven += abs(v) * (t - last)
        if gap and begun is not None:
            runs.append((begun, last, began_at))
            begun = None
        if abs(v) < still:
            if begun is None:
                begun, began_at = t, driven
        elif begun is not None:
            runs.append((begun, last, began_at))
            begun = None
        last = t
    if begun is not None:
        runs.append((begun, last, began_at))
    joined: List[Tuple[float, float, float]] = []
    for a, b, d in runs:        # one stop, with a nudge in it
        if joined and a - joined[-1][1] <= BLIP and d - joined[-1][2] < same_place:
            joined[-1] = (joined[-1][0], b, joined[-1][2])
        else:
            joined.append((a, b, d))
    stops: List[Stop] = []
    for a, b, d in joined:
        if b - a < min_stop:
            continue
        if stops and d - stops[-1].driven < same_place:
            stops[-1] = Stop(stops[-1].start, b, stops[-1].driven)
        else:
            stops.append(Stop(a, b, d))
    return stops


def list_stops(stops: Sequence[Stop], start: float) -> str:
    """Return the stops as lines a person can hold against their own notes."""
    return '\n'.join(f'  stop {i}: {s.start - start:.0f} to {s.end - start:.0f} s, '
                     f'after {s.driven:.1f} m' for i, s in enumerate(stops, 1))


@dataclass(frozen=True)
class Visit:
    """The car stood on this mark, on this lap."""

    mark: Mark
    lap: int
    stop: Stop


def match(marks: Sequence[Mark], stops: Sequence[Stop], start: float = 0.0,
          laps: int = 1) -> List[Visit]:
    """
    Return which stop was which mark: by `stop` or `time` if every mark says, else in order.

    In order, the counts must agree; over laps, the start mark once more at the end is fine.
    """
    said = [m.stop is not None or m.time is not None for m in marks]
    if any(said):
        if not all(said) or laps != 1:
            raise MarksError('give every mark a stop or a time, or none of them '
                             '(and no --laps with them)')
        visits = []
        for m in marks:
            if m.stop is not None:
                if not 1 <= m.stop <= len(stops):
                    raise MarksError(f'mark {m.name}: no stop {m.stop}. Found {len(stops)}:\n'
                                     + list_stops(stops, start))
                visits.append(Visit(m, 1, stops[m.stop - 1]))
                continue
            at = start + m.time
            hit = next((s for s in stops if s.start <= at <= s.end), None)
            if hit is None:
                raise MarksError(f'mark {m.name}: the car was not standing at {m.time:g} s. '
                                 'It stood:\n' + list_stops(stops, start))
            visits.append(Visit(m, 1, hit))
        if len({v.stop for v in visits}) != len(visits):
            raise MarksError('two marks have the same stop')
        return sorted(visits, key=lambda v: v.stop.start)
    wanted = [(m, lap) for lap in range(1, laps + 1) for m in marks]
    if laps > 1 and len(stops) == len(wanted) + 1:
        wanted.append((marks[0], laps + 1))      # it ended on the start mark
    if len(stops) != len(wanted):
        raise MarksError(
            f'{len(wanted)} marks, but the car stood still {len(stops)} times:\n'
            + (list_stops(stops, start) or '  (never)')
            + '\nA stop too many (somebody waited)? Add a "stop" column to the marks and '
              'number the right ones. Too few? It stood too short: --min-stop.')
    return [Visit(m, lap, s) for (m, lap), s in zip(wanted, stops)]


# --- a way at a stop -------------------------------------------------------------------

def seen(poses: Sequence[Pose], stop: Stop, settle=SETTLE) -> Optional[Seen]:
    """Return what a way said while the car stood: the middle one, and how far it wandered."""
    times = [p.t for p in poses]
    a = bisect.bisect_left(times, min(stop.start + settle, stop.end))
    b = bisect.bisect_right(times, stop.end)
    here = [p for p in poses[a:b] if math.isfinite(p.x) and math.isfinite(p.y)]
    if not here:
        return None
    x = statistics.median(p.x for p in here)
    y = statistics.median(p.y for p in here)
    yaws = [p.yaw for p in here if p.yaw is not None]
    yaw = (math.atan2(sum(map(math.sin, yaws)), sum(map(math.cos, yaws))) if yaws else None)
    sigmas = [p.sigma for p in here if p.sigma is not None and math.isfinite(p.sigma)]
    return Seen(x, y, max(math.hypot(p.x - x, p.y - y) for p in here), yaw,
                statistics.median(sigmas) if sigmas else None)


def best_turn(moves: Sequence[Tuple[float, float]],
              truths: Sequence[Tuple[float, float]]) -> Optional[float]:
    """Return the one angle that turns the moves onto the truths best; None: nothing moved."""
    dot = sum(a * c + b * d for (a, b), (c, d) in zip(moves, truths))
    cross = sum(a * d - b * c for (a, b), (c, d) in zip(moves, truths))
    return math.atan2(cross, dot) if math.hypot(dot, cross) > 1e-6 else None


def in_a_line(marks: Sequence[Mark]) -> bool:
    """Whether every mark lies on one line from the first: `fit` then hides a steady pull."""
    x0, y0 = marks[0].x, marks[0].y
    far = max(marks, key=lambda m: math.hypot(m.x - x0, m.y - y0))
    fx, fy = far.x - x0, far.y - y0
    length = math.hypot(fx, fy)
    return length < 1e-9 or all(
        abs((m.x - x0) * fy - (m.y - y0) * fx) / length < 0.05 * length for m in marks)


def score(name: str, poses: Sequence[Pose], visits: Sequence[Visit], turn: str = 'fit',
          heading: Optional[Sequence[Pose]] = None) -> Way:
    """
    Return one way, scored at every visit.

    turn: `fit` or `heading` (the module docstring). heading: the poses to take the start's
    heading from, for a way that can't say its own (GPS: the mix's, in the same map frame).
    """
    way = Way(name, heard=len(poses))
    at = [(v, seen(poses, v.stop)) for v in visits]
    way.missing = [label(v) for v, s in at if s is None]
    at = [(v, s) for v, s in at if s is not None]
    if not at:
        return way
    v0, s0 = at[0]
    way.zero = label(v0)
    moves = [(s.x - s0.x, s.y - s0.y) for _, s in at]
    truths = [(v.mark.x - v0.mark.x, v.mark.y - v0.mark.y) for v, _ in at]
    if turn == 'fit':
        way.turned = best_turn(moves, truths)
    else:
        yaw = s0.yaw
        if yaw is None and heading is not None:
            other = seen(heading, v0.stop)
            yaw = other.yaw if other else None
        way.turned = None if yaw is None else -yaw
    if way.turned is None:
        way.missing += [label(v) for v, _ in at]
        return way
    c, s_ = math.cos(way.turned), math.sin(way.turned)
    for (v, s), (mx, my), (tx, ty) in zip(at[1:], moves[1:], truths[1:]):
        dx, dy = c * mx - s_ * my - tx, s_ * mx + c * my - ty
        way.misses.append(Miss(v.mark.name, v.lap, v.stop.start, v.stop.driven - v0.stop.driven,
                               math.hypot(dx, dy), dx, dy, s.wander, s.sigma))
    return way


def label(visit: Visit) -> str:
    return visit.mark.name if visit.lap == 1 else f'{visit.mark.name} (lap {visit.lap})'


# --- the answer ------------------------------------------------------------------------

def cm(metres: Optional[float]) -> str:
    if metres is None:
        return '-'
    return f'{metres * 100:.0f} cm' if metres < 1.0 else f'{metres:.2f} m'


def report(name: str, visits: Sequence[Visit], ways: Sequence[Way], other: Sequence[Way],
           turn: str, start: float, picture: str = '') -> str:
    """Return report.md: ways turned by `turn`, and `other` the same the other way."""
    others = {w.name: w for w in other}
    out = [f'# How far off is each way of knowing: {name}', '',
           f'{len(visits)} stops on tape marks. **The tape is the truth.**', '',
           '| Way | Worst | Where, when | Average | Off per 10 m driven | Not heard at |',
           '|---|---|---|---|---|---|']
    for w in ways:
        worst = w.worst()
        if worst is None:
            why = 'never recorded' if not w.heard else 'nothing while it stood on two marks'
            out.append(f'| {w.name} | **{why}** | | | | |')
            continue
        where = f'mark {worst.mark}' + (f', lap {worst.lap}' if worst.lap > 1 else '')
        per = cm(w.per_ten_metres()) if w.name.startswith('Wheels') else ''
        out.append(f'| {w.name} | **{cm(worst.error)}** | {where}, {worst.time - start:.0f} s '
                   f'| {cm(w.average())} | {per} | {", ".join(w.missing) or "-"} |')
    if picture:
        out += ['', f'![Each way against the marks]({picture})', '',
                '*Picture: black, the tape marks. Each colour, where that way said the car was.*']
    out += ['', '## At every mark', '',
            'The error, and in brackets how far it wandered while the car stood still.', '',
            '| Mark | Driven | ' + ' | '.join(w.name for w in ways) + ' |',
            '|---|---|' + '---|' * len(ways)]
    for v in visits[1:]:
        row = [label(v), f'{v.stop.driven - visits[0].stop.driven:.1f} m']
        for w in ways:
            m = next((m for m in w.misses if (m.mark, m.lap, m.time)
                      == (v.mark.name, v.lap, v.stop.start)), None)
            row.append(f'{cm(m.error)} ({cm(m.wander)})' if m
                       else 'its zero' if label(v) == w.zero else '**not heard**')
        out.append('| ' + ' | '.join(row) + ' |')
    out += ['', '## Did it know?', '',
            'How sure it said it was (one sigma) at its worst mark. '
            '**Much smaller than the error: sure, and wrong.**', '',
            '| Way | Worst error | It said | |', '|---|---|---|---|']
    for w in ways:
        worst = w.worst()
        if worst is None or worst.sigma is None:
            continue
        verdict = 'sure and wrong' if worst.error > 3 * worst.sigma else 'fair'
        out.append(f'| {w.name} | {cm(worst.error)} | {cm(worst.sigma)} | {verdict} |')
    out += ['', '## How they were compared', '',
            '- The ways have different zeros and directions. So only **how far each says the car '
            'moved from the start mark** is compared.',
            '- Each place is the middle of what it said while the car stood, after the first '
            f'{SETTLE:g} s.',
            '- A way that was wrong **on the start mark** carries that into every other mark.']
    if turn == 'fit':
        out.append('- Each way is turned by the **one angle that fits best**. This hides a '
                   'heading that was wrong by the same amount all along. The last column below '
                   'does not hide it.')
        if in_a_line([v.mark for v in visits]):
            out.append('- **These marks are in one straight line, so the best turn also hides '
                       'pulling to one side.** Use `--turn heading`, or write the sideways '
                       'error down by hand.')
    else:
        out.append('- Each way is turned by the heading the **car said on the start mark**. The '
                   "car must have stood exactly along the marks' x: 1 degree is 17 cm at 10 m.")
    name_a, name_b = (('best turn', "the car's own heading") if turn == 'fit'
                      else ("the car's own heading", 'best turn'))
    out += ['', f'| Way | Turned by | Counted from | Worst, {name_a} | Worst, {name_b} |',
            '|---|---|---|---|---|']
    for w in ways:
        if w.worst() is None:
            continue
        b = others[w.name].worst() if w.name in others else None
        out.append(f'| {w.name} | {math.degrees(w.turned):.1f}° | mark {w.zero} '
                   f'| {cm(w.worst().error)} | {cm(b.error) if b else "-"} |')
    out += ['', '**It does not prove:** another place, another day, or a faster drive. A mark '
            'the car missed by 10 cm is 10 cm of error here, for every way.', '']
    return '\n'.join(out)


COLOURS = ('#d55e00', '#0072b2', '#009e73', '#cc79a7')     # Okabe and Ito: colour-blind safe


def svg(visits: Sequence[Visit], ways: Sequence[Way]) -> str:
    """Return the marks from above, and where each way put them."""
    marks = [v.mark for v in visits]
    by_time = {v.stop.start: v.mark for v in visits}
    points = {w.name: [(by_time[m.time].x + m.dx, by_time[m.time].y + m.dy, by_time[m.time])
                       for m in w.misses] for w in ways}
    xs = [m.x for m in marks] + [p[0] for ps in points.values() for p in ps]
    ys = [m.y for m in marks] + [p[1] for ps in points.values() for p in ps]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    k = min(640 / max(x1 - x0, 1.0), 420 / max(y1 - y0, 1.0))
    w, h = (x1 - x0) * k + 80, (y1 - y0) * k + 110

    def at(x, y):
        return 40 + (x - x0) * k, 40 + (y1 - y) * k

    w = max(w, 560)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w:.0f} {h:.0f}" '
           f'width="{w:.0f}" font-family="sans-serif" font-size="13">',
           f'<rect width="{w:.0f}" height="{h:.0f}" fill="#fff"/>']
    for way, colour in zip(ways, COLOURS):
        for x, y, m in points[way.name]:
            (a, b), (c, d) = at(m.x, m.y), at(x, y)
            out.append(f'<path d="M{a:.1f} {b:.1f}L{c:.1f} {d:.1f}" stroke="{colour}" '
                       'stroke-width="1.5"/>'
                       f'<circle cx="{c:.1f}" cy="{d:.1f}" r="4" fill="{colour}"/>')
    for m in {(m.name, m.x, m.y): m for m in marks}.values():
        a, b = at(m.x, m.y)
        out.append(f'<path d="M{a - 6:.1f} {b:.1f}h12M{a:.1f} {b - 6:.1f}v12" stroke="#000" '
                   f'stroke-width="2"/><text x="{a + 8:.1f}" y="{b - 8:.1f}">'
                   f'{escape(m.name)}</text>')
    metre = 10 ** math.floor(math.log10(max(x1 - x0, y1 - y0, 1.0)))
    out.append(f'<path d="M40 {h - 40:.0f}h{metre * k:.1f}" stroke="#000" stroke-width="2"/>'
               f'<text x="40" y="{h - 46:.0f}">{metre:g} m</text>')
    x = 40.0
    for way, colour in zip(ways, COLOURS):
        if not points[way.name]:
            continue
        out.append(f'<circle cx="{x:.0f}" cy="{h - 16:.0f}" r="4" fill="{colour}"/>'
                   f'<text x="{x + 8:.0f}" y="{h - 12:.0f}">{escape(way.name)}</text>')
        x += 24 + 7.2 * len(way.name)
    return '\n'.join([*out, '</svg>', ''])


def escape(text: str) -> str:
    return text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')


def as_json(name: str, visits: Sequence[Visit], ways: Sequence[Way], turn: str,
            start: float) -> Dict:
    """Return the same as numbers: metres, seconds into the recording, degrees."""
    def r(v):
        return None if v is None else round(v, 4)

    return {'recording': name, 'turn': turn, 'stops': len(visits), 'ways': [{
        'name': w.name, 'heard': w.heard, 'missing': w.missing, 'counted_from': w.zero,
        'turned_deg': None if w.turned is None else r(math.degrees(w.turned)),
        'worst_m': r(w.worst().error) if w.worst() else None,
        'worst_mark': w.worst().mark if w.worst() else None,
        'worst_at_s': r(w.worst().time - start) if w.worst() else None,
        'average_m': r(w.average()),
        'per_10_m': r(w.per_ten_metres()) if w.name.startswith('Wheels') else None,
        'marks': [{'mark': m.mark, 'lap': m.lap, 'at_s': r(m.time - start),
                   'driven_m': r(m.driven), 'error_m': r(m.error), 'dx': r(m.dx), 'dy': r(m.dy),
                   'wander_m': r(m.wander), 'said_sigma_m': r(m.sigma)} for m in w.misses],
    } for w in ways]}

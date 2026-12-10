"""
Test courses on campus parking lots: the file, its checks and the score (no ROS).

A course is `tools/courses/<name>.yaml`: a lot, where the course's own corner lies on it,
the cones, and the gates the car passes in order (the last is where it stops). The same file
places the cones in the simulator, gives the car its goals, and is what the drive is scored
against (docs/designs/2026-12-10_test-courses.md).

| Part | What |
|---|---|
| `load`, `names` | a course by name, or from a file, checked: `BadCourse` says what is wrong |
| `Course` | its start, gates and cones in the map frame; `goals` for the navigator |
| `problems` | gates and cones inside the area, the area inside the lot, the car fits |
| `score` | a drive's poses: each gate in order, cones touched, the area left, the closest |

A cone is touched when any part of it is under the car's outline (`vehicle.yaml`'s body),
not when the car's middle is near it.

Tested in `tests/test_courses.py`.
"""

from dataclasses import dataclass, field
import math
from pathlib import Path

from aav_description import vehicle
import yaml

FOLDER = Path(__file__).resolve().with_name('courses')
LOTS = FOLDER / 'lots.yaml'
CONE_HALF = 0.15    # m: half a cone's square foot (aav_sim_models/models/cone)
ROOM = 0.5          # m a course leaves at least between a cone and the car at a gate
FASTEST = 2.5       # m/s: no course asks for more; the car's own limits are lower still


class BadCourse(ValueError):
    """A course file that can't be driven, and everything wrong with it."""


@dataclass(frozen=True)
class Pose:
    """A place and the way the car faces there: m and rad."""

    x: float
    y: float
    yaw: float

    def put(self, x, y, yaw=0.0):
        """Return a pose given in this one's frame, in the frame this one is given in."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose(self.x + c * x - s * y, self.y + s * x + c * y, turn(self.yaw + yaw))

    def seen(self, x, y):
        """Return a point's (ahead, left) of this pose."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy


@dataclass(frozen=True)
class Gate:
    """A line across the course, `width` m long, crossed the way `pose` faces."""

    at: str
    pose: Pose
    width: float


@dataclass(frozen=True)
class Course:
    """One course, its places in the map frame."""

    name: str
    about: str
    lot: str
    corner: Pose
    area: tuple     # (m along the course's x, m along its y)
    start: Pose
    gates: tuple
    cones: tuple    # (x, y) each
    speed: float

    def ring(self):
        """Return the area's four corners."""
        long, wide = self.area
        return [(p.x, p.y) for p in (self.corner.put(x, y) for x, y in
                                     ((0, 0), (long, 0), (long, wide), (0, wide)))]

    def goals(self):
        """Return each gate as (what it is called, x, y, yaw), in order."""
        return [(g.at, g.pose.x, g.pose.y, g.pose.yaw) for g in self.gates]


def turn(angle):
    """Return an angle in (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def inside(point, ring):
    """Return True if a point is inside a ring (even-odd)."""
    x, y = point
    odd = False
    for (ax, ay), (bx, by) in zip(ring, ring[1:] + ring[:1]):
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            odd = not odd
    return odd


def crossed(a, b, c, d):
    """Return True if the pieces of line a-b and c-d cross."""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def within(ring, lot):
    """Return True if all of a ring lies in the lot: its corners, and no edge out of it."""
    edges = list(zip(ring, ring[1:] + ring[:1]))
    sides = list(zip(lot, lot[1:] + lot[:1]))
    return (all(inside(p, lot) for p in ring)
            and not any(crossed(*e, *s) for e in edges for s in sides))


def names(folder=FOLDER):
    """Return the courses there are."""
    return sorted(p.stem for p in Path(folder).glob('*.yaml') if p.name != LOTS.name)


def lots(path=LOTS):
    """Return each lot's outline, by its name."""
    found = yaml.safe_load(Path(path).read_text())['lots']
    return {name: [(float(x), float(y)) for x, y in lot['outline']]
            for name, lot in found.items()}


def body():
    """Return the car's outline in base_link: (rear, front, right, left), m."""
    path = (Path(__file__).resolve().parents[1]
            / 'ros/bringup/aav_description/config/vehicle.yaml')
    (front, left), _, (rear, right), _ = vehicle.footprint_points(
        vehicle.load(path)['vehicle'])
    return rear, front, right, left


def gap(pose, cone, outline):
    """Return the m between a cone's edge and the car's outline there; 0 or less: touched."""
    ahead, side = pose.seen(*cone)
    rear, front, right, left = outline
    dx = max(rear - ahead, 0.0, ahead - front)
    dy = max(right - side, 0.0, side - left)
    if dx == dy == 0.0:
        return -CONE_HALF
    return math.hypot(dx, dy) - CONE_HALF


def load(which, folder=FOLDER, outline=None):
    """
    Return the course called `which`, or in the file `which`.

    Raise `BadCourse` if the file can't be read as a course, or can't be driven.
    """
    path = Path(which)
    if path.suffix != '.yaml':
        path = Path(folder) / f'{which}.yaml'
    if not path.is_file():
        raise BadCourse(f'no course {which}: there is {", ".join(names(folder)) or "none"}')
    try:
        course = read(yaml.safe_load(path.read_text()))
    except (KeyError, TypeError, ValueError, yaml.YAMLError) as e:
        raise BadCourse(f'{path.name}: not a course: {type(e).__name__}: {e}') from e
    wrong = problems(course, lots(), outline or body())
    if wrong:
        raise BadCourse(f'{path.name}: ' + '; '.join(wrong))
    return course


def read(data):
    """Return the course in a file's data, its places moved to the map frame."""
    def pose(at):
        return Pose(float(at['x']), float(at['y']), math.radians(float(at.get('deg', 0.0))))

    corner = pose(data['corner'])

    def placed(at):
        p = pose(at)
        return corner.put(p.x, p.y, p.yaw)

    gates = tuple(Gate(str(g.get('at', f'gate {i}')), placed(g), float(g['width']))
                  for i, g in enumerate(data['gates'], 1))
    cones = tuple((p.x, p.y) for p in (corner.put(float(x), float(y))
                                       for x, y in data.get('cones') or []))
    long, wide = data['area']
    return Course(str(data['name']), str(data.get('about', '')), str(data['lot']), corner,
                  (float(long), float(wide)), placed(data['start']), gates, cones,
                  float(data['speed']))


def problems(course, known_lots, outline):
    """Return everything wrong with a course, in words; nothing: it can be driven."""
    wrong = []
    long, wide = course.area
    if not course.gates:
        wrong.append('no gates')
    if not 0.0 < course.speed <= FASTEST:
        wrong.append(f'speed {course.speed:g} m/s: over 0, at most {FASTEST:g}')
    if course.lot not in known_lots:
        wrong.append(f'no lot {course.lot}: lots.yaml has {", ".join(known_lots)}')
    elif not within(course.ring(), known_lots[course.lot]):
        wrong.append(f'the area is not all inside lot {course.lot}')

    rear, front, right, left = outline
    for what, at in [('the start', course.start)] + [(g.at, g.pose) for g in course.gates]:
        corners = (at.put(x, y) for x in (rear, front) for y in (right, left))
        own = [course.corner.seen(p.x, p.y) for p in corners]
        if not all(0.0 <= x <= long and 0.0 <= y <= wide for x, y in own):
            wrong.append(f'{what}: the car there is not all inside the area')
        near = min((gap(at, cone, outline) for cone in course.cones), default=math.inf)
        if near < ROOM:
            wrong.append(f'{what}: a cone {max(near, 0.0):.2f} m from the car there, '
                         f'under {ROOM:g}')
    for g in course.gates:
        if g.width < left - right + 2 * ROOM:
            wrong.append(f'{g.at}: {g.width:g} m wide, too narrow for the car')
    for i, cone in enumerate(course.cones, 1):
        x, y = course.corner.seen(*cone)
        if not (0.0 <= x <= long and 0.0 <= y <= wide):
            wrong.append(f'cone {i} is outside the area')
    return wrong


@dataclass
class Score:
    """How a drive went: what must be right, and the numbers to watch."""

    gates: int                                     # how many there are
    passed: list = field(default_factory=list)     # s at which each was crossed, in order
    touched: list = field(default_factory=list)    # the cones the car touched (1, 2...)
    left_area: bool = False
    arrived: bool = False                          # the navigator reached the last gate
    closest: float = math.inf                      # m from the car to the nearest cone
    began: float = 0.0                             # s, the clock at the first pose
    seconds: float = 0.0
    metres: float = 0.0
    off_end: tuple = None                          # m (past, left of) the last gate's middle

    @property
    def ok(self):
        """Return True if the course is passed."""
        return (self.arrived and len(self.passed) == self.gates and not self.touched
                and not self.left_area)

    def answers(self):
        """Return the questions of the design's section 5: (question, passed, what)."""
        return [
            ('Through every gate, in order?', len(self.passed) == self.gates,
             f'{len(self.passed)} of {self.gates}'),
            ('No cone touched?', not self.touched,
             'none' if not self.touched
             else 'cone ' + ', '.join(str(i) for i in sorted(self.touched))),
            ('Stayed in the area?', not self.left_area, 'yes' if not self.left_area else 'no'),
            ('Stopped at the end?', self.arrived, 'yes' if self.arrived else 'no'),
        ]


def score(course, poses, arrived, outline=None):
    """
    Score a drive: `poses`, the car's true (s, x, y, yaw) in the map frame, in order.

    A gate counts when the car's middle (base_link) crosses its line the way it faces, inside
    its width, after every gate before it. The last one counts where the car stops, as the
    navigator stops base_link on it and not past it: `arrived`, and within its width.
    """
    outline = outline or body()
    rear, front, right, left = outline
    long, wide = course.area
    out = Score(len(course.gates), arrived=arrived)
    before = None
    for t, x, y, yaw in poses:
        pose = Pose(x, y, yaw)
        for i, cone in enumerate(course.cones, 1):
            near = gap(pose, cone, outline)
            out.closest = min(out.closest, near)
            if near <= 0.0 and i not in out.touched:
                out.touched.append(i)
        corners = (pose.put(a, b) for a in (rear, front) for b in (right, left))
        own = [course.corner.seen(p.x, p.y) for p in corners]
        if not all(0.0 <= a <= long and 0.0 <= b <= wide for a, b in own):
            out.left_area = True
        if before is not None:
            out.metres += math.hypot(x - before[1], y - before[2])
            while len(out.passed) < len(course.gates) - 1 and \
                    through(course.gates[len(out.passed)], before, (t, x, y)):
                out.passed.append(t)
        before = (t, x, y)
    if poses:
        out.began = poses[0][0]
        out.seconds = poses[-1][0] - out.began
        last = course.gates[-1]
        _, side = out.off_end = last.pose.seen(before[1], before[2])
        if arrived and len(out.passed) == len(course.gates) - 1 and \
                abs(side) <= last.width / 2:
            out.passed.append(before[0])
    return out


def through(gate, a, b):
    """Return True if the step from a to b (s, x, y) crosses the gate the way it faces."""
    ahead_a, side_a = gate.pose.seen(a[1], a[2])
    ahead_b, side_b = gate.pose.seen(b[1], b[2])
    if not ahead_a < 0.0 <= ahead_b:
        return False
    share = -ahead_a / (ahead_b - ahead_a)
    return abs(side_a + share * (side_b - side_a)) <= gate.width / 2

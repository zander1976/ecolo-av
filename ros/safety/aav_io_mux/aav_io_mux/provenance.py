"""
Where the data comes from, and whether a target may act on it. No ROS here.

The sensor mux (sensor_mux.py) and the output mux (output_mux.py) ask these functions:

| Rule | Where |
|---|---|
| The sources and targets, and each target's topic and source | SOURCES, TARGETS, command_topic |
| A launch's target:= and source:=, checked before anything starts | choose |
| Forget an announcement once its announcer has gone; doubt one not heard yet | Announcers |
| Any announcement that isn't the source this run asked for | foreign |
| Each sensor: one publisher, from the source asked for | check_sensors |
| What the ROS graph suggests counts once it lasts (discovery takes a moment) | Hold |
| A missing announcement counts only after the start-up grace (a busy computer) | Hold |
| Pass the target's commands on, wait, or latch a stop | Gate |
| The real car on its stands: STANDS on its stands_topics, and the interlock's heartbeat | Gate |

Every rule errs towards "this is the real car, and something is wrong": an unknown source
number is never REAL, and a silent sensor mux closes the gate. Evidence (an announcement
of another source) latches a stop; doubt (a silent sensor mux, a graph finding still
young) only holds the gate shut.

STANDS (the digital twin, step 6): the real car on its stands, fed a pose on the campus.
Only target:=stands takes it, and only on the topics in `stands_topics` (the car file's
`stands: true` slots); never as REAL. That target also needs the interlock, a heartbeat
on /safety/stands from one named node (`stands_publisher`): WAIT until it is first
heard; `false`, silence for `stands_timeout` s, or a second publisher latch a STOP.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace
from typing import (Collection, Dict, Iterable, List, Mapping, Optional, Sequence, Set,
                    Tuple)

# aav_interfaces/SensorSource's values.
REAL, SIM, BENCH, REPLAY, STANDS = 0, 1, 2, 3, 4
NAMES = {REAL: 'REAL', SIM: 'SIM', BENCH: 'BENCH', REPLAY: 'REPLAY', STANDS: 'STANDS'}
# source:= on the sensor mux: where this run's sensor data must come from.
SOURCES = {'real': REAL, 'sim': SIM, 'bench': BENCH, 'replay': REPLAY}
# target:= on the output mux: who plays the car, and the set of sources it accepts.
# STANDS counts only on the stands_topics (the per-topic rule, `accepts`).
TARGETS = {'car': frozenset({REAL}), 'sim': frozenset({SIM}), 'turtle': frozenset({SIM}),
           'bench': frozenset({BENCH}), 'stands': frozenset({REAL, STANDS})}
# The targets an unknown target:= is told about: the everyday ones. target:=stands is
# left out of that line so the launch-time refusals stay word for word (vectors.json).
LISTED_TARGETS = ('car', 'sim', 'turtle', 'bench')
# Where a target's commands go when it isn't its own backend: the car on its stands is
# still the real car, read by spine_bridge on /control/car/actuator_cmd.
BACKENDS = {'stands': 'car'}
# The interlock: "the car is on its stands", a std_msgs/Bool heartbeat at 10 Hz.
STANDS_TOPIC = '/safety/stands'
STANDS_TIMEOUT = 0.3   # s: a heartbeat older than this is silence
# The name the ROS graph gives a publisher before discovery has its node's name.
UNKNOWN_NODE = '_NODE_NAME_UNKNOWN_'

# The sensor topics the sensor mux watches: the raw data, as each driver or stand-in
# publishes it. The derived topics (/sensors/imu/data, the EKFs) follow from these.
SENSORS = (
    ('imu', '/sensors/imu/data_raw'),
    ('gps', '/sensors/gps/fix'),
    ('camera_front_left', '/sensors/camera/front_left/image_raw'),
    ('camera_front_right', '/sensors/camera/front_right/image_raw'),
    ('camera_rear', '/sensors/camera/rear/image_raw'),
    ('radar', '/sensors/radar/points'),
    ('lidar', '/sensors/lidar/points'),
    ('odometry', '/vehicle/odom'),
    ('wheels', '/vehicle/wheels'),
    ('vehicle', '/vehicle/status'),
    ('battery', '/vehicle/battery'),
)


def kind_name(kind: int) -> str:
    """REAL, SIM, BENCH, REPLAY, STANDS; a number newer than this shows as UNKNOWN(n)."""
    return NAMES.get(kind, f'UNKNOWN({kind})')


def kinds_name(kinds: Collection[int]) -> str:
    """Return a set of kinds for people, in number order: REAL; REAL or STANDS."""
    return ' or '.join(kind_name(k) for k in sorted(kinds))


def as_kinds(expected) -> frozenset:
    """One kind (an int) or a set of kinds, as a set."""
    return frozenset({expected}) if isinstance(expected, int) else frozenset(expected)


def accepts(accepted: Collection[int], kind: int, topic: str,
            stands_topics: Collection[str] = ()) -> bool:
    """
    Whether an entry of this kind on this topic is one the run accepts.

    STANDS counts only where the set holds it and only on a stands topic: the car file's
    `stands: true` slots. Every other kind counts where the set holds it.
    """
    if kind == STANDS:
        return STANDS in accepted and topic in stands_topics
    return kind in accepted


def source_of(source: str) -> int:
    """Return the SensorSource value for source:=real|sim|bench|replay, or raise ValueError."""
    if source not in SOURCES:
        raise ValueError(f'source:={source}: use one of {", ".join(SOURCES)}')
    return SOURCES[source]


def accepted_of(target: str) -> frozenset:
    """Return the set of sources a target accepts (stands: REAL, STANDS), or raise."""
    if target not in TARGETS:
        raise ValueError(f'target:={target}: use one of {", ".join(LISTED_TARGETS)}')
    return TARGETS[target]


def target_of(target: str) -> int:
    """
    Return the source the sensor mux checks for, for a target (car: REAL...), or raise.

    The car on its stands is the real car: REAL; its STANDS topics are the sensor mux's
    stands_topics on top.
    """
    kinds = accepted_of(target)
    return REAL if REAL in kinds else min(kinds)


def backend_of(target: str) -> str:
    """Return the backend a target's commands go to: itself, except stands: the car."""
    accepted_of(target)
    return BACKENDS.get(target, target)


def command_topic(target: str) -> str:
    """Return the topic the output mux sends this target's commands on."""
    return f'/control/{backend_of(target)}/actuator_cmd'


def choose(target: str, source: str) -> Tuple[str, str]:
    """
    Return (target, source) for a launch: source defaults to the target's own.

    Raise ValueError for an unknown name, for neither, or for a source the target can't
    take: the output mux would refuse every command, so say so before anything starts.
    """
    if not target and not source:
        raise ValueError('give target:= (car, sim, bench, turtle) or source:=')
    if target:
        needs = target_of(target)
        if not source:
            source = next(s for s, k in SOURCES.items() if k == needs)
        elif source_of(source) != needs:
            raise ValueError(f'target:={target} needs source:={kind_name(needs).lower()}, '
                             f'not {source}: the output mux would refuse every command')
    source_of(source)
    return target, source


@dataclass(frozen=True)
class Entry:
    """One sensor in one /system/source announcement."""

    announcer: str   # the node that says so
    name: str        # imu, gps, camera_front_left, actuators...
    topic: str       # its main topic; '' if it has none
    kind: int        # REAL, SIM, BENCH, REPLAY or STANDS


@dataclass
class Announcers:
    """
    /system/source as heard, against the nodes the ROS graph shows publishing it.

    The message and the graph arrive separately, and either can come first (24 Oct,
    measured: in one process together; across processes the graph up to 30 ms ahead).
    Both gaps err shut:

    | Announcer | Its entries |
    |---|---|
    | heard, and in the graph | count |
    | heard, not in the graph yet | count, for up to `grace` s (from a live writer) |
    | heard, seen in the graph, now gone | forgotten: once Gazebo stops, a stop can be cleared |
    | in the graph, not heard yet | a doubt (`unheard`): its announcement may say SIM |
    """

    grace: float = 10.0
    heard: Dict[str, Tuple[float, List[Entry]]] = field(default_factory=dict)
    seen: Set[str] = field(default_factory=set)   # heard, then seen in the graph

    def hear(self, announcer: str, entries: Sequence[Entry], now: float) -> None:
        """Keep an announcement, heard at `now` (s, a steady clock)."""
        self.heard[announcer] = (now, list(entries))
        self.seen.discard(announcer)

    def entries(self, alive: Collection[str], now: float) -> List[Entry]:
        """Every entry that counts now; alive: the nodes publishing /system/source."""
        self.seen |= set(alive) & self.heard.keys()
        return [e for announcer, (time, entries) in self.heard.items()
                if announcer in alive
                or (announcer not in self.seen and now - time < self.grace)
                for e in entries]

    def unheard(self, alive: Collection[str]) -> List[str]:
        """One doubt per node publishing /system/source whose announcement hasn't come."""
        return [f'{a} publishes /system/source, its announcement not heard yet'
                for a in sorted(set(alive) - self.heard.keys())]


def foreign(entries: Iterable[Entry], expected, stands_topics: Collection[str] = ()
            ) -> List[str]:
    """
    One line per announced entry whose source isn't one this run accepts.

    expected: one kind, or a set (a target's). A STANDS entry the set takes, on a topic
    that isn't a stands topic, is foreign too, and says so.
    """
    accepted = as_kinds(expected)
    return [f'{e.name} is {kind_name(e.kind)} ({e.announcer})'
            + (', not on a stands topic' if e.kind == STANDS and STANDS in accepted else '')
            for e in entries if not accepts(accepted, e.kind, e.topic, stands_topics)]


@dataclass(frozen=True)
class Sensor:
    """One watched sensor topic, as found."""

    name: str
    topic: str
    kind: int                       # the source found: announced, or REAL if unannounced
    publishers: Tuple[str, ...]


@dataclass(frozen=True)
class Check:
    """
    The sensor mux's verdict.

    problems: an announcement says another source: certain, at once. doubts: what the ROS
    graph suggests (two publishers on a sensor, one nobody announces): discovery and a
    late announcement can show these for a moment, so Hold turns a doubt into a problem
    only once it lasts. The output mux latches on a problem, and waits on a doubt.

    pending: the doubts a late announcement would settle (a sensor nobody announces, an
    announcer not heard yet). Hold gives them the start-up grace as well.
    """

    source: int                     # what source:= asked for
    ok: bool                        # no problems and no doubts
    problems: Tuple[str, ...]
    doubts: Tuple[str, ...]
    sensors: Tuple[Sensor, ...]     # the watched topics that have a publisher
    pending: Tuple[str, ...] = ()   # the doubts an announcement on its way would settle


def check_sensors(expected: int, entries: Sequence[Entry],
                  publishers: Mapping[str, Sequence[str]],
                  watched: Sequence[Tuple[str, str]] = SENSORS,
                  unheard: Sequence[str] = (), stands_topics: Collection[str] = ()) -> Check:
    """
    Check that each watched sensor topic comes from exactly one source: `expected`.

    entries: the live /system/source entries. publishers: topic -> the nodes publishing
    it now. A topic nobody publishes is absent, not a fault (the sensor watchdog minds
    silence). A publisher nobody announced counts as REAL: the car's stock drivers
    (ublox_gps, velodyne, usb_cam) can't announce, and a stand-in always does.
    unheard: Announcers.unheard, doubts like the rest. stands_topics: STANDS is accepted
    on these topics too (target:=stands); empty, nowhere.
    """
    accepted = frozenset({expected} | ({STANDS} if stands_topics else set()))
    problems = foreign(entries, accepted, stands_topics)
    doubts = list(unheard)
    pending = list(unheard)
    sensors = []
    for name, topic in watched:
        # Every endpoint, duplicates kept: two stacks with the same node names are two
        # publishers, not one (the audit's 9 gate 1, 24 Dec).
        pubs = tuple(sorted(publishers.get(topic, ())))
        if not pubs:
            continue
        if len(pubs) > 1:
            doubts.append(f'{name}: {len(pubs)} publishers on {topic} ({", ".join(pubs)}): '
                          'two sources at once')
        kinds = {e.kind for e in entries if e.topic == topic}
        if not kinds:
            kind = REAL
            if expected != REAL:
                doubt = (f'{name}: {topic} from {", ".join(pubs)}, which nobody '
                         'announces on /system/source: a real driver?')
                doubts.append(doubt)
                pending.append(doubt)
        else:
            # One that isn't the source asked for is already a problem (foreign, above).
            # STANDS beside REAL shows as STANDS: never treated as REAL.
            fine = {k for k in kinds if accepts(accepted, k, topic, stands_topics)}
            kind = max(kinds) if fine == kinds else min(kinds - fine)
        sensors.append(Sensor(name, topic, kind, pubs))
    return Check(expected, not problems and not doubts, tuple(problems), tuple(doubts),
                 tuple(sensors), tuple(pending))


@dataclass
class Hold:
    """
    Turn a doubt into a problem once it has lasted `hold` s (the sensor mux's memory).

    A pending doubt (an announcement may still be on its way) also waits for
    `grace_until` (s, the same steady clock): at start-up, on a busy computer, discovery
    can show a simulator's sensors 10 s before the node that announces them (TODO 234).
    Until then it stays a doubt, so the output mux holds WAIT, closed: nothing drives.
    After it, a doubt that has lasted `hold` s latches as before. An announcement of
    another source never waits for either.
    """

    hold: float = 5.0
    grace_until: float = 0.0
    since: Dict[str, float] = field(default_factory=dict)

    def in_grace(self, now: float, check: Check) -> bool:
        """Whether a pending doubt is being given the start-up grace now."""
        return bool(check.pending) and now < self.grace_until

    def judge(self, now: float, check: Check) -> Check:
        """Return the check with each doubt that has lasted long enough as a problem."""
        self.since = {d: self.since.get(d, now) for d in check.doubts}
        lasting = tuple(d for d in check.doubts if now - self.since[d] >= self.hold
                        and (d not in check.pending or now >= self.grace_until))
        doubts = tuple(d for d in check.doubts if d not in lasting)
        problems = check.problems + lasting
        return replace(check, ok=not problems and not doubts, problems=problems,
                       doubts=doubts)


@dataclass(frozen=True)
class Report:
    """The sensor mux's last verdict, as the output mux heard it."""

    time: float                     # s, when it arrived (a steady clock)
    source: int
    ok: bool
    problems: Tuple[str, ...] = ()
    doubts: Tuple[str, ...] = ()


@dataclass
class Gate:
    """
    The output mux's rule: pass the target's commands on, or latch a stop.

    Open only when the sensor mux, heard within stale_after s, says ok for the target's
    source; nothing on /system/source says otherwise; and both have held for settle s.

    Evidence latches a stop until clear(), which a person calls and which works only once
    the evidence has gone: an announcement of another source, the sensor mux's problems,
    or a sensor mux checking for another source. Doubt only waits, closed, and reopens
    after settle s of all clear: the sensor mux not heard yet or quiet, or its doubts.

    screens: screens that must be alive for commands to flow, for a test of what stops the
    car (Ben, 5 Nov). A silent one only waits; with no commands the spine's own watchdog
    latches, as with any lost computer. Never on the real car: a laptop dropping off isn't
    a reason to brake on the road, so a car target refuses them.

    The car on its stands (target stands): REAL, and STANDS on `stands_topics` only. Its
    commands go to the real car, so it also needs the interlock: /safety/stands, a
    heartbeat from `stands_publisher` alone. Not named (empty): nothing is trusted and
    it waits for ever. Not heard yet: WAIT. `false`, `stands_timeout` s of silence, or
    another node publishing it (`stands_graph`): evidence, a latched STOP.
    """

    target: str
    settle: float = 2.0             # s of all clear before commands flow
    stale_after: float = 3.0        # s: a quieter sensor mux closes the gate (waits)
    report: Optional[Report] = None
    entries: List[Entry] = field(default_factory=list)
    unheard: List[str] = field(default_factory=list)   # Announcers.unheard: waits
    latched: Tuple[str, ...] = ()   # why it stopped, while latched
    clear_since: Optional[float] = None
    screens: Tuple[str, ...] = ()   # names of the screens that must be alive
    screen_timeout: float = 1.0     # s: 10 beats a second, so a quiet second is no glitch
    beats: Dict[str, float] = field(default_factory=dict)   # each screen's newest beat
    stands_topics: Tuple[str, ...] = ()   # where STANDS counts (target stands)
    stands_publisher: str = ''      # the one node trusted on /safety/stands; '': none
    stands_timeout: float = STANDS_TIMEOUT
    stands_graph: Tuple[str, ...] = ()    # the nodes publishing /safety/stands now
    stands_beat: Optional[Tuple[float, bool]] = None   # the newest heartbeat: (time, value)

    def __post_init__(self):
        self.expected = target_of(self.target)      # what the sensor mux checks for
        self.accepted = accepted_of(self.target)    # what the gate takes
        if self.screens and REAL in self.accepted:
            raise ValueError(f'target:={self.target} takes no screens: a test-only rule')

    def hear_stands(self, now: float, value: bool) -> None:
        """
        Keep one /safety/stands message, if it can only be the named node's.

        A message carries no sender, so it counts only while the graph shows the named
        node, and only it, publishing the topic. Any other publisher is a problem anyway.
        """
        if self.stands_publisher and tuple(self.stands_graph) == (self.stands_publisher,):
            self.stands_beat = (now, bool(value))

    def judge_stands(self, now: float) -> Tuple[List[str], List[str]]:
        """Return (problems, waits) from the interlock, for a target that takes STANDS."""
        if not self.stands_publisher:
            return [], [f'no stands_publisher named: nothing on {STANDS_TOPIC} is trusted']
        problems, waits = [], []
        why = 'STANDS data while off the stands'
        others = sorted(set(self.stands_graph) - {self.stands_publisher, UNKNOWN_NODE})
        if others:
            problems.append(f'{STANDS_TOPIC} has another publisher ({", ".join(others)}): '
                            + why)
        named = list(self.stands_graph).count(self.stands_publisher)
        if named > 1:
            problems.append(f'{named} nodes named {self.stands_publisher} publish '
                            f'{STANDS_TOPIC}: {why}')
        if UNKNOWN_NODE in self.stands_graph:
            # While discovery settles, a publisher shows before its name: that only waits.
            waits.append(f'{STANDS_TOPIC} has a publisher not named yet (discovery settling)')
        if self.stands_beat is None:
            waits.append(f'waiting for the stands interlock ({STANDS_TOPIC} from '
                         f'{self.stands_publisher})')
        else:
            heard, on = self.stands_beat
            if not on:
                problems.append(f'the stands interlock says false: {why}')
            elif now - heard >= self.stands_timeout:
                problems.append(f'the stands interlock is silent ({now - heard:.1f} s): '
                                + why)
        return problems, waits

    def beat(self, screen: str, now: float) -> None:
        """Note that a screen is alive."""
        self.beats[screen] = now

    def judge(self, now: float) -> Tuple[List[str], List[str]]:
        """Return (problems, waits) now: what latches a stop, and what only holds it shut."""
        if self.report is None:
            return [], ['waiting for the sensor mux (/system/sensor_mux/state)']
        problems, waits = [], []
        age = now - self.report.time
        if age > self.stale_after:
            waits.append(f'the sensor mux is quiet ({age:.1f} s)')
        if self.report.source != self.expected:
            problems.append(f'the sensor mux checks for {kind_name(self.report.source)}, '
                            f'target {self.target} needs {kind_name(self.expected)}')
        elif not self.report.ok:
            problems += self.report.problems
            waits += [f'unsure: {d}' for d in self.report.doubts]
            if not self.report.problems and not self.report.doubts:
                problems.append('the sensor mux says no')
        problems += foreign(self.entries, self.accepted, self.stands_topics)
        waits += self.unheard
        for screen in self.screens:
            heard = self.beats.get(screen)
            if heard is None:
                waits.append(f'waiting for the {screen} screen')
            elif now - heard > self.screen_timeout:
                waits.append(f'the {screen} screen is quiet ({now - heard:.1f} s)')
        if STANDS in self.accepted:
            more, wait = self.judge_stands(now)
            problems += more
            waits += wait
        return problems, waits

    def update(self, now: float) -> None:
        """Re-judge, after a report, an announcement, a command or a tick."""
        if self.latched:
            return
        problems, waits = self.judge(now)
        if problems:
            self.latched = tuple(problems)
            self.clear_since = None
        elif waits:
            self.clear_since = None
        elif self.clear_since is None:
            self.clear_since = now

    def is_open(self, now: float) -> bool:
        """Whether a command arriving now goes on to the target."""
        self.update(now)
        return (not self.latched and self.clear_since is not None
                and now - self.clear_since >= self.settle)

    def clear(self, now: float) -> Tuple[bool, str]:
        """Unlatch, if the evidence has gone: a person's reset. Commands flow after settle."""
        problems, waits = self.judge(now)
        if problems:
            return False, 'still wrong: ' + '; '.join(problems)
        was = self.latched
        self.latched = ()
        self.clear_since = None if waits else now
        then = ('once ' + '; '.join(waits) + ' passes') if waits else f'in {self.settle:g} s'
        return True, (f'cleared ({"; ".join(was)}): commands flow {then}'
                      if was else 'nothing was latched')

    def state(self, now: float) -> str:
        """One line for people: OPEN, WAIT or STOP, the target, and why."""
        want = kinds_name(self.accepted)
        if self.is_open(now):
            return f'OPEN - {self.target}: every source {want}'
        if self.latched:
            return (f'STOP - target {self.target} needs {want} - ' + '; '.join(self.latched)
                    + ' - latched: /safety/output_mux/clear')
        _, waits = self.judge(now)
        if waits:
            return f'WAIT - {self.target}: ' + '; '.join(waits)
        return f'WAIT - {self.target}: all {want}, settling for {self.settle:g} s'

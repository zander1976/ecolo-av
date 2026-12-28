# aav_io_mux

## Overview

The sensor mux and the output mux in Rust (rclrs): the **default**, in place of
`aav_io_mux`'s Python nodes. The same node names, topics, QoS, parameters, service and
answers.

**A safety lock.** The output mux makes the heartbeat the ESP32 brakes without. Ben
decided (17 Nov: "Rust tomorrow ... I don't think we want to do this again later"): Rust
on the car (the Motor Pi alone too) and in the simulator. The only muxes since 22 Nov:
the Python nodes were removed (tag `save/python-fallbacks-1`); `aav_io_mux` keeps the
launch file and the rules in Python.

```
/system/source + the ROS graph ──► sensor_mux ──► /system/sensor_mux/state ──┐
                                                                             ▼
/ego/actuator_cmd ─────────────────────────────────────────────────► output_mux
         ──► /control/<target>/actuator_cmd + /control/<target>/heartbeat (only while OPEN)
         ──► /safety/output_mux/state (OPEN, WAIT or STOP)
         ◄── /safety/output_mux/clear (Trigger): a person reopens a latched STOP
```

What the muxes check, and why: `aav_io_mux`'s README and `docs/sources-and-targets.md`.

## Interface

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/io-mux-core` | the logic: `provenance` (the rules), `muxes` (each node's work), `Counter` (the heartbeat) | no: `cargo test` on any laptop |
| `crates/io-mux-node` | the two nodes, binaries `sensor_mux` and `output_mux` | yes (rclrs 0.8, `ros-env` 0.3) |

colcon builds it through `CMakeLists.txt` (`cargo build --release --locked`), installed as
`lib/aav_io_mux/sensor_mux` and `lib/aav_io_mux/output_mux`. It reuses `aav_ego`'s
`ego-core` (Python's `%g`).

### Picking it

`io_mux.launch.py io_mux_impl:=rust` (`vehicle.DEFAULT_IO_MUX_IMPL`; the only value, a hook).
`car.launch.py` and `sim.launch.py` declare it and pass it on; the other profiles (bench,
turtle, replay) take it from the command line the same way.

### Nodes

As `aav_io_mux`'s README lists them (the Python's, as they were): every topic, QoS, parameter and
default, and the clear service. Nothing added. The parameters are read only.

### `io-mux-core`

| Module | Holds | From |
|---|---|---|
| `provenance` | `Kind` (REAL, SIM, BENCH, REPLAY, STANDS, `Unknown(n)`), `Target` (with `accepted()`, `backend()`), `accepts`, `kinds_name`, `ChoiceError`, `SENSORS`, `Announcers`, `foreign`, `check_sensors`, `Hold`, `Report`, `Gate` (`clear` → `Result`) | `provenance.py` |
| `muxes` | `SensorMux`, `OutputMux`: each message and tick in, what to publish and log out; `screen_names`; `Level`, `Log`, `Published` | `muxes.py` |
| `lib` | `Counter`: 1, 2 ... 255, 0 | `heartbeat.py` |
| `latch` | the latch's file: `saved`, `restored` (24 Dec) | Rust only |

## Invariants

- **The same answers as the Python, exactly.** `aav_io_mux`'s `muxes.py` is the nodes'
  work without ROS (the Python nodes called it too, until 22 Nov). `gen_vectors.py` runs it and writes
  `vectors.json`; `tests/vectors.rs` replays every step in Rust, and `aav_io_mux`'s
  `test_vectors.py` checks the Python still writes the same file. No tolerance: text as
  text. Change one, change both.
- Fail-safe as the Python, and where the Python would crash: a ROS graph that can't be
  read skips that judgement (the sensor mux publishes nothing, so the output mux waits);
  a clear is refused.
- Both time on a steady clock, never simulated time.
- `io-mux-core` has no ROS. Rust API Guidelines: enums (`Kind`, `Target`, `Level`),
  `Result` (`ChoiceError`, a clear's answer), no `unwrap` in library code; `cargo fmt` and
  `cargo clippy -D warnings` clean (the node crate too). `Cargo.lock` committed.

## How it matches the Python

`gen_vectors.py` plays hand-written stories and 70 random runs through the Python:

| Story | Covers |
|---|---|
| the car on its stock drivers | unannounced publishers are REAL; quiet while discovery settles |
| a simulator on the car | NOT REAL at once; STOP latched; commands and heartbeat held; clear refused while it lives, still latched once it goes, then cleared and settled |
| the simulator's busy start-up | sensors 10 s before their announcer: WAIT through the 30 s grace, never a latch |
| never announced | after the grace and the hold, a problem (NOT SIM) |
| two publishers, an announcer not heard yet, an unknown number | doubts, pending doubts, UNKNOWN(n) never REAL |
| a quiet sensor mux, one checking the wrong source, "says no", unsure | WAIT without latching; the latches with their reasons |
| screens | waiting, beats, a quiet screen; refused for the car |
| every limit exactly | `settle`, `stale_after`, `hold`, `grace`, the announcers' 10 s, the screens' 1 s, at the boundary |
| the heartbeat | +1 per command passed on, wrapping 255 → 0 |
| each target and the refusals | car, sim, turtle, bench; `target:=gazebo`, `source:=gazebo`, empty |
| target stands (step 6; after all the runs above, which stay as they were) | STANDS on and off `stands_topics`; the interlock before it is heard, beating, false, silent, a second publisher, none named; SIM on stands; the car target with the stands parameters; 40 random runs |

| Compared | Steps | Different |
|---|---|---|
| each SourceCheck (source, ok, problems, doubts, sensors) and log line | 1,847 | 0 |
| each state line and log line, command and heartbeat counter, clear's answer | 4,704 | 0 |

Mutation check (17 Nov): flipping any limit's `<` or `>=`, dropping the sort, the
"says no", or the announcers' forgetting, each fails `tests/vectors.rs`.

## Measured

Our simulator's road world, headless (`pixi run sim-check`, through `tools/ros.sh
--local`), Ben's MacBook, 17 Nov. CPU: each node's CPU seconds a second over about 25 s
of the run, from 15 s after it started, sampled with `ps`.

| | Python | Rust |
|---|---|---|
| `sensor_mux` | 17.2 % of a core | 4.1 % |
| `output_mux` | 21.7 % | 4.7 % |
| sim-check's road world (start-up, contract, sensors, lidar, scripted drive, EKF, wheels) | pass | pass (twice) |

Most of what is left is the ROS graph read each tick (12 topics, twice a second).

## Side Effects

- Publishes the topics above; reads the ROS graph every tick; serves the clear service.
- Stops cleanly on SIGINT, SIGTERM or SIGHUP (`ctrlc`).

## Verification

```sh
cd ros/safety/aav_io_mux && cargo test --locked -p io-mux-core     # no ROS; tools/test.sh
pixi run python ros/safety/aav_io_mux/gen_vectors.py              # after changing the Python
pixi run build && colcon test --packages-select aav_io_mux && colcon test-result --verbose
```

| Test | Covers |
|---|---|
| `tests/vectors.rs` | the Python's answers, step by step (above) |
| `lib.rs`'s unit test | the counter wraps in a byte |
| `test/test_io_mux_nodes.py` | the two processes, target car: OPEN, commands and a +1 heartbeat; a SIM announcement: STOP, nothing goes on, clear refused; it goes: still STOP, cleared, OPEN; a clean Ctrl-C |
| `aav_io_mux`'s `test_real_backend_guard.py`, `aav_legacy`'s `test_heartbeat_chain.py` | these muxes with the real backends: `spine_bridge` (in Rust and in Python) and `legacy_uart_bridge` (Rust) |

In the simulator: `pixi run virtualcar` (the default). Not yet run on the car.

## The Python half: the launch file, the config and the maths

Until 13 Dec a package of its own (the Python `aav_io_mux`, beside the Rust `aav_io_mux_rs`); merged into this one, which installs both. The Python has no node: its modules are the Rust's yardstick in the tests, and other packages import them.

The sensor mux and the output mux: where the data comes from, and where the commands
go. Together they make sure a simulator's commands, or a run on simulated data, can
never drive the real car (`docs/sources-and-targets.md`, `docs/plan.md` S-4).

The two nodes run in Rust: [`aav_io_mux`](../aav_io_mux/README.md). This package's
Python nodes were removed on 22 Nov 2026 (Ben: "lets start removing the python fall back
after being tested enough times"; git tag `save/python-fallbacks-1`).

| Here | What |
|---|---|
| `launch/io_mux.launch.py` | starts the Rust muxes; every profile includes it |
| `provenance.py`, `heartbeat.py`, `muxes.py` | the rules in Python, no ROS: the Rust's yardstick; `stack.launch.py` imports `choose` |
| `domains.py` | `free_domain()`, for tests and checks |
| `test/test_real_backend_guard.py` | the real-backend guard, on the Rust muxes |

```
/system/source (who says REAL, SIM, BENCH, REPLAY, STANDS) + the ROS graph
      -> sensor_mux -> /system/sensor_mux/state -> output_mux (the gate)
ego -> /ego/actuator_cmd -> output_mux -> /control/<target>/actuator_cmd -> one backend
                                       -> /control/<target>/heartbeat
```

### Overview

Each profile's launch file (turtle, sim, bench, car) includes `io_mux.launch.py`
with its own target. The sensor mux moves no data: it checks the graph. So the heavy
topics (pictures, point clouds) cost nothing extra.

| Target | Its source | Command topic |
|---|---|---|
| `car` | REAL | `/control/car/actuator_cmd` |
| `sim` (Ravensim), `turtle` | SIM | `/control/<target>/actuator_cmd` |
| `bench` | BENCH | `/control/bench/actuator_cmd` |
| `stands` (the real car on its stands; `car.launch.py target:=stands`, off by default) | REAL, and STANDS on its `stands_topics` only; the `/safety/stands` interlock | `/control/car/actuator_cmd` |

Each target takes a **set** of kinds (`provenance.TARGETS`; the digital twin, step 6).
STANDS = 4 is the real car on its stands, fed a pose on the campus: never REAL.

### Interface

Launch: `ros2 launch aav_io_mux io_mux.launch.py target:=car|sim|bench|turtle|stands [source:=real|sim|bench|replay] [io_mux_impl:=rust] [stands_topics:=] [stands_publisher:=]`
(the last two for `target:=stands` only).
An empty `target` starts no output mux (a replay drives nothing). An empty `source`
takes the target's. A source the target can't take is refused before anything starts.

**Which language.** Rust: `io_mux_impl:=rust`, the default since Ben, 17 Nov ("Rust
tomorrow"), starts both muxes from [`aav_io_mux`](../aav_io_mux/README.md). It is the
only value since 22 Nov; the switch stays as a hook. `car.launch.py` and `sim.launch.py`
pass it on.

**`sensor_mux`** (the node is `aav_io_mux`'s)

| Item | What |
|---|---|
| Subscribes | `/system/source` (`aav_interfaces/DataSource`; reliable, transient local, depth 50) |
| Publishes | `/system/sensor_mux/state` (`aav_interfaces/SourceCheck`), every `period` |
| Parameters | `source` (`real`), `period` (0.5 s), `startup` (2.0 s silent while discovery settles), `hold` (5.0 s before a graph doubt counts), `grace` (30.0 s from start before a missing announcement counts), `stands_topics` (comma-separated: STANDS accepted on these too; empty, the default: nowhere) |

It watches `provenance.SENSORS`: IMU, GPS, three cameras, radar, lidar, `/vehicle/odom`,
`/vehicle/wheels`, `/vehicle/status`, `/vehicle/battery`.

**`output_mux`** (the node is `aav_io_mux`'s)

| Item | What |
|---|---|
| Subscribes | `/ego/actuator_cmd` (`ackermann_msgs/AckermannDriveStamped`), `/system/sensor_mux/state`, `/system/source`; with target `stands` also `/safety/stands` (`std_msgs/Bool`, the interlock's 10 Hz heartbeat) |
| Publishes | `/control/<target>/actuator_cmd` (ego's command, unchanged, while OPEN); `/control/<target>/heartbeat` (`aav_interfaces/Heartbeat`, counter +1 per command passed on, a byte); `/safety/output_mux/state` (`std_msgs/String`, 2 Hz and on change: OPEN, WAIT or STOP, the target, and why) |
| Serves | `/safety/output_mux/clear` (`std_srvs/Trigger`): a person reopens a latched STOP (`pixi run clear gate`) |
| Parameters | `command_publisher` (`''`: not checked; `io_mux.launch.py` sets `ego`): the one node that may publish `/ego/actuator_cmd`; any other (a bag played beside the car, a second stack, a `ros2 topic pub`) latches STOP (24 Dec, the audit's 1.9; Rust only, not in the vectors); `state_file` (`''`: not kept; the car's `~/.local/state/aav/output-mux-latch`, `io_mux.launch.py latch_file:=`): the latch's reasons, so a restart keeps STOP until a person clears it (24 Dec, the audit's 1.15); `target` (`car`), `settle` (2.0 s), `stale_after` (3.0 s), `screens` (`hud/<screen>/heartbeat`s commands need: a test; refused for `car` and `stands`), `stands_topics` (target `stands`: where STANDS counts), `stands_publisher` (target `stands`: the one node trusted on `/safety/stands`; empty, the default: none, so it waits) |

Modules:

| Module | Holds |
|---|---|
| `provenance.py` | the rules, no ROS: `SOURCES`, `TARGETS`, `SENSORS`, `command_topic`, `choose`, `Announcers`, `foreign`, `check_sensors`, `Hold`, `Report`, `Gate` |
| `heartbeat.py` | no ROS: `heartbeat_topic(target)`, `Counter.beat()` (1 ... 255, 0) |
| `muxes.py` | no ROS: `SensorMuxLogic`, `OutputMuxLogic`, `screen_names`: each node's work, each message and tick in, what to publish and log out. The Rust twins are checked against it |
| `domains.py` | `free_domain()`: a free ROS domain (150-230) for a test or check; used by the guard test, `sim_check.py`, `bench_check.py` |

### Invariants

- `provenance.py`, `heartbeat.py` and `muxes.py` have no ROS imports.
- **The Rust twins answer the same**: `aav_io_mux/gen_vectors.py` writes this
  package's answers; after a change here, run it (and port the change). `test_vectors.py`
  fails until you do.
- Every rule errs towards "this is the real car, and something is wrong": an unknown
  source number is never REAL; a silent sensor mux closes the gate.
- Each sensor topic has at most one publisher, from the source asked for. An
  unannounced publisher counts as REAL (the car's stock drivers can't announce). Publishers
  are counted by endpoint, not by name (24 Dec, the audit's 9 gate 1): two stacks with the
  same node names are two, and a second node named as the stands interlock latches STOP.
- An announcement counts only while its announcer still publishes `/system/source`.
- **Evidence latches STOP**: an announcement of another source, or the sensor mux's
  problems. Only `/safety/output_mux/clear` reopens it, and only once the evidence is gone.
  With `state_file` (the car's) a restart keeps it: the reasons come back marked
  "latched before a restart" (`io-mux-core`'s `latch`; not in the vectors, which play no restart).
- **Doubt only holds WAIT**: the sensor mux not heard yet or quiet for `stale_after`,
  its doubts, an announcer not heard yet. It reopens after `settle` s of all clear.
- **A missing announcement gets a start-up grace** (`grace`, 30 s; TODO 234): a sensor
  nobody announces, or an announcer not heard yet, stays a doubt (WAIT, closed) until
  then, because on a busy computer discovery has shown `sim_gps` 10 s before `sim_adapter`,
  which announces it. After the grace it latches as before. An announcement of another
  source (a simulator on the car) and two publishers on one sensor get no grace.
- Closed, nothing goes out; each backend's own timeout brakes (spine_bridge 0.1 s then
  the spine's 100 ms; legacy_uart_bridge 0.3 s; Ravensim's `sim_adapter` 0.2 s).
- Each backend reads only its own target's topic, so a simulator's ego can't reach the car.
- The heartbeat moves only while OPEN. The ESP32 brakes, latched, when it stops for 100 ms.
- A quiet screen (`screens`) is doubt: WAIT, never STOP. It only exists in tests.
- **STANDS is never REAL.** Only target `stands` takes it, only on `stands_topics`;
  anywhere else it is evidence (STOP). Target `stands` also needs the interlock: WAIT
  until `/safety/stands` is first heard from `stands_publisher` (while the graph shows
  that node alone on it); `false`, 0.3 s of silence or a second publisher: STOP, latched
  ("STANDS data while off the stands"). An unannounced driver still counts as REAL.
- A publisher of `/ego/actuator_cmd` or `/safety/stands` with no node name yet (discovery
  settling) only holds the gate at WAIT; once its name is another's, it latches.
- `target:=stands` is left out of an unknown target's "use one of" line, so the
  launch-time refusals stay word for word (the vectors).
- Both nodes time on a steady clock, not simulated time.

### Side Effects

- The nodes (Rust) publish the topics above, log each state change (STOP as an error),
  and read the ROS graph every tick.
- `domains.py` starts probe nodes on other ROS domains and sets
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in its process.

### Verification

```sh
pixi run build && colcon test --packages-select aav_io_mux && colcon test-result --verbose
```

Quick, without ROS: `cd ros/safety/aav_io_mux && python3 -m pytest -q` (`tools/test.sh`
runs it). `pixi run test` runs everything.

| Test | Covers |
|---|---|
| `test_provenance.py` | the rules: choose, announcers, check, hold, gate; target `stands`: WAIT before the interlock, OPEN with it, a silent, false or second-publisher interlock latching, SIM and off-topic STANDS latching, unannounced drivers passing, car and sim unchanged |
| `test_heartbeat.py` | the counter wraps in a byte |
| `test_vectors.py` | `muxes.py` still gives the answers the Rust is checked against (`aav_io_mux`'s `vectors.json`) |
| `test_real_backend_guard.py` | real nodes on a private domain (the Rust muxes; `spine_bridge` in Rust and in Python): a SIM announcement stops DRIVE_CMD frames to the real spine_bridge; STANDS on target car stops them too; target stands drives only while its interlock beats (needs ROS) |

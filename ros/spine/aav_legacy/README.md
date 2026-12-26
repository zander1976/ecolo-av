# aav_legacy

## Overview

The interim backend for the 2025-26 hardware, until the CAN spine drives the car, in Rust
(rclrs). `legacy_uart_bridge` drives the ESP32 over UART from ego's commands (since
17 Nov; Ben: "Rust tomorrow ... I don't think we want to do this again later").
`encoder_udp` turns the 2025-26 UDP wheel encoder into `/vehicle/odom` (since 17 Dec).
`legacy.launch.py` starts them with `config/legacy.yaml`; `car.launch.py` includes it with
`actuators:=uart` (today's wiring), on the Motor Pi; `ravensim.launch.py esp32:=true` too.

```
/control/car/actuator_cmd ─┐
/control/car/heartbeat ────┼─> legacy_uart_bridge ──frames (v1-v4)──> ESP32 (UART)
/safety/estop ─────────────┤          │  │
/vehicle/odom ─────────────┘          │  ▲
                                      │  └── uplink frames (uplink: true)
            /vehicle/status, /vehicle/rc, /vehicle/steering, ... <─┘
            /safety/legacy_uart_bridge/lock, /control/car/link_frame, /system/source
```

| Since 17 Dec | |
|---|---|
| One package | `aav_legacy_py` folded in: its launch file, `legacy.yaml` and Python modules came here; its Python node went (tag `save/legacy-py-2026-12-17b`) |
| The Python modules (`aav_legacy/`) | the Rust's **yardstick**, never installed: `gen_vectors.py` runs them, and `tools/esp32_qemu.py` and the chain tests use them to read and write frames |
| No Python on the car | only the two Rust binaries, the launch file and the config are installed |

**One source of truth for the bytes**: every frame is packed and decoded by the
firmware's own crate, `firmware/spine/crates/legacy-link`, the code the Rust ESP32 runs.

**Read docs/firmware.md before driving.** `frame_version: 2` is this package's default
(12 Dec); the car's launch asks for 4 (26 Dec). With either
the Rust ESP32 firmware brakes 100 ms after the Orin's counter stops. The 2025-26 C++
firmware has no command timeout: if the bridge dies, the last throttle stays on. So with
`frame_version: 1` (the C++ only) the bridge locks the programs out (the no-timeout lock,
below).

### The speed loop (`speed_loop.mode`)

| Mode | Throttle | Brake |
|---|---|---|
| `open` (default) | ego's speed ÷ `full_throttle_speed`, open loop | while the car is faster than asked (26 Dec, below), and below `stop_speed`: `hold_brake` |
| `pi` | feed-forward (the slope of ego's speed) + PI on `/vehicle/odom`, inverted through the car model; backwards the same loop mirrored, the speed number negative | the same loop, whenever it asks to slow faster than coasting does |

**`open` brakes when it slows** (26 Dec, the audit's A38; `open.rs`). It compares ego's
speed with the wheels' (`/vehicle/odom`), or with a guess when they are silent: a car that
coasts down at `coast_decel`.

| Parameter | Value | Is |
|---|---|---|
| `open.slow_brake` | 0.5 (waits for test 4.3) | the most brake it uses to slow |
| `open.brake_band` | 0.25 m/s | this much too fast is all of it |
| `open.release` | 0.05 m/s | less than this too fast: no brake |
| `open.coast_decel` | 0.7 m/s² | how fast the guessed car slows by itself |

`pi` never sends throttle and brake together, and with no fresh wheel speed it runs on
feed-forward alone. Its PI compares the car with ego's speed delayed by `response_lag`
(the actuators' lag), so it doesn't brake harder to win back a lag it expects.
The **smooth stop** (Autoware's design, Apache-2.0, our own code): when ego reaches 0 the car
keeps slowing as it was, then the slowing fades with the speed, so it stops without a
jolt; stopped, the brake rises gently to `stopped_brake` and holds.

**Backwards** (4 Dec): the loop itself is forward only, so the relay (`relay.rs`) runs
it mirrored, on minus ego's speed and the wheel speed's size, and sends the frame's speed
number negative: the direction, as `open` reverses.

| | |
|---|---|
| The gear changes | only with a fresh wheel speed under 0.05 m/s; until then ego's speed the other way holds the loop at 0 and it brakes |
| Why | before, `pi` braked any speed below 0: in the virtual car (`esp32:=true`, `pi`) a three-point turn stood at its cusp and the follower gave up ("no progress in time") |
| Wheel speed without a sign | fine: backwards the loop reads its size |

**On stands** (`speed_loop.on_stands`, TODO 285): the motor moves only the free wheels,
about 20 kg, not the 181 kg car, so the same throttle spins them up 9 times faster. The
`pi` loop then inverts the free wheels' model (`stands_gain` = vehicle.yaml `mass /
free_wheel_mass`), not the car's.

| | |
|---|---|
| Who says so | a person: nothing on the car senses stands. `actuator-test --stands` and `car-test --stands` set it true for their run and put it back after |
| Why it is needed | with the car's model on free wheels the feed-forward alone asks 9 times the push it means: in Ravensim the wheels went 0 to 0.51 m/s for 0.3 asked, and the stands limit (0.46) stopped the preflight |
| Live | the only parameter that may change while the bridge runs (`ros2 param set /legacy_uart_bridge speed_loop.on_stands true`); a change forgets the loop's past |
| Left true on the ground | too little throttle, never too much: the car barely moves |
| `open` | no model to change: ignored |

In Ravensim: `pixi run virtualcar esp32:=true`, the Rust firmware's logic standing in (`aav_sim_models`' `sim_esp32`). The design: `docs/designs/2026-10-27_control-plan.md`, step 1.

### The adaptive brake (`adaptive_brake`, TODO 258)

Off by default. With `adaptive_brake: true` (`car.launch.py adaptive_brake:=true`) and
`speed_loop.mode: pi`, the sim's adaptive brake (`aav_description` `adaptive_brake.py`; the
Rust bridge runs its twin, `firmware/spine/crates/adaptive-brake`) sits between the pi loop
and the brake actuator: it brakes harder when the car slows less than the car model says,
**never above `vehicle.yaml`'s `brake: safe_max`**.

| Why here | |
|---|---|
| The brake level exists only after the speed loop | ego sends a speed, not a brake |
| Below every lock | the stops (stale command, e-stop, calibration) send `stop_command` as before, never through it |
| Today's car runs its speed loop here | `actuators:=uart`: the Motor Pi, before the ESP32's C++, which isn't ours to change |

With `open` it is refused (no brake to adapt). With `actuators:=can` the spine's firmware
runs the loop: `car.launch.py` refuses it there for now. Its car model (`adaptive_brake.*`)
and limits (`brake.*`) come from `vehicle.yaml` through `legacy.launch.py`.

### A person arms the car (`/spine/arm`, 26 Dec)

Until a person arms it, every frame is a stop (`crates/legacy-bridge/src/arming.rs`; the
audit of 23 Dec, row 1.4). The gates and the words are the CAN spine's (`spine-bridge`).

| | |
|---|---|
| Armed by | `pixi run arm`, the Lab page's ARM |
| Refused | an e-stop; the output mux not OPEN; the self-test not READY (`require_ready`, the car); no fresh command from ego |
| Disarmed by | `pi`, on the ground, 3 s of throttle with the wheels at 0 (a dead wheel sensor, or a car that is stuck; 26 Dec); an e-stop, a command older than `cmd_timeout`, a second sender of the command or its counter (a bag beside the car, another stack), `pixi run arm off` |
| The edge | five not-armed frames on every arming: the ESP32's own latch lets go only on its armed bit going 0 to 1 |
| In Ravensim | `arm_by: itself` (`esp32_arm:=person` for the car's way). Refused with `source: real` |
| Not in the Python yardstick | it has no arming: a relay not held gives its frames, byte for byte |

### The no-timeout lock

| `frame_version` | `allow_programs_without_timeout` | `/safety/legacy_uart_bridge/lock` | Who drives |
|---|---|---|---|
| 1 (the C++, no timeout) | false (the default) | **true** | people (joy, RC, keyboard) and the actuator tests (60) only |
| 1 | true: **supervised stand only**, wheels off the ground | false | everyone |
| 2, 3 or 4 (the Rust, brakes after 100 ms) | either | false | everyone |

twist_mux's `no_timeout` lock (priority 60, timeout 0) reads it. It holds every input
below 60: scripted, replay, point, Nav2, AI. Timeout 0, so where no legacy bridge runs
it never locks.

### The wheel speed to the ESP32 (`frame_version: 4`, 1 Dec)

Ben, 1 Dec: "the orin can publish to the esp32 when it gets speed data. Not ideal but
better than nothing". Version 4 is version 3 and the car's wheel speed, so the Rust
firmware runs its two speed rules (it has no wheel sensor of its own).

```text
front wheel sensors ─CAN─> Orin (/vehicle/odom) ─ROS─> Motor Pi bridge ─UART v4─> ESP32
```

| | |
|---|---|
| What goes in | `/vehicle/odom`'s `twist.linear.x` (m/s, + forward) |
| When it is unknown (NaN) | never heard, or older than `speed_loop.odom_timeout` (0.3 s) |
| What the firmware does | past 1.25 m/s (0.75 back): throttle off, brake; a known speed then silent for 300 ms: a hard stop, latched |
| Which firmware | the Rust one only. The C++ reads only version 1 |
| On the car | `car.launch.py` asks for it since 26 Dec (`frame_version:=4`): flash the ESP32's Rust firmware first ([car day](../../../docs/car-day.md)). Not yet run there |

| Caveat | So |
|---|---|
| The speed is the front wheels' | on stands they don't turn: it reads 0, and the overspeed rule can't be tested there (TODO 49b) |
| The hop (CAN, the Orin, ROS, the Pi) adds ~20-40 ms | fine for a safety check, not for control |
| `/vehicle/odom` stops (the Orin, the wheel sensors, the network) | the ESP32 latches a stop 300 ms after the speed goes unknown |

`/control/car/link_frame` reports version 4 frames as `version: 4`; it has no field for the
speed itself.

### Finding the steering actuator's ends and centre (1 Nov)

`frame_version: 3` (or 4) carries the hardware panel's calibration request to the Rust firmware:
the steering actuator **limp** (its motor off, a person turns the wheels) or a **jog**
target in counts. The uplink sends back each Jrk's position in raw counts. The procedure
and its fill-in sheet: `docs/actuator-tests.md`.

| The bridge passes the request on only when | |
|---|---|
| `steering_calibration` is `stands` or `bench` (default `none`) | the hardware lead's say-so |
| `frame_version: 3` or `4`, `uplink: true`, an uplink frame within `uplink_timeout` | |
| no e-stop; ego asks for no speed; the wheel speed (if fresh) under 0.05 m/s | |
| the panel asked within 0.5 s | it asks at 10 Hz while its person holds |

Meanwhile its frames stand the car still: no speed, the brake full, not armed. The
firmware checks again and holds the throttle at 0 (`legacy-link`'s `SteerCal`).

`steering_limits` (no ROS; Rust, in `aav_hud`'s panel-core since 17 Dec) turns the marked
left end, centre and right end into equal limits each side of the centre (the smaller side
less 5 %), the gain and the steering limit, with warnings:

```sh
ros2 run aav_hud steering_limits --left 3420 --centre 1890 --right 480 --left-deg 31 --right-deg 29
```

## Interface

### Executables

| Executable | Runs on | Does |
|---|---|---|
| `legacy_uart_bridge` | the Motor Pi, wired to the ESP32 (`/dev/ttyAMA0`) | commands to serial frames; with `uplink`, the ESP32's frames back. The serial port (`serialport`, no libudev) or `socket://host:port` (Ravensim's `sim_esp32`) |
| `encoder_udp` | the Motor Pi (the encoder sends only there) | UDP spoke counts to speed. Off since 23 Oct: the wheels are on CAN |

### `legacy_uart_bridge` topics

| Direction | Topic | Type |
|---|---|---|
| sub | `/control/car/actuator_cmd` | ackermann_msgs/AckermannDriveStamped |
| sub | `/control/car/heartbeat` | aav_interfaces/Heartbeat |
| sub | `/safety/estop` | std_msgs/Bool |
| sub | `/vehicle/odom` | nav_msgs/Odometry: the wheel speed `pi` closes on and `open` brakes by, sent to the ESP32 in version 4 |
| sub | `/safety/output_mux/state`, `/safety/self_test/status` | the gates for `/spine/arm` |
| srv | `/spine/arm` | std_srvs/SetBool |
| pub | `/system/source` (latched, REAL) | aav_interfaces/DataSource |
| pub | `/safety/legacy_uart_bridge/lock` (latched, and again at 5 Hz) | std_msgs/Bool |
| pub | `/control/car/link_frame` (`link_frame_rate_hz`, default 10; every frame version) | aav_interfaces/LinkFrame: what really went out, decoded from the bytes written; `written` and `write_errors` count every frame |
| pub, `uplink` only | `/vehicle/status` (10 Hz) | aav_interfaces/VehicleStatus |
| pub, `uplink` only | `/vehicle/steering`, `/vehicle/brake` | aav_interfaces/ActuatorState |
| pub, `uplink` only | `/vehicle/throttle` | aav_interfaces/ActuatorState: command is the uplink's `throttle_out`, before the firmware's ramp; measured is NaN, as no sensor reads the throttle |
| pub, `uplink` only | `/vehicle/esp32/uplink_health` (1 Hz) | aav_interfaces/UplinkHealth: fresh, and the frames, lost and bad counted |
| pub, `uplink` only | `/vehicle/rc` | aav_interfaces/RcSticks |
| pub, `uplink` only | `/vehicle/steering_actuator/raw`, `/vehicle/brake_actuator/raw` (50 Hz) | aav_interfaces/ActuatorRaw: counts, not converted; the calibration state |
| pub, `uplink` only | `/vehicle/steering_actuator/calibration` | std_msgs/String: one line, what the calibration does and why |
| sub, `uplink` only | `/drivers/buttons/steering_calibration` | aav_interfaces/SteeringCalibration: the panel's limp or jog |

`encoder_udp` publishes `/vehicle/odom` (nav_msgs/Odometry, forward speed only, in
`base_link`).

### `encoder_udp`

The 2025-26 wheel encoder (a Pico 2 with a W5500) on UDP, as `/vehicle/odom`. Run it on
the Motor Pi: the encoder sends only there. `legacy.launch.py encoder:=true` starts it.

| Receives | Publishes |
|---|---|
| UDP on `port`: a big-endian `i32` spoke count a packet, about every 0.1 s | `/vehicle/odom` (nav_msgs/Odometry, 10 Hz, reliable, depth 10): forward speed only, `odom` → `base_link` |

| Parameter (`config/legacy.yaml`) | Default |
|---|---|
| `port`, `bind_address` | 10111, 0.0.0.0 |
| `wheel_diameter`, `counts_per_rev` | from `vehicle.yaml` (launch) |
| `window_s`, `timeout_s` | 0.5, 0.3: the speed averaged over the window; nothing published after `timeout_s` of silence, rather than 0 m/s |
| `speed_variance` | 0.05; standing still the twist is nearly certain (1e-6, TODO 191) |

Never run it where the `spine` part runs: two `/vehicle/odom` publishers stop the output mux.

### Parameters (`config/legacy.yaml`)

| Node | Name | Value | Unit |
|---|---|---|---|
| bridge | `port`, `baud` | `/dev/ttyAMA0`, 115200 | |
| bridge | `rate_hz`, `cmd_timeout` | 50.0, 0.3 | Hz, s |
| bridge | `frame_version` | 2, the default (the Rust firmware, since 12 Dec); 1 for the C++ firmware; 3 adds the steering calibration; 4 adds the wheel speed | |
| bridge | `arm_by`, `require_ready` | `person`, false (the car's launch: true, not on `motor_pi_alone`) | |
| bridge | `gate_timeout`, `ready_timeout` | 2.0, 2.0 | s |
| bridge | `steering_calibration` | `none`; `stands` or `bench` only with the hardware lead | |
| bridge | `allow_programs_without_timeout` | false; true only on a supervised stand | |
| bridge | `uplink`, `uplink_timeout` | false, 0.2 | s |
| bridge | `link_frame_rate_hz` | 10.0 (0.0: no samples; the counts still run) | Hz |
| bridge | `max_steering_angle` | from `vehicle.yaml` | rad |
| bridge | `steering_sign` | -1.0 (TODO check) | |
| bridge | `full_throttle_speed`, `stop_speed` | 3.0, 0.05 | m/s |
| bridge | `hold_brake`, `stop_brake` | 0.3, 1.0 | 0..1 |
| bridge | `open.slow_brake`, `brake_band`, `release`, `coast_decel` | 0.5, 0.25, 0.05, 0.7 (guesses) | 0..1, m/s, m/s, m/s² |
| bridge | `speed_loop.mode` | `open` (the 2025-26 mapping; the car's, for now) or `pi` | |
| bridge | `speed_loop.kp`, `speed_loop.ki` | 2.0, 0.5 (guesses) | m/s² per m/s, per m/s·s |
| bridge | `speed_loop.max_accel`, `max_brake`, `drag` | from `vehicle.yaml` `actuators:` | m/s², m/s², 1/s |
| bridge | `speed_loop.on_stands` | false; **live**: true while the wheels are off the ground (the actuator tests set it) | |
| bridge | `speed_loop.stands_gain` | from `vehicle.yaml`: `mass / free_wheel_mass` (181 / 20, a guess) | |
| bridge | `speed_loop.response_lag` | 0.3 (guess): how far behind ego the car is expected to run | s |
| bridge | `speed_loop.hold_brake`, `speed_loop.odom_timeout` | 0.2, 0.3 | 0..1, s |
| bridge | `adaptive_brake` | false (true needs `pi`; TODO 258) | |
| bridge | `adaptive_brake.max_brake`, `brake_lag`, `brake_dead_time`, `drag`, `throttle_dead_time`, `throttle_lag`; `brake.released`, `touch`, `full`, `safe_max`, `max_hold_time` | from `vehicle.yaml` `actuators:` and `brake:` | m/s², s, 1/s; counts, s |
| bridge | `speed_loop.smooth_stop_speed`, `smooth_stop_rate`, `weak_stop_decel`, `weak_stop_time`, `strong_stop_decel`, `stopped_brake`, `stopped_brake_rate` | 0.3 (0: off), 1.5, 0.2, 2.0, 1.0, 0.5, 1.0 (guesses) | m/s, 1/s, m/s², s, m/s², 0..1, per s |
| encoder | `port`, `bind_address` | 10111, 0.0.0.0 | |
| encoder | `wheel_diameter`, `counts_per_rev` | from `vehicle.yaml` | m, counts |
| encoder | `window_s`, `timeout_s` | 0.5, 0.3 | s |
| encoder | `speed_variance` (on `/vehicle/odom`) | 0.05 | (m/s)² |

### Launch

`legacy.launch.py [uart:=true] [encoder:=true] [rc:=true] [legacy_impl:=rust] [rc_impl:=rust]
[port:=] [frame_version:=] [adaptive_brake:=false]`: the bridge, the encoder, and
`rc_driver` beside the bridge.
`port` and `frame_version` (empty: `legacy.yaml`'s) change one run without editing the file:
the bridge has `namespace='/'`, so launch's values beat the YAML (`docs/languages.md`,
"Launch overrides"; `aav_bringup`'s `test_rust_overrides.py`).

| Switch | The only choice (a hook) |
|---|---|
| `legacy_impl` | `rust`: this package's `legacy_uart_bridge` (the Python went on 17 Dec) |
| `rc_impl` | `rust`: `aav_rc`'s `rc_driver` (the Python went on 15 Dec) |

### Crates

| Crate | Is | ROS? |
|---|---|---|
| `crates/legacy-bridge` | the logic: the mapping, the relay (counter, stale stop, e-stop, the steering calibration's rules, the lock), the `pi` speed loop and after it the adaptive brake (`firmware/spine/crates/adaptive-brake`, TODO 258; why here: above), the uplink reader, the link report | no: `cargo test` on any laptop |
| `crates/legacy-node` | the nodes: binary `legacy_uart_bridge`, and `encoder_udp` (`src/bin`); the serial port (`serialport`, no libudev) or `socket://host:port` (Ravensim's `sim_esp32`) | yes (rclrs 0.8, `ros-env` 0.3) |

colcon builds it through `CMakeLists.txt` (`cargo build --release --locked`), installed as
`lib/aav_legacy/legacy_uart_bridge` and `lib/aav_legacy/encoder_udp`, with `launch/` and
`config/` in `share/aav_legacy`.

### `legacy-bridge`

| Module | Holds | From |
|---|---|---|
| `mapping` | `Mapping`, `to_legacy`, `from_pedals`, `stop_command`, `clamp1` | `legacy_protocol.py` |
| `relay` | `Relay` (each tick's frame), `FrameVersion`, `CalWhere`, `CalMode`, `CalRefusal`, `programs_locked` | `uart_relay.py` |
| `speed` | `SpeedControl`, `SpeedConfig`, `Pedals`, `Stance` (on the ground, or on stands: the free wheels' model) | `speed_control.py` |
| `open` | `OpenConfig`, `OpenLoop`: `open` mode's brake while it slows | `open_loop.py` |
| `arming` | `ArmLatch`, `Disarmed`: a person arms it | none (Rust only) |
| `uplink` | `UplinkParser`, `UplinkReader`, `status`, `rc`, `raw`, `calibration_line`, `Health` | `legacy_protocol.py`, `uplink_reader.py` |
| `link` | `LinkReport`, `frame_fields` | `link_report.py` |
| `encoder` | `encoder_counts`, `metres_per_count`, `EncoderSpeed`, `twist_covariance` (checked with `firmware/udp/wheel_encoder_vectors.txt`) | `legacy_protocol.py`, `encoder_udp.py` (removed 17 Dec) |

### The yardstick (`aav_legacy/`, Python, never installed)

| Module | Holds |
|---|---|
| `legacy_protocol.py` | the frames: `pack_frame` (v1, 13 bytes), `pack_frame_v2` (17 bytes), `pack_frame_v3` (20 bytes), `pack_frame_v4` (24 bytes), `unpack_uplink` (35 or 40 bytes), `UplinkParser`, `to_legacy`, `from_pedals`, `stop_command` |
| `uart_relay.py` | `Relay`: what to write each tick; `programs_locked`: the no-timeout lock |
| `speed_control.py` | `SpeedControl`: feed-forward from ego's speed profile plus PI on the wheel speed, out as throttle or brake; the smooth stop |
| `open_loop.py` | `OpenLoop`: `open` mode's brake while it slows |
| `uplink_reader.py` | `UplinkReader`, `status_fields`, `steering_state`, `throttle_state`, `brake_state`, `rc_fields`, `raw_fields`, `calibration_line`, `health_fields` |
| `link_report.py` | `LinkReport`: counts every frame written, and when a sample is due; `frame_fields`: a written frame's values, decoded from its bytes |

| Who uses them | For |
|---|---|
| `gen_vectors.py` | `crates/legacy-bridge/tests/vectors.json`: the Rust's answers |
| `firmware/spine/crates/legacy-link/gen_vectors.py` | the firmware's frame vectors |
| `tools/esp32_qemu.py` (`--bridge python`), `tools/link_check.py`'s tests | frames to send and read |
| the chain tests | the frames the test plays (the ESP32's uplink) and reads |

Why kept, not only the vectors: the QEMU rehearsal and the firmware's vectors need a live
library, and a change to the bridge's rules is made here first, then in Rust.

## Invariants

- **The same answers as the Python, exactly**: `tests/vectors.rs` reads `vectors.json`,
  which `gen_vectors.py` writes by running the Python modules: every frame byte for byte
  (versions 1, 2, 3, 4; open and pi; forward and backwards; the calibration on stands; version 4's wheel speed fresh, stale and never heard), every pedal (the pi loop on
  the ground and on stands), every uplink
  field, every word of the calibration line. Change one, change both, then
  `pixi run python ros/spine/aav_legacy/gen_vectors.py`.
- The bridge only relays the Orin's counter, never makes one up.
- A stale command or an e-stop sends brake frames; on exit, five stop frames.
- `legacy-bridge` has no ROS. Rust API Guidelines: enums, `Result`, no `unwrap` in
  library code; `cargo fmt` and `cargo clippy -D warnings` clean. `Cargo.lock` committed.
- Reads only `/control/car/actuator_cmd` (the output mux, target car), never
  `/ego/actuator_cmd`.
- The Rust ESP32 firmware brakes when the counter hasn't changed for 100 ms.
- Version 2, 3 and 4 frames and the uplink use CRC-8/SAE-J1850, as `aav.dbc`. Both sides check
  `firmware/spine/crates/legacy-link/vectors.json`.
- With `frame_version: 1` (set by hand) and no override, the lock says true: no program drives
  through firmware with no command timeout. It is sent again at 5 Hz, as twist_mux's
  lock subscription is volatile: a mux started (or restarted) later still hears it.
- ROS's steering is + left; `steering_sign` flips it for the ESP32.
- `encoder_udp` stops publishing after `timeout_s` of silence, rather than say 0 m/s.
- Never run `encoder_udp` where the `spine` part runs: two `/vehicle/odom` publishers
  stop the output mux.
- `/control/car/link_frame` reports the bytes written, not what the relay meant. A failed or
  short write never counts as written. Reporting can't stop the frames. `written` means the
  kernel took the bytes: only the ESP32's own count says they arrived.
- The yardstick modules have no ROS imports, and are never installed.

## Side Effects

- Writes and reads the serial port; drives the real car's throttle, brake and steering
  through the ESP32.
- `encoder_udp` binds a UDP socket on port 10111.

## Verification

```sh
cd ros/spine/aav_legacy && cargo test -p legacy-bridge   # tools/test.sh runs it
cd ros/spine/aav_legacy && python3 -m pytest -q test/test_legacy_protocol.py \
   test/test_uart_relay.py test/test_speed_control.py test/test_uplink_reader.py \
   test/test_link_report.py                               # the yardstick; tools/test.sh too
pixi run build && colcon test --packages-select aav_legacy && colcon test-result --verbose
```

| Test (`colcon test`) | Runs |
|---|---|
| `test_encoder_udp_node.py` | `encoder_udp`: UDP in, `/vehicle/odom` out |
| `test_heartbeat_chain.py` | the bridge with the Rust muxes: the counter the mux makes reaches the frames |
| `test_uplink_chain.py` | the bridge with `aav_rc`'s `rc_driver`: the uplink becomes `/vehicle/*` and the RC's command |
| `test_uplink_socket.py` | the bridge on `socket://`: every uplink frame comes through |
| `test_no_timeout_lock.py` | the bridge with the stock twist_mux: the lock holds the programs |
| `test_steering_calibration_chain.py` | the panel's limp request into version 3 frames |
| `test_wheel_speed_chain.py` | `/vehicle/odom` into version 4 frames |

Each runs the built Rust bridge as its own process group, on a private ROS domain, and is
skipped where it isn't built. `pixi run test` runs every package's tests.

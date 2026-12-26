# The hardware layer

What sits between ROS and the motors, on one page: the Spine, the boards, the links, and
who decides what.

**You'll learn:**
- what "the Spine" means in this repository;
- which board runs which program, and in which language;
- which wire or socket carries what;
- who owns each part.

## The Spine is three things

| Part | Where | Does |
|---|---|---|
| The firmware | `firmware/` | the board programs, in Rust (`no_std`, Embassy); the logic in crates tested on a laptop (`spine-core`, `spine-board`, `bench-core`...) |
| The bridge | `ros/spine/` | the ROS node that turns the car's actuator command (`/control/car/actuator_cmd`) into frames, and frames into `/vehicle/*`: `aav_legacy` (UART, today) or `aav_spine` (CAN) |
| The contract | `firmware/can/aav.dbc` | the CAN frames both sides agree on, with shared test vectors |

```
ROS (Orin) ── ego ── output mux ── bridge (aav_legacy | aav_spine) ──UART or CAN── ESP32 spine ──I2C── steering, brake, throttle
```

**The spine decides what is safe.** ROS asks; the board can refuse. The red button cuts
the car whatever any program does.

## The boards

| Board | Program | Language | On the car |
|---|---|---|---|
| ESP32 MicroMod (the control board) | `firmware/spine/boards/esp32-umod` | Rust | **yes, since 28 Nov (#52)**; Ben, 9 Dec: "The rust code is running on the esp32" |
| the same, before | `firmware/legacy/` (the 2025-26 C++) | C++ | replaced; kept to compare |
| Motor-Pi (Raspberry Pi 4) | `aav_legacy`'s bridge: UART frames to the ESP32 | Rust (rclrs) | yes |
| Wheel sensors' Arduino | the hardware lead's (`aav.dbc` 0x200, 0x201) | Arduino C++ | yes |
| Wheel encoder Pico 2 | `boards/wheel-encoder-pico2` | Rust | not flashed; the C++ runs |
| Status display Pico 2 (sentinel) | `boards/sentinel-pico2` | Rust | not flashed; the C++ runs |
| A Pico 2 CAN spine | `boards/pico2` | Rust | not flashed; the car's chip is still open (Q10-Q13) |

Pins, I2C addresses and calibration live in the firmware. ROS never sees a pin.

## The links

| Link | Between | Carries | Contract |
|---|---|---|---|
| **UART** (today) | Motor-Pi → ESP32 | the drive frames (version 2: with the Orin's heartbeat), 50 a second; the status back with `uplink` | `legacy-link`, `legacy_protocol.py` |
| **CAN** | Orin ↔ ESP32 (the KEFC plan); Arduino → Orin (today) | drive frames and feedback; the wheel speeds | `aav.dbc` |
| **UDP** | wheel encoder → Motor-Pi | the 4-byte spoke packet | `firmware/udp/` |
| **WebSocket** | the ESP32 ↔ a page | the status lines (`/ws`, `/log`), read only; with `wifi-control`, the shared bench (`/direct`) | `firmware/status/`, `bench-core` |
| **iBUS** | RC receiver → ESP32 | the RC sticks; the RC outranks the computer | `ibus` |
| **I2C** | ESP32 → devices | the steering and brake actuators (Jrk G2), the throttle DAC, the expander | `spine-board` |

### The shared bench (`/direct`, 14 Dec)

Any page, the Orin's Lab page or the ESP32's own, may send bench tests straight to the
ESP32. The newest command wins; any let-go or STOP ends every press; 1 s of silence
means throttle 0, brake on. While a page sends, the computer's drive frames wait; its
e-stop always passes. Off by default: [the board's README](../firmware/spine/boards/esp32-umod/README.md#the-shared-bench-wifi-control).

### GPS corrections (14 Dec)

`aav_ntrip` fetches RTCM corrections from a caster and publishes `/sensors/gps/rtcm`.
Off by default (`rtk:=true`). Today's NEO-M9N can't do RTK: centimetres need a ZED-F9P or
ZED-F9R ([its README](../ros/sensors/aav_ntrip/README.md)).

## Who owns what

| Part | Decides | Notes |
|---|---|---|
| The hardware: boards, wiring, receivers, what gets flashed | **the hardware lead** | software may be ready ahead; it is never "approved" until the hardware lead says so |
| The red button and its wiring | the hardware lead | firmware only reads a spare contact |
| The firmware's logic and limits | the team, in `spine-core` | the team's choices: `ESTOP_STEERING`, `IDLE_BRAKE` ([firmware](firmware.md)) |
| The bridge and the contract | the software team | change `aav.dbc` first, then both codecs and the vectors |

## Where to read more

| Page | For |
|---|---|
| [The car, box by box](learn-car.md) | every computer and wire |
| [Rust on the hardware](rust-firmware.md) | the plan, pins, what differs from the C++ |
| [ESP32 first flash](esp32-bench.md) | flashing and the first checks |
| [The CAN bus](can-plan.md) | today's wiring and the KEFC change |

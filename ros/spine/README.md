# ros/spine

## Overview

The **real car's backend**: ego's commands go out to the car's boards, and the car's
feedback comes back as `/vehicle/*`. Only one of these runs at a time.

```
/control/car/actuator_cmd ──▶ spine_bridge ──CAN (aav.dbc)──▶ spine board
                         └──▶ legacy_uart_bridge ──UART──▶ 2025-26 ESP32 (today)
```

`spine_bridge` on a stand-in reads `/control/bench/actuator_cmd` or
`/control/sim/actuator_cmd` instead (its `source` parameter: `bench` or `sim`).

## Subdirectories & Boundaries

| Package | What it is |
|---|---|
| [aav_spine](./aav_spine/README.md) | the default `spine_bridge`, in Rust (rclrs); packs frames with the firmware's `spine-core`. Logic crate: [spine-bridge](./aav_spine/crates/spine-bridge/README.md) |
| [aav_spine_py](./aav_spine_py/README.md) | the Python twin of `spine_bridge`, and `spine.launch.py` (`bridge:=rust|python`) |
| [aav_legacy](./aav_legacy/README.md) | the 2025-26 hardware's backend in Rust (rclrs): `legacy_uart_bridge` (since 17 Nov; packs frames with the firmware's `legacy-link`) and `encoder_udp` (UDP wheel encoder, since 17 Dec); `legacy.launch.py`, `legacy.yaml`, and the Python modules the Rust is checked against (never installed; `aav_legacy_py` folded in, 17 Dec) |

## Invariants

- CAN ids and layouts come from `firmware/can/aav.dbc`; the codecs share its test vectors.
- Bridges read only the output mux's `/control/<target>/actuator_cmd`, never
  `/ego/actuator_cmd`. On the car that is `/control/car/actuator_cmd`.
- A stale command or an e-stop sends brake frames. How fast:

  | Bridge | Stale after | Board's own watchdog | Car brakes within |
  |---|---|---|---|
  | `spine_bridge` | 0.1 s | 100 ms (spine-core) | 0.2 s |
  | `legacy_uart_bridge` | 0.3 s | 100 ms with `frame_version` 2 to 4 (the car's launch: 4); none with 1 (the C++) | 0.3 s |
- Both bridges start not armed, and a person arms them (`/spine/arm`, `pixi run arm`).
  Arming is refused during an e-stop or while the output mux gate is not OPEN.
- Both take the command and its counter only from **one `output_mux`** (looked up 5 times a
  second): a bag played beside the car, or a second stack, disarms them, and `/spine/arm`
  says who until they are gone (26 Dec, the audit's 1.9).
- `legacy_uart_bridge` with `frame_version: 1` (no board watchdog) says true on
  `/safety/legacy_uart_bridge/lock`: twist_mux's no-timeout lock (60) holds every
  program; only people and the actuator tests drive.
- The Python and Rust `spine_bridge` behave the same, topic for topic. `legacy_uart_bridge`
  is Rust only (17 Dec); its Python modules stay as the yardstick, in `aav_legacy`.

## Side Effects

- Moves the real car: CAN frames on `can0` (Linux only), or the ESP32's serial port.
- UDP port 10111 for the old wheel encoder.

## Verification

- Run: `pixi run test` (also runs the `spine-bridge` crate's `cargo test`).

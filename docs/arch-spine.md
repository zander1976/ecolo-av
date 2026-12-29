# RavenSpine: the hardware

**Its job:** carry ego's command to the motors, and the car's own readings back to ROS.
The spine decides what is safe: ROS asks, the board can refuse.

One of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)). It is three
things: the firmware (`firmware/`), the bridge (`ros/spine/`) and the contract
(`firmware/can/aav.dbc`). The whole layer on one page: [The hardware layer](hardware-layer.md).

## The picture

```text
          Orin                                 Motor Pi                   the car
 ego ─▶ output mux ─/control/car/actuator_cmd─▶ legacy_uart_bridge ─UART─▶ ESP32 (Rust)
                                                (aav_legacy, today)        │ I2C
                                                                           ▼
                                                                 steering, brake, throttle
 /vehicle/odom, /vehicle/wheels ◀─ spine_bridge role:=sensors ◀─ CAN ◀─ wheel sensors' Arduino
                                   (aav_spine)                       (0x200, 0x201)

 later: ego ─▶ output mux ─▶ spine_bridge ─CAN (aav.dbc)─▶ the CAN spine board
```

## Topics in and out

| In | From |
|---|---|
| `/control/car/actuator_cmd`, `/control/car/heartbeat` | the output mux ([RavenSafety](arch-safety.md)) |
| `/safety/estop`, `/safety/output_mux/state`, `/safety/self_test/status` | RavenSafety |
| `/drivers/buttons/steering_calibration` | the hardware panel |
| `/can/rx` | `socket_can_receiver` |

| Out | Read by |
|---|---|
| `/vehicle/odom`, `/vehicle/wheels` | [RavenPose](arch-pose.md), the watchdog, screens |
| `/vehicle/status`, `/vehicle/steering`, `/vehicle/throttle`, `/vehicle/brake` | screens, the actuator tests, the watchdog |
| `/vehicle/rc` | the RC driver |
| `/vehicle/steering_actuator/*`, `/vehicle/esp32/uplink_health`, `/control/car/link_frame` | the hardware panel, the web page |
| `/safety/legacy_uart_bridge/lock` | twist_mux |
| `/system/source` (REAL) | the sensor mux |
| `/can/tx` | `socket_can_sender` |

Service: `/spine/arm`.

## Packages and crates

| Where | Language | Does |
|---|---|---|
| `aav_legacy` (`_py` the fall-back) | Rust | the UART bridge to the ESP32, on the Motor Pi (today) |
| `aav_spine` (`_py` the fall-back) | Rust | the CAN bridge (wheels today; the spine later) |
| `firmware/spine/boards/esp32-umod` | Rust (`no_std`, Embassy) | the ESP32's program, on the car since 28 Nov |
| `firmware/spine/crates/spine-core` | Rust | the spine's logic: arming, stop rules, the speed loop |
| `firmware/spine/crates/*` | Rust | the drivers (`jrk-g2`, `ad5311`, `mcp2515`...) and glue (`spine-board`) |
| `firmware/can/aav.dbc` | DBC | the CAN contract, with shared test vectors |

## Defaults and challengers

The spine's safety is never swapped. Its other choices:

| Level | Default | Other choices |
|---|---|---|
| The link to the actuators | `actuators:=uart` (today's wiring) | `actuators:=can` (the CAN spine) |
| The bridge | Rust | none: the Python went on 17 Dec |
| The speed loop | Motor Pi `open` (car); spine-core `default` (sim) | `pi`; spine `smooth`, `firm`, `lqi` |

## What is tested

| What | How | Status |
|---|---|---|
| Firmware logic and drivers | `cargo test` in `firmware/spine` (`tools/test.sh`) | [[works]], against mocks |
| The CAN contract both ways | the shared vectors (`firmware/can/gen_test_vectors.py`) | [[works]] |
| The ESP32's stop | QEMU: brakes 111-120 ms after frames stop | [[works]] in QEMU |
| The spine in the loop | `pixi run sim-check --spine`, `pixi run bench-check` | [[works]] in Ravensim and on the bench |
| On the car | the Rust ESP32 runs; its stop not yet timed on stands | [[untested]] |

Hardware choices are the hardware lead's.

## Read more

[The hardware layer](hardware-layer.md) · [Firmware](firmware.md) ·
[Rust firmware](rust-firmware.md) · [Learn: CAN](learn-can.md) · [The CAN plan](can-plan.md)

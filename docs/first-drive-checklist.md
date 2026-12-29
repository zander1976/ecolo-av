# First-drive safety checklist

Before the car drives **itself** for the first time, every stop is proved **on stands**,
wheels off the ground. This is rung 2a of the testing ladder in `TODO.md`, before "the car on stands". Each row has how
to test it, the pass mark, and a signature. **No signature on every row, no ground.**

```text
  people first ─────────▶ the computer's locks ─────────▶ the firmware ─────────▶ the hardware
  1 e-stops               3 speed cap · 4 watchdogs       6 link to the ESP32     1 Kar-Tech, red button
  2 RC and joystick       5 one backend, real data only
                          7 the other locks
```

## Before you start

| ☐ | Set-up | Where it's written |
|---|---|---|
| ☐ | A [test card](test-card.md) filled in for this session, its part 5 ticked | [test card](test-card.md) |
| ☐ | All four wheels off the ground, on stands; the area around the car clear | [car day A9](car-day.md#session-9-the-first-drive-on-stands) |
| ☐ | The e-stop person holds the **Kar-Tech** stop; the red button within reach | [car day, the people](car-day.md#the-people) |
| ☐ | The hardware lead is there; the Rust ESP32 is on the car (their call) | [car day 6](car-day.md#session-6-the-esp32) |
| ☐ | One drive path (ours, not `aav_serial_bridge`); one mux (the Orin **or** the Motor Pi alone) | [car setup](car-setup.md#step-5-start-at-boot) |
| ☐ | `max_speed:=0.3` on the launch; recording on (`tools/record.sh --lidar stands`) | [car day A9b](car-day.md#a9b-the-joystick-on-stands) |
| ☐ | The ESP32's USB log open on a laptop (`t=`, `mode=`, `faults=`) | [ESP32 safety](esp32-safety.md) |
| ☐ | `pixi run doctor` and `pixi run check car` pass from a laptop | [after the install](after-install.md#3-the-car-together) |

`pixi run car-test --stands` runs many of the rows below in one go and writes one report
([phase A](testing-plan.md#phase-a-the-car-on-stands)). Run it, then sign the rows its
report shows as PASS, and do the rest by hand.

---

## 0. Nothing drives until a person arms it

| # | Prove | How to test | Pass | Name | Date |
|---|---|---|---|---|---|
| 0.1 | It starts not armed | everything started; the keyboard's forward key, or the joystick | the wheels stay still, braked | | |
| 0.2 | A person arms it | `pixi run arm`, then the same | the wheels turn | | |
| 0.3 | A stop disarms it | e-stop, clear it, drive again | still, until `pixi run arm` | | |
| 0.4 | A lost command disarms it | stop ego's computer for 1 s, bring it back | still, until `pixi run arm` | | |

## 1. E-stop: every source

Drive the wheels slowly from the keyboard or joystick, then press each stop in turn.

| # | Stop | How to test | Pass | Name | Date |
|---|---|---|---|---|---|
| 1.1 | **Kar-Tech wireless stop** | press it while the wheels turn | the wheels stop; what it cuts is **written down** (S1) | | |
| 1.2 | **Red mushroom button** | the same | the wheels stop; what it cuts is written down (S2) | | |
| 1.3 | The joystick's e-stop button | the same | `/safety/estop` true; brake full; the HUD says E-STOP | | |
| 1.4 | The HUD's button | the same | the same | | |
| 1.5 | `pixi run estop` from a laptop | the same | the same | | |
| 1.6 | The web page's stop (`http://<orin>:8780`) | the same | the same | | |
| 1.7 | It stays stopped | after each: release, then try to drive | nothing moves until a person clears it **and arms again** (`pixi run arm`) | | |
| 1.8 | The brake with no power | power off with the brake released (the hardware lead) | what the brake does is written down (B4) | | |

## 2. People outrank the computer

| # | Prove | How to test | Pass | Name | Date |
|---|---|---|---|---|---|
| 2.1 | The RC's right stick takes the car | the computer drives (right stick up 0.5 s, keyboard); then right stick **down** ([card 19](team-tasks.md#19-the-rc-takes-over-from-the-computer)) | brake full at once, `mode=Rc`; still braked after letting go, until the left stick moves | | |
| 2.2 | The left stick can't steal it | the computer drives; push the left stick alone | nothing changes | | |
| 2.3 | The RC lost | the computer drives; switch the transmitter off | brake full within 0.1 s, `faults` has 256, latched | | |
| 2.4 | The joystick outranks every program | a program drives (`pixi run actuator-test preflight --stands`); move the joystick | the joystick wins (twist_mux 100 against 60 and below); `/control/command_mux/state` names the joystick | | |
| 2.5 | The joystick unplugged | while driving with it, pull its USB | `joy_alive` SILENT in 0.5 s; the wheels slow to 0 in about 1 s | | |
| 2.6 | The joystick frozen | hold the stick still at a speed | FROZEN after 2 s; the wheels slow to 0 | | |
| 2.7 | The joystick dies while a **program** drives | navigation drives on stands; pull the joystick's USB | the program stops within about 2 s; `/safety/sensor_watchdog/state` says `joy`; plugged back in and the trigger released, it still waits: a person gives the car back (the page's GIVE IT BACK) | | |

## 3. The speed cap

| # | Prove | How to test | Pass | Name | Date |
|---|---|---|---|---|---|
| 3.0 | **Which way is left** (do this first) | on stands, send steering count 3500 to the steering actuator (the ESP32 page or `pixi run actuator-test`) | the wheels' direction written down; `legacy.yaml`'s `steering_sign` and the firmware's `Calibration::TODAY` changed to agree (they disagree today, 18 Dec: [trials](trials.md)); then the ESP32 page's left arrow turns the wheels left | | |
| 3.1 | ego's cap | full stick forward with `max_speed:=0.3` | `/ego/actuator_cmd` never asks over 0.3 m/s | | |
| 3.2 | The wheels obey it | the same; a tachometer app on a **rear** wheel (nothing measures the driven rear wheels yet: TODO 49b) | the rear wheels' speed at most 0.3 m/s (+10 %) | | |
| 3.3 | The throttle's ceiling | the ESP32's log at full stick | the DAC never above 700 forward, 622 back | | |

The ESP32's own overspeed stop is **off** until the car sends wheel speed (version 4
frames): [ESP32 safety](esp32-safety.md#4-what-counts-as-a-lost-connection). So 3.1-3.3
are the cap today.

## 4. The watchdogs: a sensor lost stops the car

A program drives (as 2.4); the hardware lead unplugs one sensor at a time, then plugs it back.

| # | Unplug | Pass (the watchdog names it, the program is held) | Name | Date |
|---|---|---|---|---|
| 4.1 | the lidar | "lidar STALE" within 2 s; the wheels stop; it clears when back | | |
| 4.2 | the IMU | named within its `max_age` + 1 s; the wheels stop | | |
| 4.3 | the GPS | the same | | |
| 4.4 | the front camera | the same | | |
| 4.5 | the localization Pi's network | the IMU and GPS both named; the wheels stop | | |
| 4.6 | The latch | after 4.1-4.5 | the lock holds until `/safety/sensor_watchdog/clear`, pressed by a person | | |

## 5. One backend, and the real car only on real data

| # | Prove | How to test | Pass | Name | Date |
|---|---|---|---|---|---|
| 5.1 | One backend | `pixi run check car`; `ros2 topic info /control/car/actuator_cmd` | only `/control/car/actuator_cmd` has a publisher, the output mux; no `/control/sim/...` | | |
| 5.2 | The sensor mux says REAL | `ros2 topic echo /system/sensor_mux/state --once` | ok, every source REAL | | |
| 5.3 | A stand-in on the network stops the car | while driving, a laptop on the car's network runs a stand-in that announces BENCH: `tools/ros.sh ros2 run aav_bench mock_imu` (**on purpose without `--local`**; untested way: check with the hardware lead) | the output mux goes **STOP**, latched, with the reason; the ESP32 brakes within 0.1 s | | |
| 5.4 | Only a person clears it | stop the stand-in; wait 5 s | still STOP until `/safety/output_mux/clear` | | |

## 6. The link to the ESP32 lost

From [card 18](team-tasks.md#18-the-esp32-loses-the-computer): 10 tries each way, each timed
from the ESP32's log.

| # | Break | How to test | Pass | Name | Date |
|---|---|---|---|---|---|
| 6.1 | The frames stop | **kill** the Motor Pi's bridge with `kill -9` (Ctrl-C sends 5 stop frames first, which hides the timeout) | throttle 0, brake full within **130 ms**, fault 1, 10 of 10 | | |
| 6.2 | The counter freezes | unplug the Orin's network cable, the bridge running | the same, 10 of 10 | | |
| 6.3 | The serial wire | the hardware lead pulls it | the same | | |
| 6.4 | It stays braked | after each, bring the link back | braked until a person arms it (`pixi run arm`); never lets go by itself | | |

## 7. The other locks

| # | Lock | How to test, on stands | Pass | Name | Date |
|---|---|---|---|---|---|
| 7.1 | Stop zone | navigation on (`behaviour:=true stands:=true`, a goal ahead); a person steps in front of the lidar | the stop zone says STOP; the wheels stop; they go again only after 1 s clear (stop hold) | | |
| 7.2 | Boot self-test | reboot the Orin; `ros2 topic echo /safety/self_test/status` | nothing drives until it says OK (`spine_bridge` reads it; check what the ESP32 path does with the hardware lead) | | |
| 7.3 | The no-timeout lock | only if the C++ ESP32 is back on | every program held (twist_mux 60); only people drive | | |
| 7.4 | Geofence | not on stands (it needs a GPS fix and a fence): on the Lot, rung 4 | - | | |

---

## Sign-off

Every row above passed or marked "-" with why. Then rung 2a is done.

| Role | Name | Date | ✍ |
|---|---|---|---|
| Hardware lead | | | |
| E-stop person | | | |
| Approver (not the laptop person) | | | |

The report folder and the bag: ________. Copy the numbers into [the safety case](safety-case.md).

## Read more

[RavenSafety](arch-safety.md) · [the safety case](safety-case.md) · [ESP32 safety](esp32-safety.md) ·
[sources and targets](sources-and-targets.md) · [proving it](proving-it.md) · [car day](car-day.md)

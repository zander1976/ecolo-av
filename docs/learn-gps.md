# GPS from zero

GPS tells the car where it is on the earth, as a latitude and longitude. This page
explains how that works, how good it is, and how our car turns it into metres on a map.

**You'll learn:**
- what GNSS is, and why "GPS" is only part of it;
- fix types, and what RTK float and RTK fixed mean;
- what our receiver, the u-blox NEO-M9N, can do, and why the ZED-F9R came off the car;
- every field of a ROS `NavSatFix` message;
- the datum, and how `navsat_transform` turns degrees into metres;
- how to check that GPS data is really arriving;
- the bench's GPS noise problem (N7 in `TODO.md`).

This page goes deeper than [Maps and position](maps-and-position.md), which
shows the big picture. Read that one first if you haven't.

## 1. GNSS: satellites and clocks

| Word | Means |
|---|---|
| **GNSS** | any satellite positioning system. "GPS" is the American one |
| The four systems | GPS (USA), GLONASS (Russia), Galileo (Europe), BeiDou (China). Modern receivers use all four |
| How it works | each satellite sends the time. The receiver works out how far away each one is from how late the signal arrives |
| How many satellites | at least **4**: three for the position, one for the receiver's own clock error |
| What it gives | latitude, longitude, altitude and very exact time |

### What spoils it

| Problem | Effect |
|---|---|
| The sky is blocked (buildings, trees, a garage) | fewer satellites; no fix indoors |
| Signals bounce off walls (multipath) | a position a few metres off, near buildings |
| The air (ionosphere) slows the signal | metres of error, mostly removed by dual-band receivers |
| A poor antenna cable or socket | weak or no signal. The car's ZED-F9R heard no satellites at all: its antenna input had failed ([section 3](#3-our-receiver-u-blox-neo-m9n)) |

## 2. Fix types: how good is this fix?

| Fix | Typical error | Needs |
|---|---|---|
| No fix | - | fewer than 4 satellites |
| 2D | 5-10 m | 3 satellites: no altitude |
| 3D | **2-5 m** | 4+ satellites. What a phone gets |
| SBAS / DGPS | about 1 m | correction signals from a satellite or a station |
| **RTK float** | 10-50 cm | RTK corrections, still being worked out |
| **RTK fixed** | **1-2 cm** | RTK corrections, fully worked out |

### RTK in one picture

```text
  satellites ───────────┬────────────────────┐
                        ▼                    ▼
   base station (fixed, known spot)     our car (rover)
        │  "here's the error I see right now"  ▲
        └──── corrections (RTCM) over radio or the internet ────┘
```

- A **base station** sits on a known spot. It sees the same errors as the car.
- It sends **corrections** (RTCM messages), often through an internet service (NTRIP).
- The car's receiver removes the shared errors.
- **Float:** the maths hasn't settled yet. **Fixed:** it has. Fixed can take tens of
  seconds after the corrections start.

!!! note "Where do our corrections come from?"
    Not known yet. The switch has a port labelled **RTK-PI**, so the 2025-26 car probably
    had a corrections setup. Still to find out at the car ([Audit questions](history/audit-questions.md)).

## 3. Our receiver: u-blox NEO-M9N

Since 3 December the car's GPS is a **u-blox NEO-M9N**: single band, no RTK and no
built-in IMU. It replaced the ZED-F9R, whose antenna input had failed.

| Feature | NEO-M9N (on the car) | ZED-F9R (removed 3 Dec) |
|---|---|---|
| Bands | L1 only | L1 + L2: removes most of the air's error |
| Satellite systems | GPS, Galileo, GLONASS, BeiDou, all at once | the same |
| Accuracy, no corrections | about 1.5-2 m (u-blox: 1.5 m CEP) | about 1.5 m; 2.06 m measured by the 2025-26 team |
| RTK (centimetres) | **no** | yes, with corrections (0.16 m measured by the 2025-26 team) |
| Built-in IMU, dead reckoning | **no** | yes, but it never ran: it needs a fix to calibrate |
| Rate | **10 Hz**, saved on the receiver (factory: 1 Hz) | 10 Hz, saved by the 2025-26 team |
| USB | `/dev/ttyACM*`; our udev rule names it `/dev/aav/gps` (same USB ID, `1546:01a9`) | the same |
| Antenna | u-blox ANN-MB (multi-band, active), through a u.FL-to-SMA lead | the same antenna |

On the car: the NEO-M9N board on the ceiling panel, USB into the localization Pi.

### The ZED-F9R's fault (3 Dec)

From its first runs with our stack the ZED-F9R heard **no satellites**, also on the 13 Nov
drive. On a laptop, outdoors, each part was swapped in turn:

| Test | Satellites heard | Receiver's gain (AGC) |
|---|---|---|
| ZED-F9R, its own lead, ANN-MB | 0 | stuck at 86 % |
| ZED-F9R, spare lead, ANN-MB | 0 | stuck at 86 % |
| ZED-F9R, spare lead, a second antenna | 0 | stuck at 86 % |
| ZED-F9R, u.FL plug held down by hand | 0 | stuck at 86 % |
| **NEO-M9N**, spare lead, ANN-MB | **14**, at 45-49 dB-Hz; 3D fix, 12 used | 39 % |
| **NEO-M9N**, spare lead, the second antenna | **13**, at 42-49 dB-Hz | 38 % |

The ZED-F9R's chip and settings were fine (it answered over USB; all four satellite
systems on, in RAM and in flash), so the fault is its antenna socket or the circuit behind
it. The board is set aside, labelled. The three spare boards are all NEO-M9N.

!!! warning "Dead reckoning is now the EKF's job"
    With no IMU in the receiver, dead reckoning through a GPS gap comes from `ekf_global`:
    the Yahboom gyro for heading and, once fitted, the wheel encoder for speed. Without
    wheel speed, the EKF can hold the heading through a gap but not the position.

### The NEO-M9N's saved settings

Two settings were written to the receiver on 3 Dec, to RAM, battery-backed RAM and flash;
it acknowledged both. **A new or reset NEO-M9N needs both again.** Stop the stack first
(`systemctl --user stop aav-car` on the localization Pi): `ublox_gps` holds the port.

| Key (u-blox configuration) | Value | Why |
|---|---|---|
| `CFG-RATE-MEAS` | `100` (ms): 10 Hz | the factory's 1 Hz is under the contract's 4.5 Hz |
| `CFG-UART1OUTPROT-NMEA` | `0` | nothing is wired to UART1; at 10 Hz its 38400 baud overflowed, and the driver logged `INF: txbuf alloc` every second |

Set them with u-blox's u-center (Configure, Generation 9 Advanced Configuration) or with a
`UBX-CFG-VALSET` message. To undo: rate back to `1000`, UART1 NMEA back to `1`.

### The first drive (4 Dec)

22 minutes and about 1.2 km, driven by RC (bag `2026-12-04-0126_full-route-2`):

| | |
|---|---|
| Fix | 3D in every one of 13,449 epochs, at 10 Hz, also beside and under a building |
| Satellites used | median 15, at least 8 |
| The receiver's own estimate (`h_acc`, 1 sigma) | median ±0.69 m, 95 % under ±1.10 m, worst ±2.36 m |
| Scatter, parked 15 s | half the fixes within 0.11 m, 95 % within 0.20 m |
| Speed seen | up to 2.1 m/s |

`h_acc` is the receiver's own guess, not a measured error. The true accuracy needs the car
parked on a surveyed point for 20-30 minutes (T6.9).

### The driver: three choices

`sensors.launch.py gps_driver:=...` picks one. Each publishes `/sensors/gps/fix`.

| Choice | Package | Notes |
|---|---|---|
| `ublox` (default) | `ublox_gps` (KumarRobotics) | in Pixi. Uses the receiver **as it is set up**: changes nothing that lasts |
| `nmea` | `nmea_navsat_driver` | any receiver that speaks NMEA text |
| `ublox_dgnss` | `ublox_dgnss` | the 2024-25 team's choice. apt only, not in Pixi |

Which one stays is open question **Q18** (Tentative: `ublox`).

## 4. The message: sensor_msgs/NavSatFix

| Field | Example | Means |
|---|---|---|
| `header.stamp` | | when the fix was taken |
| `header.frame_id` | `gps_link` | **the antenna**, not the box. Its spot on the car is in `vehicle.yaml`: over the rear axle (x = 0), 1.50 m up (a guess until measured) |
| `status.status` | 0 | -1 no fix, 0 fix, 1 SBAS, 2 GBAS (ground-based corrections) |
| `status.service` | 1 | which systems: 1 GPS, 2 GLONASS, 4 BeiDou, 8 Galileo (added together) |
| `latitude` | 45.3860 | degrees, + north |
| `longitude` | -75.6960 | degrees, + east (so Ottawa is negative) |
| `altitude` | | metres above the WGS-84 ellipsoid, not sea level |
| `position_covariance` | 9 numbers | how unsure, in m², east-north-up. The middle diagonal ones matter |
| `position_covariance_type` | 2 | 0 unknown, 1 approximate, 2 diagonal known, 3 full |

**Reading the covariance:** the square root is the error in metres.
`position_covariance[0] = 0.25` means about **0.5 m** east-west (1 sigma).

**Degrees to metres, near Ottawa:**

| Change | Is about |
|---|---|
| 0.00001° of latitude | 1.1 m north |
| 0.00001° of longitude | 0.79 m east (less, because we're at 45° north) |

## 5. The datum: where degrees meet metres

"Datum" has two meanings. Both matter.

| Meaning | Ours |
|---|---|
| **The earth's shape** that latitude and longitude are measured on | WGS-84, what every GPS uses |
| **robot_localization's datum**: the one point where the `map` frame is (0, 0) | 45.3860 N, -75.6960: a **placeholder** near Carleton (`navsat.yaml`) |

From the datum:
- x points **east**, y points **north**, in metres;
- every map, every goal and every GPS waypoint uses this frame;
- set it to the test site before the car drives there.

## 6. navsat_transform: degrees in, metres out

```text
/sensors/gps/fix  ─┐
/sensors/imu/data ─┼─► navsat_transform ─► /localization/gps/odom_ekf  (x, y in map) ─► ekf_global
/localization/odom/global ─┘                └► /localization/gps/fix  (the filtered position, as lat/lon)
```

| Setting (`navsat.yaml`) | Ours | Why |
|---|---|---|
| `wait_for_datum` | true | use our datum, not the first fix |
| `datum` | [45.3860, -75.6960, 0.0] | the placeholder above |
| `zero_altitude` | true | a flat map: ignore height |
| `delay` | 3.0 s | wait for the EKF before starting |
| `magnetic_declination_radians`, `yaw_offset` | 0.0 | must be 0 with a datum. No magnetometer yet |
| `frequency` | 30 Hz | |

It also:
- removes the antenna's offset, using TF `base_link → gps_link`: that's why the antenna's
  spot in `vehicle.yaml` matters (and where it is mounted: below);
- serves `/fromLL` (lat/lon → x, y) and `/toLL` (back). A street route reaches the navigator
  through `/fromLL` (`street_router`, [Street routes](routes.md)).

### Mount the antenna over the rear axle

To remove the offset, `navsat_transform` turns it by the car's heading **as the global EKF
believes it** (`map → base_link`). A heading error then moves the GPS position sideways,
and the EKF corrects its heading from that. Driving forward, the two agree. Reversing,
they pull the wrong way, and the heading gets worse.

Measured in Gazebo, the simulator then (22 Oct; two runs of each; 15 s legs at 0.5 m/s, forward and back):

| Antenna | Heading off, reversing (median) | Forward (median) | Worst |
|---|---:|---:|---:|
| 0.8 m ahead of the rear axle (the old guess, before 23 Oct) | 7.5-12.8° | 3.7-6.7° | 39-54° |
| **over the rear axle** | 4.6-6.6° | 5.1-7.5° | 26-31° |

So the antenna belongs **above the rear axle** (any height): it is there already
(`vehicle.yaml`, 23 Oct; measure it to be sure). Then the
offset doesn't turn with the heading, and reversing is as good as forward. A heading
source helps too: since 25 Oct the receiver's own velocity gives one while the car moves
(`gps_heading`, [Learn: localization](learn-localization.md#where-the-heading-comes-from-todo-13)).

## 7. GPS in the simulator and on the bench

| | Ravensim (`pixi run virtualcar`) | Bench (`pixi run bench`) | The car |
|---|---|---|---|
| Made by | Ravensim's GPS on `gps_link` (Gazebo's numbers) | `mock_gps` | `ublox_gps` |
| Path | `/vehicle/sim/navsat` → `sim_gps` → `/sensors/gps/fix` | straight to `/sensors/gps/fix` | straight to `/sensors/gps/fix` |
| Rate | 5 Hz | 5 Hz | 1 Hz (factory) |
| Noise | 4.5e-6° (about 0.5 m) per fix | 0.5 m per fix | unknown until we log it |
| Velocity (`/sensors/gps/fix_velocity`) | `sim_gps`: the car's true motion + 0.05 m/s noise | none | `ublox_gps`, from the Doppler shift |
| Status | always `STATUS_FIX` | always `STATUS_FIX` | depends on the sky |
| Origin | the world's `spherical_coordinates` = our datum | the datum | the earth |

### The bench's GPS problem: N7

| | Bench GPS today | A real receiver |
|---|---|---|
| Error | **fresh** random noise on every fix | **drifts slowly**: wrong by the same metre for a while |
| Looks like | dots jumping around the truth, 5 times a second | a smooth line, a little off to one side |
| Effect on `ekf_global` | the map correction jiggles, so the car **weaves** a little | smooth, but offset |

So tuning `ekf_global` on the bench tunes it for the wrong kind of noise. The fix in
`TODO.md` (N7): model the bench's GPS error as a slow drift, then tune `ekf_global` for
the real receiver, once we have logs from it (Q18).

## Try it

| You want to | Run |
|---|---|
| A GPS in Ravensim | `pixi run virtualcar` |
| How often fixes come (expect 5 Hz) | `pixi run tools/ros.sh ros2 topic hz /sensors/gps/fix` |
| One fix, every field | `pixi run tools/ros.sh ros2 topic echo --once /sensors/gps/fix` |
| The same fix after `navsat_transform`, in metres | `pixi run tools/ros.sh ros2 topic echo --once /localization/gps/odom` |
| A lat/lon as map x, y | `pixi run tools/ros.sh ros2 service call /fromLL robot_localization/srv/FromLL "{ll_point: {latitude: 45.3861, longitude: -75.6959}}"` |
| The real receiver (on the Pi it's plugged into) | `ls -l /dev/aav/gps`, then `pixi run tools/ros.sh ros2 launch aav_sensors sensors.launch.py imu:=false` |

The `/fromLL` example is about 11 m north and 8 m east of the datum, so expect x near 8
and y near 11.

!!! note "Nothing on the topic?"
    `ublox_dgnss` publishes best effort. Add `--qos-reliability best_effort` to
    `ros2 topic echo`. Indoors, a real receiver has no fix at all: go outside.

## Where this lives in the code

| What | Where |
|---|---|
| GPS driver settings | `ros/sensors/aav_sensors/config/ublox_gps.yaml` |
| Which driver starts | `ros/sensors/aav_sensors/launch/sensors.launch.py` (`gps_driver:=`) |
| The datum, navsat_transform | `ros/pose/aav_localization/config/navsat.yaml` |
| The antenna's spot on the car | `ros/bringup/aav_description/config/vehicle.yaml` (`gps_link`) |
| Ravensim's GPS and its noise | `ros/sim/aav_simulator/crates/sim-core/src/sim.rs` (`navsat`, `gps_horizontal_deg`) |
| The simulator → our topic name | `ros/sim/aav_sim_nodes/crates/sim-node/src/bin/sim_gps.rs` |
| The bench's pretend GPS | `ros/sim/aav_bench/aav_bench/sensors.py` (`MockGps`) |
| The device name `/dev/aav/gps` | `tools/udev/99-aav.rules` |
| The contract | `docs/interfaces.yaml`: `/sensors/gps/fix`, `/localization/gps/*` |

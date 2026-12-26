# Our stack on the car, from a USB stick

How to put our ROS 2 Jazzy on the Orin and the Motor-Pi **with no internet**, **without
sudo**, and **without touching** the 2025-26 Humble software. It all goes in one folder,
`~/aav-jazzy`. Deleting that folder undoes everything, and keeps the recordings (`~/aav`).

!!! warning "Not on the car yet"
    The kit is made and checked on a Mac, and installed offline on 64-bit ARM Linux by CI
    on every push (GitHub's ARM runner, Ubuntu 24.04). **Only the localization Pi has it**
    (by 11 Nov; the car drove with it on 13 Nov). On the Orin and the Motor Pi it is
    [[untested]] ([Car day](car-day.md), session 4). Back up first, then install.

This page says **what the kit is, how it installs and how to undo it**. The steps for one
computer, with services at boot: [Car setup](car-setup.md). The order on the car:
[Rolling out](history/rollout.md) (short) and [Car day](car-day.md) (full).

## The plan in one picture

```text
  Mac (internet)                    USB stick                 car computer (no internet)
  pixi run car-kit   ──────────►   car-kit/  (2.3 GB)  ──►   car_install.sh  ──►  ~/aav-jazzy/
                                                              car_listen.sh       (read-only)
```

| # | Where | Step | Time (measured) |
|---|---|---|---|
| 1 | Mac | `pixi run car-kit` | 26 s with Pixi's cache full; else the time to download 1.6 GB |
| 2 | Mac | copy `car-kit/` to a stick | a few minutes |
| 3 | car | `bash .../car_install.sh --dry-run` | 1 min (the checksums) |
| 4 | car | `bash .../car_install.sh` | GitHub's ARM runner (4 cores, 16 GB), `--all`, no network: 4.5 min (24 Oct). A Mac took 91 s; guess 10 min on the Orin, 30-60 min on a Pi 4 |
| 5 | car | `~/aav-jazzy/aav.sh tools/car_listen.sh` | seconds |

## 1. Make the kit (on a Mac, with internet)

```bash
cd ~/ecolo-av
git fetch upstream && git switch main && git merge --ff-only upstream/main
                                    # the team's main (CONTRIBUTING.md); the kit holds
                                    # what is committed, nothing else
pixi run car-kit                    # writes car-kit/ (git ignores it)
```

What it holds (sizes from a fresh clone on Ben's Mac, 17 Nov; 2.3 GB in all):

| File | What | Size |
|---|---|---|
| `aav-jazzy-linux-aarch64.tar` | every package of our default Pixi environment, for 64-bit ARM, from `pixi.lock` (packed by pixi-pack) | 1.3 GB |
| `bin/pixi`, `bin/pixi-unpack` | the programs that unpack and run it, for 64-bit ARM, version-pinned and checksummed | 78 MB |
| `aav.bundle` | the repo (git bundle: `HEAD`, and `main` if the clone has one) | 201 MB |
| `aav-src.tar.gz` | the same code, for a computer with no git | 177 MB |
| `rust-crates.tar.gz` | every crate our Rust packages use (each `Cargo.lock` in `ros/`, among them the car's default ego, behaviour, sensor watchdog and localization_health since 16 Nov), so `cargo` needs no internet | 161 MB |
| `models/` | the model files from `models/`, if you have them (`pixi run get models`; the Orin's ONNX: [Car day](car-day.md#session-0-before-leaving-at-home) A0 step 3). Never training data or a Mac's compiled models | 355 MB (RF-DETR's `.pth` and YOLO11n); more with the trials' models |
| `onnxruntime/` | the detector's Jetson ONNX Runtime (TensorRT, CUDA), if its tarball is in `vendor/car-kit-cache/onnxruntime-jetson/`; `car_install.sh` puts it in `~/aav-jazzy/onnxruntime/lib`. Built on the Orin once: no download exists for JetPack 7.2 ([ONNX](onnx.md#the-jetson-build-jetpack-72-no-download-yet)). Without it the Orin's detector is skipped | about 300 MB |
| `maps/` | what the HUD and the map window draw: the street map, the places, the campus's roads and lots, if you have them ([which, and how](car-screens.md#install-on-the-car-computer-with-the-screens)) | about 100 MB |
| `car_install.sh`, `README.md`, `KIT.txt`, `SHA256SUMS` | the installer, a short how-to, the commit, the checksums | small |

Any stick works, even FAT32: the biggest file is under 4 GB.

## 2. Check first (on the car)

Log in as your normal user (ask the team for the login). Then:

```bash
uname -m                                            # must say aarch64
bash /media/$USER/<stick>/car-kit/car_install.sh --dry-run
```

`--dry-run` changes nothing. Each line says OK, NOTE or STOP:

| Check | Needs |
|---|---|
| system, processor | Linux on `aarch64`. A Pi on a 32-bit OS says `armv7l`: then the kit can't run there |
| user | not root: no `sudo` |
| glibc | 2.28 or newer (Ubuntu 22.04 has 2.35) |
| kit, checksums | every file there, and copied whole |
| disk | 13 GB free in your home folder (4 GB when the environment is already there) |
| git | optional: without it, the code comes from `aav-src.tar.gz` |
| memory | under 6 GB (a 4 GB Pi), it builds one package at a time |

## 3. Install

```bash
bash /media/$USER/<stick>/car-kit/car_install.sh
```

| Step | What happens | Where |
|---|---|---|
| 1 | unpacks ROS 2 Jazzy: 9.0 GB of package contents | `~/aav-jazzy/envs/<its id>` |
| 2 | clones the code beside the version in use, and links the environment in as Pixi's own | `~/aav-jazzy/releases/<commit>/aav` |
| 3 | unpacks the Rust crates, and tells cargo to stay offline | `~/aav-jazzy/crates/<its id>` |
| 4 | writes this version's `aav.sh`, which runs a command inside our Jazzy | `releases/<commit>/aav.sh` |
| 5 | `colcon build`, offline. The HUD (`aav_hud`) only with `--all`; without it, `aav_hud`'s web page alone (`AAV_WEB_ONLY`, for the Orin's `web` part) | `releases/<commit>/aav/install` |
| 6 | **only if everything built**: changes over (`current`), and removes versions older than the one before | `~/aav-jazzy/aav`, `aav.sh` |

- Run it again any time: it skips what is done. A newer kit unpacks the environment again
  only if `pixi.lock` changed.
- **A build that fails changes nothing**: the computer still runs the version it had, and
  `~/aav-jazzy/build.log` says which package. `--even-if-failed` changes over all the same.
- An older kit says `this kit is OLDER than the version in use`.
- On the computer that drives the dash's two screens, add **`--screens`**: it builds the
  HUD and the map, and starts them at login, full screen, one on each screen
  ([The two screens](car-screens.md)).

### Go back to the version before

```bash
bash ~/aav-jazzy/aav/tools/car_install.sh --back    # and --back again: forward
bash ~/aav-jazzy/aav/tools/car_install.sh --list    # what is here, which one runs
systemctl --user restart aav-car                    # or start it again by hand
```

It takes a second: both versions stay built. What runs already keeps the old one until it is
started again.

### Where the recordings are

| What | Where | Why |
|---|---|---|
| bags | `~/aav/bags` (also seen as `~/aav-jazzy/aav/bags`) | no version owns them, and the undo keeps them |
| the scenes baked on the car | `~/aav/maps/scenes` | the same |

An install from before 26 Dec: its bags and scenes are moved there, once. It stays for
`--back` until two newer versions are in.

!!! note "What it never touches"
    `sudo`, `/opt/ros` (Humble), `~/.bashrc`, `~/.cargo`, system services, the network
    settings. Everything is in `~/aav-jazzy`, and the recordings in `~/aav`. Only `--screens` adds files outside it:
    two systemd *user* units and an autostart entry in `~/.config`.

## 4. Look, read-only: car_listen

```bash
~/aav-jazzy/aav.sh tools/car_listen.sh
```

It lists the serial, camera and CAN devices, and says whether each of our drivers
**could** open its device. It opens none of them: opening a USB serial port can reset an
ESP32.

| Column | Means |
|---|---|
| Wants | the name our config uses, like `/dev/aav/imu` |
| Found | that device, or the raw one with the right USB IDs (`/dev/ttyUSB0 (no udev name)`): our udev rules need sudo, so they aren't on the car yet |
| Can open? | `yes`, or `needs group dialout` (an admin adds you later) |
| In use by | a program already holding it: the 2025-26 software, probably |

## Why ROS_DOMAIN_ID 42

A domain is a separate ROS network on the same wires: each one uses its own UDP ports.
The 2025-26 software runs on domain 0 (the 21 Oct audit; their camera README says 10). `aav.sh` always sets **42**, so our nodes and
theirs never see each other: no mixed Humble and Jazzy messages, no topic clashes.

- To watch our nodes from a Mac: `export ROS_DOMAIN_ID=42` there too.
- A domain keeps the **messages** apart, not the **devices**: two programs can't share a
  serial port. Stop the 2025-26 driver before ours uses its device, and only when the
  team agrees.

## 5. Run

| Want | Run |
|---|---|
| any ROS command | `~/aav-jazzy/aav.sh ros2 topic list` |
| the Motor-Pi's part of the car | `~/aav-jazzy/aav.sh car motor_pi` |
| the Orin's part | `~/aav-jazzy/aav.sh car orin` |
| the Orin's part, one switch changed | `~/aav-jazzy/aav.sh car orin -- max_speed:=0.5` (the `--` is needed; 0.3 m/s unless you say more) |
| if it says `already runs on this computer` | one stack at a time: the one from boot is `systemctl --user stop aav-car` |
| a rebuild after an edit | `~/aav-jazzy/aav.sh build` |

`aav.sh` runs `pixi run --as-is` in `~/aav-jazzy/aav`, after clearing anything a Humble
terminal set (`AMENT_PREFIX_PATH`, `PYTHONPATH`...). Pixi and cargo never go online.

!!! warning "Before `car`"
    Wheels off the ground, the e-stop in a hand, and the 2025-26 software stopped
    ([Platforms](platforms.md), "The first hardware test"; [Car day](car-day.md), session 9).

## Undo

```bash
bash ~/aav-jazzy/aav/tools/car_screens_install.sh uninstall   # only after --screens
rm -rf ~/aav-jazzy
```

Nothing else changed, so nothing else needs undoing. The recordings stay in `~/aav`.

## When there's internet

The online way works too: install Pixi, clone, `pixi install` ([Platforms](platforms.md),
"Try Jazzy on the car before the reflash"). The kit's clone already points `origin` at
GitHub, so `git pull` in `~/aav-jazzy/aav` works once the computer has a GitHub key.

## What was tested

| Part | Status |
|---|---|
| `pixi run car-kit` on a Mac | [[works]] 15 Oct: 1.8 GB, 26 s with Pixi's cache full |
| the linux-aarch64 pack | [[works]] pixi-pack packed all 1040 packages from `pixi.lock` |
| `car_install.sh --dry-run` on a Mac | [[works]] it refuses: not Linux, not aarch64, nothing changed |
| the same installer on a Mac, with a Mac pack, the network blocked | [[works]] 15 Oct: unpack 44 s, build all 25 packages 43 s (the Rust ones from the kit's crates), run again 16 s; `aav.sh` cleared a Humble `PYTHONPATH` and set domain 42 |
| `car_listen.sh` | [[works]] on a Mac (bash 3.2); its Linux parts (sysfs, /proc, `ss`) are [[untested]] |
| `car-kit`, then `car_install.sh --all` on 64-bit ARM Linux, no network | [[works]] 24 Oct, CI's job `car-kit` (every push): GitHub's ARM runner, Ubuntu 24.04; the kit 1 min, the install and the build of every package, the HUD too, 4.5 min |
| the install on the localization Pi | by 11 Nov: the first try failed building `aav_bringup` (it depended on the skipped `aav_hud`; PR #28, with a test). 13 Nov: the car drove with this update installed (Ben). No audit or bag records it |
| versions side by side, a failed build, `--back`, the move from the old layout | [[works]] 26 Dec on a pretend car (`tools/tests/test_car_install.py`: the real script, a pretend kit); on a real computer [[untested]] |
| the install on the Orin or the Motor Pi | [[untested]] |

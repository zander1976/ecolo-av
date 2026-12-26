# Car-computer upgrade: the runbook

**For the hardware lead.** The AGX Orin to JetPack 7.2 (Ubuntu 24.04), the Pis to Ubuntu
24.04, our car kit on each, the checks, and the way back. **Every hardware call here is
yours**: when to start, which module, whether to flash. This page is the order and the
commands; the details live in the pages it links.

```text
 0 check the facts ─▶ 1 back up ─▶ 2 prove a restore ─▶ 3 Pis ─▶ 4 the Orin ─▶ 5 car kit ─▶ 6 checks
     (no hardware)     (all, ✍)       (one Pi, ✍)        (✍ each)   (reflash, ✍)              │
                                                                                     fails? ─▶ 7 roll back
```

A ✍ step is signed by the approver before the next one ([car day](car-day.md#the-people)).
The same steps, in car day's order: [Day B](car-day.md#day-b-upgrades-and-the-reflash).

---

## 0. Check the facts (no hardware)

What NVIDIA's pages say (looked up 17 Dec 2026):

| Fact | JetPack 7.2 | Source |
|---|---|---|
| Jetson Linux | **39.2** (point releases 7.2.1, 7.2.2 since) | [JetPack 7.2 archive](https://developer.nvidia.com/embedded/jetpack/downloads/archive-7.2) |
| Ubuntu, kernel | **24.04**, 6.8 | the same |
| Orin supported | "Jetson Orin family" (7.2 is the first JetPack 7 for Orin) | the same |
| CUDA, TensorRT, cuDNN | 13.2.1, **10.16.2**, 9.20.0 | the same |
| Install ways | SDK Manager; a unified ISO installer for dev kits; manual `flash.sh` | the same |
| AGX Orin modules in Jetson Linux's guide | P3701-0000 (dev kit, 32 GB), -0004 (32 GB), -0005 (64 GB), -0008 (Industrial) | [Quick start](https://docs.nvidia.com/jetson/archives/r39.2/DeveloperGuide/IN/QuickStart.html) |
| Recovery mode | power off; hold Force Recovery; press and release Power; release Force Recovery. `lsusb`: `0955:7023` (-0000, -0005) or `0955:7223` (-0004) | the same |

| ☐ | Still to check (unverified) | Write it here |
|---|---|---|
| ☐ | Our module's part number, from the label or `cat /proc/device-tree/model` ([Platforms](platforms.md#moving-the-orin-to-jetpack-72): a -502 had a reported flashing problem) | |
| ☐ | **The flashing host's Ubuntu for 7.2.** The quick start page says 22.04 or 20.04; [Platforms](platforms.md#moving-the-orin-to-jetpack-72) says 22.04 or 24.04. Check SDK Manager's page for 7.2 | |
| ☐ | Which 7.2.x to take. Recommended: the newest 7.2.x the day you flash | |
| ☐ | The 39.2 release notes' known issues for AGX Orin (the PDF wouldn't read here) | |

---

## 1. Back up (✍)

The whole list and the commands: [car day A2](car-day.md#a2-back-up-every-machine).
Everything goes onto the **encrypted** backup drive: the backups hold passwords and keys.

| What | Where it is | Why |
|---|---|---|
| Each Pi's whole SD card, as an image | the card | undo is a card swap |
| The Orin's home and `/etc` | `/home/<user>/`, `/etc` | the 2025-26 detector and lidar setup live only there |
| The Orin's full disk image | `l4t_backup_restore.sh`, on the lab desktop ([11b](car-day.md#11b-in-the-lab-the-orins-full-image)) | the only full way back |
| **Maps** | `~/aav/maps` (and `~/aav-jazzy/aav/maps/`); the Orin's 2025-26 SLAM maps in its home | baked maps take car time to make again |
| **Recordings** | `~/aav/bags`; any 2025-26 bags in the Orin's home | they can't be made again |
| The ESP32's flash, the actuators' settings | [6a](car-day.md#6a-back-up-whats-on-the-board), [Way A](actuator-tests.md#way-a-pololus-utility-over-usb-car-day) | the firmware and its tuning |
| Each computer's packages, services, addresses | `bash car_setup.sh <role> backup --apply` | to set it up the same again |

### Where the secrets are (never copy one out)

| Secret | Where it lives | Type |
|---|---|---|
| The car computers' logins | Ben's macOS Keychain, entries `aav-*` (`aav-jetson`, `aav-cortex`...); a shared team vault is Q34, not set up yet | passwords |
| ssh keys | each computer's `~/.ssh/` (so inside the home backup) | key files |
| WiFi passwords | each computer's `/etc/netplan/` or NetworkManager (inside `/etc`) | passwords |
| The ESP32's WiFi | the untracked `secrets.h` (from `secrets.h.example`), and the ESP32's flash | password |
| The 2025-26 repos' old credentials | public in their history; to be rotated (Q34) | passwords |

Type a password when asked; never paste one into a file, a chat, a log or the repo.

---

## 2. Prove a restore (✍)

One Pi's card image written to a **spare** card, booted in that Pi: it answers `ssh` and
runs as before ([B1](car-day.md#day-b-upgrades-and-the-reflash)). No proven restore, no upgrade.

---

## 3. The Pis (✍ each)

One computer at a time, with `tools/car_setup.sh` ([Car setup](car-setup.md#running-the-script)).

| Order | Computer | Today | Do | Page |
|---|---|---|---|---|
| 1 | LOCALIZATION | Ubuntu 24.04 already | `upgrade --apply` (updates only) | [step 2](car-setup.md#step-2-the-ubuntu-2204-pis-to-2404) |
| 2 | the dash | Ubuntu 22.04 Desktop | `upgrade --apply`, then `--release-upgrade` | [step 2](car-setup.md#step-2-the-ubuntu-2204-pis-to-2404) |
| 3 | CAM1-PI, CAM2-PI | Pi OS | stay on Pi OS: `upgrade --apply` only | [step 3](car-setup.md#step-3-the-pis-on-raspberry-pi-os) |
| 4 | the Motor Pi | Ubuntu 22.04 | only after the Rust ESP32 passed session 6: `upgrade --apply --after-esp32` | [step 2](car-setup.md#step-2-the-ubuntu-2204-pis-to-2404) |

"Current" means: after the release upgrade, `upgrade --apply` once more, so the newest
24.04 updates are on. `lsb_release -d` says Ubuntu 24.04.x.

---

## 4. The Orin to JetPack 7.2 (✍)

A **reflash**: everything on the Orin is wiped. `do-release-upgrade` never runs on a
Jetson (the script refuses). The steps: [Car setup, step 6](car-setup.md#step-6-the-orin-to-jetpack-72).

| # | Do | You should see |
|---|---|---|
| 1 | Section 0's boxes filled; the full image taken (section 1) | two copies of the image |
| 2 | The Orin beside the lab desktop (the flashing host; its OS frozen until this is done, [B4](car-day.md#b4-the-lab-desktop-stays-frozen)); USB-C data cable; recovery mode | `lsusb`: `0955:` |
| 3 | SDK Manager: Jetson AGX Orin, JetPack 7.2.x; flash, then the SDK components | 30-90 min; the first-boot setup |
| 4 | The user and hostname as before; on the car's network | `ssh` works |
| 5 | Our kit (section 5), with `--host-ok` if the hostname changed | |
| 6 | The detector's ONNX Runtime for JetPack 7.2, then the engine again: TensorRT 10.16 can't load an old one ([4d](car-day.md#4d-rf-detr-on-the-orins-gpu), [ONNX](onnx.md#the-jetson-build-jetpack-72-no-download-yet)) | old engines in `models/*.cache/tensorrt/` deleted; the log says `on tensorrt` |

---

## 5. Our car kit

| # | Where | Do |
|---|---|---|
| 1 | a laptop with internet | `pixi run car-kit`, then `pixi run car-day-check` until it says 0 missing |
| 2 | the laptop | `scp -r car-kit <user>@<address>:~/` (or the USB stick) |
| 3 | the computer | `bash ~/car-kit/car_setup.sh <role> install --apply`, then `services --apply`, then `sudo reboot` |

Not the camera Pis: they get only `mediamtx.yml`. The kit's details: [From a USB stick](car-install.md).

---

## 6. The checks after

The full list: [After the install](after-install.md), parts 2 and 3. The short version:

| ☐ | Where | Do | Pass |
|---|---|---|---|
| ☐ | each computer | `bash ~/car-kit/car_setup.sh <role> check` | the new release; **no STOP** line |
| ☐ | each computer | `systemctl --user status aav-car`, then reboot and again | `active (running)`, back by itself |
| ☐ | the Orin | `tegrastats` | the GPU seen |
| ☐ | a laptop on the car's network | `pixi run doctor` | OK lines; it finds the car on domain 42 |
| ☐ | the same laptop | `pixi run check car` | every topic in the contract, at its rate |

### The last Python off the car (TODO 2a)

Built on 17 Dec, before this day: the Orin runs the **Rust** camera streams and the
**Rust** detector on their pictures (`orin.yaml`: `detector: true`, `detector: {model:
models/rf-detr-nano.onnx}`). The Python `aav_camera_stream_py` and `aav_detector_py` are
deleted (tag `save/camera-stream-detector-py-2026-12-17`). [[untested]] on the Orin.

The detector opens ONNX Runtime when it starts. It needs the Jetson build with TensorRT
and CUDA, which nobody publishes for JetPack 7.2 yet: build it once on the Orin
([ONNX](onnx.md#the-jetson-build-jetpack-72-no-download-yet)), then the car kit carries it.

| ☐ | Where | Do | Pass |
|---|---|---|---|
| ☐ | the Orin | build ONNX Runtime 1.23 with TensorRT and CUDA ([steps 1-5](onnx.md#the-jetson-build-jetpack-72-no-download-yet)); copy the tarball to `vendor/car-kit-cache/onnxruntime-jetson/` on the laptop that makes the kit | `lib/libonnxruntime.so` and `libonnxruntime_providers_tensorrt.so` in it |
| ☐ | a laptop | `pixi run car-kit`, then `car_install.sh` on the Orin | `ONNX Runtime: ... into ~/aav-jazzy/onnxruntime/lib` |
| ☐ | the Orin | `models/rf-detr-nano.onnx` there (the kit's `models/`, or copied) | `ls -l models/` |
| ☐ | the Orin | `pixi run car orin`; the detector's first lines | `on tensorrt (auto)`; any provider it skipped, with why; the first start builds the engine (minutes) |
| ☐ | a laptop | `pixi run check car`; a stop sign held up in front of each camera | `/perception/detections` at 15 a second per camera; `stop sign` named; the watchdog's `front_left_stream`, `front_right_stream` OK |
| ☐ | the Orin | `tegrastats` while it runs; the detector's "frames in 10 s, ms each" line | written down (PLAN T8.3) |

| If | Then |
|---|---|
| no `libonnxruntime.so` | the detector is skipped, NO CAMERA on the screens, the streams still feed the watchdog: the car still starts |
| `on cuda` or `on cpu` | the lines before say why TensorRT didn't open: write them down |
| wrong boxes or too slow | the Python is in the save tag; write down why before bringing anything back |

Then the car goes on stands: the [first-drive checklist](first-drive-checklist.md).

---

## 7. Roll back

| Computer | The way back | How long |
|---|---|---|
| a Pi | put the old card back, or write its image to a card (Raspberry Pi Imager → Use custom) | 15 min |
| the Orin | restore the full image with `l4t_backup_restore.sh` from the lab desktop, in recovery mode (its README in the BSP has the restore command: the BSP must match JetPack 6, R36.4.x) | 1-2 h |
| the Orin, no image | flash JetPack 6 (R36.4.7) with SDK Manager, then copy the home and `/etc` back | half a day |
| our kit, one version | `car_install.sh --back` ([how](car-install.md#go-back-to-the-version-before)) | 1 s |
| our kit only | `rm -rf ~/aav-jazzy` ([Undo](car-install.md#undo)); `systemctl --user disable aav-car`. The recordings stay in `~/aav` | 1 min |

---

## What's untested

| Part | Status |
|---|---|
| JetPack 7.2 on our Orin | [[untested]]: nobody has flashed it |
| The flashing host's Ubuntu for 7.2 | unverified (section 0) |
| `l4t_backup_restore.sh`'s image and restore on our Orin | [[untested]] |
| `car_setup.sh --apply` on the Orin and the Motor Pi | [[untested]] ([Car setup](car-setup.md#whats-untested)) |
| Our kit on the Orin | [[untested]]; on 64-bit ARM Ubuntu 24.04 it builds in CI every push |

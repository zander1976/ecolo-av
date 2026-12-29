# Step by step 1: Set up the car

<!-- Made from docs/jobs.yaml by tools/gen_jobs.py: edit that, never this. -->

Every computer on the newest software, every sensor fitted and talking, the car measured. **Nothing moves.**

What the boxes mean, the addresses and the rules: [Every step](every-step.md).

| Part | Jobs | It takes |
|---|---|---|
| [The car's computers](#part-0a) | [S1](#s1) [S2](#s2) [B1](#b1) [S3](#s3) [S4](#s4) [S5](#s5) [S6](#s6) [S7](#s7) [S8](#s8) [S9](#s9) [B2](#b2) [S10](#s10) [S11](#s11) [S12](#s12) [B3](#b3) [B4](#b4) [B5](#b5) | the car, switched on; the hardware lead for the Orin; nothing moves |
| [Fit every sensor, one at a time](#part-0b) | [S13](#s13) [S14](#s14) [S15](#s15) [S16](#s16) [S17](#s17) [S18](#s18) [S19](#s19) [S20](#s20) | the hardware lead; nothing moves |
| [Measure the car](#part-0c) | [M1](#m1) [M2](#m2) [M3](#m3) [M4](#m4) | two or three people, a tape, string, a phone level, scales |

---

## The car's computers {#part-0a}

**It takes:** the car, switched on; the hardware lead for the Orin; nothing moves. **Leads it:** ________

### S1 · Find every computer on the car {#s1}

> **We want to know:** Is everything switched on, and where is it?

![The bay: the switch, the Orin, the router and the power](img/car/bay.jpg)

*Picture: The bay: the switch, the Orin, the router and the power*

**Time, people, things:** 30 min, one laptop on the car's network

1. Join the car's network: a cable into its switch is best. No address by itself? Give your laptop a free one, such as `192.168.1.50`, mask `255.255.255.0`
2. `ping 192.168.1.140` : that is **the Orin**. Then the others in [the address table](every-step.md#the-addresses)
3. One doesn't answer? `pixi run bash tools/net_map.sh` looks for it
4. `ssh <user>@192.168.1.140`, then `hostname`. The logins: ask Ben, type them, never save them in a file
5. `pixi run doctor`: every line OK

| | |
|---|---|
| **It counts when** | each one answers at its address, or its new address is written down |
| **It proves** | The network works and we can log in |
| **It does not prove** | That any software on them runs |
| **What can fool us** | Addresses move. The Motor Pi was .120, then .145. Ask the hardware lead to **reserve** each one in the router |
| **More** | the [address table](every-step.md#the-addresses); `ping`, then `pixi run doctor` |
| **Name** | ________ |

### S2 · The people, and the stands {#s2}

> **We want to know:** Who does what when something goes wrong?

**Time, people, things:** 30 min, everyone

1. Name the **e-stop person** (does nothing else), the **safety driver**, the **laptop person**, the hardware lead, the approver
2. Jack the car. Stands under it, wheels off the ground, chocks, nobody in reach of a wheel
3. Rock it by hand. It must not move
4. Say out loud what "stop" means and who may say it (anybody)

| | |
|---|---|
| **It counts when** | a name in every box, and the car can't roll |
| **It proves** | We are ready to switch on |
| **It does not prove** | That a stop works: that is stage 2's whole job |
| **📷 Take this photo** | the car on its stands, from the side, with the e-stop person in the picture |
| **More** | the [test card](test-card.md), filled in |
| **Name** | ________ |

### B1 · Back up every computer on the car {#b1}

> **We want to know:** If we break it, can we go back?

![The control board: a Pi 4, the ESP32 and the two actuator drivers](img/car/control-board.jpg)

*Picture: The control board: a Pi 4, the ESP32 and the two actuator drivers*

**Time, people, things:** 2 to 4 h, the laptop person, the **encrypted** backup drive

1. Each Pi: `sudo poweroff`, its SD card into the Mac's reader, copy the **whole card** ([the commands](car-day.md#a2-back-up-every-machine))
2. `gunzip -t` each copy: it must say GOOD before the card goes back
3. The Orin: its home folder with `rsync`, and `/etc`
4. The ESP32's 4 MB, and both actuators' settings files
5. Put a label on every file: which computer, what date

| | |
|---|---|
| **It counts when** | one restored, to prove it |
| **It proves** | We have a copy of everything |
| **It does not prove** | That the copy works. **Only S3 shows that** |
| **What can fool us** | A copy that stopped halfway looks fine until you need it |
| **More** | [Car day A2](car-day.md#a2-back-up-every-machine) |
| **Name** | ________ |

### S3 · Prove one backup works {#s3}

> **We want to know:** Is the backup real?

**Time, people, things:** 1 h, a **spare** SD card

1. Raspberry Pi Imager, **Use custom**, pick one Pi's `.img.gz`, write it to the spare card
2. Put the spare card in that Pi, switch on, wait 2 minutes
3. `ssh` in, and check its program runs as before
4. Put the real card back. Keep the spare, labelled

| | |
|---|---|
| **It counts when** | the Pi starts from the copied card and works as before |
| **It proves** | We can undo an upgrade. **No upgrade before this passes** |
| **It does not prove** | That the Orin can be restored: that is S8 |
| **📷 Take this photo** | the spare card in the Pi, with its label |
| **More** | [Car day B1](car-day.md#day-b-upgrades-and-the-reflash) |
| **Name** | ________ |

### S4 · Update the Ubuntu Pis (localization, dash) {#s4}

> **We want to know:** Are they on the newest software, and still working?

![The ceiling panel: the GPS and two Pis](img/car/ceiling-panel.jpg)

*Picture: The ceiling panel: the GPS and two Pis*

**Time, people, things:** 1 to 2 h each, one at a time

1. From the laptop: `scp tools/car_setup.sh <user>@192.168.1.113:` (the localization Pi; the dash is .196)
2. `ssh -t` in, then `tmux new -s setup`: it keeps going if the WiFi drops
3. `bash car_setup.sh localization` : a dry run, changes nothing. Read it
4. `bash car_setup.sh localization upgrade --apply`, then `sudo reboot`
5. The dash is still on 22.04: after the reboot, `bash car_setup.sh dash upgrade --apply --release-upgrade`. Keep the **installed** config files when asked
6. `lsb_release -d`, then `bash car_setup.sh <role> check`

| | |
|---|---|
| **It counts when** | `lsb_release -d` says Ubuntu 24.04, and `car_setup.sh <role> check` has no STOP line |
| **It proves** | The Pi runs a supported system with today's fixes |
| **It does not prove** | That our code runs on it: B2 |
| **What can fool us** | The upgrade ends the 2025-26 software on that Pi. The card from B1 is the only way back |
| **More** | [Car setup, step 2](car-setup.md#step-2-the-ubuntu-2204-pis-to-2404) |
| **Name** | ________ |

### S5 · Update the camera Pis {#s5}

> **We want to know:** Newest software, and the cameras still work?

![A camera Pi at the windscreen](img/car/camera-pi.jpg)

*Picture: A camera Pi at the windscreen*

**Time, people, things:** 1 h

1. Look at the picture first, so you know it worked **before**
2. `bash car_setup.sh camera_pi upgrade --apply` on .108, then on .118
3. `sudo reboot`, wait 2 minutes, look at the picture again

| | |
|---|---|
| **It counts when** | updated, rebooted, and `http://192.168.1.108:8889/front_left` still shows a picture |
| **It proves** | The camera computers are up to date |
| **It does not prove** | That the picture is sharp or on time: S17 |
| **What can fool us** | They stay on Raspberry Pi OS **on purpose**: the camera works best there. Never put Ubuntu on them |
| **More** | [Car setup, step 3](car-setup.md#step-3-the-pis-on-raspberry-pi-os) |
| **Name** | ________ |

### S6 · Update the Motor Pi, last of the Pis {#s6}

> **We want to know:** Does it still talk to the motor board after the update?

![The Motor Pi sits on this board, beside the ESP32](img/car/control-board.jpg)

*Picture: The Motor Pi sits on this board, beside the ESP32*

**Time, people, things:** 2 h, with the hardware lead

1. **Wait for B19** (the ESP32's first flash) to pass. The script refuses before
2. Write down `/boot/firmware/config.txt` and `cmdline.txt` first: this Pi's serial port is a special one (UART5)
3. `bash car_setup.sh motor_pi upgrade --apply --after-esp32`, reboot, then with `--release-upgrade`
4. `bash car_setup.sh motor_pi check`: the UART line must say OK
5. Watch the ESP32's log: `frames=` climbing, `bad=0`

| | |
|---|---|
| **It counts when** | Ubuntu 24.04, and the ESP32's `frames=` climbs again with `bad=0` |
| **It proves** | The one cable that moves the car still works |
| **It does not prove** | That the car obeys safely: that is B28 to B35 |
| **What can fool us** | **Pins 8 and 10 on this Pi are burnt. Never use them again** |
| **More** | [Car setup, step 2](car-setup.md#step-2-the-ubuntu-2204-pis-to-2404), with `--after-esp32` |
| **Name** | ________ |

### S7 · The Orin: check the facts before the update {#s7}

> **We want to know:** Can this exact Orin take JetPack 7.2?

![The Orin is in the bay, beside the switch](img/car/bay.jpg)

*Picture: The Orin is in the bay, beside the switch*

**Time, people, things:** 30 min, no risk: only looking

1. `ssh <user>@192.168.1.140`, then `cat /etc/nv_tegra_release` : R36 means JetPack 6, today's
2. `cat /proc/device-tree/model` and `free -h`: which module, 32 or 64 GB?
3. Read the label on the module for its part number (P3701-....). A **-502** has had trouble: stop and ask
4. On NVIDIA's page for 7.2: which Ubuntu must the **other** computer have? Does the lab desktop have it?
5. `df -h`: how big is its disk? The image needs that much room, and 10 % more

| | |
|---|---|
| **It counts when** | four answers written down, and the hardware lead's yes |
| **It proves** | We won't get stuck halfway |
| **It does not prove** | That the update works. **Nobody has done it on our Orin yet** |
| **More** | [the runbook, part 0](car-computer-upgrade.md#0-check-the-facts-no-hardware) |
| **Name** | ________ |

### S8 · The Orin: a copy of its whole disk {#s8}

> **We want to know:** Can we get today's Orin back?

**Time, people, things:** 2 to 3 h, **in the lab**, the hardware lead

1. The Orin beside the lab's Ubuntu desktop. A USB-C **data** cable to its flashing port
2. Recovery mode: power off; hold **Force Recovery**; press and let go of **Power**; let go of Force Recovery
3. On the desktop, `lsusb` must show NVIDIA (`0955:`)
4. In NVIDIA's package **for R36.4**, run `l4t_backup_restore.sh -e <disk> -b jetson-agx-orin-devkit`
5. Restart the Orin normally. `ssh` in. Copy the image to the encrypted drive too

| | |
|---|---|
| **It counts when** | every part copied, two copies kept, and the Orin starts as before |
| **It proves** | The only full way back exists |
| **It does not prove** | That a restore works: nobody has tried one. Check the sizes at least |
| **What can fool us** | NVIDIA's package must match what is **on** the Orin (R36.4), not what comes next |
| **📷 Take this photo** | the Orin on the lab bench, its flashing cable in, and which port it is |
| **More** | [Car day 11b](car-day.md#11b-in-the-lab-the-orins-full-image) |
| **Name** | ________ |

### S9 · The Orin: update NVIDIA's software to JetPack 7.2 {#s9}

> **We want to know:** Can the Orin run the detector at full speed?

**Time, people, things:** half a day, the hardware lead decides when

1. S7 and S8 signed. **This wipes the Orin.** Never use `do-release-upgrade` on it
2. Recovery mode again, as in S8; `lsusb` shows `0955:`
3. On the lab desktop: **SDK Manager**, *Jetson AGX Orin*, the newest **JetPack 7.2.x**. Flash it, then let it install the SDK parts (30 to 90 min)
4. First start: the same user name as before. Then the car's network, and its old address **192.168.1.140**
5. `cat /etc/nv_tegra_release`, `lsb_release -d`, then `tegrastats`: the graphics processor is there
6. `bash car_setup.sh orin upgrade --apply`, then reboot

| | |
|---|---|
| **It counts when** | `cat /etc/nv_tegra_release` says R39, `lsb_release -d` says 24.04, and it answers at 192.168.1.140 |
| **It proves** | The Orin has the system our detector is built for |
| **It does not prove** | That our software runs on it: B2 and S11 |
| **What can fool us** | Don't update the lab desktop until this is done: the flashing tools could stop working |
| **Nobody has yet** | Nobody has flashed our Orin with 7.2 yet. |
| **📷 Take this photo** | SDK Manager's last screen, and the Orin's first `ssh` |
| **More** | [the runbook, part 4](car-computer-upgrade.md#4-the-orin-to-jetpack-72); [Car setup, step 6](car-setup.md#step-6-the-orin-to-jetpack-72) |
| **Name** | ________ |

### B2 · Our software on the Orin and the Motor Pi {#b2}

> **We want to know:** Does our whole software run on the car's own computers?

![Which computer does what](img/chips-and-ros.svg)

*Picture: Which computer does what*

**Time, people, things:** 1 h an Orin, 30 to 60 min a Pi

1. On a laptop with internet: `pixi run car-kit`, then `pixi run car-day-check` until it says **0 missing**
2. `scp -r car-kit <user>@192.168.1.140:~/` (or a USB stick)
3. On the Orin: `bash ~/car-kit/car_install.sh --dry-run`: every line OK or NOTE
4. `bash ~/car-kit/car_setup.sh orin install --apply` (about 10 min), then `~/aav-jazzy/aav.sh tools/car_listen.sh`: the devices it finds
5. The same on the Motor Pi (.145), the localization Pi (.113) and the dash (.196), with their own role

| | |
|---|---|
| **It counts when** | `pixi run check car`: 0 failed |
| **It proves** | It builds and starts on the real computers, with no internet |
| **It does not prove** | That the sensors are plugged in right: part 0b |
| **What can fool us** | One computer with an old version. All of them get the **same** kit, the same day |
| **More** | [Car install](car-install.md) |
| **Name** | ________ |

### S10 · It starts by itself, on time, on the right network {#s10}

> **We want to know:** Can somebody switch the car on without knowing Linux?

![The network switch: everything meets here](img/car/switch.jpg)

*Picture: The network switch: everything meets here*

**Time, people, things:** 1 h

1. On each: `bash ~/car-kit/car_setup.sh <role> services --apply`, then `sudo reboot`
2. The Orin has several network cards. `ip -br addr | grep 192.168.1.` gives the right one: write its name in `~/.config/aav/cyclonedds.xml`
3. Wait 2 min. `systemctl --user status aav-car` on each
4. `chronyc sources`: the Orin has the `*`. It keeps the car's time
5. Switch the whole car off and on. Do it all again

| | |
|---|---|
| **It counts when** | after a restart, `systemctl --user status aav-car` says running on each, and the clocks agree within 10 ms |
| **It proves** | The car wakes up by itself, and its computers agree what time it is |
| **It does not prove** | That anything it says is right |
| **What can fool us** | Two clocks half a second apart make a good map blurry, and nobody sees why |
| **More** | [Car setup, step 5](car-setup.md#step-5-start-at-boot); [Car day 4c](car-day.md#4c-cyclones-network-card-on-the-orin) |
| **Name** | ________ |

### S11 · The camera's detector on the Orin's graphics processor {#s11}

> **We want to know:** Is it fast enough to see a person in time?

![The detector naming what it sees](img/release-0.4-detector.png)

*Picture: The detector naming what it sees*

**Time, people, things:** half a day, most of it waiting; some Linux

1. After S9. Build the library on the Orin, by the steps in the link. Keep the file: it goes in the kit
2. Start the Orin's part: `~/aav-jazzy/aav.sh car orin`. The first start takes minutes
3. Read the log: `on tensorrt`. `on cuda` or `on cpu` is too slow: the lines above say why
4. Write down the milliseconds per picture, and `tegrastats`

| | |
|---|---|
| **It counts when** | the detector's log says `on tensorrt`, and it keeps up with both cameras (15 pictures a second each) |
| **It proves** | The car can name what it sees, live |
| **It does not prove** | That it names it **right**: B9 and B39 |
| **Nobody has yet** | The library has no download for 7.2: it is built once, on the Orin. |
| **More** | [ONNX: the Jetson build](onnx.md#the-jetson-build-jetpack-72-no-download-yet), then [Car day 4d](car-day.md#4d-rf-detr-on-the-orins-gpu) |
| **Name** | ________ |

### S12 · Open the car's own page {#s12}

> **We want to know:** Can anyone watch the car without installing anything?

![The page you should see. Here it is a virtual car](img/web-orin-car.png)

*Picture: The page you should see. Here it is a virtual car*

**Time, people, things:** 15 min, any laptop on the car's network

1. Join the car's network. Open <http://192.168.1.140:8780>
2. **Car** tab: which sensors are OK, which are missing? A photo of the screen
3. Open **Eyes** and **Tests, Jobs** too
4. Switch the Orin's program off. Does the page say so, or does it show old numbers?

| | |
|---|---|
| **It counts when** | it opens on two laptops at once, and says REAL |
| **It proves** | The Orin's website works, and it is honest when something stops |
| **It does not prove** | That a sensor's numbers are true |
| **More** | <http://192.168.1.140:8780> |
| **Name** | ________ |

### B3 · How busy is the Orin? {#b3}

> **We want to know:** Has the Orin room to spare, or will it be late when it matters?

**Time, people, things:** 1 h

1. Everything on, the car still. On the Orin: `tegrastats`, 5 minutes
2. Write down the processor, memory, graphics processor and temperature
3. Again with two laptops watching the page. How much did they add?

| | |
|---|---|
| **It counts when** | under half of its processor and memory |
| **It proves** | Safety programs have room to run |
| **It does not prove** | A busy moment: do it again while driving (H13) |
| **What can fool us** | A hot Orin slows itself down. Note the temperature and the weather |
| **📷 Take this photo** | `tegrastats` on the screen, everything running |
| **More** | [card 25](team-tasks.md#25-the-orins-cpu-gpu-and-memory) |
| **Name** | ________ |

### B4 · How full is the network? {#b4}

> **We want to know:** Can the network carry it all?

**Time, people, things:** 1 h

1. On the car's network: `pixi run measure bandwidth --seconds 30 --markdown`
2. Mark what crosses WiFi. Anything over 1 MB/s?
3. Again while a laptop watches the cameras

| | |
|---|---|
| **It counts when** | nothing over 1 MB/s on WiFi |
| **It proves** | Commands won't wait behind a big picture |
| **It does not prove** | WiFi outside, far from the router: H13 and P1 |
| **What can fool us** | WiFi in an empty lab is not WiFi in a full building |
| **📷 Take this photo** | the car with every laptop that was watching |
| **More** | [card 23](team-tasks.md#23-network-traffic-who-sends-how-much) |
| **Name** | ________ |

### B5 · Record 10 minutes, everything on {#b5}

> **We want to know:** Can we keep everything we see?

**Time, people, things:** 45 min

1. On the Orin: `~/aav-jazzy/aav.sh tools/record.sh --mapping --name bench`. Read its checks
2. 10 minutes, everything on. Somebody walks past at a time you write down
3. Ctrl-C. Read `summary.md`: gaps? what is it good for?
4. Copy it to a laptop: the page's **Places, ⑤ Process, DOWNLOAD**. Time it
5. `pixi run play bags/<it>`: find the person at the time you wrote

| | |
|---|---|
| **It counts when** | no gaps; its size written down |
| **It proves** | Any problem at the car can be studied at home |
| **It does not prove** | That the disk is big enough for a day: up to **87 GB an hour** |
| **What can fool us** | A recording with a hole in it looks fine in a list. Read the summary every time |
| **📷 Take this photo** | the disk in the Orin, and its label |
| **More** | `pixi run record-drive --name bench` |
| **Name** | ________ |

---

## Fit every sensor, one at a time {#part-0b}

**It takes:** the hardware lead; nothing moves. **Leads it:** ________

### S13 · Fit the lidar {#s13}

> **We want to know:** Is it alive, level, and facing forward?

![The lidar on its tripod, and the antennas](img/car/roof-lidar-antennas.jpg)

*Picture: The lidar on its tripod, and the antennas*

**Time, people, things:** 1 h, the hardware lead

1. 12 V to the lidar's box, its network cable to the car's switch. The Orin must be **192.168.1.140**: the lidar sends only there
2. `ping 192.168.1.201` : that is the lidar. Its own page is at <http://192.168.1.201>
3. On the Orin: `~/aav-jazzy/aav.sh ros2 topic hz /sensors/lidar/points`
4. A phone level on its top: level both ways? Tighten the tripod
5. On the page's **Eyes** tab, one person stands straight ahead of the car, then on its left. Is that what you see?

| | |
|---|---|
| **It counts when** | `/sensors/lidar/points` at about 10 a second, and "ahead" on the screen is ahead of the car |
| **It proves** | The lidar talks to our software, the right way round |
| **It does not prove** | That its distances are right: B8 |
| **What can fool us** | Turned a few degrees, everything looks fine up close and is a metre off at 20 m |
| **More** | plug it in, check its address, look at its points |
| **Name** | ________ |

### S14 · Fit the IMU (it feels turning and shaking) {#s14}

> **We want to know:** Is it fixed down, and does it know which way is left?

**Time, people, things:** 1 h

1. Screw the board to something **stiff**, near the middle of the car, away from motors. Tape is not enough
2. Photograph the arrows printed on it. Write which way X, Y and Z point
3. USB to the localization Pi. There: `ls -l /dev/aav/imu`. Missing? Its serial number goes in `tools/udev/99-aav.rules`
4. `~/aav-jazzy/aav.sh ros2 topic hz /sensors/imu/data_raw`: about 200
5. `... ros2 topic echo /sensors/imu/data_raw --field angular_velocity`. Turn the car (or the board) to the left: **z goes up**
6. Lying still, `linear_acceleration` z is about **+9.8**

| | |
|---|---|
| **It counts when** | 200 messages a second, and turning the car **left** gives a **positive** number |
| **It proves** | The car can feel itself turn, the right way round |
| **It does not prove** | How much it drifts: B13 |
| **What can fool us** | Upside down or turned a quarter, it still gives nice smooth numbers. **They are just wrong** |
| **📷 Take this photo** | the IMU on the car, close, with its arrows, and a wide one showing where it is |
| **More** | the board by USB to the **localization Pi** (.113) |
| **Name** | ________ |

### S15 · Fit the GPS {#s15}

> **We want to know:** Does it see the sky?

![The GPS antenna](img/car/gps-antenna.jpg)

*Picture: The GPS antenna*

**Time, people, things:** 1 h, **outside**

1. The antenna flat on the roof, over the rear axle, nothing above it, its cable not pinched
2. USB to the localization Pi: `ls -l /dev/aav/gps`
3. Push the car outside. `~/aav-jazzy/aav.sh ros2 topic echo --once /sensors/gps/fix`: status **0 or more** is a fix
4. `... ros2 topic hz /sensors/gps/fix`: 10
5. Put its place in a phone's map. Is that the car park you are in?

| | |
|---|---|
| **It counts when** | outside, a fix within 2 minutes, 10 a second |
| **It proves** | The receiver, antenna and cable work |
| **It does not prove** | How exact it is. Expect it to be **metres** off: B12 |
| **What can fool us** | **Indoors it has nothing**, or an old place. Never test it at the bench |
| **More** | the NEO-M9N by USB to the localization Pi, its antenna on the roof |
| **Name** | ________ |

### S16 · Fit the radar {#s16}

> **We want to know:** Is it alive, and does it look forward?

**Time, people, things:** 1 h

1. Fixed to the front, its flat face straight ahead and upright
2. `ls -l /dev/aav/radar_cmd /dev/aav/radar_data`: both there
3. In `machines/localization.yaml`: `radar: true`. Restart that Pi's program
4. `~/aav-jazzy/aav.sh ros2 topic hz /sensors/radar/points`: 10
5. Walk from 8 m to 2 m in front. On the page, do the points come with you?

| | |
|---|---|
| **It counts when** | points at 10 a second, at the right distance for a person ahead |
| **It proves** | A second pair of eyes that works in the dark and in rain |
| **It does not prove** | That it is exact: it gives a few points, and poor height |
| **What can fool us** | Metal shelves, fences and the car's own grille answer it too |
| **Nobody has yet** | Its driver has never run on the car. |
| **📷 Take this photo** | the radar on the front of the car, from the side and from ahead |
| **More** | its USB (two ports) to the localization Pi; the part switched on there |
| **Name** | ________ |

### S17 · Fit and tune the cameras {#s17}

> **We want to know:** Is the picture sharp, on time, and the right way round?

![The board to print. Measure a square with a ruler: printers shrink it](img/checkerboard-9x6-25mm-a4.svg)

*Picture: The board to print. Measure a square with a ruler: printers shrink it*

**Time, people, things:** 2 h, two people, the printed checkerboard, two phones

1. <http://192.168.1.108:8889/front_left>. Cover the **left** lens with a hand: that picture must go dark
2. Clean the lenses. Aim both straight ahead, level. Tighten
3. How late? A stopwatch on one phone in front of the camera; the other phone films it **and** the screen. The difference is the delay
4. The lens: `pixi run calibrate-camera front_left --host 192.168.1.108 --square <your square, in m>`. Move the board until the bars are green; CALIBRATE; SAVE
5. The same for `front_right`. Send both files in a pull request

| | |
|---|---|
| **It counts when** | both at 15 pictures a second, under 150 ms late, and a lens file for each |
| **It proves** | The car's pictures can be measured with, not only looked at |
| **It does not prove** | That it knows what it sees: B9 |
| **What can fool us** | Moved after this, even a little? **Do it again.** Without its lens file the car stops too early for a sign |
| **More** | [Car day, session 5](car-day.md#session-5-the-camera-pi), ten steps; [Camera calibration](camera-calibration.md) |
| **Name** | ________ |

### S18 · Connect the wheel sensors {#s18}

> **We want to know:** Do we know how fast the wheels turn?

![The CAN wires: two wires, a resistor at each end](img/can-bus.svg)

*Picture: The CAN wires: two wires, a resistor at each end*

**Time, people, things:** 1 h, the hardware lead, a multimeter

1. Power **off**. Across the two CAN wires: about **60 ohms**. 120 means one end is missing
2. On the Orin: `sudo ip link set can0 up type can bitrate 500000`
3. `candump can0`: lines starting **200** and **201**
4. Spin the front **left** wheel. `~/aav-jazzy/aav.sh ros2 topic echo /vehicle/wheels`: the left one moves

| | |
|---|---|
| **It counts when** | spin one front wheel by hand and only its number moves, about 100 messages a second |
| **It proves** | The car can count its own metres: everything called "dead reckoning" starts here |
| **It does not prove** | The metres are right: B14 and H14. And **nothing measures the rear, driven wheels yet** |
| **What can fool us** | On stands the front wheels don't turn, so the car says 0 m/s while the back wheels spin |
| **More** | [Car day, session 7](car-day.md#session-7-can-read-only), read only |
| **Name** | ________ |

### S19 · The screens, the remote and the joystick {#s19}

> **We want to know:** Can the people in and beside the car see and take over?

![The dash's two screens](img/car/dash-screens.jpg)

*Picture: The dash's two screens*

**Time, people, things:** 2 h

1. The dash (.196): `bash ~/car-kit/car_setup.sh dash install --apply`, then `services --apply`, then reboot. Two screens, two pictures
2. The remote (FS-i6X): set its fail-safe **exactly** as the table T1 to T5 says. Then switch it off: the ESP32 must notice
3. The joystick into the Motor Pi. Move it: the page shows who is asking

| | |
|---|---|
| **It counts when** | both screens come on by themselves, and the remote and joystick each show up on the page |
| **It proves** | A person can see what it thinks, and can reach the controls |
| **It does not prove** | That they win against the computer: B26 |
| **What can fool us** | A remote with the wrong fail-safe looks fine **until it is switched off** |
| **More** | [The two screens](car-screens.md); [the remote](car-day.md#the-rc-transmitter) |
| **Name** | ________ |

### S20 · The whole platform, all together {#s20}

> **We want to know:** Is every part there, at the right speed, at the same time?

![Everything green. Here it is a virtual car](img/web-orin-car.png)

*Picture: Everything green. Here it is a virtual car*

**Time, people, things:** 1 h, three people, wheels off the ground

1. Everything on. From a laptop: `pixi run doctor`, then `pixi run check car`
2. `pixi run drop-in --measure`: each sensor's speed against what we promised
3. Restart the whole car. Do it again: does it come back the same?
4. Take a photo of the page with everything green. **That photo is the start of every later day**

| | |
|---|---|
| **It counts when** | `pixi run check car`: 0 failed, and `pixi run drop-in` has no bad line |
| **It proves** | The platform works. Now we may test it |
| **It does not prove** | That it is **safe**. Stage 2 is for that |
| **What can fool us** | "It worked yesterday." Do this at the start of every session: 5 minutes |
| **More** | [After the install, part 3](after-install.md#3-the-car-together) |
| **Name** | ________ |

---

## Measure the car {#part-0c}

**It takes:** two or three people, a tape, string, a phone level, scales. **Leads it:** ________

### M1 · Mark the zero point {#m1}

> **We want to know:** Where is "here", for the car?

![The zero point is on the floor, under the rear axle](img/measure-map-side.png)

*Picture: The zero point is on the floor, under the rear axle*

**Time, people, things:** 30 min, two people; a plumb line, string, tape

1. Flat floor, wheels straight, tyres pumped up
2. A plumb line from the middle of each **rear** hub: two marks on the floor
3. String between them. Its middle is the X. Every other number starts from it
4. A second string from the X straight forward, under the car's middle

| | |
|---|---|
| **It counts when** | an X on the floor, and two people agree within 5 mm |
| **It proves** | One point all the measurements share |
| **It does not prove** | Anything by itself |
| **More** | [Measure the car, 1](measure-the-car.md#1-the-zero-point) |
| **Name** | ________ |

### M2 · How big is the car? {#m2}

> **We want to know:** Will it fit, and how sharply can it turn?

![The steps, from above, with today's numbers. Some are guesses](img/measure-map-top.png)

*Picture: The steps, from above, with today's numbers. Some are guesses*

**Time, people, things:** 45 min, two people

1. Print the sheet. Follow the circles in the picture, in order
2. The **wheelbase** (front hub to rear hub) on both sides: the steering maths uses it
3. The wheel's height **with the car's weight on it**: a wrong wheel makes every metre wrong
4. Photograph the tape at each one. Write "?" rather than guess

| | |
|---|---|
| **It counts when** | every box filled, measured by two people, within 1 cm of each other |
| **It proves** | The car's real size: the planner keeps this far from walls |
| **It does not prove** | How it behaves: H6 to H10 |
| **What can fool us** | Our file and an earlier tape disagree on the wheel (46 cm, 36 and 42). **This one matters most** |
| **More** | [the measuring sheet](measure-the-car.md#the-route), steps 1 to 9 and 12 |
| **Name** | ________ |

### M3 · Where is each sensor? {#m3}

> **We want to know:** When the lidar says "2 m", 2 m from what?

![The sensors, from behind](img/measure-map-rear.png)

*Picture: The sensors, from behind*

**Time, people, things:** 1 h, two people, a phone level

1. From the roof's mark to the **middle** of each: the lens, the lidar's window, the antenna
2. The phone level on each one's flat face: tilt and lean
3. Type them in `readings.yaml`; `pixi run python3 tools/measure_map.py --readings readings.yaml` turns them into the car's numbers
4. In a pull request, into `vehicle.yaml`. Then `pixi run dev-window`, CAR tab: does the drawing look like the car?

| | |
|---|---|
| **It counts when** | each one's place within 1 cm, and its tilt within 1 degree |
| **It proves** | The lidar's person and the camera's person land on the same spot |
| **It does not prove** | That they do exactly: B10 |
| **What can fool us** | A lidar tilted 1 degree is 17 cm wrong at 10 m, and sees the road as a wall |
| **More** | [the sheet](measure-the-car.md#5-where-each-sensor-is), steps 8, 10, 11 and 13 to 16 |
| **Name** | ________ |

### M4 · What does it weigh, and where? {#m4}

> **We want to know:** How hard is it to stop, and could it tip?

**Time, people, things:** 1 h, three people, four scales, two blocks

1. A scale under each wheel, on flat ground. Read all four
2. Both rear wheels up on equal blocks, chocked. Read the front two again: that tells how **high** the weight is
3. Again with the driver in the seat

| | |
|---|---|
| **It counts when** | the four corners written down, twice, within 2 kg |
| **It proves** | The numbers for braking and for leaning in a turn |
| **It does not prove** | The real stopping distance: H8 |
| **What can fool us** | Laptops and batteries left in, or out. Write down what was aboard |
| **📷 Take this photo** | the car on the four scales |
| **More** | [the sheet](measure-the-car.md#6-weight), four bathroom scales |
| **Name** | ________ |

---

All of it passed? Next: [The bench](steps-2-bench.md).

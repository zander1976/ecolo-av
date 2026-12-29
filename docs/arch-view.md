# RavenView: every screen

**Its job:** let people watch the car, real or virtual: what it sees, where it is, what it
will do (the trajectory line), and why it waits. It draws; the stack never depends on it.

Around the car, one of the nine parts ([How it fits](how-it-fits.md#the-parts-by-name)).
Folders: `ros/hud/` (the car's own screens, raylib, on the Pi) and `ros/view/` (screens on
laptops, Bevy, and in a browser).

## The picture

```text
                ┌──── the car's stack (one domain) ────┐
                │ /ego/trace, /plan, /world/things,     │
                │ /safety/*, /localization/*, /vehicle/*│
                └───────┬──────────────────────┬────────┘
                        │ reads                 │ a few writes: e-stop, a goal,
                        ▼                       │ the panel's buttons, heartbeats
   in the car (the Pi, raylib)        on a laptop or phone
   ┌──────────────┬─────────────┐     ┌──────────────────────────────────────┐
   │ HUD          │ map window  │     │ web page: Drive, Eyes, Tests, Places │
   │ speed, the   │ the Fresh   │     │ developer window (Bevy)              │
   │ trajectory   │ street map, │     │ the world sim: every car on domain   │
   │ line         │ the route   │     │ 101; open ONE car to look inside it  │
   └──────────────┴─────────────┘     └──────────────────────────────────────┘
```

The Orin runs no graphics: its web page is served, and drawn in the browser.

## Topics in and out

RavenView reads almost everything. What it writes:

| Out | Who writes it | Why |
|---|---|---|
| `/safety/estop` | HUD, hardware panel, web page, developer window | the red button on every screen |
| `/goal_pose` | the map window, the developer window | send the car somewhere |
| `/drivers/buttons/cmd_vel` | the hardware panel, the web page | the buttons, while Space is held |
| `/hud/heartbeat`, `/hud/*/heartbeat` | HUD, developer window, panel | the watchdog stops the car if the HUD freezes |
| `/localization/amcl/initial_pose` | the Lab page | where the car starts |

The browser may write to ROS and the ESP32 on the development car (Ben, 10 Dec); the
safety locks stay in front of every write.

## Packages

| Package | Language | Does |
|---|---|---|
| `aav_hud` | Rust (raylib) | the HUD, the map window, the debug and hardware screens, the Orin's web page (`web-app`) ([HUD](hud.md)) |
| `aav_dev_window` | Rust (Bevy) | the developer window: the scene, the lidar, a map you click |
| `aav_web_views` | Rust | the views in a browser |
| `aav_world` | Rust (Bevy) | the world sim: every car, watch only (`pixi run world`) |

## The web pages

| Page | Where | For |
|---|---|---|
| **The Garage** | <http://127.0.0.1:8770>, on your laptop | the virtual cars: their worlds, sensors and pads; editing a map |
| **The car's page** | port 8780, on the car or a virtual car | **Drive**, **Eyes**, **Tests**, **Places**, the map |
| The map editor | port 8771, opened from the Garage | fix a map |

## What is tested

| What | How | Status |
|---|---|---|
| Each screen's logic | `cargo test` in `aav_hud`, `aav_dev_window`, `aav_world` | [[works]] |
| The browser views load, and their frame rate | `pixi run web-views-check` (headless Chromium) | [[works]] |
| The screens on the virtual car | `pixi run virtualcar`, then `pixi run screens` | [[works]] on a Mac |
| The trajectory line | on the web views | [[works]]; a live HUD screenshot is left |
| The screens in the car | the Pi with its two monitors | [[untested]] since the 0.5 changes |

## Read more

[HUD](hud.md) · [Car screens](car-screens.md) · [Bevy add-ons](bevy-addons.md) ·
[The map editor](map-editor.md)

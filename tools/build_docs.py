#!/usr/bin/env python3
"""
Build the docs as web pages and one PDF, from the markdown in docs/.

Purpose: docs that are easy to scan. Each page gets a red title bar, a short lead, its
sections as separate cards, tables and pictures, and a reading time. Markdown stays the
source: edit docs/<page>.md, then rebuild.

    pixi run docs              # docs/html/*.html, aav-docs.pdf and the shared PDFs (SHARED)
    pixi run docs --no-pdf     # just the web pages
    pixi run docs --site       # for the published site: links to code go to GitHub

Only the pages in PAGES are built, in that order. Open docs/html/index.html in a browser.
The published site (CI, on every push to main) is docs/html/ and docs/img/ side by side,
as here: https://aav-2025-2026.github.io/ecolo-av/ (docs/infrastructure.md).

Markdown extras on top of the usual (headings, lists, tables, code):
- `!!! note "Title"` or `!!! warning "Title"`, body indented: a callout box.
- `[[works]]`, `[[untested]]`, `[[stub]]`, `[[missing]]`, `[[later]]`, `[[needs-you]]`:
  a status badge.
- `[[pages]]` alone on a line: the reading list, with reading times.
"""

import argparse
import datetime
import html
from pathlib import Path
import re
import shutil
import sys

ROOT = Path(__file__).resolve().parent.parent
DOCS = ROOT / 'docs'
OUT = DOCS / 'html'
STYLE = DOCS / 'style.css'
# The published site's links to code go to the file on GitHub, on main (--site).
GITHUB_REPO = 'https://github.com/AAV-2025-2026/ecolo-av'
WPM = 150          # an unhurried reading speed, so the times are a promise

# (file in docs/, menu title, what it's for). A name in ROOT_PAGES is a page kept at the
# repository's root instead, built the same way (none since 25 Oct: every page is in docs/).
PAGES = [
    ('index.md', 'Start here', 'The picture, and where to go next'),
    ('walkthrough.md', 'The walkthrough',
     'New here: see it, drive it, its senses, many cars, maps, then pick your piece'),
    ('team-tasks.md', 'Team tasks',
     'Tracks to own and task cards: how to test, what is untested, the steps'),
    ('every-step.md', 'Every step',
     'The addresses, the rules, what each sensor is good and bad at, who leads what'),
    ('steps-0-laptop.md', 'Step by step 0: your laptop',
     'Learn what a healthy car looks like; break it; swap its parts'),
    ('steps-1-setup.md', 'Step by step 1: set up the car',
     'The Orin and the Pis updated, every sensor fitted, the car measured'),
    ('steps-2-bench.md', 'Step by step 2: the bench',
     'Every sensor and every stop, wheels in the air'),
    ('steps-3-hall.md', 'Step by step 3: the hall',
     'How it moves; where it is with no GPS; a dummy in the way'),
    ('steps-4-lot.md', 'Step by step 4: the parking lot',
     'Every driver, every way of knowing, pretend people, then a dummy'),
    ('steps-5-roads.md', 'Step by step 5: the roads',
     'Record, map, watch real traffic, ride along, then drive'),
    ('bench-to-road.md', 'From the bench to the road',
     'Every job left, in order: a laptop, the bench, the hall, the lot, the roads'),
    ('how-it-fits.md', 'How it fits', 'What each box does, and the safety layers'),
    ('arch-perception.md', 'RavenPerception',
     'What is around the car: the lidar group, cameras, radar, things'),
    ('arch-pose.md', 'RavenPose',
     'Where the car is: the two EKFs, GPS, NDT; map, odom, base_link'),
    ('arch-world.md', 'RavenWorld',
     'The map: RavenTiles, lanes, maps from drives'),
    ('arch-plan.md', 'RavenPlan',
     'What to do: route, rules, path and speed; the costmap'),
    ('arch-control.md', 'RavenControl',
     'How to move: the MPC, MPPI, the command limiter, ego'),
    ('arch-safety.md', 'RavenSafety',
     'The locks, never swapped: muxes, watchdog, e-stop, stop zone'),
    ('arch-spine.md', 'RavenSpine',
     'The hardware: firmware, the spine bridge, aav.dbc'),
    ('arch-virtual.md', 'RavenBody',
     "A virtual car's body kit: physics and sensors (Ravensim)"),
    ('arch-view.md', 'RavenView',
     'Every screen: the HUD, the web page, the developer window, the world sim'),
    ('arch-real-and-virtual.md', 'The real car = the virtual car',
     'ego + RavenSpine against ego + RavenBody; RavenState; the drop-in rule'),
    ('arch-one-world.md', 'One world: peers and maps',
     'The world link on domain 101, RavenTiles, the Places bakes, the voxel map, lanes'),
    ('status.md', 'Status', "What works, what's untested, what's missing"),
    ('status-pictures.md', 'Status in pictures',
     'One page: the nine parts coloured, what ran on the car, what is next'),
    ('what-we-built.md', 'What we built',
     'The whole stack on one page, to share: each area, its numbers, what is next'),
    ('release-0.9.md', 'Release 0.9',
     "The release candidate for car day: what's new since 0.5, the tests, what's left"),
    ('release-0.5.md', 'Release 0.5',
     "The release before: what's new since 0.4-rc1, how to run it, what was left"),
    ('commands.md', 'Every command', 'Each pixi run command, by what you want to do'),
    ('first-day.md', 'Your first day', 'Install, the turtle, rqt_graph, Ravensim, a goal'),
    ('mac.md', 'Your Mac', 'Set up the Mac, join the car, drive and watch'),
    ('try-the-car.md', 'Try the car',
     'Test and use the car: the addresses, the ladder, hardware in the loop, debugging'),
    ('proving-it.md', 'Proving it',
     'How the tests fit together: the ladder, the algorithm tests, the same test in the sim'),
    ('league.md', 'The league',
     "Each area's champion and challengers, how they are scored; stack:="),
    ('switches.md', 'Switches', 'Every part you can swap, and pixi run pick'),
    ('car-day.md', 'Car day', 'The order: Day A changes nothing, Day B upgrades'),
    ('real-sensors.md', 'Real sensors, virtual car',
     'a real lidar and camera on the virtual car: stand in front, and it stops'),
    ('lab-on-the-mac.md', 'The Lab on the Mac',
     'The real lidar and a camera on a Mac: record, bake, walk in front'),
    ('decisions.md', 'Decisions', 'Decided, Tentative, Proposed, and Q1–Q34'),
    ('features.md', 'Features', 'What the software does, why, and who built it'),
    ('codemap.md', 'Code map',
     'Where the code is: one line per package (made by tools/codemap.py)'),
    ('learn-car.md', 'The car, box by box', 'Every computer, board and wire on the car'),
    ('learn-journey.md', "A command's journey", 'One push and one goal, from hand to wheels'),
    ('learn-sensors.md', 'Learn: sensors', 'Every sensor: what, how often, topic, driver'),
    ('learn-gps.md', 'Learn: GPS', 'GNSS, RTK, NavSatFix, the datum, navsat_transform'),
    ('learn-localization.md', 'Learn: localization',
     'Odometry, Kalman, frames, TF, our two EKFs, NDT and ICP'),
    ('learn-speed.md', 'Learn: speed', 'How fast are we going? Wheels, IMU, GPS, lidar, the EKF'),
    ('learn-lidar.md', 'Learn: lidar', 'Points, cubes, the costmap, named objects, NDT, AMCL'),
    ('learn-control.md', 'Learn: control', 'Feedback loops, PID, Ackermann, limits, timeouts'),
    ('learn-navigation.md', 'Learn: navigation',
     'Navigator, planner, path follower, costmaps, the stop zone'),
    ('learn-can.md', 'Learn: CAN', 'CAN from two wires to our DRIVE_CMD, byte by byte'),
    ('learn-state-space.md', 'Learn: state space',
     'From a drawing to a car simulator: matrices, poles, Bode, roll'),
    ('how-self-driving-works.md', 'How self-driving works',
     'Every algorithm, taught: AMCL, NDT, SLAM, A*, Hybrid-A*, MPC, MPPI, with pictures'),
    ('control-explained.md', 'Control, explained',
     'Models, feedforward, PI, LQR, LQI, MPC, MPPI, stability, the EKF: to learn from'),
    ('ros2.md', 'ROS 2', 'Nodes, topics and tools; stock packages vs our code'),
    ('faq.md', 'Questions', 'What a professor or a new teammate asks, answered'),
    ('glossary.md', 'Glossary', 'Every acronym and term, in plain words'),
    ('drive-and-record.md', 'Drive by hand and record',
     'The laptop as the Orin: joystick, screen, RC; record everything'),
    ('car-setup.md', 'Car setup', 'One car computer: back up, upgrade, install, start at boot'),
    ('first-drive-checklist.md', 'First-drive checklist',
     'Every stop proved on stands and signed, before the car drives itself'),
    ('car-computer-upgrade.md', 'Car-computer upgrade',
     'The Orin to JetPack 7.2, the Pis to 24.04: back up, order, kit, checks, roll back'),
    ('tests.md', 'Every test', 'Every test, in order: sim, bench, stands, lot, the drive'),
    ('after-install.md', 'After the install',
     'Every laptop and car computer checked, before the stands'),
    ('testing-plan.md', 'The testing plan', 'Seven phases, stands to campus twin, each automated'),
    ('wrap-up.md', 'Wrapping up: the plan',
     'Ten rungs, virtual first then the car; fewer commands, four screens; the final report'),
    ('recording.md', 'Recording a mapping drive',
     'Every sensor at full rate: checks before, a summary after'),
    ('maps-from-drives.md', 'Maps from drives',
     "KISS-SLAM on a recorded drive: NDT's map and a 2D map, placed by the GPS"),
    ('map-editor.md', 'The map editor',
     'Our map over the street map: line it up, delete parked cars, label, approve, save'),
    ('map-tiles.md', 'Map tiles: every layer in one chunk',
     'Costmap, NDT, lanes, stop lines and objects per 64 m chunk; one reader'),
    ('labelling.md', 'Labelling after a drive',
     "OWLv2's boxes onto the lidar points, labels.yaml, our small model, the campus twin"),
    ('measure-the-car.md', 'Measure the car', 'The sheet for whoever measures the car'),
    ('infrastructure.md', 'Infrastructure', 'The repo, Pixi, the contracts, profiles, computers'),
    ('git.md', 'Git', 'Rebasing, conflicts, worktrees; the flow is in CONTRIBUTING.md'),
    ('stack-survey.md', 'The stack, surveyed',
     'Every algorithm we built or studied: where from, what testing found, still used?'),
    ('start-up.md', 'Bottom-up', 'Each layer from the device up; start-up; testing each layer'),
    ('team.md', 'Starting points', 'Find your area: what to read, run and pick up first'),
    ('modules.md', 'Every module', 'One card per package, crate and board'),
    ('plan.md', 'The plan', 'The proposal as a to-do list: the gates, every task'),
    ('acknowledgements.md', 'Acknowledgements',
     'What we copied, ported, or took an idea from, and its licence'),
    ('before-the-car.md', 'Before the live car test',
     'The order, what changed, what to measure, the weak points'),
    ('controllers.md', 'Controllers',
     'Every controller, side by side: which one, where it runs, and why'),
    ('campus.md', 'The campus',
     'Carleton in Ravensim: what is real, what is guessed, what was measured'),
    ('maps-and-position.md', 'Maps and position',
     'From the wheels to OpenStreetMap: frames, the datum, costmaps'),
    ('howto-driver.md', 'Build a driver', 'A new driver, from an empty folder to the turtle'),
    ('costmaps.md', 'Costmaps', 'How the planner sees obstacles; draw your first map'),
    ('trials.md', 'Trials', 'A challenger beside the champion: commands, scoring localizers'),
    ('mppi.md', 'MPPI with lag', "Nav2's MPPI in Rust, planning with the actuators' lag"),
    ('own-costmap.md', 'Our own costmap', "Nav2's costmap layers, ported to Rust"),
    ('own-planner.md', 'Our own planner',
     "Nav2's State Lattice planner, ported to Rust; the lane planner"),
    ('own-navigator.md', 'Our own navigator',
     'The navigator in Rust: goals, replanning, recoveries, waypoints'),
    ('own-smoother.md', 'The command limiter',
     "Our velocity smoother (aav_smoother) for a car: the steering's rate and full lock"),
    ('stopping.md', 'How the car stops',
     'One stopping law, the behaviour planner, and where the car really stops'),
    ('a-to-b.md', 'A to B', 'Drive from A to B and stop: three ways, and the point driver'),
    ('routes.md', 'Street routes',
     'A destination to GPS waypoints along streets (Valhalla); directions on the campus'),
    ('perception.md', 'Perception', 'Cameras, RF-DETR, stop signs, lanes and radar'),
    ('kerbs.md', 'Kerbs', 'Does the lidar see a kerb? The step finder, and the map'),
    ('camera-pipeline.md', 'Camera pipeline',
     "The Pi's H.264 stream to detections on the Orin: settings, measured delay"),
    ('camera-calibration.md', 'Camera calibration',
     'At the car: print the board, run camera_calibration on the stream, file the result'),
    ('older-code.md', 'Older code', "The previous teams' repos: what we have, what's missing"),
    ('languages.md', 'Languages', "Python and Rust: what goes where, and the C++ we don't write"),
    ('rclrs-upstream.md', 'rclrs issues',
     "ros2-rust's open issues: which hit our nodes, the tests and fixes"),
    ('simulation.md', 'Simulation', 'Ravensim, replay; when nothing moves'),
    ('own-simulator.md', 'Our own simulator',
     'Ravensim, in Rust: the worlds, the car, the lidar, IMU, GPS; simulator:=ravensim'),
    ('own-simulator-cameras.md', "Our simulator's cameras",
     "Bevy draws the car's cameras offscreen; the camera lockstep with no GPU"),
    ('bevy-addons.md', 'Bevy add-ons',
     "Sky, trees, picking, points, egui, the browser: which add-ons for the twin's screens"),
    ('bench.md', 'Bench mode', "The car's software on one computer, with stand-ins"),
    ('actuator-tests.md', 'Actuator tests', 'Measure how the car moves: on stands, in a lot'),
    ('hardware-debug.md', 'Hardware debug',
     "One part at a time: the parts, by hand through the Pi, ego's messages; the link check"),
    ('vehicle-model.md', 'The car as a linear model',
     'Transfer functions, state space, poles and margins (SYSC 3600)'),
    ('car-model.md', 'One car model', "The lags, ego's lead and its trace, in Python and Rust"),
    ('safety-case.md', 'The safety case',
     'Each hazard: what stops it, the number, who measured it; sim or car'),
    ('test-card.md', 'The test card',
     'One card per car session: the plan, the people, the stops, the sign-off; Gate 2 today'),
    ('ghost-obstacles.md', 'Ghost obstacles',
     'A pretend person only navigation sees: test stopping'),
    ('geofence.md', 'The geofence', "An area the computer's drivers may not leave"),
    ('sources-and-targets.md', 'Sources and targets',
     'The sensor mux and the output mux: simulated data never drives the car'),
    ('mcp.md', 'AI apps (MCP)', 'Claude and other AI apps: read the project and the graph'),
    ('plain-english.md', 'Plain English', 'Type what the car should do; a model plans it'),
    ('model-comparison.md', 'Newer models', 'YOLO26 and RF-DETR vs YOLO11; newer local LLMs'),
    ('detector-test.md', 'The detector test',
     'RF-DETR, D-FINE and YOLO11 live on a Mac (Core ML), then the Orin'),
    ('onnx.md', 'ONNX from Rust',
     'The detector as ONNX, run from Rust: same boxes, its time, the Orin'),
    ('firmware.md', 'Firmware', 'ros vs firmware, the CAN contract, the spine'),
    ('hardware-layer.md', 'The hardware layer',
     'The Spine (firmware, bridge, aav.dbc), the boards, the links, who owns what'),
    ('can-plan.md', 'CAN plan', "Today's wiring (CAN for sensors), and the KEFC plan"),
    ('rust-firmware.md', 'Rust firmware', 'Rust on the chips: layers, frameworks, toolchains'),
    ('esp32-motor-pi-runbook.md', 'Flash the ESP32, upgrade the Motor Pi',
     "Senura's runbook: the order, the commands, the gates, the way back"),
    ('esp32-bench.md', 'ESP32 first flash', 'The Rust ESP32 on the bench: flash, check, undo'),
    ('esp32-safety.md', 'ESP32 safety rules',
     'How the ESP32 boots, what lets it drive, what makes it brake'),
    ('esp32-cpp-parity.md', 'ESP32 C++ parity',
     'Every behaviour of the C++ ESP32, and where the Rust has it'),
    ('platforms.md', 'Platforms', 'Ubuntu, the Orin and Pis, networking'),
    ('bandwidth.md', 'Bandwidth', 'How much data each sensor sends, and which wires have room'),
    ('car-install.md', 'From a USB stick', 'Our Jazzy on the car offline, no sudo: the kit'),
    ('car-screens.md', 'The two screens', 'The HUD and the map, full screen at boot'),
    ('car-photos.md', 'Car photos', 'What the car has, from photos (14 Oct), and the audit list'),
    ('conventions.md', 'Conventions', 'Names, package layout and code style'),
    ('naming.md', 'Topic areas', 'Topic names by area (Decided), and why the EKFs meet in TF'),
    ('join-the-world.md', 'Join the world',
     "Another team's vehicle in our world: the contract, level A on domain 101"),
    ('interfaces.md', 'Topics', 'Every topic, service, action and frame'),
    ('car_measurements.md', 'Car numbers', 'vehicle.yaml, and how to measure the car'),
    ('imu-noise.md', 'IMU noise', 'T6.5: the IMU measured still for hours, by Allan deviation'),
    ('hud.md', 'HUD', 'The in-car screen and the map window: Rust and raylib'),
    ('league-results-2026-12-03.md', 'League scores, 3 Dec',
     'The full stack, both followers, seven options; 196 of 196 legs'),
    ('load-check-2026-12-13.md', 'Load check, 13 Dec',
     "What the car's stack costs: CPU, memory, processes; the virtual car's stack"),
    ('analysis-2026-12-13.md', 'Code analysers, 13 Dec',
     'Strict clippy, unused code and dependencies, licences, the ROS graph against the contract'),
    ('league-results-2026-12-02.md', 'League scores, 2 Dec',
     'Every algorithm, one swap at a time, with comfort; the trajectory and its jerk limit'),
    ('league-results-2026-12-12.md', 'League scores, 12 Dec',
     'The GPS drift: the EKF with the NEO-M9N, NDT in or out'),
    ('league-results-2026-12-13.md', 'League scores, 13 Dec',
     "The MPC against MPPI on the car's stack: the MPC becomes the default follower"),
    ('results-0.5.md', 'Results 0.5, 15 Dec',
     'The full virtual run: tests, ladder, courses, lot tour, Places, cost, ready for the car'),
    ('driving-tests-2026-12-15.md', 'Driving tests, 15 Dec',
     'How often the virtual car gets round the test courses: pass rates over repeated runs'),
    ('nightly.md', 'Nightly driving scores',
     'The same drives every night, a row a run, a graph: pixi run nightly, and launchd'),
]
# The reading list is every page before the first learn page; after the learn pages, reference.
READ_FIRST = next(i for i, p in enumerate(PAGES) if p[0] == 'learn-car.md')
LEARN_END = next(i for i, p in enumerate(PAGES) if p[0] == 'ros2.md')
BUILT = {name for name, _, _ in PAGES}
# The pages kept at the root: their name here -> their file, from the root.
ROOT_PAGES = {}
# Links to them from docs/ (../FILE.md) go to the built page.
ROOT_LINKS = {'../' + file: name for name, file in ROOT_PAGES.items()}
# Pages also printed on their own, with a cover, to share: page -> (PDF, footer words).
SHARED = {'what-we-built.md': ('aav-what-we-built.pdf', 'what we built'),
          'walkthrough.md': ('aav-walkthrough.pdf', 'the walkthrough'),
          'every-step.md': ('aav-every-step.pdf', 'every step'),
          **{f'steps-{n}-{stage}.md': (f'aav-steps-{n}-{stage}.pdf', f'step by step, {stage}')
             for n, stage in enumerate(('laptop', 'setup', 'bench', 'hall', 'lot', 'roads'))},
          'bench-to-road.md': ('aav-bench-to-road.pdf', 'from the bench to the road'),
          'release-0.9.md': ('aav-0.9.pdf', 'release 0.9'),
          'release-0.5.md': ('aav-0.5.pdf', 'release 0.5'),
          'testing-plan.md': ('aav-testing-plan.pdf', 'the testing plan'),
          'control-explained.md': ('aav-control-explained.pdf', 'control, explained'),
          'stack-survey.md': ('aav-stack-survey.pdf', 'the self-driving survey'),
          'how-self-driving-works.md': ('aav-how-self-driving-works.pdf',
                                        'how a self-driving car works'),
          'after-install.md': ('aav-after-install.pdf', 'after the install'),
          'try-the-car.md': ('aav-try-the-car.pdf', 'try the car: testing and debugging')}
# A shared page's own PDF: a running footer, and the cover on a page of its own.
RELEASE_STYLE = """
@page {
  @bottom-left { content: "AAV 2026-27 autonomy stack · %(footer)s"; font-size: 9px;
                 color: #777; font-family: Verdana, "DejaVu Sans", Tahoma, Arial, sans-serif; }
  @bottom-center { content: none; }
  @bottom-right { content: counter(page) " of " counter(pages); font-size: 9px; color: #777;
                  font-family: Verdana, "DejaVu Sans", Tahoma, Arial, sans-serif; }
}
@page :first { @bottom-left { content: none; } @bottom-right { content: none; } }
.release .cover { break-after: page; }
"""
BADGES = ('works', 'untested', 'stub', 'missing', 'later', 'needs-you')

LIST_ITEM = re.compile(r'\s*([-*+]|\d+\.)\s')
PDF_CONTENTS_NOTE = '<p>The contents, with page numbers, are on the first page.</p>'


def slug(name):
    return name[:-3]


def minutes(text):
    prose = re.sub(r'```.*?```', '', text, flags=re.S)
    return max(1, round(len(re.findall(r"[A-Za-z0-9']+", prose)) / WPM))


def loosen(text):
    """
    Python-Markdown wants a blank line before a list or table; GitHub doesn't. Add it.

    Inside a quote box too (`> **The short version**` then `> - ...`): there the blank
    line is a bare `>`, or the list ran into the paragraph above it (found 1 Nov).
    """
    out, fence = [], False
    for line in text.splitlines():
        if line.lstrip().startswith('```'):
            fence = not fence
        prev = out[-1] if out else ''
        quoted = line.startswith('>') and prev.startswith('>')
        here, before = (line[1:].lstrip(' '), prev[1:].lstrip(' ')) if quoted else (line, prev)
        starts_block = LIST_ITEM.match(here) or here.startswith('|')
        prev_is_text = (before.strip() and not before.startswith((' ', '|', '\t'))
                        and not LIST_ITEM.match(before))
        if not fence and starts_block and not here.startswith(' ') and prev_is_text:
            out.append('>' if quoted else '')
        out.append(line)
    return '\n'.join(out) + '\n'


def callouts(text):
    """
    Indent each `!!! note` box's body by two spaces, not four.

    The pages indent a box's body by four spaces, as MkDocs does; with tab_length 2
    that read as a code block inside the box (found 24 Oct). Fences inside move with it.
    """
    out, inside = [], False
    for line in text.splitlines():
        if line.startswith('!!! '):
            inside = True
        elif inside and line.strip() and not line.startswith('    '):
            inside = False
        out.append(line[2:] if inside and line.startswith('    ') else line)
    return '\n'.join(out) + '\n'


def table_bars(body):
    r"""
    Show `\|` in a table's code as the `|` it means.

    Markdown needs the backslash to keep a table's cells apart, and GitHub drops it; this
    converter leaves it in code, so a command copied from the page failed (26 Dec).
    """
    def cell(m):
        return re.sub(r'<code>[^<]*</code>', lambda c: c[0].replace('\\|', '|'), m[0])
    return re.sub(r'<td.*?</td>', cell, body, flags=re.S)


def convert(text):
    import markdown   # only the docs environment has it
    md = markdown.Markdown(
        extensions=['tables', 'attr_list', 'def_list', 'md_in_html', 'sane_lists', 'toc',
                    'admonition', 'pymdownx.superfences'],
        tab_length=2)  # our lists nest by two spaces
    return table_bars(md.convert(loosen(callouts(text))))


def site_link(url, site=False):
    """
    Where a link to a file that is not a built page goes, from docs/html/.

    url is relative to docs/ (img/x.png, interfaces.yaml, ../ros/x.py). Locally the
    file is one folder up, in the repository: ../url. On the published site (site=True)
    only docs/html/ and docs/img/ exist, side by side, so pictures keep ../img/ and
    everything else goes to the file on GitHub, on main.
    """
    if not site:
        return f'../{url}'
    path, hash_, frag = url.partition('#')
    parts = []
    for part in ('docs/' + path).split('/'):
        if part == '..':
            if parts:
                parts.pop()
        elif part not in ('', '.'):
            parts.append(part)
    repo_path = '/'.join(parts)
    if repo_path.startswith('docs/img/'):
        return f'../{url}'
    if not repo_path:
        return GITHUB_REPO + hash_ + frag
    return f'{GITHUB_REPO}/blob/main/{repo_path}{hash_}{frag}'


def fix_links(body, pdf=False, site=False):
    """
    Point the links at the built pages.

    Links in the markdown are relative to docs/. Pages become .html; anything else points
    back at the file in the repository (site_link: one folder up from docs/html/, or on
    GitHub for the published site).
    """
    def fix(m):
        attr, url = m.group(1), m.group(2)
        if re.match(r'[a-z]+:|#|/', url):
            return m.group(0)
        path, _, frag = url.partition('#')
        path = ROOT_LINKS.get(path, path)
        if path in BUILT:
            if pdf:
                return f'{attr}="#{slug(path)}{"--" + frag if frag else ""}"'
            return f'{attr}="{slug(path)}.html{"#" + frag if frag else ""}"'
        return f'{attr}="{site_link(url, site)}"'
    return re.sub(r'(href|src)="([^"]*)"', fix, body)


def from_root(text):
    """
    Make a root page's links relative to docs/, as the other pages' are.

    docs/x.md becomes x.md; tools/x.py becomes ../tools/x.py.
    """
    def fix(m):
        url = m.group(1)
        if re.match(r'[a-z]+:|#|/', url):
            return m.group(0)
        return '](' + (url[5:] if url.startswith('docs/') else '../' + url) + ')'
    return re.sub(r'\]\(([^)\s]+)\)', fix, text)


def source_of(name):
    """Return the page's markdown file, from the repository's root."""
    return ROOT_PAGES.get(name, f'docs/{name}')


def badges(body):
    """[[works]] -> a coloured badge, everywhere except inside code."""
    parts = re.split(r'(<pre.*?</pre>|<code>.*?</code>)', body, flags=re.S)
    pattern = re.compile(r'\[\[(' + '|'.join(BADGES) + r')\]\]')
    for i in range(0, len(parts), 2):
        parts[i] = pattern.sub(
            lambda m: f'<span class="badge b-{m.group(1)}">{m.group(1).replace("-", " ")}</span>',
            parts[i])
    return ''.join(parts)


def reading_list(pages, pdf=False):
    rows = []
    for i, (name, title, purpose, mins) in enumerate(pages):
        if i in (READ_FIRST, LEARN_END):
            label = ('Learn: the car and the code, step by step' if i == READ_FIRST
                     else 'Reference: look things up here')
            rows.append(f'<tr><td colspan="{5 if pdf else 4}" class="group">'
                        f'{label}</td></tr>')
        href = f'#{slug(name)}' if pdf else f'{slug(name)}.html'
        num = str(i + 1) if i < READ_FIRST else ''
        page = f'<td class="time"><a class="pg" href="{href}"></a></td>' if pdf else ''
        rows.append(f'<tr><td class="num">{num}</td>'
                    f'<td><a href="{href}"><b>{html.escape(title)}</b></a></td>'
                    f'<td>{html.escape(purpose)}</td>'
                    f'<td class="time">{mins} min</td>{page}</tr>')
    head = '<th>Page</th>' if pdf else ''
    return ('<div class="table-wrap"><table class="pages"><tr><th></th><th>Section</th>'
            f'<th>Read it for</th><th>Time</th>{head}</tr>' + ''.join(rows) + '</table></div>')


def split_page(body):
    """-> (title, intro, [(h2 id, h2 text, section html)])."""
    m = re.search(r'<h1[^>]*>(.*?)</h1>', body, flags=re.S)
    title = re.sub(r'<[^>]+>', '', m.group(1)) if m else ''
    if m:
        body = body[:m.start()] + body[m.end():]
    parts = re.split(r'(?=<h2[ >])', body)
    sections = []
    for part in parts[1:]:
        h = re.match(r'<h2(?: id="([^"]*)")?>(.*?)</h2>', part, flags=re.S)
        sections.append((h.group(1) or '', re.sub(r'<[^>]+>', '', h.group(2)), part))
    return title, parts[0].strip(), sections


def page_body(intro, sections):
    out = [f'<div class="lead">{intro}</div>'] if intro else []
    out += [f'<section class="card">{s}</section>' for _, _, s in sections]
    return '\n'.join(out)


def menu(here):
    links = []
    for i, (name, title, _) in enumerate(PAGES):
        if i == READ_FIRST:
            links.append('<span class="sep">Learn:</span>')
        if i == LEARN_END:
            links.append('<span class="sep">Reference:</span>')
        cls = ' class="here"' if name == here else ''
        links.append(f'<a{cls} href="{slug(name)}.html">{html.escape(title)}</a>')
    return '\n'.join(links)


def prev_next(i):
    out = []
    if i > 0:
        name, title, _ = PAGES[i - 1]
        out.append(f'<a class="prev" href="{slug(name)}.html">'
                   f'<small>Previous</small>← {html.escape(title)}</a>')
    else:
        out.append('<span></span>')
    if i + 1 < len(PAGES):
        name, title, _ = PAGES[i + 1]
        out.append(f'<a class="next" href="{slug(name)}.html">'
                   f'<small>Next</small>{html.escape(title)} →</a>')
    return '\n'.join(out)


def web_page(i, source, title, mins, intro, sections):
    toc = ''.join(f'<a href="#{sid}">{html.escape(text)}</a>' for sid, text, _ in sections)
    md = source_of(source)
    return f"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{html.escape(title)} · AAV 2026–27</title>
<link rel="stylesheet" href="style.css">
</head><body>
<!-- Generated from {md} by tools/build_docs.py. Edit the markdown, not this file. -->
<header class="bar"><div class="kicker">AAV 2026–27 · AUTONOMY STACK</div>
<h1>{html.escape(title)}</h1>
<div class="meta">{mins} min read · {len(sections)} sections</div></header>
<nav class="menu">{menu(source)}</nav>
<main>
<nav class="toc"><span>On this page:</span>{toc}</nav>
{page_body(intro, sections)}
<nav class="prevnext">{prev_next(i)}</nav>
</main>
<footer>Source: <code>{md}</code>. Edit it, then run <code>pixi run docs</code>.</footer>
</body></html>
"""


def pdf_article(name, title, intro, sections):
    """One page of the PDF: ids get the page's name in front, so they stay unique."""
    body = page_body(intro, sections)
    body = re.sub(r'id="([^"]+)"', lambda m: f'id="{slug(name)}--{m.group(1)}"', body)
    body = re.sub(r'href="#([^"]+)"', lambda m: f'href="#{slug(name)}--{m.group(1)}"', body)
    return (f'<article class="page" id="{slug(name)}"><header class="bar">'
            f'<div class="kicker">AAV 2026–27 · AUTONOMY STACK</div><h1>{html.escape(title)}</h1>'
            f'</header>{body}</article>')


def write_pdf(articles, listing, out):
    from weasyprint import HTML   # only the docs environment has it
    today = datetime.date.today().strftime('%-d %B %Y')
    cover = f"""<section class="cover"><div class="kicker">CARLETON UNIVERSITY · AAV CAPSTONE</div>
<h1>The AAV 2026–27 autonomy stack</h1>
<p class="sub">How it fits together, how to run it, and what's left</p>
{listing}
<p class="date">Built {today} from the markdown in the repository's docs/ folder</p></section>"""
    doc = (f'<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">'
           f'<link rel="stylesheet" href="style.css"></head><body class="print">'
           f'{cover}{"".join(articles)}</body></html>')
    HTML(string=doc, base_url=str(OUT) + '/').write_pdf(out)


def write_release_pdf(title, intro, sections, out, footer='release notes'):
    """Print a shared page on its own: a cover with the pitch, then the sections."""
    from weasyprint import HTML   # only the docs environment has it
    inside = ''.join(f'<li><a href="#{sid}">{html.escape(text)}</a>'
                     f'<a class="pg" href="#{sid}"></a></li>' for sid, text, _ in sections)
    cover = ('<section class="cover"><div class="kicker">CARLETON UNIVERSITY · '
             f'AUTONOMOUS VEHICLE CAPSTONE</div><h1>{html.escape(title)}</h1>{intro}'
             f'<h3 class="inside-title">Inside</h3><ol class="inside">{inside}</ol></section>')
    doc = ('<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">'
           f'<link rel="stylesheet" href="style.css">'
           f'<style>{RELEASE_STYLE % {"footer": footer}}</style></head>'
           f'<body class="print release">{cover}{page_body("", sections)}</body></html>')
    HTML(string=doc, base_url=str(OUT) + '/').write_pdf(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--no-pdf', action='store_true', help='build the web pages only')
    ap.add_argument('--site', action='store_true',
                    help='for the published site (GitHub Pages): links to code go to '
                         'GitHub, not to ../ (CI uses it)')
    args = ap.parse_args()

    OUT.mkdir(exist_ok=True)
    shutil.copyfile(STYLE, OUT / 'style.css')
    pages = []
    for name, title, purpose in PAGES:
        text = (ROOT / source_of(name)).read_text(encoding='utf-8')
        if name in ROOT_PAGES:
            text = from_root(text)
        pages.append((name, title, purpose, minutes(text), convert(text)))
    listing = [(n, t, p, m) for n, t, p, m, _ in pages]

    articles, shared = [], {}
    for i, (name, _, _, mins, body) in enumerate(pages):
        body = badges(body).replace('<table>', '<div class="table-wrap"><table>') \
                           .replace('</table>', '</table></div>')
        web = fix_links(body, site=args.site).replace('<p>[[pages]]</p>',
                                                      reading_list(listing))
        title, intro, sections = split_page(web)
        (OUT / f'{slug(name)}.html').write_text(
            web_page(i, name, title, mins, intro, sections), encoding='utf-8')
        if not args.no_pdf:
            printed = body.replace('<p>[[pages]]</p>', PDF_CONTENTS_NOTE)
            printed = fix_links(printed, pdf=True, site=args.site)
            articles.append(pdf_article(name, *split_page(printed)))
            if name in SHARED:
                shared[name] = split_page(fix_links(body, pdf=True, site=args.site))
    print(f'{len(pages)} pages -> {OUT.relative_to(ROOT)}/')

    if not args.no_pdf:
        pdf = OUT / 'aav-docs.pdf'
        write_pdf(articles, reading_list(listing, pdf=True), pdf)
        print(f'PDF -> {pdf.relative_to(ROOT)} ({pdf.stat().st_size // 1024} KB)')
        for name, page in shared.items():
            file, footer = SHARED[name]
            pdf = OUT / file
            write_release_pdf(*page, pdf, footer)
            print(f'PDF -> {pdf.relative_to(ROOT)} ({pdf.stat().st_size // 1024} KB)')
    return 0


if __name__ == '__main__':
    sys.exit(main())

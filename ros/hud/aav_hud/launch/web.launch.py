"""
The Orin's web page (aav_hud's `aav_web`): no window; read only unless drive:=true.

  ros2 launch aav_hud web.launch.py                          the car: 127.0.0.1:8780
  ros2 launch aav_hud web.launch.py bind:=0.0.0.0            laptops on the car's network
  ros2 launch aav_hud web.launch.py profile:=virtual esp32:=ws://127.0.0.1:8766/ws
  ros2 launch aav_hud web.launch.py drive:=true              the Drive tab sends (D1)
  ros2 launch aav_hud web.launch.py parts:=true              the Parts tab's swaps
  ros2 launch aav_hud web.launch.py lab:=maps/scenes/lab stands:=true   the Places tab's Lab
  ros2 launch aav_hud web.launch.py places:=~/aav hall:=true   the Places tab's Hall, Lot, Campus
      [preroll:=true]   the record strip keeps the last minute before REC
  ros2 launch aav_hud web.launch.py views:=~/aav/web-views views_assets:=~/aav/maps/campus
  ros2 launch aav_hud web.launch.py views:=~/aav/web-views maps:=~/aav/maps   chunks streamed
  ros2 launch aav_hud web.launch.py domains:=42,61-80             the car picker: these too
  ros2 launch aav_hud web.launch.py tls_cert:=~/.config/aav/tls/aav.pem \
      tls_key:=~/.config/aav/tls/aav-key.pem host:=aav-orin    HTTPS on 8781 too

drive: the Drive tab (the hardware panel's buttons through twist_mux's buttons slot, 45, and
its E-STOP), off by default: on the car it stays off until the team says so (D1); the
simulator's sim.launch.py turns it on (web_drive:=true). Speed only on SIM and BENCH.

parts: the Parts tab's swap buttons (/system/swap_part, the parts keeper's), off by
default; only on a virtual car (the real car's Parts tab is read only, whatever this says).
sim.launch.py passes web_parts:= (with keeper:=true, on) and web_port:= (port).

views: the Views tab (the digital twin, step 8), off by default (empty): the folder
pixi run web-views built (dist/, copied to the Orin's ~/aav/web-views/ with --to-orin);
views_assets: the campus model's files for it (maps/campus). Read only: /ws/views.
maps: the folder of maps (~/aav/maps, each map a folder with chunks/), off by default
(empty): /api/maps and /maps/, the chunks streamed round the camera (the screens in the
browser, step 3); the views use it when it answers, else views_assets as before.

lab: the Places tab's Lab page (the car on stands), off by default (empty): the scene's
folder (maps/scenes/lab). It writes the steering calibration request (limp, jog), the pedal
pulses (the buttons slot, held, 0.3 m/s for at most 2 s) and the room's scene.yaml there.
stands:=true: a person says the wheels are off the ground (the pedals may send on REAL).

places: the Places tab's Hall, Lot and Campus pages, off by default (empty): the repository's
folder, where their tools run (tools/record.sh, tools/map_area.py, tools/course_run.py), one at
a time, each in its own process group. The hall's scene is places/maps/scenes/<hall_scene>
(hall). It writes the hall's held moves (the buttons slot, held: 0.3 m/s straight, or up to
0.5 m/s and down) and AMCL's start (/localization/amcl/initial_pose). hall:=true: the car is in
the hall, on the ground, spotters out (the held moves may send on REAL).

ladder: the Tests tab, off by default (empty): the repository's folder, for the test
ladder's results (tools/ladder.py). Read only here: no launch file can turn its Run on.

tls_cert, tls_key: the team certificate (pixi run tls), off by default (empty): HTTPS on
tls_port (8781) beside the plain HTTP, where browsers give the Views tab WebGPU (the
pretty sky); over plain HTTP from another computer they get WebGL2. host: names the page
answers to beside localhost, this computer's name and IP addresses (comma-separated).

domains: the car picker (the screens in the browser, step 2), empty by default: only this
launch's own domain (ROS_DOMAIN_ID). 42 and 61-80 join those domains too, watch only (no
publisher, no client, no rosout); every tab follows the car picked. The car's launch passes 42
(its own domain), never 61-80.

Three tabs: CAR (each sensor and actuator), HOPS (what ROS asked, what CORTEX wrote, what
the ESP32 got, 60 s graphs) and ROS (every topic against docs/interfaces.yaml for the
profile, as pixi run check). Topic names: hw_panel's built-in defaults (its subscriptions).
esp32: the ESP32's WebSocket of status lines (the board's, or the virtual car's sim_esp32).
Design: docs/designs/2026-11-27_web-screens.md.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def web_node(context):
    """Make the node; the address, the profile and the ESP32 are its arguments."""
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    arguments = ['--bind', arg('bind'), '--port', arg('port'), '--profile', arg('profile')]
    if arg('esp32'):
        arguments += ['--esp32', arg('esp32')]
    if arg('drive').lower() == 'true':
        arguments.append('--drive')
    if arg('parts').lower() == 'true':
        arguments.append('--parts')
    if arg('cameras').lower() == 'false':
        arguments.append('--no-cameras')
    if arg('views'):
        arguments += ['--views', os.path.expanduser(arg('views'))]
        if arg('views_assets'):
            arguments += ['--views-assets', os.path.expanduser(arg('views_assets'))]
        if arg('maps'):
            arguments += ['--maps', os.path.expanduser(arg('maps'))]
    if arg('lab'):
        arguments += ['--lab', os.path.abspath(os.path.expanduser(arg('lab')))]
        if arg('stands').lower() == 'true':
            arguments.append('--stands')
    if arg('places'):
        arguments += ['--places', os.path.abspath(os.path.expanduser(arg('places'))),
                      '--hall-scene', arg('hall_scene')]
        if arg('hall').lower() == 'true':
            arguments.append('--hall')
        if arg('preroll').lower() == 'true':
            arguments.append('--preroll')
        if arg('place'):
            arguments += ['--place', arg('place')]
    if arg('ladder'):
        # Read only, always: --ladder-run is for a laptop (pixi run tests-page).
        arguments += ['--ladder', os.path.expanduser(arg('ladder'))]
    if arg('tls_cert') or arg('tls_key'):
        arguments += ['--tls-cert', os.path.expanduser(arg('tls_cert')),
                      '--tls-key', os.path.expanduser(arg('tls_key')),
                      '--tls-port', arg('tls_port')]
    for name in filter(None, (h.strip() for h in arg('host').split(','))):
        arguments += ['--host', name]
    if arg('domains'):
        arguments += ['--domains', arg('domains')]
    return [Node(
        package='aav_hud',
        executable='aav_web',
        name='web',
        arguments=arguments,
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bind', default_value='127.0.0.1',
                              description='The address to serve on: 0.0.0.0 for every '
                                          'computer on the network'),
        DeclareLaunchArgument('port', default_value='8780', description='The HTTP port'),
        DeclareLaunchArgument('profile', default_value='car',
                              description='The ROS tab judges against this profile of '
                                          'docs/interfaces.yaml (car, virtual, sim, ...)'),
        DeclareLaunchArgument('esp32', default_value='',
                              description="The ESP32's WebSocket of status lines, such as "
                                          'ws://192.168.4.1/ws. Empty: none'),
        DeclareLaunchArgument('drive', default_value='false',
                              description='true: the Drive tab sends the hardware '
                                          "panel's buttons (twist_mux slot 45) and its "
                                          'E-STOP. Off on the car unless the team says so'),
        DeclareLaunchArgument('parts', default_value='false',
                              description="true: the Parts tab's swap buttons ask the parts "
                                          'keeper (/system/swap_part), on a virtual car only'),
        DeclareLaunchArgument('cameras', default_value='true',
                              description='false: this run has no cameras, so the Nodes and '
                                          'ROS tabs miss none'),
        DeclareLaunchArgument('views', default_value='',
                              description='The Views tab: the folder pixi run web-views '
                                          'built (dist/). Empty: off'),
        DeclareLaunchArgument('views_assets', default_value='',
                              description="The Views tab's campus model (maps/campus): "
                                          'chunks, lanes, meshes. Empty: none'),
        DeclareLaunchArgument('maps', default_value='',
                              description='The folder of maps (each with chunks/), streamed '
                                          'chunk by chunk to the Views tab. Empty: none'),
        DeclareLaunchArgument('lab', default_value='',
                              description="The Places tab's Lab page: the scene's folder "
                                          '(maps/scenes/lab). Empty: off'),
        DeclareLaunchArgument('stands', default_value='false',
                              description='true: the wheels are off the ground (the Lab '
                                          "page's pedals may send on the real car)"),
        DeclareLaunchArgument('places', default_value='',
                              description="The Places tab's Hall, Lot and Campus: the "
                                          "repository's folder, where their tools run. Empty: "
                                          'off'),
        DeclareLaunchArgument('hall', default_value='false',
                              description='true: the car is in the hall, on the ground (the '
                                          "Hall's held moves may send on the real car)"),
        DeclareLaunchArgument('hall_scene', default_value='hall',
                              description="The hall's scene: maps/scenes/<this>"),
        DeclareLaunchArgument('place', default_value='',
                              description='with places:=: the place this start gave the nodes '
                                          'the maps of, and which maps (JSON: aav_description '
                                          'place.py for_the_page)'),
        DeclareLaunchArgument('preroll', default_value='false',
                              description='true (with places:=): the record strip keeps the '
                                          'last minute before REC (two snapshot recorders, '
                                          'about 320 MB of memory)'),
        DeclareLaunchArgument('ladder', default_value='',
                              description="The Tests tab, read only: the repository's folder, "
                                          'whose tools/ladder.py gives the results. Empty: off'),
        DeclareLaunchArgument('tls_cert', default_value='',
                              description="HTTPS: the team certificate (PEM, pixi run tls's "
                                          '~/.config/aav/tls/aav.pem). Empty: plain HTTP only'),
        DeclareLaunchArgument('tls_key', default_value='',
                              description="HTTPS: the certificate's key (aav-key.pem)"),
        DeclareLaunchArgument('tls_port', default_value='8781',
                              description='The HTTPS port, beside the HTTP one'),
        DeclareLaunchArgument('host', default_value='',
                              description='Names the page answers to beside localhost, this '
                                          "computer's name and IP addresses: aav-orin on "
                                          'the car. Comma-separated'),
        DeclareLaunchArgument('domains', default_value='',
                              description='The car picker: other domains joined watch only, '
                                          'such as 42,61-80 (42 and 61-80 only). Empty: this '
                                          "launch's own domain only"),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=web_node),
    ])

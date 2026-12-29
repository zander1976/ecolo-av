"""
The sensor mux and the output mux: where the data comes from, and where the commands go.

  ros2 launch aav_io_mux io_mux.launch.py target:=car|sim|bench|turtle|stands
      [source:=real|sim|bench|replay]
      [stands_topics:=<topic>,<topic>] [stands_publisher:=<node>]

  target       who plays the car: the output mux sends ego's commands to
               /control/<target>/actuator_cmd. Empty: no output mux (a replay drives
               nothing)
  source       where the sensor data must come from; empty: the target's own (car: real;
               sim, turtle: sim; bench: bench). A source the target can't take is
               refused here: the real car only ever runs on real data
  stands_topics     target stands only (the real car on its stands, the digital twin,
                    step 6): where STANDS data may come, comma-separated; car.launch.py
                    takes them from the car file's stands: true slots. Empty: nowhere
  stands_publisher  target stands only: the one node trusted on /safety/stands (the
                    interlock). Empty, the default: none, so the gate stays at WAIT

Every profile launch file includes this with its own target (turtle, sim, bench, car),
so `pixi run virtualcar` and the rest start both muxes as before.
"""

from aav_io_mux.provenance import accepted_of, choose, STANDS
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    target, source = choose(LaunchConfiguration('target').perform(context).strip(),
                            LaunchConfiguration('source').perform(context).strip())
    # STANDS only for target stands: every other target starts exactly as before.
    stands = STANDS in accepted_of(target) if target else False
    sensor = {'source': source}
    output = {'target': target, 'screens': LaunchConfiguration('screens').perform(context)}
    # Only ego may send ego's commands: a bag played beside the car, a second stack or a
    # stray `ros2 topic pub` latches STOP (the audit's 1.9, 24 Dec).
    output['command_publisher'] = 'ego'
    latch_file = LaunchConfiguration('latch_file').perform(context).strip()
    if latch_file:
        output['state_file'] = latch_file
    if stands:
        topics = LaunchConfiguration('stands_topics').perform(context).strip()
        sensor['stands_topics'] = topics
        output.update(stands_topics=topics, stands_publisher=LaunchConfiguration(
            'stands_publisher').perform(context).strip())
    actions = [Node(package='aav_io_mux', executable='sensor_mux', name='sensor_mux',
                    parameters=[sensor])]
    if target:
        actions.append(Node(package='aav_io_mux', executable='output_mux', name='output_mux',
                            parameters=[output]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='',
                              description='car, sim, bench, turtle or stands: who '
                                          'plays the car (empty: no output mux)'),
        DeclareLaunchArgument('source', default_value='',
                              description="real, sim, bench or replay (empty: the target's)"),
        DeclareLaunchArgument('screens', default_value='',
                              description='screens that must be alive for commands to flow, '
                                          'such as dev_window,hw_panel: a test, never the car'),
        DeclareLaunchArgument('stands_topics', default_value='',
                              description='target stands only: the topics STANDS data may '
                                          'come on, comma-separated (empty: nowhere)'),
        DeclareLaunchArgument('stands_publisher', default_value='',
                              description='target stands only: the one node trusted on '
                                          '/safety/stands (empty: none, the gate waits)'),
        DeclareLaunchArgument('latch_file', default_value='',
                              description='where the output mux keeps a latched STOP '
                                          "across a restart (empty: not kept; the car's: "
                                          '~/.local/state/aav/output-mux-latch)'),
        OpaqueFunction(function=launch_setup),
    ])

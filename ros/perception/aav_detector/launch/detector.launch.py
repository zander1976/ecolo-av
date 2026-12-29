"""
The object detector, on the camera's pictures: RF-DETR Nano, in Rust (aav_detector).

  pixi run detect                       # on /sensors/camera/front_left/image_raw
  pixi run detect picture:=ros/perception/aav_detector/test/stop_sign.jpg   # a test picture

What you can set:
  model       the model file; empty (the default): a Mac's models/rf-detr-nano.mlpackage
              (Core ML itself), else models/rf-detr-nano.onnx (ONNX Runtime). Make them
              with pixi run -e ml python3 tools/export_model.py --format coreml / onnx
  device      auto (the default): every provider this build has, best first, the first
              that opens (the Orin: TensorRT, then CUDA, then the CPU; it logs which and
              why). Or one by name, that one alone: cpu, coreml (mps), cuda, tensorrt
  detector_backend  auto (the default: Core ML itself on a Mac when its .mlpackage is here;
              else ONNX Runtime), coreml or ort
  confidence  the lowest score kept, 0 to 1
  labels      the labels to keep, comma-separated; empty keeps them all
  image       the camera topic to read
  extra_images  more camera topics for the same model, comma-separated (the other front
              camera, the rear one); empty, the default: none
  publish_image  false: no /perception/detections/image
  picture     an image or video file, published as the camera (image_publisher), for tests
  node_name   the node's name: object_detector, or object_detector_<machine> on the car.
              One detector per computer, each under its own name, all on
              /perception/detections
  use_sim_time  true in Ravensim (sim.launch.py): the detector is a process, not a
              launch_ros Node, so launch_ros's SetParameter doesn't reach it
  detector, compressed  rfdetr and false only (the Python's YOLO and JPEG went with it)

On Linux the node opens ONNX Runtime when it starts (nothing is linked): this file sets
ORT_DYLIB_PATH to the first libonnxruntime.so it finds (aav_description
vehicle.onnxruntime_library: ORT_DYLIB_PATH if set, else the car kit's
~/aav-jazzy/onnxruntime, vendor/onnxruntime, the system's). Without one, or without the
model, the detector is not started, and the log says why (docs/onnx.md).
"""

import os
import sys

from aav_description import vehicle, watching
from ament_index_python.packages import get_package_prefix, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def program():
    """Return aav_detector's detector, or '' where it isn't built."""
    try:
        prefix = get_package_prefix('aav_detector')
    except PackageNotFoundError:
        return ''
    path = os.path.join(prefix, 'lib', 'aav_detector', 'detector')
    return path if os.path.isfile(path) else ''


def root():
    """Return the repository: where models/ is (the node reads it from here too)."""
    return os.environ.get('PIXI_PROJECT_ROOT', os.getcwd())


def detector(context):
    """Return the detector's process, or a warning saying why it can't run here."""
    arg = LaunchConfiguration

    def now(name):
        return arg(name).perform(context)

    if now('detector').strip().lower() != 'rfdetr':
        raise ValueError(f'detector:={now("detector")}: the detector runs RF-DETR only '
                         f'({vehicle.PYTHON_DETECTOR_GONE}, and YOLO with it)')
    if now('compressed').strip().lower() == 'true':
        raise ValueError('compressed:=true: the detector reads raw pictures only '
                         f'({vehicle.PYTHON_DETECTOR_GONE}, and JPEG with it)')
    models = [os.path.join(root(), os.path.expanduser(m))
              for m in vehicle.detector_models(now('model'), sys.platform)]
    env = {}
    runtime_why = ''
    if sys.platform != 'darwin':
        library, where = vehicle.onnxruntime_library(os.environ, os.path.expanduser('~'),
                                                     root())
        if library:
            env[vehicle.ORT_DYLIB_ENV] = library
        else:
            runtime_why = where
    exe = program()
    why = vehicle.detector_problem(sys.platform, bool(exe), models, os.path.exists,
                                   runtime_why)
    if why:
        return [LogInfo(msg=f'[detector.launch.py] WARNING: the detector is not started: {why}')]
    args = ['--ros-args',
            '-r', ['__node:=', arg('node_name')],
            '-p', 'detector:=rfdetr',
            '-p', ['model:="', arg('model'), '"'],
            '-p', ['device:=', arg('device')],
            '-p', ['backend:=', arg('detector_backend')],
            '-p', ['confidence:=', arg('confidence')],
            '-p', ['labels:="', arg('labels'), '"'],
            '-p', ['publish_image:=', arg('publish_image')],
            '-p', ['extra_images:="', arg('extra_images'), '"'],
            '-p', ['use_sim_time:=', arg('use_sim_time')],
            '-r', ['image:=', arg('image')],
            '-r', 'detections:=/perception/detections',
            '-r', 'detections/image:=/perception/detections/image',
            # watch:=, trace:= (aav_watch): a process, out of launch_ros's SetParameter's
            # reach, so given here; not declared, so sim's or car's reach it.
            *watching.ros_args(watching.from_configurations(context.launch_configurations))]
    note = f' ({vehicle.ORT_DYLIB_ENV}={env[vehicle.ORT_DYLIB_ENV]})' if env else ''
    return [LogInfo(msg=f'[detector.launch.py] the detector: rust{note}'),
            ExecuteProcess(name=now('node_name'), output='screen', emulate_tty=True,
                           cmd=[exe] + args, additional_env=env)]


def generate_launch_description():
    arg = LaunchConfiguration
    picture = PythonExpression(["'", arg('picture'), "' != ''"])

    return LaunchDescription([
        DeclareLaunchArgument('detector', default_value='rfdetr',
                              description='rfdetr (RF-DETR) only'),
        DeclareLaunchArgument('model', default_value='',
                              description="the model file; empty = this computer's own"),
        DeclareLaunchArgument('device', default_value='auto',
                              description='auto (the best that opens), cpu, coreml, cuda or '
                                          'tensorrt'),
        DeclareLaunchArgument('detector_backend', default_value='auto',
                              description='the runtime: auto (Core ML itself on a Mac, else '
                                          'ONNX Runtime), coreml or ort'),
        DeclareLaunchArgument('confidence', default_value='0.5'),
        DeclareLaunchArgument('labels', default_value=''),
        DeclareLaunchArgument('image', default_value='/sensors/camera/front_left/image_raw'),
        DeclareLaunchArgument('extra_images', default_value='',
                              description='more camera topics, comma-separated'),
        DeclareLaunchArgument('publish_image', default_value='true',
                              description='false: no /perception/detections/image (a big '
                                          'picture a frame that nobody may read)'),
        DeclareLaunchArgument('compressed', default_value='false',
                              description='false only: raw pictures'),
        DeclareLaunchArgument('picture', default_value=''),
        DeclareLaunchArgument('node_name', default_value='object_detector'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='image_publisher', executable='image_publisher_node', name='test_camera',
            parameters=[{'filename': arg('picture'), 'publish_rate': 10.0,
                         'frame_id': 'camera_left_link'}],
            remappings=[('image_raw', arg('image')),
                        ('camera_info', '/sensors/camera/front_left/camera_info')],
            condition=IfCondition(picture),
        ),
        OpaqueFunction(function=detector),
    ])

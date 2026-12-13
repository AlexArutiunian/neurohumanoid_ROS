import fcntl
import json
import os
import shlex
import sys
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

NODES = [
    ('main_logic', 'true', 'soarm_control', 'main_logic_node'),
    ('camera', 'false', 'soarm_control', 'camera_node'),
    ('arm', 'true', 'soarm_control', 'arm_control_node'),
    ('tracker', 'true', 'soarm_control', 'loco_tracker_node'),
    ('driver', LaunchConfiguration('tracker'), 'soarm_control', 'motor_driver_node'),
    ('duplex', 'true', 'soarm_control', 'duplex_node'),
    ('presentation', 'false', 'soarm_control', 'presentation_node'),
    ('cv', 'false', 'soarm_control', 'face_detector_node'),
    ('preview', 'false', 'soarm_control', 'wrist_preview.py'),
]


def build_nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    nodes = []
    for name, _, _, _ in NODES:
        if value(name) != 'true':
            continue
        package = value(name + '_package')
        executable = value(name + '_executable')
        if not package or not executable:
            raise RuntimeError(f'{name}: specify package and executable')
        parameters = []
        python = value('node_python') if package == 'soarm_control' else ''
        prefix = shlex.join([python, '-u']) if python else None
        if name in ('tracker', 'driver') and value('motor_python'):
            prefix = shlex.join([value('motor_python'), '-u'])
        if name == 'driver' and value('driver_params'):
            path = Path(value('driver_params')).expanduser()
            # Hold the profile lock for the lifetime of launch, before spawning any nodes.
            lock = path.open()
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                lock.close()
                raise RuntimeError('SO-ARM already running with this driver profile') from exc
            context.extend_globals({'soarm_driver_lock': lock})
            parameters = [str(path)]
        if name == 'duplex' and value('voice_prefix'):
            executable = 'duplex_audio'
            prefix = value('voice_prefix')
        elif name == 'duplex' and value('voice') == 'true':
            executable = 'duplex_audio'
            runner = Path(get_package_prefix('soarm_control')) / 'lib/soarm_control/start-voice'
            prefix = shlex.join([str(runner), python or sys.executable])
        if name == 'preview':
            parameters = [
                dict(topic='/cv/face_preview', host=value('preview_host'), port=int(value('preview_port')))
            ]
        if name == 'presentation':
            parameters = [{'deck': ParameterValue(value('deck'), value_type=str)}]
            if package == 'soarm_control' and executable == 'presentation_node':
                parameters[0].update(terminal=sys.stdin.isatty(), port=int(value('presentation_port')))
        elif name == 'camera':
            parameters = [
                {
                    'device': value('camera_device'),
                    'backend': value('camera_backend'),
                    'serial': ParameterValue(value('camera_serial'), value_type=str),
                    'orientation_file': ParameterValue(value('orientation_file'), value_type=str),
                    'initial_flip': value('camera_flip') == 'true',
                }
            ]
        elif name == 'cv' and package == 'soarm_control' and executable == 'face_detector_node':
            parameters = [{'model': value('face_model')}]
        nodes.append(
            Node(
                package=package,
                executable=executable,
                exec_name=executable,
                output='screen',
                prefix=prefix,
                parameters=parameters,
            )
        )
    return nodes


def generate_launch_description():
    # Host-specific defaults are opt-in. Command-line launch arguments still win.
    profile = os.environ.get('SOARM_BRINGUP')
    defaults = json.loads(Path(profile).expanduser().read_text()) if profile else {}
    arguments = [
        DeclareLaunchArgument('deck', default_value=''),
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
        DeclareLaunchArgument('camera_backend', default_value='v4l2', choices=['v4l2', 'realsense']),
        DeclareLaunchArgument('camera_serial', default_value=''),
        DeclareLaunchArgument('orientation_file', default_value=''),
        DeclareLaunchArgument('camera_flip', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('face_model', default_value=''),
        DeclareLaunchArgument('preview_port', default_value='8090'),
        DeclareLaunchArgument('presentation_port', default_value='8091'),
        DeclareLaunchArgument('preview_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('node_python', default_value=''),
        DeclareLaunchArgument('voice', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('motor_python', default_value=''),
        DeclareLaunchArgument('driver_params', default_value=''),
        DeclareLaunchArgument('voice_prefix', default_value=''),
    ]
    for name, enabled, package, executable in NODES:
        arguments.extend(
            [
                DeclareLaunchArgument(name, default_value=enabled, choices=['true', 'false']),
                DeclareLaunchArgument(name + '_package', default_value=package),
                DeclareLaunchArgument(name + '_executable', default_value=executable),
            ]
        )
    unknown = defaults.keys() - {arg.name for arg in arguments}
    if unknown:
        raise ValueError(f'Unknown SOARM_BRINGUP parameters: {sorted(unknown)}')
    for i, arg in enumerate(arguments):
        if arg.name in defaults:
            arguments[i] = DeclareLaunchArgument(arg.name, default_value=defaults[arg.name], choices=arg.choices)
    return LaunchDescription(arguments + [OpaqueFunction(function=build_nodes)])

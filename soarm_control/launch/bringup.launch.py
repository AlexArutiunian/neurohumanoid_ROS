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
    ('sound_call', 'false', 'soarm_control', 'sound_localizer'),
    ('tracker', 'true', 'soarm_control', 'loco_tracker_node'),
    ('driver', LaunchConfiguration('tracker'), 'soarm_control', 'motor_driver_node'),
    ('duplex', 'true', 'soarm_control', 'duplex_node'),
    ('presentation', 'false', 'soarm_control', 'presentation_node'),
    ('hand', 'false', 'soarm_control', 'hand_detector_node'),
    ('cv', 'false', 'soarm_control', 'face_detector_node'),
    ('preview', 'false', 'soarm_control', 'wrist_preview.py'),
]


def build_nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    reach = value('hand_reach') == 'true'
    hand = reach or value('hand') == 'true'
    if hand and value('camera_backend') != 'realsense':
        raise ValueError('Hand detection requires camera_backend:=realsense')
    hd = value('hd_preview') == 'true'
    if hd and value('camera_backend') != 'realsense':
        raise ValueError('hd_preview requires camera_backend:=realsense')
    nodes = []
    for name, _, _, _ in NODES:
        if value(name) != 'true' and not (name == 'hand' and reach):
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
        if name == 'sound_call':
            parameters = [
                dict(
                    vosk_model=ParameterValue(value('sound_model'), value_type=str),
                    host=value('sound_host'),
                    edge_lag=float(value('sound_edge_lag')),
                    min_db=float(value('sound_min_db')),
                    reverse=value('sound_reverse') == 'true',
                )
            ]
        if name == 'tracker' and package == 'soarm_control' and executable == 'loco_tracker_node':
            parameters = [
                dict(sound_call=value('sound_call') == 'true', sound_yaw_deg=float(value('sound_yaw_deg')))
            ]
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
        if name == 'driver' and package == 'soarm_control' and value('fast_tracking') == 'true':
            parameters.append(dict(fast_tracking=True))
        if name in ('tracker', 'driver') and package == 'soarm_control' and value('sound_call') == 'true':
            parameters.append(dict(sound_elbow_ticks=int(value('sound_elbow_ticks'))))
        if name == 'duplex' and value('voice_prefix'):
            executable = 'duplex_audio'
            prefix = value('voice_prefix')
        elif name == 'duplex' and value('voice') == 'true':
            executable = 'duplex_audio'
            runner = Path(get_package_prefix('soarm_control')) / 'lib/soarm_control/start-voice'
            prefix = shlex.join([str(runner), python or sys.executable])
        if name == 'hand':
            parameters = [dict(model=value('hand_model'))]
        if name in ('main_logic', 'driver') and reach:
            parameters.append(dict(hand_reach=True))
        if name == 'preview':
            parameters = [
                dict(
                    topic='/camera/wrist/preview/compressed'
                    if hd
                    else ('/camera/wrist/image_raw' if hand else '/cv/face_preview'),
                    host=value('preview_host'),
                    port=int(value('preview_port')),
                )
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
                    'hand_depth': hand,
                    'initial_flip': value('camera_flip') == 'true',
                }
            ]
            if hd:
                parameters[0].update(width=1920, height=1080, fps=30, tracking_width=640)
        elif name == 'cv' and package == 'soarm_control' and executable == 'face_detector_node':
            parameters = [
                {
                    'model': value('face_model'),
                    'face_gallery': ParameterValue(value('face_gallery'), value_type=str),
                }
            ]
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
    local = Path(os.getenv('SOARM_LOCAL', Path.home() / '.config/soarm'))
    arguments = [
        DeclareLaunchArgument('sound_model', default_value=str(local / 'models/vosk-model-small-ru-0.22')),
        DeclareLaunchArgument('sound_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('sound_edge_lag', default_value='0.0'),
        DeclareLaunchArgument('sound_min_db', default_value='-40.0'),
        DeclareLaunchArgument('sound_reverse', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('sound_elbow_ticks', default_value='-1'),
        DeclareLaunchArgument('sound_yaw_deg', default_value='180.0'),
        DeclareLaunchArgument('deck', default_value=''),
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
        DeclareLaunchArgument('camera_backend', default_value='v4l2', choices=['v4l2', 'realsense']),
        DeclareLaunchArgument('camera_serial', default_value=''),
        DeclareLaunchArgument('orientation_file', default_value=''),
        DeclareLaunchArgument('camera_flip', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('hand_reach', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'hand_model', default_value=str(local / 'models/palm_detection_mediapipe_2023feb.onnx')
        ),
        DeclareLaunchArgument('face_model', default_value=''),
        DeclareLaunchArgument('face_gallery', default_value=''),
        DeclareLaunchArgument('hd_preview', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('preview_port', default_value='8090'),
        DeclareLaunchArgument('presentation_port', default_value='8091'),
        DeclareLaunchArgument('preview_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('node_python', default_value=''),
        DeclareLaunchArgument('voice', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('motor_python', default_value=''),
        DeclareLaunchArgument('fast_tracking', default_value='false', choices=['true', 'false']),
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

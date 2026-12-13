from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


NODES = [
    ('main_logic', 'true', 'soarm_control', 'main_logic_node'),
    ('camera', 'false', 'soarm_control', 'camera_node'),
    ('arm', 'true', 'soarm_control', 'arm_control_node'),
    ('tracker', 'true', 'soarm_control', 'loco_tracker_node'),
    ('duplex', 'true', 'soarm_control', 'duplex_node'),
    ('presentation', 'true', 'soarm_control', 'presentation_node'),
    ('cv', 'false', '', ''),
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
        if name == 'presentation':
            parameters = [{'deck': value('deck')}]
        elif name == 'camera':
            parameters = [{'device': value('camera_device')}]
        nodes.append(Node(package=package, executable=executable,
                          output='screen', parameters=parameters))
    return nodes


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('deck', default_value=''),
        DeclareLaunchArgument('camera_device', default_value='/dev/video0'),
    ]
    for name, enabled, package, executable in NODES:
        arguments.extend([
            DeclareLaunchArgument(name, default_value=enabled, choices=['true', 'false']),
            DeclareLaunchArgument(name + '_package', default_value=package),
            DeclareLaunchArgument(name + '_executable', default_value=executable),
        ])
    return LaunchDescription(arguments + [OpaqueFunction(function=build_nodes)])

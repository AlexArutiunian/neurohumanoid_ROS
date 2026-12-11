from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


# имя параметра, запуск по умолчанию, пакет, executable
NODES = [
    ('main_logic', 'true', 'g1_control', 'main_logic_node'),
    ('camera', 'false', 'g1_control', 'camera_node'),
    ('arm', 'true', 'g1_control', 'arm_control_node'),
    ('mock_tracker', 'true', 'g1_control', 'mock_tracker_node'),
    ('duplex', 'true', 'g1_control', 'duplex_node'),
    ('tracker', 'false', '', ''),
    ('cv', 'false', '', ''),
    ('listen', 'false', '', ''),
    ('speak', 'false', '', ''),
]


def build_nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    if value('tracker') == 'true' and value('mock_tracker') == 'true':
        raise RuntimeError('disable mock_tracker before starting tracker')

    nodes = []
    for name, _, _, _ in NODES:
        if value(name) != 'true':
            continue

        package = value(name + '_package')
        executable = value(name + '_executable')
        if not package or not executable:
            raise RuntimeError(f'{name}: specify {name}_package and {name}_executable')

        parameters = []
        if name in ('main_logic', 'arm'):
            parameters = [{'dry_run': True}]

        nodes.append(Node(package=package, executable=executable,
                          output='screen', parameters=parameters))
    return nodes


def generate_launch_description():
    arguments = []
    for name, enabled, package, executable in NODES:
        arguments.extend([
            DeclareLaunchArgument(name, default_value=enabled,
                                  choices=['true', 'false']),
            DeclareLaunchArgument(name + '_package', default_value=package),
            DeclareLaunchArgument(name + '_executable', default_value=executable),
        ])
    return LaunchDescription(arguments + [OpaqueFunction(function=build_nodes)])

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # общий запуск только для тестирования без робота
    return LaunchDescription([
        Node(package='g1_control', executable='mock_tracker', output='screen'),
        Node(package='g1_control', executable='arm_control', output='screen',
             parameters=[{'dry_run': True}]),
        Node(package='g1_control', executable='main_logic', output='screen',
             parameters=[{'dry_run': True}]),
        Node(package='g1_control', executable='duplex', output='screen'),
    ])

from setuptools import setup

setup(
    name='g1_control',
    version='0.1.0',
    packages=['g1_control', 'g1_control.nodes', 'g1_control.utils'],
    package_dir={'g1_control': '.'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/g1_control']),
        ('share/g1_control', ['package.xml']),
        ('share/g1_control/launch', ['launch/bringup.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Neurohumanoid',
    maintainer_email='robotics@example.com',
    description='G1 ROS 2 control',
    license='MIT',
    entry_points={'console_scripts': [
        'main_logic_node = g1_control.nodes.main_logic_node:main',
        'arm_control_node = g1_control.nodes.arm_control_node:main',
        'camera_node = g1_control.nodes.camera_node:main',
        'duplex_node = g1_control.nodes.duplex_node:main',
        'mock_tracker_node = g1_control.nodes.mock_tracker_node:main',
    ]},
)

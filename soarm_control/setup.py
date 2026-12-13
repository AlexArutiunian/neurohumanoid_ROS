from setuptools import setup

setup(
    name='soarm_control',
    version='0.1.0',
    packages=['soarm_control', 'soarm_control.nodes', 'soarm_control.utils'],
    package_dir={'soarm_control': '.'},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/soarm_control']),
        ('share/soarm_control', ['package.xml']),
        ('share/soarm_control/launch', ['launch/bringup.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Neurohumanoid',
    maintainer_email='robotics@example.com',
    description='SO-ARM-101 ROS 2 control',
    license='MIT',
    entry_points={'console_scripts': [
        'main_logic_node = soarm_control.nodes.main_logic_node:main',
        'arm_control_node = soarm_control.nodes.arm_control_node:main',
        'camera_node = soarm_control.nodes.camera_node:main',
        'face_detector_node = soarm_control.nodes.face_detector_node:main',
        'duplex_node = soarm_control.nodes.duplex_node:main',
        'loco_tracker_node = soarm_control.nodes.loco_tracker_node:main',
        'presentation_node = soarm_control.nodes.presentation_node:main',
    ]},
)

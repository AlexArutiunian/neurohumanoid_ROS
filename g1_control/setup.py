from setuptools import setup

setup(
    name='g1_control',
    version='0.1.0',
    packages=['g1_control'],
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
        'main_logic = g1_control.main_logic:main',
        'arm_control = g1_control.arm_control:main',
        'duplex = g1_control.duplex:main',
        'mock_tracker = g1_control.mock_tracker:main',
    ]},
)

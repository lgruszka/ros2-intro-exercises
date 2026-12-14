from glob import glob

from setuptools import find_packages, setup

package_name = 'h2_basics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.yaml') + glob('config/*.xml')),
        (f'share/{package_name}/urdf', glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='LucsRobotics',
    maintainer_email='lucs.robotics@gmail.com',
    description='Unitree H2 EDU w ROS 2 (W13-W15 kursu ROS 2 Intro, LucsRobotics): strażnik, makieta, symulacja',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'h2_guard = h2_basics.h2_guard:main',
            'h2_mock = h2_basics.h2_mock:main',
            'h2_sim = h2_basics.h2_sim:main',
            'gesture_demo = h2_basics.gesture_demo:main',
            'walk_demo = h2_basics.walk_demo:main',
            'goto_point = h2_basics.goto_point:main',
            'greeter = h2_basics.greeter:main',
            'arm_poses = h2_basics.arm_poses:main',
        ],
    },
)

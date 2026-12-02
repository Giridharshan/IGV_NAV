from glob import glob
import os

from setuptools import setup

package_name = 'rocker_bogie_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='thookkudurai',
    maintainer_email='thookkudurai@todo.todo',
    description=(
        'ROS 2 Jazzy rocker-bogie inverse kinematics, steering-alignment guard, '
        'and wheel odometry controller for 6-drive / 4-steer rovers.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rocker_bogie_controller = rocker_bogie_control.controller_node:main',
        ],
    },
)

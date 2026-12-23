import os
from glob import glob
from setuptools import setup

package_name = 'robot_behavior'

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
    maintainer='M5',
    maintainer_email='m5@todo.com',
    description='Task 2 state machine (mission_manager)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mission_manager = robot_behavior.mission_manager:main',
        ],
    },
)
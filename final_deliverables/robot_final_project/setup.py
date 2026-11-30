"""Setup file for standalone robot_final_project ROS 2 package."""

from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_final_project'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.*')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Auto_Driving Team',
    maintainer_email='regiaakyla@gmail.com',
    description='ROS 2 final project: SLAM, Nav2/APF navigation, and Web UI',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'apf_avoidance = robot_final_project.apf_avoidance:main',
            'web_dashboard = robot_final_project.web_dashboard:main',
            'car_teleop = robot_final_project.car_teleop:main',
        ],
    },
)

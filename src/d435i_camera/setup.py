from glob import glob
import os

from setuptools import setup

package_name = 'd435i_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='unitree',
    maintainer_email='unitree@todo.todo',
    description='Minimal RealSense D435i color publisher for ROS 2 Foxy',
    license='MIT',
    entry_points={
        'console_scripts': [
            'd435i_node = d435i_camera.camera_node:main',
        ],
    },
)

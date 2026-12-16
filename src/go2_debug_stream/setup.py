from glob import glob
import os

from setuptools import setup

package_name = 'go2_debug_stream'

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
    description='Debug MJPEG stream for D435i with optional YOLO-World overlay',
    license='MIT',
    entry_points={
        'console_scripts': [
            'stream_node = go2_debug_stream.stream_node:main',
        ],
    },
)

import os
from glob import glob
from setuptools import setup

package_name = 'lidar_slam_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jetson',
    maintainer_email='jetson@localhost',
    description='ROS 2 Gazebo 2D LiDAR SLAM simulation package',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'auto_explorer = lidar_slam_sim.auto_explorer:main',
        ],
    },
)

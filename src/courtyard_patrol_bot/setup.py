import os
from glob import glob
from setuptools import setup

package_name = 'courtyard_patrol_bot'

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
        (os.path.join('share', package_name, 'known_faces'), glob('known_faces/*')),
        (os.path.join('share', package_name, 'materials/scripts'), glob('materials/scripts/*')),
        (os.path.join('share', package_name, 'materials/textures'), glob('materials/textures/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jetson',
    maintainer_email='jetson@example.com',
    description='ROS 2 Courtyard SLAM, Nav2 Patrol & Face Recognition Greeter',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'yard_mapper_driver = courtyard_patrol_bot.yard_mapper_driver:main',
            'yard_patrol = courtyard_patrol_bot.yard_patrol:main',
            'face_greeter = courtyard_patrol_bot.face_greeter:main',
            'cat_wanderer = courtyard_patrol_bot.cat_wanderer:main',
        ],
    },
)

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('courtyard_patrol_bot')
    gazebo_pkg_dir = get_package_share_directory('gazebo_ros')

    world_path = os.path.join(pkg_dir, 'worlds', 'courtyard_mapping.world')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'yard_bot.urdf')
    slam_params = os.path.join(pkg_dir, 'config', 'slam_params.yaml')

    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    use_gui = LaunchConfiguration('gui')
    use_driver = LaunchConfiguration('driver')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('driver', default_value='true'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_pkg_dir, 'launch', 'gazebo.launch.py')),
            launch_arguments={'world': world_path, 'gui': use_gui, 'verbose': 'false'}.items(),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
        ),

        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=['-entity', 'yard_bot', '-file', urdf_path, '-x', '0.0', '-y', '-3.4', '-z', '0.05'],
                    output='screen',
                ),
            ],
        ),

        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package='slam_toolbox',
                    executable='async_slam_toolbox_node',
                    name='slam_toolbox',
                    output='screen',
                    parameters=[slam_params, {'use_sim_time': True}],
                ),
            ],
        ),

        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='courtyard_patrol_bot',
                    executable='yard_mapper_driver',
                    name='yard_mapper_driver',
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                    condition=IfCondition(use_driver),
                ),
            ],
        ),
    ])

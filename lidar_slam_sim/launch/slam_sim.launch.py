import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('lidar_slam_sim')
    gazebo_pkg_dir = get_package_share_directory('gazebo_ros')

    world_path = os.path.join(pkg_dir, 'worlds', 'slam_arena.world')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'lidar_bot.urdf')
    slam_params = os.path.join(pkg_dir, 'config', 'slam_params.yaml')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'slam_view.rviz')

    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    use_gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('rviz')
    use_explorer = LaunchConfiguration('explorer')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Start Gazebo GUI client'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('explorer', default_value='true', description='Start autonomous patrol explorer'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_pkg_dir, 'launch', 'gazebo.launch.py')),
            launch_arguments={
                'world': world_path,
                'gui': use_gui,
                'verbose': 'false',
            }.items(),
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'use_sim_time': True, 'robot_description': robot_desc}],
        ),

        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='gazebo_ros',
                    executable='spawn_entity.py',
                    arguments=['-entity', 'lidar_bot', '-file', urdf_path, '-x', '0.0', '-y', '0.0', '-z', '0.05'],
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
            period=5.0,
            actions=[
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    arguments=['-d', rviz_config],
                    parameters=[{'use_sim_time': True}],
                    condition=IfCondition(use_rviz),
                    output='screen',
                ),
            ],
        ),

        TimerAction(
            period=8.0,
            actions=[
                Node(
                    package='lidar_slam_sim',
                    executable='auto_explorer',
                    name='auto_explorer',
                    parameters=[{'use_sim_time': True}],
                    condition=IfCondition(use_explorer),
                    output='screen',
                ),
            ],
        ),
    ])

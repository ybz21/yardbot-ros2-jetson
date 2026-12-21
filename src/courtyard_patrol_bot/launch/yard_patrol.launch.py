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

    world_path = os.path.join(pkg_dir, 'worlds', 'courtyard_patrol.world')
    urdf_path = os.path.join(pkg_dir, 'urdf', 'yard_bot.urdf')
    nav2_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')
    rviz_config = os.path.join(pkg_dir, 'rviz', 'patrol_view.rviz')
    bt_xml = '/opt/ros/foxy/share/nav2_bt_navigator/behavior_trees/navigate_w_replanning_and_recovery.xml'

    with open(urdf_path, 'r') as f:
        robot_desc = f.read()

    use_gui = LaunchConfiguration('gui')
    use_rviz = LaunchConfiguration('rviz')
    use_patrol = LaunchConfiguration('patrol')
    map_yaml = LaunchConfiguration('map')

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('patrol', default_value='true'),
        DeclareLaunchArgument('map', default_value='/home/jetson/ros2_slam_ws/maps/courtyard_map.yaml'),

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

        # Core Nav2 Stack (cleanly managed without flaky waypoint_follower)
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='map_server',
                    output='screen',
                    parameters=[nav2_params, {'yaml_filename': map_yaml, 'use_sim_time': True}],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_amcl',
                    executable='amcl',
                    name='amcl',
                    output='screen',
                    parameters=[nav2_params, {'use_sim_time': True}],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_controller',
                    executable='controller_server',
                    output='screen',
                    parameters=[nav2_params, {'use_sim_time': True}],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_planner',
                    executable='planner_server',
                    name='planner_server',
                    output='screen',
                    parameters=[nav2_params, {'use_sim_time': True}],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_recoveries',
                    executable='recoveries_server',
                    name='recoveries_server',
                    output='screen',
                    parameters=[nav2_params, {'use_sim_time': True}],
                    remappings=remappings,
                ),
                Node(
                    package='nav2_bt_navigator',
                    executable='bt_navigator',
                    name='bt_navigator',
                    output='screen',
                    parameters=[nav2_params, {'default_bt_xml_filename': bt_xml, 'use_sim_time': True}],
                    remappings=remappings,
                ),
            ],
        ),

        TimerAction(
            period=9.0,
            actions=[
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_localization',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': ['map_server', 'amcl'],
                    }],
                ),
                Node(
                    package='nav2_lifecycle_manager',
                    executable='lifecycle_manager',
                    name='lifecycle_manager_navigation',
                    output='screen',
                    parameters=[{
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': ['controller_server', 'planner_server', 'recoveries_server', 'bt_navigator'],
                    }],
                ),
            ],
        ),

        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='courtyard_patrol_bot',
                    executable='face_greeter',
                    name='face_greeter',
                    output='screen',
                    parameters=[{'use_sim_time': True, 'match_threshold': 0.70}],
                ),
                Node(
                    package='courtyard_patrol_bot',
                    executable='cat_wanderer',
                    name='cat_wanderer',
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                ),
            ],
        ),

        TimerAction(
            period=8.0,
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
            period=16.0,
            actions=[
                Node(
                    package='courtyard_patrol_bot',
                    executable='yard_patrol',
                    name='yard_patrol',
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                    condition=IfCondition(use_patrol),
                ),
            ],
        ),
    ])

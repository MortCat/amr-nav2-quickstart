from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('amr_nav2_bringup')
    nav2_lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'route_server',
        'behavior_server',
        'velocity_smoother',
        'collision_monitor',
        'bt_navigator',
        'waypoint_follower',
    ]

    use_sim_time = LaunchConfiguration('use_sim_time')
    slam_params = LaunchConfiguration('slam_params')
    nav2_params = LaunchConfiguration('nav2_params')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    robot_description_file = LaunchConfiguration('robot_description_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('slam_params', default_value=PathJoinSubstitution([pkg, 'config', 'slam_toolbox.yaml'])),
        DeclareLaunchArgument('nav2_params', default_value=PathJoinSubstitution([pkg, 'config', 'nav2_params.yaml'])),
        DeclareLaunchArgument('autostart', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'robot_description_file',
            default_value=PathJoinSubstitution([pkg, 'config', 'amr_simple_robot.urdf']),
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=PathJoinSubstitution([pkg, 'config', 'amr_nav2_map_only.rviz']),
        ),

        # Odom child_frame_id fix (IsaacSim omits child_frame_id)
        Node(
            package='amr_nav2_bringup',
            executable='odom_child_frame_fix',
            name='odom_child_frame_fix',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'input_topic': '/odom',
                'output_topic': '/odometry/filtered',
                'frame_id': 'odom',
                'child_frame_id': 'base_link',
                'publish_tf': True,
            }],
        ),

        # Static TFs for sensors
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_sim_imu',
            output='screen',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'sim_imu'],
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_sim_lidar',
            output='screen',
            arguments=['0', '0', '0.27725', '0', '0', '0', 'base_link', 'sim_lidar'],
        ),

        # Publish URDF for RViz RobotModel (/robot_description)
        Node(
            package='amr_nav2_bringup',
            executable='robot_description_publisher',
            name='robot_description_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'description_topic': '/robot_description',
                'robot_description_file': robot_description_file,
                'publish_period_sec': 2.0,
            }],
        ),

        # SLAM Toolbox (map->odom)
        Node(
            package='slam_toolbox',
            executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_params, {'use_sim_time': use_sim_time}],
        ),

        # Activate slam_toolbox lifecycle
        Node(
            package='amr_nav2_bringup',
            executable='lifecycle_activator',
            name='slam_toolbox_activator',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'node_name': '/slam_toolbox',
                'activation_retries': 1,
                'timeout_sec': 10.0,
            }],
        ),

        # Nav2
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([pkg, 'launch', 'navigation_stack.launch.py'])
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': nav2_params,
                'autostart': LaunchConfiguration('autostart'),
            }.items()
        ),

        # Ensure Nav2 nodes are activated (fallback if lifecycle manager fails)
        Node(
            package='amr_nav2_bringup',
            executable='lifecycle_activator',
            name='nav2_activator',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'node_names': nav2_lifecycle_nodes,
                'startup_delay_sec': 3.0,
                'wait_timeout_sec': 12.0,
                'wait_for_publishers': ['/odometry/filtered', '/laser_scan'],
                'wait_for_tf': True,
                'tf_source_frame': 'odom',
                'tf_target_frame': 'base_link',
                'activation_retries': 3,
                'retry_delay_sec': 2.0,
            }],
        ),

        # Twist cmd_vel -> diff_wheel_cmd (Float64MultiArray)
        Node(
            package='amr_nav2_bringup',
            executable='cmd_vel_to_diff_wheel',
            name='cmd_vel_to_diff_wheel',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'cmd_vel_topic': '/cmd_vel',
                'diff_wheel_topic': '/diff_wheel_cmd',
                'wheel_separation_m': 0.55,
                'wheel_radius_m': 0.12,
                'output_unit': 'deg',
            }],
        ),

        # Optional: goal pose topic -> NavigateToPose action
        Node(
            package='amr_nav2_bringup',
            executable='goal_bridge',
            name='goal_bridge',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'goal_topic': '/goal_pose'}],
        ),

        GroupAction(
            condition=IfCondition(use_rviz),
            actions=[
                SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
                SetEnvironmentVariable('MESA_GL_VERSION_OVERRIDE', '3.3'),
                SetEnvironmentVariable('MESA_GLSL_VERSION_OVERRIDE', '330'),
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    output='screen',
                    arguments=['-d', rviz_config],
                    parameters=[{'use_sim_time': use_sim_time}],
                ),
            ],
        ),
    ])

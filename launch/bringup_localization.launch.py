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
    nav2_bringup = FindPackageShare('nav2_bringup')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    amcl_params = LaunchConfiguration('amcl_params')
    nav2_params = LaunchConfiguration('nav2_params')
    autostart = LaunchConfiguration('autostart')
    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config = LaunchConfiguration('rviz_config')
    robot_description_file = LaunchConfiguration('robot_description_file')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('amcl_params', default_value=PathJoinSubstitution([pkg, 'config', 'amcl.yaml'])),
        DeclareLaunchArgument('nav2_params', default_value=PathJoinSubstitution([pkg, 'config', 'nav2_params.yaml'])),
        DeclareLaunchArgument('autostart', default_value='true'),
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

        # Map server
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'yaml_filename': map_yaml}],
        ),

        # AMCL (map->odom)
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[amcl_params, {'use_sim_time': use_sim_time}],
        ),

        # Activate localization lifecycle nodes so /map is published to RViz
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': ['map_server', 'amcl'],
            }],
        ),

        # Nav2
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([nav2_bringup, 'launch', 'navigation_launch.py'])
            ),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': nav2_params,
                'autostart': autostart,
            }.items()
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

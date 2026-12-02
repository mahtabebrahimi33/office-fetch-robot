from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'marker_csv_path',
            description=(
                'Absolute path to aruco_marker_corners_world.csv '
                'from the office simulation.'
            ),
        ),

        Node(
            package='aruco_localization',
            executable='aruco_detector',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'marker_csv_path': LaunchConfiguration('marker_csv_path'),
            }],
        ),

        Node(
            package='aruco_localization',
            executable='ekf_localizer',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),

        Node(
            package='aruco_localization',
            executable='occupancy_mapper',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),

        Node(
            package='aruco_localization',
            executable='path_planner',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),

        Node(
            package='aruco_localization',
            executable='pure_pursuit',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),

        Node(
            package='aruco_localization',
            executable='search_controller',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),

        Node(
            package='object_detection',
            executable='color_detector',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ])

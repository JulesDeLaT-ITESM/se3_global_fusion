"""Offline DEMO: run the SE(3) fusion node against a replayed rosbag.

The bag player and Leg-KILO are launched separately (see scripts/run_demo.sh);
this launch file only brings up the filter with use_sim_time.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = 'se3_global_fusion'


def generate_launch_description():
    share = Path(get_package_share_directory(PKG))
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=str(share / 'config' / 'demo.yaml')),
        DeclareLaunchArgument('csv_dir', default_value=''),
        DeclareLaunchArgument('lio_topic', default_value='/Odometry'),
        DeclareLaunchArgument('lio_time_offset_s', default_value='0.0'),
        Node(
            package=PKG,
            executable='fusion_node',
            name=PKG,
            output='screen',
            parameters=[
                LaunchConfiguration('config_file'),
                {
                    'use_sim_time': True,
                    'csv_dir': LaunchConfiguration('csv_dir'),
                    'lio_topic': LaunchConfiguration('lio_topic'),
                    'lio_time_offset_s': ParameterValue(LaunchConfiguration('lio_time_offset_s'), value_type=float),
                },
            ],
        ),
    ])

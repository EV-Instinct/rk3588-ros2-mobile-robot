"""Isolated topics for CPU-only playback. Never bring up a chassis or publish TF."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    common = dict(package='instinct_mapping', namespace='bench', output='screen')
    return LaunchDescription([
        Node(**common, executable='laser_scan_cleaner_cpp', parameters=[{
            'input_scan_topic': '/bench/scan',
            'imu_topic': '/bench/imu',
            'output_scan_topic': '/bench/scan_filtered',
            'stamp_reference': 'first',
            'enable_deskew': True,
        }]),
        Node(**common, executable='instinct_odom_fusion_cpp'),
    ])

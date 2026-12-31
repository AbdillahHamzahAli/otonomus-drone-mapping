"""Menjelajah sendiri: pilot tanpa rute + explorer yang memilih tujuan."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def number(name):
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    camera = str(Path(get_package_share_directory('drone_mapping')) / 'config/camera.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('speed', default_value='2.0', description='m/s'),
        DeclareLaunchArgument('max_height', default_value='4.8', description='batas tinggi terbang, meter'),
        DeclareLaunchArgument('max_time', default_value='900.0', description='detik sebelum pulang walau belum selesai'),
        Node(package='drone_mapping', executable='pilot', output='screen', parameters=[{
            'use_sim_time': True, 'speed': number('speed'), 'yaw_rate': 0.9}]),
        Node(package='drone_mapping', executable='explorer', output='screen', parameters=[{
            'use_sim_time': True, 'camera': camera, 'max_height': number('max_height'), 'max_time': number('max_time')}]),
    ])

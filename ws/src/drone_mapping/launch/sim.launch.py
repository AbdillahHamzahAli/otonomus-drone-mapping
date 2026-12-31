"""Gazebo + PX4 SITL + jembatan ke ROS 2."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

from drone_mapping import drone
from drone_mapping.world import load_world

PROJECT = Path(os.environ.get('PROJECT_DIR', '/project'))
PX4_BUILD = Path(os.environ.get('PX4_BUILD', '/opt/PX4-Autopilot/build/px4_sitl_default'))

PX4_ENV = {
    'PX4_GZ_STANDALONE': '1',
    'PX4_GZ_MODELS': str(PROJECT / 'sim/models'),
    'PX4_SIM_MODEL': f'gz_{drone.MODEL}',
    'PX4_SYS_AUTOSTART': '4001',           # airframe x500
    'PX4_GZ_FOLLOW_OFFSET_X': '-1.8', 'PX4_GZ_FOLLOW_OFFSET_Y': '-1.0', 'PX4_GZ_FOLLOW_OFFSET_Z': '1.2',
    'PX4_PARAM_UXRCE_DDS_SYNCT': '0',      # timestamp PX4 = waktu simulasi, sama dengan gambar kamera
    'PX4_PARAM_NAV_DLL_ACT': '0',          # boleh terbang tanpa ground station
    'PX4_PARAM_SENS_GPS0_DELAY': '0',      # GPS simulasi tidak terlambat (bawaan PX4: 110 ms)
    'PX4_PARAM_COM_RCL_EXCEPT': '4',       # boleh offboard tanpa remote
}


# PX4 menyimpan parameter antar sesi, jadi setiap mode harus menulis semua nilainya, termasuk nilai bawaan
GPS_PARAMS = {
    'PX4_PARAM_EKF2_EV_CTRL': '0', 'PX4_PARAM_EKF2_HGT_REF': '1', 'PX4_PARAM_EKF2_GPS_CTRL': '7',
    'PX4_PARAM_EKF2_BARO_CTRL': '1', 'PX4_PARAM_EKF2_MAG_TYPE': '0',
    'PX4_PARAM_SYS_HAS_GPS': '1', 'PX4_PARAM_SYS_HAS_MAG': '1', 'PX4_PARAM_SYS_HAS_BARO': '1',
}
VIO_PARAMS = {
    'PX4_PARAM_EKF2_EV_CTRL': '15',        # posisi, ketinggian, kecepatan, dan yaw dari VIO
    'PX4_PARAM_EKF2_HGT_REF': '3',         # acuan ketinggian: vision
    'PX4_PARAM_EKF2_GPS_CTRL': '0', 'PX4_PARAM_EKF2_BARO_CTRL': '0', 'PX4_PARAM_EKF2_MAG_TYPE': '5',
    'PX4_PARAM_SYS_HAS_GPS': '0', 'PX4_PARAM_SYS_HAS_MAG': '0', 'PX4_PARAM_SYS_HAS_BARO': '0',
}
NAV_MODES = {
    'vio': VIO_PARAMS,      # bawaan: hanya kamera + IMU
    'shadow': GPS_PARAMS,   # hanya untuk menyetel VIO: terbang dengan GPS, VIO berdampingan untuk diukur
}


def vio_nodes(config):
    sim_time = {'use_sim_time': True}
    return [
        Node(package='drone_mapping', executable='vio_bridge', output='screen', parameters=[sim_time]),
        Node(package='ov_msckf', executable='run_subscribe_msckf', output='screen',
             parameters=[sim_time, {'config_path': str(config / 'openvins/estimator_config.yaml')}],
             remappings=[('odomimu', '/vio/odometry')]),
    ]


def setup(context):
    world = LaunchConfiguration('world').perform(context)
    nav = LaunchConfiguration('nav').perform(context)
    if nav not in NAV_MODES:
        raise ValueError(f'nav:={nav} tidak dikenal, pilihannya: {", ".join(NAV_MODES)}')
    headless = LaunchConfiguration('headless').perform(context).lower() in ('true', '1')
    config = Path(get_package_share_directory('drone_mapping')) / 'config'
    x, y = load_world(config / f'world_{world}.yaml').start

    drone.write_model(PROJECT / 'sim', yaml.safe_load((config / 'camera.yaml').read_text()))
    # Folder sendiri: parameter yang tersimpan hanya cocok untuk drone ini
    rootfs = Path.home() / f'px4_{drone.MODEL}'
    rootfs.mkdir(exist_ok=True)
    gazebo = ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '-v1', str(PROJECT / f'sim/worlds/{world}.sdf')],
                            output='screen', on_exit=Shutdown())
    px4 = ExecuteProcess(
        cmd=[str(PX4_BUILD / 'bin/px4'), '-d', '-w', str(rootfs), '-s', 'etc/init.d-posix/rcS',
             str(PX4_BUILD / 'etc')],
        additional_env={**PX4_ENV, **NAV_MODES[nav],
                        'PX4_GZ_WORLD': world, 'PX4_GZ_MODEL_POSE': f'{x},{y},0,0,0,0'},
        output='screen', on_exit=Shutdown())
    running = [gazebo, px4]
    if not headless:
        running.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v1'], output='log'))

    return [
        *running,
        ExecuteProcess(cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'], output='log'),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge', output='log',
             arguments=[
                 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                 '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                 '/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                 '/stereo/left@sensor_msgs/msg/Image[gz.msgs.Image',
                 '/stereo/right@sensor_msgs/msg/Image[gz.msgs.Image',
                 '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                 '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
             ]),
        *vio_nodes(config),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='gudang',
                              description='sim/worlds/<nama>.sdf dan config/world_<nama>.yaml'),
        DeclareLaunchArgument('nav', default_value='vio', description=' | '.join(NAV_MODES)),
        DeclareLaunchArgument('headless', default_value='false', description='true = tanpa jendela Gazebo'),
        OpaqueFunction(function=setup),
    ])

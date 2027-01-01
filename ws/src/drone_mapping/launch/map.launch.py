"""Peta 3D dengan RTAB-Map: posisi dari VIO (TF odom -> base_link), bentuk dari depth OAK-D, koreksi dari loop closure.

Koreksinya hanya masuk ke TF map -> odom. PX4 tetap terbang dengan VIO, supaya posisinya tidak pernah meloncat.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_mapping.camera import load_camera
from drone_mapping.drone import CAMERA_FRAME
from drone_mapping.geometry import matrix_to_quat

PROJECT = os.environ.get('PROJECT_DIR', '/project')

RTABMAP = {
    'Rtabmap/DetectionRate': '2',          # Hz
    'RGBD/LinearUpdate': '0.1', 'RGBD/AngularUpdate': '0.1',   # tidak menambah titik saat drone diam
    'RGBD/CreateOccupancyGrid': 'true',
    'Mem/UseOdomGravity': 'true',          # VIO tahu arah gravitasi, jadi peta tidak boleh miring
    # Rak-rak di gudang mirip: tolak loop closure yang sedikit cocoknya atau bertentangan dengan jalur VIO
    'Vis/MinInliers': '50', 'RGBD/OptimizeMaxError': '1.0',
    # Rak kembar bisa cocok di ratusan titik padahal salah tempat. Ini membuang yang bertentangan dengan jalur VIO
    'Optimizer/Robust': 'true',
    'Grid/3D': 'true', 'Grid/CellSize': '0.05',
    'Grid/RangeMax': '6.0',                # meter; depth OAK-D asli makin kasar di atas ini
}


def setup(context):
    config = Path(get_package_share_directory('drone_mapping')) / 'config'
    camera = load_camera(config / 'camera.yaml')
    database = Path(LaunchConfiguration('database').perform(context))
    database.parent.mkdir(parents=True, exist_ok=True)
    frames = {'use_sim_time': True, 'frame_id': 'base_link', 'odom_frame_id': 'odom', 'subscribe_rgbd': True,
              'subscribe_depth': False, 'subscribe_rgb': False, 'approx_sync': False}
    x, y, z = map(str, camera.offset)
    qw, qx, qy, qz = map(str, matrix_to_quat(camera.body_from_optical))
    nodes = [
        Node(package='tf2_ros', executable='static_transform_publisher', output='log', arguments=[
            '--x', x, '--y', y, '--z', z, '--qx', qx, '--qy', qy, '--qz', qz, '--qw', qw,
            '--frame-id', 'base_link', '--child-frame-id', CAMERA_FRAME]),
        Node(package='rtabmap_sync', executable='rgbd_sync', namespace='rtabmap', output='log',
             parameters=[{'use_sim_time': True, 'approx_sync': False}],
             remappings=[('rgb/image', '/camera/image'), ('depth/image', '/camera/depth_image'),
                         ('rgb/camera_info', '/camera/camera_info')]),
        Node(package='rtabmap_slam', executable='rtabmap', namespace='rtabmap', output='screen', arguments=['-d'],
             parameters=[{**frames, **RTABMAP, 'database_path': str(database), 'wait_for_transform': 0.3,
                          # Per ruas. Lebih kecil = VIO dianggap terlalu teliti, koreksi yang benar ikut dibuang
                          'odom_tf_linear_variance': 1e-3, 'odom_tf_angular_variance': 1e-4}]),
    ]
    if LaunchConfiguration('headless').perform(context).lower() not in ('true', '1'):
        nodes.append(Node(package='rtabmap_viz', executable='rtabmap_viz', namespace='rtabmap', output='log',
                          parameters=[{**frames, 'wait_for_transform': 1.0}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('database', default_value=f'{PROJECT}/runs/map/rtabmap.db',
                              description='peta lama di file ini ditimpa'),
        DeclareLaunchArgument('headless', default_value='false', description='true = tanpa jendela RTAB-Map'),
        OpaqueFunction(function=setup),
    ])

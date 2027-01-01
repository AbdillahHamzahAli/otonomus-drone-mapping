from pathlib import Path
import xml.etree.ElementTree as ET

from nav_msgs.msg import Odometry
import numpy as np
from px4_msgs.msg import SensorCombined
import pytest
import yaml

from drone_mapping.drone import model_sdf
from drone_mapping.camera import load_camera
from drone_mapping.geometry import matrix_to_quat, ned_enu, px4_quat_to_enu_matrix, quat_to_matrix, yaw_matrix
from drone_mapping.vio_bridge import heading, to_imu, to_px4, to_transform

CONFIG = Path(__file__).parents[1] / 'config'


def load_opencv_yaml(name):
    return yaml.safe_load((CONFIG / 'openvins' / name).read_text().replace('%YAML:1.0', ''))


@pytest.mark.parametrize('name, topic, side', [('cam0', '/stereo/left', 0.5), ('cam1', '/stereo/right', -0.5)])
def test_openvins_cameras_match_the_model(name, topic, side):
    params = yaml.safe_load((CONFIG / 'camera.yaml').read_text())
    camera, cam = load_camera(CONFIG / 'camera.yaml'), load_opencv_yaml('kalibr_imucam_chain.yaml')[name]
    T = np.array(cam['T_imu_cam'])
    assert np.allclose(T[:3, :3], camera.body_from_optical, atol=1e-5)
    assert np.allclose(T[:3, 3], camera.offset + [0, side * params['baseline'], 0])
    assert np.allclose(cam['intrinsics'], [camera.focal, camera.focal, 319.5, 239.5], atol=1e-3)
    assert cam['resolution'] == [camera.width, camera.height] and cam['rostopic'] == topic
    sensor = ET.fromstring(model_sdf(params)).find(f'.//sensor[topic="{topic}"]')
    assert float(sensor.findtext('pose').split()[1]) == pytest.approx(side * params['baseline'])


def test_openvins_does_not_skip_camera_frames():
    assert load_opencv_yaml('estimator_config.yaml')['track_frequency'] > 30


def test_imu_at_rest_points_up_in_flu():
    """Di FRD, akselerometer drone yang diam membaca -g pada sumbu bawah."""
    imu = to_imu(SensorCombined(timestamp=12_345_678, gyro_rad=[0.1, 0.2, 0.3], accelerometer_m_s2=[0.0, 0.0, -9.8]))
    assert np.isclose(imu.linear_acceleration.z, 9.8)
    w = imu.angular_velocity
    assert np.allclose([w.x, w.y, w.z], [0.1, -0.2, -0.3])
    assert (imu.header.stamp.sec, imu.header.stamp.nanosec) == (12, 345_678_000)


def vio_odometry(position, rotation, body_velocity, velocity_std=0.05):
    msg = Odometry()
    msg.header.stamp.sec, msg.header.stamp.nanosec = 12, 340_000_000
    p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
    p.x, p.y, p.z = map(float, position)
    q.w, q.x, q.y, q.z = map(float, matrix_to_quat(rotation))
    v.x, v.y, v.z = map(float, body_velocity)
    msg.pose.covariance = np.diag([0.01, 0.02, 0.03, 1e-4, 1e-4, 1e-4]).ravel().tolist()
    msg.twist.covariance = (np.eye(6) * velocity_std ** 2).ravel().tolist()
    return msg


def test_vio_pose_survives_the_trip_to_px4():
    rotation = yaw_matrix(0.7) @ np.array([[1, 0, 0], [0, 0.96, -0.28], [0, 0.28, 0.96]])
    out = to_px4(vio_odometry([3, -2, 1.5], rotation, [4, 1, -0.5]))
    assert np.allclose(ned_enu(out.position), [3, -2, 1.5])
    assert np.allclose(px4_quat_to_enu_matrix(out.q), rotation, atol=1e-6)
    assert np.allclose(out.velocity, [4, -1, 0.5])
    assert np.allclose(out.position_variance, [0.02, 0.01, 0.03])   # utara, timur, bawah
    assert out.timestamp_sample == 12_340_000


def test_lost_vio_is_not_sent_to_px4():
    assert to_px4(vio_odometry([0, 0, 1], np.eye(3), [0, 0, 0], velocity_std=2.0)) is None
    assert to_px4(vio_odometry([float('nan'), 0, 1], np.eye(3), [0, 0, 0])) is None


def test_start_heading_becomes_east():
    """OpenVINS pernah mulai dengan yaw -90 derajat; bagi PX4 drone tetap harus mulai menghadap +x."""
    start = heading(vio_odometry([0, 0, 0], yaw_matrix(-np.pi / 2), [0, 0, 0]))
    out = to_px4(vio_odometry([0, -5, 1], yaw_matrix(-np.pi / 2), [2, 0, 0]), start)   # 5 m ke depan
    assert np.allclose(ned_enu(out.position), [5, 0, 1], atol=1e-6)
    assert np.allclose(px4_quat_to_enu_matrix(out.q), np.eye(3), atol=1e-6)


def test_map_and_px4_get_the_same_pose():
    rotation = yaw_matrix(0.7) @ np.array([[1, 0, 0], [0, 0.96, -0.28], [0, 0.28, 0.96]])
    msg = vio_odometry([3, -2, 1.5], rotation, [4, 1, -0.5])
    px4, tf = to_px4(msg, 0.4), to_transform(msg, 0.4).transform
    assert np.allclose(ned_enu(px4.position), [tf.translation.x, tf.translation.y, tf.translation.z], atol=1e-6)
    q = tf.rotation
    assert np.allclose(px4_quat_to_enu_matrix(px4.q), quat_to_matrix([q.w, q.x, q.y, q.z]), atol=1e-6)


def test_ground_truth_does_not_reach_px4():
    """GZBridge meneruskan /model/<nama>/odometry_with_covariance ke EKF2 sebagai external vision."""
    model = ET.fromstring(model_sdf(yaml.safe_load((CONFIG / 'camera.yaml').read_text())))
    for plugin in model.iterfind('.//plugin[@name="gz::sim::systems::OdometryPublisher"]'):
        topic = plugin.findtext('odom_covariance_topic')
        assert topic and not topic.endswith('/odometry_with_covariance')


def test_camera_link_has_no_duplicate_names():
    """Gazebo crash kalau visual dan sensor di satu link bernama sama."""
    model = ET.fromstring(model_sdf(yaml.safe_load((CONFIG / 'camera.yaml').read_text())))
    names = [child.get('name') for child in model.find('.//link[@name="camera_link"]') if child.get('name')]
    assert len(names) == len(set(names))

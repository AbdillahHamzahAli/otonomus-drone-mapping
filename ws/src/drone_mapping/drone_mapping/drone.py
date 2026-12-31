"""Drone pemetaan: x500 bawaan PX4 dengan kamera stereo-depth OAK-D Lite di depan.

Badan, motor, dan sensornya milik PX4 (model x500, airframe 4001). Di sini hanya kamera dan posisi asli yang ditambahkan.
"""
import math

MODEL = 'x500_oakd'
BASE_HEIGHT = 0.24         # tinggi base_link dari tanah saat drone mendarat

# Dari segala arah hadap, termasuk baling-baling
BODY_HALF_WIDTH = math.hypot(0.174, 0.174) + 0.14
BODY_HALF_HEIGHT = 0.24

CAMERA_FRAME = 'camera_optical'   # frame gambar warna dan depth: z ke depan, x ke kanan, y ke bawah

# Letak lensa pada model 3D OAK-D Lite
LENS = (0.01233, -0.03, 0.01878)


def _stereo_camera(name, y, camera):
    """Kamera abu-abu untuk VIO, seperti OV7251 pada OAK-D Lite."""
    return f'''
      <sensor name="stereo_{name}" type="camera">
        <pose>0 {y} 0 0 0 0</pose>
        <topic>/stereo/{name}</topic>
        <always_on>1</always_on>
        <update_rate>30</update_rate>
        <camera>
          <horizontal_fov>{camera['hfov']}</horizontal_fov>
          <image><width>{camera['width']}</width><height>{camera['height']}</height><format>L8</format></image>
          <clip><near>0.05</near><far>100</far></clip>
        </camera>
      </sensor>'''


def model_sdf(camera):
    """camera = isi config/camera.yaml. Gambar warna dan depth sejajar piksel demi piksel, seperti keluaran OAK-D."""
    x, y, z = camera['position']
    lx, ly, lz = LENS
    return f'''<?xml version="1.0" encoding="UTF-8"?>
<!-- Dibuat oleh drone.py. Jangan diedit langsung. -->
<sdf version="1.9">
  <model name="{MODEL}">
    <include merge="true"><uri>model://x500</uri></include>
    <link name="camera_link">
      <pose relative_to="base_link">{x} {y} {z} 0 {-camera['pitch_up']} 0</pose>
      <inertial>
        <mass>0.061</mass>
        <inertia><ixx>4.608e-05</ixx><iyy>5.542e-06</iyy><izz>4.365e-05</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <visual name="housing">
        <pose>{-lx} {-ly} {-lz} 0 0 0</pose>
        <geometry><mesh><uri>model://OakD-Lite/meshes/OakDLite.dae</uri></mesh></geometry>
      </visual>
      <sensor name="oakd" type="rgbd_camera">
        <topic>/camera</topic>
        <gz_frame_id>{CAMERA_FRAME}</gz_frame_id>
        <always_on>1</always_on>
        <update_rate>30</update_rate>
        <camera>
          <horizontal_fov>{camera['hfov']}</horizontal_fov>
          <image><width>{camera['width']}</width><height>{camera['height']}</height></image>
          <clip><near>0.05</near><far>100</far></clip>
          <depth_camera><clip><near>{camera['depth_min']}</near><far>{camera['depth_max']}</far></clip></depth_camera>
        </camera>
      </sensor>{_stereo_camera('left', camera['baseline'] / 2, camera)}{_stereo_camera('right', -camera['baseline'] / 2, camera)}
    </link>
    <joint name="camera_joint" type="fixed"><parent>base_link</parent><child>camera_link</child></joint>
    <!-- Posisi asli untuk mengukur galat. Tidak dipakai oleh sistem terbang. -->
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <dimensions>3</dimensions>
      <odom_publish_frequency>100</odom_publish_frequency>
      <odom_topic>/ground_truth</odom_topic>
      <!-- Jangan dihapus: topik bawaannya dibaca PX4 sebagai external vision, jadi posisi asli bocor ke EKF2 -->
      <odom_covariance_topic>/ground_truth_covariance</odom_covariance_topic>
      <odom_frame>world</odom_frame>
      <robot_base_frame>{MODEL}</robot_base_frame>
    </plugin>
  </model>
</sdf>
'''


def write_model(sim_dir, camera):
    folder = sim_dir / 'models' / MODEL
    folder.mkdir(parents=True, exist_ok=True)
    (folder / 'model.sdf').write_text(model_sdf(camera))
    (folder / 'model.config').write_text(
        f'<?xml version="1.0"?>\n<model><name>{MODEL}</name><version>1.0</version>'
        f'<sdf version="1.9">model.sdf</sdf><description>x500 dengan OAK-D Lite</description></model>\n')

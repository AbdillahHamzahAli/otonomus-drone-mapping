"""Menjelajah gedung yang belum dikenal: membuat peta kotak dari depth, memilih tujuan, dan mengirim jalur ke pilot."""
import math

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

from .camera import load_camera
from .drone import BASE_HEIGHT
from .explore import Planner, path_blocked
from .geometry import quat_to_matrix
from .messages import LATCHED
from .voxel_map import SIZE, VoxelMap

PIXEL_STEP = 8          # satu sinar tiap 8 piksel, sekitar 11 cm pada jarak 6 m
START_RADIUS = 1.2      # meter di sekitar titik lepas landas yang dianggap kosong; pastikan memang kosong
IMAGE_TIMEOUT = 0.5     # detik menunggu posisi VIO untuk sebuah gambar


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer')
        self.camera = load_camera(self.declare_parameter('camera', '').value)
        self.heights = (self.declare_parameter('min_height', 1.0).value, self.declare_parameter('max_height', 4.8).value)
        self.max_time = self.declare_parameter('max_time', 900.0).value
        u, v = np.meshgrid(np.arange(PIXEL_STEP // 2, self.camera.width, PIXEL_STEP),
                           np.arange(PIXEL_STEP // 2, self.camera.height, PIXEL_STEP))
        self.pixels = (v.ravel(), u.ravel())
        self.rays = np.column_stack([(u.ravel() - self.camera.width / 2) / self.camera.focal,
                                     (v.ravel() - self.camera.height / 2) / self.camera.focal, np.ones(u.size)])

        self.voxels = VoxelMap()
        self.image = None
        self.home = None
        self.path = None            # titik rapat sepanjang jalur yang sedang diterbangi
        self.ready = False          # pilot melayang dan menunggu jalur
        self.look_around = [2 * math.pi / 3, -2 * math.pi / 3, 0.0]    # putaran pertama, arah hadap
        self.returning = False
        self.goals = 0
        self.started = None
        self.empty_plans = 0

        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_subscription(Image, '/camera/depth_image', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(String, 'pilot_state', self.on_state, LATCHED)
        self.path_pub = self.create_publisher(Path, 'explore/path', 10)
        self.finished_pub = self.create_publisher(Empty, 'explore/finished', 10)
        self.create_timer(0.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_state(self, msg):
        if msg.data == 'HOVER':
            self.ready, self.path = True, None

    def on_depth(self, msg):
        if self.image is None:
            self.image = msg

    def pose(self, stamp):
        """Posisi dan rotasi base_link di odom, atau None kalau belum ada."""
        try:
            t = self.tf.lookup_transform('odom', 'base_link', stamp).transform
        except TransformException:
            return None
        q = t.rotation
        return np.array([t.translation.x, t.translation.y, t.translation.z]), quat_to_matrix([q.w, q.x, q.y, q.z])

    # --- Peta ---

    def integrate(self):
        if self.image is None:
            return
        msg, stamp = self.image, Time.from_msg(self.image.header.stamp)
        pose = self.pose(stamp)
        if pose is None:
            if self.now() - stamp.nanoseconds * 1e-9 > IMAGE_TIMEOUT:
                self.image = None
            return
        self.image = None
        depth = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.width)[self.pixels].astype(float)
        origin, rotation = self.camera.pose_in_world(*pose)
        self.voxels.integrate(origin, self.rays @ rotation.T, depth)

    # --- Alur ---

    def tick(self):
        self.integrate()
        pose = self.pose(Time())
        if pose is None:
            return
        position, rotation = pose
        if self.path is not None and path_blocked(self.voxels, self.path, position):
            self.get_logger().warning('jalur terhalang, berhenti dan merencanakan ulang')
            self.path = None
            self.path_pub.publish(Path())
        elif self.ready:
            self.next_goal(position, math.atan2(rotation[1, 0], rotation[0, 0]))

    def next_goal(self, position, yaw):
        if self.home is None:
            self.home, self.started = position, self.now()
            self.voxels.mark_free(position, START_RADIUS, -BASE_HEIGHT, position[2] + 0.8)
        if self.look_around:
            self.send([position, position], self.look_around.pop(0))
            return
        planner = Planner(self.voxels, position, self.heights, seed=self.goals + self.empty_plans)
        if not self.returning:
            elapsed = self.now() - self.started
            view = planner.best_view(yaw) if elapsed < self.max_time else None
            if view is not None:
                self.goals, self.empty_plans = self.goals + 1, 0
                known = np.count_nonzero(self.voxels.known) * SIZE ** 3
                x, y, z = view.path[-1]
                self.get_logger().info(f'tujuan {self.goals}: ({x:.1f}, {y:.1f}, {z:.1f}), ruang baru {view.gain:.0f} m3, '
                                       f'dikenal {known:.0f} m3, waktu {elapsed:.0f} s')
                self.send(view.path, view.yaw)
                return
            self.empty_plans += 1
            if self.empty_plans < 3 and elapsed < self.max_time:
                return      # calon tujuan diambil acak, jadi coba lagi sebelum menyimpulkan selesai
            result = 'JELAJAH SELESAI' if elapsed < self.max_time else 'JELAJAH BELUM SELESAI, waktu habis'
            self.get_logger().info(f'{result}: {self.goals} tujuan, {elapsed:.0f} s, pulang')
            self.returning = True
        path = planner.path_near(self.home)
        if path is None or np.linalg.norm(position - path[-1]) < 0.5:
            self.ready = False
            self.finished_pub.publish(Empty())
        else:
            self.send(path, 0.0)

    def send(self, path, yaw):
        """path[0] adalah posisi sekarang dan tidak dikirim."""
        self.ready = False
        msg = Path()
        msg.header.frame_id, msg.header.stamp = 'odom', self.get_clock().now().to_msg()
        for point in path[1:]:
            pose = PoseStamped(header=msg.header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, point)
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            msg.poses.append(pose)
        self.path = np.concatenate([np.linspace(a, b, int(np.linalg.norm(b - a) / SIZE) + 2) for a, b in zip(path, path[1:])])
        self.path_pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(Explorer())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

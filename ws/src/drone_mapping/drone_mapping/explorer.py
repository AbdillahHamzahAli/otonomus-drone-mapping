"""Menjelajah gedung yang belum dikenal: membuat peta kotak dari depth, memilih tujuan, dan mengirim jalur ke pilot.

Kalau RTAB-Map berjalan, petanya disusun ulang setiap kali RTAB-Map mengoreksi drift. Tanpa RTAB-Map, drift dibiarkan.
"""
from concurrent.futures import ProcessPoolExecutor
import math
import multiprocessing
import os
import signal

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import Info, MapGraph
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

from .camera import load_camera
from .drone import BASE_HEIGHT
from .explore import Planner, path_blocked
from .geometry import quat_to_matrix
from .memory import add_frames, Correction, Frame, Memory, rebuild
from .messages import LATCHED
from .voxel_map import SIZE, VoxelMap

PIXEL_STEP = 8          # satu sinar tiap 8 piksel, sekitar 11 cm pada jarak 6 m
START_RADIUS = 1.2      # meter di sekitar titik lepas landas yang dianggap kosong; pastikan memang kosong
IMAGE_TIMEOUT = 0.5     # detik menunggu posisi VIO untuk sebuah gambar
MIN_SHIFT = 0.1         # meter; koreksi yang menggeser peta kurang dari ini diabaikan (setengah kotak)


def prepare_worker():
    """Proses penyusun peta: mengalah pada kendali terbang, dan ikut berhenti bersama induknya, bukan karena Ctrl+C."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    os.nice(5)


class Explorer(Node):
    def __init__(self):
        super().__init__('explorer')
        self.camera = load_camera(self.declare_parameter('camera', '').value)
        self.heights = (self.declare_parameter('min_height', 1.0).value, self.declare_parameter('max_height', 4.8).value)
        self.max_time = self.declare_parameter('max_time', 900.0).value
        u, v = np.meshgrid(np.arange(PIXEL_STEP // 2, self.camera.width, PIXEL_STEP),
                           np.arange(PIXEL_STEP // 2, self.camera.height, PIXEL_STEP))
        self.pixels = (v.ravel(), u.ravel())
        self.rays = np.column_stack([(u.ravel() - self.camera.center[0]) / self.camera.focal,
                                     (v.ravel() - self.camera.center[1]) / self.camera.focal, np.ones(u.size)])

        self.voxels = VoxelMap()
        self.memory = Memory()
        self.nodes = {}             # titik graf RTAB-Map: id -> (stamp, posisi, rotasi) di odom
        self.correction = None      # koreksi terbaru yang belum diperiksa
        self.rebuild = None         # (future, koreksi, jumlah gambar, geseran, waktu mulai) selama peta disusun ulang
        # Proses lain, bukan thread: thread berebut waktu dengan pengecekan jalur
        self.worker = ProcessPoolExecutor(1, multiprocessing.get_context('spawn'), prepare_worker)
        self.image = None
        self.home = None
        self.takeoff = None         # (stamp, posisi) saat mulai, sebelum dikoreksi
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
        self.create_subscription(Info, '/rtabmap/info', self.on_node, 10)
        self.create_subscription(MapGraph, '/rtabmap/mapGraph', self.on_graph, 10)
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
        self.memory.add(Frame(stamp.nanoseconds * 1e-9, origin, rotation, depth.astype(np.float32)))

    # --- Koreksi drift dari RTAB-Map ---

    def on_node(self, msg):
        """Titik baru di graf: ingat posisinya menurut VIO."""
        stamp = Time.from_msg(msg.header.stamp)
        pose = self.pose(stamp)
        if pose is not None:
            self.nodes[msg.ref_id] = (stamp.nanoseconds * 1e-9, *pose)

    def on_graph(self, msg):
        poses = np.array([[p.position.x, p.position.y, p.position.z,
                           p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w] for p in msg.poses])
        if not len(poses):
            return
        t, q = msg.map_to_odom.translation, msg.map_to_odom.rotation
        optimized = dict(zip(msg.poses_id, zip(poses[:, :3], Rotation.from_quat(poses[:, 3:]).as_matrix())))
        self.correction = Correction.from_graph(optimized, self.nodes, (np.array([t.x, t.y, t.z]),
                                                                        quat_to_matrix([q.w, q.x, q.y, q.z])))

    def takeoff_space(self, correction):
        """Argumen mark_free untuk ruang di sekitar titik lepas landas."""
        stamp, position = self.takeoff
        center = correction.apply(stamp, position)
        return center, START_RADIUS, center[2] - position[2] - BASE_HEIGHT, center[2] + 0.8

    def correct(self):
        """Susun ulang peta di latar belakang, lalu tukar setelah selesai."""
        if self.rebuild is None:
            correction, self.correction = self.correction, None
            if correction is None or self.takeoff is None:
                return
            shift = self.memory.shift(correction)
            if shift > MIN_SHIFT:
                frames = list(self.memory.frames)
                future = self.worker.submit(rebuild, self.rays, frames, correction, self.takeoff_space(correction))
                self.rebuild = future, correction, len(frames), shift, self.now()
        elif self.rebuild[0].done():
            future, correction, count, shift, started = self.rebuild
            voxels, self.rebuild = future.result(), None
            add_frames(voxels, self.rays, self.memory.frames[count:], correction)   # yang dilihat selama menyusun ulang
            self.voxels, self.memory.correction = voxels, correction
            self.home = correction.apply(*self.takeoff)
            self.get_logger().info(f'peta dikoreksi: {count} gambar, geseran sampai {shift:.2f} m, '
                                   f'titik awal bergeser {np.linalg.norm(self.home - self.takeoff[1]):.2f} m, '
                                   f'{self.now() - started:.1f} s')

    # --- Alur ---

    def tick(self):
        self.integrate()
        self.correct()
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
            self.takeoff = self.started, position
            self.voxels.mark_free(*self.takeoff_space(Correction()))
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

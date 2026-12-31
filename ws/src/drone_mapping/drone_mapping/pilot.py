"""Terbang mengikuti rute: arm, lepas landas, berhenti di tiap titik, mendarat. Mengirim setpoint offboard ke PX4."""
import math

import numpy as np
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLandDetected,
                          VehicleLocalPosition, VehicleStatus)
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .geometry import ned_enu, wrap, yaw_ned_enu
from .messages import LATCHED, PX4_QOS, px4_topic
from .planner import plan_to_point
from .world import load_world

RATE = 50.0
YAW_RATE = 0.6           # rad/s; menoleh pelan supaya VIO tidak kehilangan titik acuan
POSITION_TIMEOUT = 0.3   # detik tanpa posisi valid sebelum penerbangan dihentikan
ARRIVED = 0.3            # meter


class Pilot(Node):
    def __init__(self):
        super().__init__('pilot')
        self.speed = self.declare_parameter('speed', 2.0).value
        # Drone butuh waktu untuk miring, jadi percepatan dikirim sedikit lebih awal
        self.lead = self.declare_parameter('accel_lead', 0.2).value
        self.route = load_world(self.declare_parameter('world', '').value).local_route

        self.pos = self.vel = None
        self.pos_time = 0.0
        self.yaw_measured = 0.0
        self.status = None
        self.landed = True

        self.state = 'WAIT'
        self.ref_pos = self.ref_vel = self.ref_acc = self.lead_acc = np.zeros(3)
        self.yaw = self.yaw_rate = 0.0
        self.traj = None
        self.traj_start = 0.0
        self.leg = 0
        self.last_request = -10.0
        self.ticks = 0

        self.create_subscription(VehicleLocalPosition, px4_topic('out', 'vehicle_local_position', VehicleLocalPosition),
                                 self.on_position, PX4_QOS)
        self.create_subscription(VehicleStatus, px4_topic('out', 'vehicle_status', VehicleStatus),
                                 lambda m: setattr(self, 'status', m), PX4_QOS)
        self.create_subscription(VehicleLandDetected, px4_topic('out', 'vehicle_land_detected', VehicleLandDetected),
                                 lambda m: setattr(self, 'landed', m.landed), PX4_QOS)

        self.mode_pub = self.create_publisher(OffboardControlMode,
                                              px4_topic('in', 'offboard_control_mode', OffboardControlMode), 10)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint,
                                                  px4_topic('in', 'trajectory_setpoint', TrajectorySetpoint), 10)
        self.command_pub = self.create_publisher(VehicleCommand, px4_topic('in', 'vehicle_command', VehicleCommand), 10)
        self.state_pub = self.create_publisher(String, 'pilot_state', LATCHED)
        self.set_state('WAIT')
        self.create_timer(1.0 / RATE, self.tick)

    # --- PX4 ---

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_position(self, msg):
        # Saat dead_reckoning, PX4 masih menyebut posisinya valid selama 5 detik padahal hanya menebak dari IMU
        if not (msg.xy_valid and msg.z_valid and msg.v_xy_valid) or msg.dead_reckoning:
            return
        self.pos, self.vel = ned_enu([msg.x, msg.y, msg.z]), ned_enu([msg.vx, msg.vy, msg.vz])
        self.yaw_measured = yaw_ned_enu(msg.heading)
        self.pos_time = self.now()

    @property
    def offboard(self):
        return self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def command(self, command, **params):
        msg = VehicleCommand(command=command, target_system=1, target_component=1, source_system=1,
                             source_component=1, from_external=True)
        for key, value in params.items():
            setattr(msg, key, float(value))
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        self.command_pub.publish(msg)

    def send_setpoint(self):
        stamp = self.get_clock().now().nanoseconds // 1000
        self.mode_pub.publish(OffboardControlMode(timestamp=stamp, position=True, velocity=True, acceleration=True))
        msg = TrajectorySetpoint(timestamp=stamp, yaw=float(yaw_ned_enu(self.yaw)),
                                 yawspeed=float(-self.yaw_rate))
        msg.position = ned_enu(self.ref_pos).astype(np.float32)
        msg.velocity = ned_enu(self.ref_vel).astype(np.float32)
        msg.acceleration = ned_enu(self.lead_acc).astype(np.float32)
        msg.jerk = np.full(3, np.nan, dtype=np.float32)
        self.setpoint_pub.publish(msg)

    # --- Alur ---

    def set_state(self, state):
        self.state = state
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f'status: {state}')

    def tick(self):
        if self.pos is None or self.status is None:
            return
        if self.state in ('TAKEOFF', 'ROUTE') and self.now() - self.pos_time > POSITION_TIMEOUT:
            self.get_logger().error('posisi hilang, mendarat')
            self.land()
        previous_yaw = self.yaw
        getattr(self, f'do_{self.state.lower()}')()
        self.yaw_rate += 0.3 * (wrap(self.yaw - previous_yaw) * RATE - self.yaw_rate)
        # Saat PX4 mendarat sendiri, setpoint dari sini melawannya: drone tertahan di dekat lantai lalu naik lagi
        if self.state in ('WAIT', 'TAKEOFF', 'ROUTE') or self.state == 'LAND' and self.offboard:
            self.send_setpoint()

    def do_wait(self):
        """Kirim setpoint dulu, lalu minta offboard dan arm sampai PX4 menerima."""
        self.ref_pos, self.yaw = self.pos.copy(), self.yaw_measured
        self.ticks += 1
        if self.ticks < RATE:
            return
        armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if self.offboard and armed:
            first = self.route[0]
            self.start(plan_to_point(self.pos, np.zeros(3), np.zeros(3),
                                     [self.pos[0], self.pos[1], first[2]], speed=self.speed))
            self.set_state('TAKEOFF')
        elif self.now() - self.last_request > 1.0:
            self.last_request = self.now()
            if not self.offboard:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1, param2=6)
            else:
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1)

    def do_takeoff(self):
        if self.follow() and self.arrived():
            self.set_state('ROUTE')

    def do_route(self):
        """Tiap ruas: hadapkan kamera ke titik berikutnya, terbang ke sana, berhenti."""
        if self.traj is not None:
            if self.follow() and self.arrived():
                self.traj = None
                self.get_logger().info(f'titik {self.leg + 1}/{len(self.route)} tercapai')
                self.leg += 1
            return
        if self.leg == len(self.route):
            self.land()
            return
        target = self.route[self.leg]
        offset = target - self.ref_pos
        if np.linalg.norm(offset[:2]) < 0.5 or self.turn_to(math.atan2(offset[1], offset[0])):
            self.start(plan_to_point(self.ref_pos, np.zeros(3), np.zeros(3), target, self.speed))

    def land(self):
        self.ref_vel = self.ref_acc = self.lead_acc = np.zeros(3)
        self.last_request = -10.0
        self.set_state('LAND')

    def do_land(self):
        if self.landed or self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.set_state('DONE')
        elif self.offboard and self.now() - self.last_request > 1.0:
            self.last_request = self.now()
            self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def do_done(self):
        pass

    # --- Lintasan ---

    def start(self, traj):
        self.traj, self.traj_start = traj, self.now()

    def follow(self):
        """Majukan titik acuan. True jika lintasan sudah habis."""
        t = self.now() - self.traj_start
        self.ref_pos, self.ref_vel, self.ref_acc = self.traj.sample(t)
        self.lead_acc = self.traj.sample(t + self.lead)[2]
        if t >= self.traj.duration:
            self.ref_vel = self.ref_acc = self.lead_acc = np.zeros(3)
            return True
        return False

    def arrived(self):
        return np.linalg.norm(self.pos - self.ref_pos) < ARRIVED

    def turn_to(self, target):
        """True jika sudah menghadap `target`."""
        error = wrap(target - self.yaw)
        self.yaw = wrap(self.yaw + np.clip(error, -YAW_RATE / RATE, YAW_RATE / RATE))
        return abs(error) < 0.01 and abs(wrap(self.yaw_measured - target)) < 0.1


def main():
    rclpy.init()
    try:
        rclpy.spin(Pilot())
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

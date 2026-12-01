"""Nodul MPC neliniar cu model dinamic (faza 3): odometrie -> stare -> referință -> acados -> /drive.

    ros2 launch mpcc spielberg_nmpc_launch.py
"""
import math
import os
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from visualization_msgs.msg import Marker

from mpcc.dynamic_model import F1TENTH, FULLSCALE
from mpcc.nmpc_ocp import NY, NY_E, build_solver
from mpcc.track import Track, load_xy, speed_profile

TRACKS = {'spielberg': 'Spielberg_raceline_safe_0.6.csv', 'levine': 'levine_centerline.csv'}

# câștigurile regulatorului P de viteză din simulator (a = k·(v_cmd − v)), vezi dynamic_models/utils.py
K_ACCEL = 4.755
K_BRAKE = 19.02
# regulatorul de direcție din simulator: v_delta = clip(K_STEER·(delta_cmd − delta), ±SV_MAX)
K_STEER = 38.2
SV_MAX = 3.2
# sub viteza asta modelul dinamic nu e definit (termenii 1/v); starea dată solverului e ridicată la ea
V_MODEL_MIN = 1.0
# pornirea de pe loc: drept, cu viteza-țintă LAUNCH_SPEED, până trece de V_LAUNCH; apoi preia MPC-ul
V_LAUNCH = 1.5
LAUNCH_SPEED = 3.0


class NMPC(Node):
    def __init__(self):
        super().__init__('nmpc_node')
        defaults = {
            'track': 'spielberg', 'vehicle': 'f1tenth',
            # profilul de viteză (ca în Lab 7)
            'vmax': 8.0, 'vmin': 3.0, 'a_lat': 6.0, 'a_brake': 3.0, 'a_acc': 3.0,
            # orizontul
            'N': 20, 'tf': 1.0,
            # ponderile costului
            'w_xy': 10.0, 'w_psi': 5.0, 'w_v': 2.0, 'w_v_delta': 1.0, 'w_a': 0.1,
            # limitele
            'a_max': 6.0, 'a_min': -6.0,
            # cum se trimite viteza: 'inverse' = v + a/k (simulatorul face exact a); 'predicted' = v prezis la pasul 1
            'speed_mode': 'inverse',
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value  # noqa: E731

        # traseul și profilul de viteză
        path = os.path.join(get_package_share_directory('mpcc'), 'waypoints', TRACKS[p('track')])
        xy = load_xy(path)
        v = speed_profile(xy, p('vmax'), p('vmin'), p('a_lat'), p('a_brake'), p('a_acc'))
        self.track = Track(xy, v)
        self.a_acc = p('a_acc')
        self.speed_mode = p('speed_mode')
        self.get_logger().info(f'{p("track")}: {len(xy)} puncte, {self.track.length:.1f} m, v {v.min():.1f}..{v.max():.1f} m/s')

        # solverul (prima pornire compilează codul C, durează câteva secunde)
        self.N = int(p('N'))
        self.dt = p('tf') / self.N
        weights = {'xy': p('w_xy'), 'psi': p('w_psi'), 'v': p('w_v'), 'v_delta': p('w_v_delta'), 'a': p('w_a')}
        limits = {'a_max': p('a_max'), 'a_min': p('a_min')}
        params = FULLSCALE if p('vehicle') == 'fullscale' else F1TENTH
        t0 = time.time()
        self.solver = build_solver(params, self.N, p('tf'), weights, limits)
        self.get_logger().info(f'solver acados gata în {time.time() - t0:.1f} s (N={self.N}, pas {self.dt * 1000:.0f} ms)')

        self.delta_cmd = 0.0  # ultimul unghi trimis
        self.delta_est = 0.0  # unghiul estimat al roților (vezi odom_callback)
        self.last_time = None
        self.initialized = False
        self.launched = False
        self.psi_prev = None
        self.solve_times = []
        self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.marker_pub = self.create_publisher(Marker, '/nmpc/markers', 10)
        self.path_marker = self.line_marker(0, np.append(xy[:, 0], xy[0, 0]), np.append(xy[:, 1], xy[0, 1]), 0.0, 0.6, 1.0)
        self.create_timer(1.0, self.publish_path)
        self.create_timer(2.0, self.log_timing)

    def odom_callback(self, msg):
        # starea x = [X, Y, delta, v, psi, r, beta]
        q = msg.pose.pose.orientation
        psi = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # orientarea continuă: fără saltul de 2π la ±π, altfel soluția precedentă (de la care pornește acados)
        # și starea nouă diferă cu 2π și predicția face o buclă completă
        if self.psi_prev is not None:
            psi = self.psi_prev + math.atan2(math.sin(psi - self.psi_prev), math.cos(psi - self.psi_prev))
        self.psi_prev = psi
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        v = math.hypot(vx, vy)
        r = msg.twist.twist.angular.z
        beta = math.atan2(vy, vx) if v > V_MODEL_MIN else 0.0
        X = msg.pose.pose.position.x
        Y = msg.pose.pose.position.y

        # unghiul roților nu e în odometrie: îl estimăm simulând regulatorul de direcție pe timpul real scurs
        # de la mesajul trecut (mesajele vin des, la câteva ms, nu la pasul de 50 ms al orizontului)
        now = time.perf_counter()
        dt_real = min(now - self.last_time, 0.1) if self.last_time is not None else 0.0
        self.last_time = now
        steps = max(1, int(dt_real / 0.001))
        for _ in range(steps):
            sv = np.clip(K_STEER * (self.delta_cmd - self.delta_est), -SV_MAX, SV_MAX)
            self.delta_est += sv * dt_real / steps

        # pornirea de pe loc ("launch control"): sub V_LAUNCH modelul dinamic nu e valid (1/v), deci mergem
        # drept, cu viteză-țintă fixă, fără MPC; peste ea preia MPC-ul, cu ghicirea inițială pusă din nou
        if v < V_LAUNCH and not self.launched:
            self.delta_cmd = 0.0
            self.initialized = False
            self.publish_drive(0.0, LAUNCH_SPEED)
            return
        self.launched = True

        x0 = np.array([X, Y, self.delta_est, max(v, V_MODEL_MIN), psi, r, beta])

        # referința pe orizont
        rx, ry, rpsi, rv = self.track.reference(X, Y, psi, v, self.N, self.dt, self.a_acc)
        for k in range(self.N):
            self.solver.set(k, 'yref', np.array([rx[k], ry[k], rpsi[k], rv[k], 0.0, 0.0]))
        self.solver.set(self.N, 'yref', np.array([rx[self.N], ry[self.N], rpsi[self.N], rv[self.N]]))

        # ghicirea inițială: implicit acados pornește din x = 0, adică v = 0, unde modelul (termenii 1/v)
        # nu e definit și solverul se blochează; o punem pe starea curentă, cu mașina în mișcare
        if not self.initialized:
            self.reset_guess(x0)

        # o iterație SQP-RTI pornind din starea curentă
        self.solver.set(0, 'lbx', x0)
        self.solver.set(0, 'ubx', x0)
        t0 = time.perf_counter()
        status = self.solver.solve()
        self.solve_times.append(time.perf_counter() - t0)
        if status != 0:
            self.get_logger().warn(f'acados status {status}', throttle_duration_sec=1.0)

        u0 = self.solver.get(0, 'u')
        if not np.all(np.isfinite(u0)):
            self.get_logger().warn('soluție invalidă (NaN), reiau ghicirea inițială')
            self.reset_guess(x0)
            return
        x1 = self.solver.get(1, 'x')
        self.delta_cmd = float(x1[2])
        if self.speed_mode == 'inverse':
            a = float(u0[1])
            speed = v + a / (K_ACCEL if a >= 0 else K_BRAKE)
        else:
            speed = float(x1[3])
        self.publish_drive(self.delta_cmd, max(speed, 0.0))  # niciodată cu spatele

        pred = np.array([self.solver.get(k, 'x') for k in range(self.N + 1)])
        self.marker_pub.publish(self.points_marker(1, rx, ry, 0.1, 0.9, 0.2))
        self.marker_pub.publish(self.line_marker(2, pred[:, 0], pred[:, 1], 1.0, 0.2, 0.2))

    def publish_drive(self, steer, speed):
        drive = AckermannDriveStamped()
        drive.drive.steering_angle = float(steer)
        drive.drive.speed = float(speed)
        self.drive_pub.publish(drive)

    def reset_guess(self, x0):
        for k in range(self.N + 1):
            self.solver.set(k, 'x', x0)
        for k in range(self.N):
            self.solver.set(k, 'u', np.zeros(2))
        self.initialized = True

    def log_timing(self):
        if self.solve_times:
            t = np.array(self.solve_times) * 1000
            self.get_logger().info(f'rezolvare acados: medie {t.mean():.2f} ms, max {t.max():.2f} ms ({len(t)} rezolvări)')
            self.solve_times = []

    # markere pentru Foxglove: traseul (albastru), referința (verde), predicția (roșu)
    def make_marker(self, marker_id, marker_type, r, g, b):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'nmpc'
        m.id = marker_id
        m.type = marker_type
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
        return m

    def line_marker(self, marker_id, xs, ys, r, g, b):
        m = self.make_marker(marker_id, Marker.LINE_STRIP, r, g, b)
        m.scale.x = 0.05
        m.points = [Point(x=float(px), y=float(py), z=0.0) for px, py in zip(xs, ys)]
        return m

    def points_marker(self, marker_id, xs, ys, r, g, b):
        m = self.make_marker(marker_id, Marker.SPHERE_LIST, r, g, b)
        m.scale.x = m.scale.y = m.scale.z = 0.12
        m.points = [Point(x=float(px), y=float(py), z=0.0) for px, py in zip(xs, ys)]
        return m

    def publish_path(self):
        self.path_marker.header.stamp = self.get_clock().now().to_msg()
        self.marker_pub.publish(self.path_marker)


def main(args=None):
    rclpy.init(args=args)
    node = NMPC()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

"""Nodul MPCC (faza 4): odometrie -> stare + progres pe pistă -> acados -> /drive.

Nu are raceline și nici profil de viteză: primește doar linia de mijloc și lățimea pistei.

    ros2 launch mpcc spielberg_mpcc_launch.py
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

from mpcc.dynamic_model import F1TENTH, FULLSCALE, with_tire
from mpcc.mpcc_ocp import NP, NX, P_PHI, P_SC, P_WL, P_WR, P_XC, P_YC, build_solver
from mpcc.track import Track, load_centerline

CENTERLINES = {'spielberg': 'Spielberg_centerline.csv', 'levine': 'levine_centerline.csv'}

# aceleași interfețe cu simulatorul ca în nmpc_node.py
K_ACCEL = 4.755
K_BRAKE = 19.02
K_STEER = 38.2
SV_MAX = 3.2
V_MODEL_MIN = 1.0
V_LAUNCH = 1.5
LAUNCH_SPEED = 3.0


class MPCC(Node):
    def __init__(self):
        super().__init__('mpcc_node')
        defaults = {
            'track': 'spielberg', 'vehicle': 'f1tenth', 'tire': 'pacejka',
            'N': 20, 'tf': 1.0,
            # ponderile: e_c (lateral), e_l (lag), v_s (progres), v_delta, a
            'w_c': 0.1, 'w_l': 100.0, 'w_vs': 0.5, 'w_v_delta': 1.0, 'w_a': 0.1,
            'vs_max': 20.0, 'a_max': 6.0, 'a_min': -6.0,
            # limita de aderență: |v·r| <= a_lat (sub limita anvelopelor, ~10 m/s² cu Pacejka)
            'a_lat': 8.0,
            # cât păstrăm de la marginea pistei până la centrul mașinii [m]
            'margin': 0.30,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = lambda name: self.get_parameter(name).value  # noqa: E731

        path = os.path.join(get_package_share_directory('mpcc'), 'waypoints', CENTERLINES[p('track')])
        xy, w_right, w_left = load_centerline(path)
        self.track = Track(xy, np.zeros(len(xy)), w_right, w_left)
        self.margin = p('margin')
        self.get_logger().info(f'{p("track")}: {len(xy)} puncte, {self.track.length:.1f} m, '
                               f'lățime {w_right.min() + w_left.min():.2f}..{w_right.max() + w_left.max():.2f} m')

        self.N = int(p('N'))
        self.dt = p('tf') / self.N
        weights = {'c': p('w_c'), 'l': p('w_l'), 'vs': p('w_vs'), 'v_delta': p('w_v_delta'), 'a': p('w_a')}
        limits = {'vs_max': p('vs_max'), 'a_max': p('a_max'), 'a_min': p('a_min'), 'a_lat': p('a_lat')}
        self.a_lat = p('a_lat')
        params = with_tire(FULLSCALE if p('vehicle') == 'fullscale' else F1TENTH, p('tire'))
        t0 = time.time()
        self.solver = build_solver(params, self.N, p('tf'), weights, limits, self.margin)
        self.get_logger().info(f'solver MPCC gata în {time.time() - t0:.1f} s (N={self.N}, pas {self.dt * 1000:.0f} ms, '
                               f'anvelope {p("tire")})')

        self.delta_cmd = 0.0
        self.delta_est = 0.0
        self.last_time = None
        self.psi_prev = None
        self.s_prev = None
        self.launched = False
        self.initialized = False
        self.solve_times = []
        self.create_subscription(Odometry, '/ego_racecar/odom', self.odom_callback, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.marker_pub = self.create_publisher(Marker, '/mpcc/markers', 10)
        self.border_markers = self.make_border_markers(xy, w_right, w_left)
        self.create_timer(1.0, self.publish_borders)
        self.create_timer(2.0, self.log_timing)

    def odom_callback(self, msg):
        q = msg.pose.pose.orientation
        psi = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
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

        # unghiul roților: regulatorul de direcție al simulatorului pe timpul real scurs (ca în nmpc_node.py)
        now = time.perf_counter()
        dt_real = min(now - self.last_time, 0.1) if self.last_time is not None else 0.0
        self.last_time = now
        steps = max(1, int(dt_real / 0.001))
        for _ in range(steps):
            sv = np.clip(K_STEER * (self.delta_cmd - self.delta_est), -SV_MAX, SV_MAX)
            self.delta_est += sv * dt_real / steps

        # progresul pe linia de mijloc, ținut continuu peste linia de start (s crește la fiecare tur)
        s = self.track.project(X, Y)
        if self.s_prev is not None:
            L = self.track.length
            s = self.s_prev + ((s - self.s_prev + L / 2) % L - L / 2)
        self.s_prev = s

        if v < V_LAUNCH and not self.launched:
            self.delta_cmd = 0.0
            self.publish_drive(0.0, LAUNCH_SPEED)
            return
        self.launched = True

        x0 = np.array([X, Y, self.delta_est, max(v, V_MODEL_MIN), psi, r, beta, s])
        if not self.initialized:
            self.reset_guess(x0)

        # parametrii pistei la fiecare pas, în jurul progresului prezis la iterația trecută
        for k in range(self.N + 1):
            s_c = float(self.solver.get(k, 'x')[7]) if k > 0 else s
            self.set_track_params(k, s_c)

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
        a = float(u0[1])
        speed = v + a / (K_ACCEL if a >= 0 else K_BRAKE)
        self.publish_drive(self.delta_cmd, max(speed, 0.0))

        pred = np.array([self.solver.get(k, 'x') for k in range(self.N + 1)])
        self.marker_pub.publish(self.line_marker(3, pred[:, 0], pred[:, 1], 1.0, 0.2, 0.2, 0.06))

    def set_track_params(self, k, s_c):
        xy, yaw, _ = self.track.at(s_c)
        w_r, w_l = self.track.widths(s_c)
        par = np.zeros(NP)
        par[P_XC], par[P_YC], par[P_PHI], par[P_SC] = xy[0], xy[1], yaw, s_c
        par[P_WL], par[P_WR] = w_l, w_r
        self.solver.set(k, 'p', par)
        # pista: -(w_left - margin) <= e_c <= (w_right - margin), plus aderența |v·r| <= a_lat;
        # la pasul 0 starea e fixă, deci rămân limitele largi din build_solver
        if 0 < k < self.N:
            self.solver.constraints_set(k, 'lh', np.array([-(w_l - self.margin), -self.a_lat]))
            self.solver.constraints_set(k, 'uh', np.array([w_r - self.margin, self.a_lat]))

    def reset_guess(self, x0):
        for k in range(self.N + 1):
            xk = x0.copy()
            xk[7] = x0[7] + x0[3] * k * self.dt  # progresul crește cu viteza actuală
            self.solver.set(k, 'x', xk)
        for k in range(self.N):
            self.solver.set(k, 'u', np.array([0.0, 0.0, x0[3]]))
        self.initialized = True

    def publish_drive(self, steer, speed):
        drive = AckermannDriveStamped()
        drive.drive.steering_angle = float(steer)
        drive.drive.speed = float(speed)
        self.drive_pub.publish(drive)

    def log_timing(self):
        if self.solve_times:
            t = np.array(self.solve_times) * 1000
            self.get_logger().info(f'rezolvare acados: medie {t.mean():.2f} ms, max {t.max():.2f} ms ({len(t)} rezolvări)')
            self.solve_times = []

    # markere: linia de mijloc (gri), marginile (albastru), predicția (roșu)
    def make_border_markers(self, xy, w_right, w_left):
        d = np.roll(xy, -1, axis=0) - xy
        n = np.stack([-d[:, 1], d[:, 0]], axis=1) / np.linalg.norm(d, axis=1)[:, None]  # normala la stânga
        left = xy + n * w_left[:, None]
        right = xy - n * w_right[:, None]
        close = lambda a: np.vstack([a, a[:1]])  # noqa: E731
        return [
            self.line_marker(0, *close(xy).T, 0.6, 0.6, 0.6, 0.03),
            self.line_marker(1, *close(left).T, 0.0, 0.6, 1.0, 0.05),
            self.line_marker(2, *close(right).T, 0.0, 0.6, 1.0, 0.05),
        ]

    def line_marker(self, marker_id, xs, ys, r, g, b, width):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'mpcc'
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = width
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
        m.points = [Point(x=float(px), y=float(py), z=0.0) for px, py in zip(xs, ys)]
        return m

    def publish_borders(self):
        for m in self.border_markers:
            m.header.stamp = self.get_clock().now().to_msg()
            self.marker_pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = MPCC()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

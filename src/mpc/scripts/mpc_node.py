#!/usr/bin/env python3
import math
from dataclasses import dataclass, field

import os
import cvxpy
import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDrive, AckermannDriveStamped
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from scipy.linalg import block_diag
from scipy.sparse import block_diag, csc_matrix, diags
from sensor_msgs.msg import LaserScan
from utils import nearest_point, calc_interpolated_ref_trajectory
from ament_index_python.packages import get_package_share_directory

# TODO CHECK: include needed ROS msg type headers and libraries


@dataclass
class mpc_config:
    NXK: int = 4  # length of kinematic state vector: z = [x, y, v, yaw]
    NU: int = 2  # length of input vector: u = = [steering speed, acceleration]
    TK: int = 8  # finite time horizon length kinematic

    # ---------------------------------------------------
    # TODO: you may need to tune the following matrices
    Rk: list = field(
        default_factory=lambda: np.diag([0.01, 100.0])
    )  # input cost matrix, penalty for inputs - [accel, steering_speed]
    Rdk: list = field(
        default_factory=lambda: np.diag([0.01, 100.0])
    )  # input difference cost matrix, penalty for change of inputs - [accel, steering_speed]
    Qk: list = field(
        default_factory=lambda: np.diag([13.5, 13.5, 5.5, 13.0])
    )  # state error cost matrix, for the the next (T) prediction time steps [x, y, v, yaw]
    Qfk: list = field(
        default_factory=lambda: np.diag([13.5, 13.5, 5.5, 13.0])
    )  # final state error matrix, penalty  for the final state constraints: [x, y, v, yaw]
    # ---------------------------------------------------

    N_IND_SEARCH: int = 20  # Search index number
    DTK: float = 0.1  # time step [s] kinematic
    dlk: float = 0.03  # dist step [m] kinematic
    LENGTH: float = 0.58  # Length of the vehicle [m]
    WIDTH: float = 0.31  # Width of the vehicle [m]
    WB: float = 0.33  # Wheelbase [m]
    MIN_STEER: float = -0.4189  # maximum steering angle [rad]
    MAX_STEER: float = 0.4189  # maximum steering angle [rad]
    MAX_DSTEER: float = np.deg2rad(180.0)  # maximum steering speed [rad/s]
    MAX_SPEED: float = 10.0  # maximum speed [m/s]
    MIN_SPEED: float = 0.0  # minimum backward speed [m/s]
    MAX_ACCEL: float = 3.0  # maximum acceleration [m/ss]


@dataclass
class State:
    x: float = 0.0
    y: float = 0.0
    v: float = 0.0
    yaw: float = 0.0

class MPC(Node):
    """ 
    Implement Kinematic MPC on the car
    This is just a template, you are free to implement your own node!
    """
    def __init__(self):
        super().__init__('mpc_node')
        # launch/levine_launch.py sets track:=levine, launch/spielberg_launch.py track:=spielberg
        self.declare_parameter('track', 'levine')
        track = self.get_parameter('track').value
        self.declare_parameter('vmax',5.0)
        self.declare_parameter('vmin',3.0)
        self.declare_parameter('a_lat',6.0)
        self.declare_parameter('a_brake',3.0)
        self.vmax=self.get_parameter('vmax').value
        self.vmin=self.get_parameter('vmin').value
        self.a_lat=self.get_parameter('a_lat').value
        self.a_brake=self.get_parameter('a_brake').value
        self.declare_parameter('a_acc',3.0)
        self.a_acc=self.get_parameter('a_acc').value

        # TODO: create ROS subscribers and publishers
        #       use the MPC as a tracker (similar to pure pursuit)
        self.create_subscription(Odometry,'/ego_racecar/odom',self.odom_callback,10)
        self.drive_pub=self.create_publisher(AckermannDriveStamped,'/drive',10)
        # TODO: load the waypoints of `track` from the package's installed waypoints/ folder:
        #       os.path.join(get_package_share_directory('mpc'), 'waypoints', <your csv>)
        #       (ament_index_python.packages). A path like /home/you/... only exists on your laptop.
        fisiere = {'spielberg': 'Spielberg_raceline_safe_0.6.csv', 'levine': 'levine_centerline.csv'}
        nume = os.path.join(get_package_share_directory('mpc'), 'waypoints', fisiere[track])
        xy = np.loadtxt(nume, delimiter=',', comments='#', usecols=(0, 1))
        x=xy[:,0]
        y=xy[:,1]
        
        self.waypoints = xy
        self.kappa = self.compute_curvature()
        v = self.accel_profile(self.brake_profile(self.turn_speed()))
        dx=np.roll(x,-1) -x
        dy=np.roll(y,-1) -y
        yaw=np.arctan2(dy,dx)
        self.waypoints = np.column_stack((x,y,v,yaw))

        # markere pentru Foxglove: traseul (republicat la 1 s), referința pe orizont și predicția MPC
        self.marker_pub=self.create_publisher(Marker,'/mpc/markers',10)
        self.path_marker=self.make_line_marker(0,x,y,0.0,0.6,1.0)
        self.path_marker.points.append(self.path_marker.points[0])  # închide bucla
        self.create_timer(1.0,self.publish_path)

        self.config = mpc_config()
        # limitele și ponderile ca parametri, ca să se poată regla din comandă fără build
        # (valorile implicite sunt cele din mpc_config)
        self.declare_parameter('max_speed', self.config.MAX_SPEED)
        self.declare_parameter('max_accel', self.config.MAX_ACCEL)
        self.declare_parameter('q_xy', 13.5)
        self.declare_parameter('q_v', 5.5)
        self.declare_parameter('q_yaw', 13.0)
        self.declare_parameter('r_steer', 100.0)
        self.declare_parameter('rd_steer', 100.0)
        self.declare_parameter('max_decel', -1.0)  # frânarea maximă; negativ = la fel ca max_accel
        self.declare_parameter('horizon', self.config.TK)  # numărul de pași de predicție (× 0.1 s)
        p = lambda name: self.get_parameter(name).value
        self.config.MAX_SPEED = p('max_speed')
        self.config.MAX_ACCEL = p('max_accel')
        self.max_decel = p('max_decel') if p('max_decel') > 0 else self.config.MAX_ACCEL
        self.config.TK = int(p('horizon'))
        self.config.Qk = np.diag([p('q_xy'), p('q_xy'), p('q_v'), p('q_yaw')])
        self.config.Qfk = self.config.Qk.copy()
        self.config.Rk = np.diag([0.01, p('r_steer')])
        self.config.Rdk = np.diag([0.01, p('rd_steer')])
        self.odelta = None
        self.oa = None
        self.init_flag = 0

        # initialize MPC problem
        self.mpc_prob_init()
        
    def accel_profile(self,v):
            v=v.copy()
            N=len(v)
            for _ in range(2):
                for i in range(N):
                    j=(i+1)%N
                    d= np.linalg.norm(self.waypoints[i] - self.waypoints[j])
                    v[j]=min(v[j],np.sqrt(v[i]*v[i] + 2*self.a_acc*d))
            return v
        
    def brake_profile(self,v):
        v=v.copy()
        N=len(v)
        for _ in range(2):
            for i in range(N-1,-1,-1):
                j=(i+1)%N
                d= np.linalg.norm(self.waypoints[j] - self.waypoints[i])
                v[i]=min(v[i],np.sqrt(v[j]*v[j] + 2*self.a_brake*d))
        return v
    def turn_speed(self):
        v=np.sqrt(self.a_lat/(self.kappa + 1e-6))
        v=np.clip(v,self.vmin,self.vmax)
        return v
        

    def compute_curvature(self):
        wp=self.waypoints
        p0=np.roll(wp,1,axis=0)
        p1=wp
        p2=np.roll(wp,-1,axis= 0)

        a=np.linalg.norm(p1-p0,axis=1)
        b=np.linalg.norm(p2-p1,axis=1)
        c=np.linalg.norm(p0-p2,axis=1)

        u= p1-p0
        w=p2-p0
        aria = 0.5 * (np.abs(u[:,0]*w[:,1] - u[:,1] * w[:,0]))

        kappa = 4*aria/(a*b*c +1e-9)
        return kappa

    def odom_callback(self, odom_msg):
        # TODO: extract pose from ROS msg
        qx=odom_msg.pose.pose.orientation.x
        qy=odom_msg.pose.pose.orientation.y
        qz=odom_msg.pose.pose.orientation.z
        qw=odom_msg.pose.pose.orientation.w
        yaw= math.atan2(2*(qw*qz + qx*qy),1-2*(qy*qy +qz*qz))
        vehicle_state = State(x=odom_msg.pose.pose.position.x,y=odom_msg.pose.pose.position.y,v=odom_msg.twist.twist.linear.x,yaw=yaw)
        

        # TODO: Calculate the next reference trajectory for the next T steps
        #       with current vehicle pose.
        #       ref_x, ref_y, ref_yaw, ref_v are columns of self.waypoints
        ref_x=self.waypoints[:,0]
        ref_y=self.waypoints[:,1]
        ref_yaw=self.waypoints[:,3]
        ref_v=self.waypoints[:,2]
        # pozițiile de referință distanțate cu viteza ACTUALĂ (minim 1 m/s), ca să fie unde poate ajunge mașina în 0.8 s;
        # viteza de referință (rândul 2) rămâne cea din profil
        v_now = np.full_like(ref_v, max(vehicle_state.v, 1.0))
        ref_path = self.calc_ref_trajectory(vehicle_state, ref_x, ref_y, ref_yaw, v_now)
        ref_path[2,:] = self.calc_ref_trajectory(vehicle_state, ref_x, ref_y, ref_yaw, ref_v)[2,:]
        d=ref_path[3,:] - vehicle_state.yaw
        d=np.arctan2(np.sin(d),np.cos(d))
        ref_path[3,:]= vehicle_state.yaw + d
        x0 = [vehicle_state.x, vehicle_state.y, vehicle_state.v, vehicle_state.yaw]

        # TODO: solve the MPC control problem
        (
            self.oa,
            self.odelta,
            ox,
            oy,
            oyaw,
            ov,
            state_predict,
        ) = self.linear_mpc_control(ref_path, x0, self.oa, self.odelta)

        # TODO: publish drive message.
        steer_output = self.odelta[0]
        speed_output = vehicle_state.v + self.oa[0] * self.config.DTK
        self_pub=AckermannDriveStamped()
        self_pub.drive.steering_angle=float(steer_output)
        self_pub.drive.speed=float(speed_output)
        self.drive_pub.publish(self_pub)

        self.marker_pub.publish(self.make_points_marker(1,ref_path[0,:],ref_path[1,:],0.1,0.9,0.2))
        if ox is not None:
            self.marker_pub.publish(self.make_line_marker(2,ox,oy,1.0,0.2,0.2))

    def make_marker(self, marker_id, marker_type, r, g, b):
        m=Marker()
        m.header.frame_id='map'
        m.header.stamp=self.get_clock().now().to_msg()
        m.ns='mpc'
        m.id=marker_id
        m.type=marker_type
        m.action=Marker.ADD
        m.pose.orientation.w=1.0
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
        return m

    def make_line_marker(self, marker_id, xs, ys, r, g, b):
        m=self.make_marker(marker_id,Marker.LINE_STRIP,r,g,b)
        m.scale.x=0.05
        m.points=[Point(x=float(px),y=float(py),z=0.0) for px,py in zip(xs,ys)]
        return m

    def make_points_marker(self, marker_id, xs, ys, r, g, b):
        m=self.make_marker(marker_id,Marker.SPHERE_LIST,r,g,b)
        m.scale.x=m.scale.y=m.scale.z=0.15
        m.points=[Point(x=float(px),y=float(py),z=0.0) for px,py in zip(xs,ys)]
        return m

    def publish_path(self):
        self.path_marker.header.stamp=self.get_clock().now().to_msg()
        self.marker_pub.publish(self.path_marker)

    def mpc_prob_init(self):
        """
        Create MPC quadratic optimization problem using cvxpy, solver: OSQP
        Will be solved every iteration for control.
        More MPC problem information here: https://osqp.org/docs/examples/mpc.html
        More QP example in CVXPY here: https://www.cvxpy.org/examples/basic/quadratic_program.html
        """
        # Initialize and create vectors for the optimization problem
        # Vehicle State Vector
        self.xk = cvxpy.Variable(
            (self.config.NXK, self.config.TK + 1)
        )
        # Control Input vector
        self.uk = cvxpy.Variable(
            (self.config.NU, self.config.TK)
        )
        objective = 0.0  # Objective value of the optimization problem
        constraints = []  # Create constraints array

        # Initialize reference vectors
        self.x0k = cvxpy.Parameter((self.config.NXK,))
        self.x0k.value = np.zeros((self.config.NXK,))
        # ultimul viraj trimis efectiv, ca planul nou să nu înceapă cu un salt față de el
        self.dprev_k = cvxpy.Parameter()
        self.dprev_k.value = 0.0

        # Initialize reference trajectory parameter
        self.ref_traj_k = cvxpy.Parameter((self.config.NXK, self.config.TK + 1))
        self.ref_traj_k.value = np.zeros((self.config.NXK, self.config.TK + 1))

        # Initializes block diagonal form of R = [R, R, ..., R] (NU*T, NU*T)
        R_block = block_diag(tuple([self.config.Rk] * self.config.TK))

        # Initializes block diagonal form of Rd = [Rd, ..., Rd] (NU*(T-1), NU*(T-1))
        Rd_block = block_diag(tuple([self.config.Rdk] * (self.config.TK - 1)))

        # Initializes block diagonal form of Q = [Q, Q, ..., Qf] (NX*T, NX*T)
        Q_block = [self.config.Qk] * (self.config.TK)
        Q_block.append(self.config.Qfk)
        Q_block = block_diag(tuple(Q_block))

        # Formulate and create the finite-horizon optimal control problem (objective function)
        # The FTOCP has the horizon of T timesteps

        # --------------------------------------------------------
        # TODO: fill in the objectives here, you should be using cvxpy.quad_form() somehwhere

        # TODO: Objective part 1: Influence of the control inputs: Inputs u multiplied by the penalty R
        objective+=cvxpy.quad_form(cvxpy.vec(self.uk,order='F'),R_block)

        # TODO: Objective part 2: Deviation of the vehicle from the reference trajectory weighted by Q, including final Timestep T weighted by Qf
        objective+=cvxpy.quad_form(cvxpy.vec(self.xk-self.ref_traj_k,order='F'),Q_block)
        # TODO: Objective part 3: Difference from one control input to the next control input weighted by Rd
        objective+=cvxpy.quad_form(cvxpy.vec(cvxpy.diff(self.uk, axis=1),order='F'), Rd_block)
        # --------------------------------------------------------
        
        # Constraints 1: Calculate the future vehicle behavior/states based on the vehicle dynamics model matrices
        # Evaluate vehicle Dynamics for next T timesteps
        A_block = []
        B_block = []
        C_block = []
        # init path to zeros
        path_predict = np.zeros((self.config.NXK, self.config.TK + 1))
        for t in range(self.config.TK):
            A, B, C = self.get_model_matrix(
                path_predict[2, t], path_predict[3, t], 0.0
            )
            A_block.append(A)
            B_block.append(B)
            C_block.extend(C)

        A_block = block_diag(tuple(A_block))
        B_block = block_diag(tuple(B_block))
        C_block = np.array(C_block)

        # [AA] Sparse matrix to CVX parameter for proper stuffing
        # Reference: https://github.com/cvxpy/cvxpy/issues/1159#issuecomment-718925710
        m, n = A_block.shape
        self.Annz_k = cvxpy.Parameter(A_block.nnz)
        data = np.ones(self.Annz_k.size)
        rows = A_block.row * n + A_block.col
        cols = np.arange(self.Annz_k.size)
        Indexer = csc_matrix((data, (rows, cols)), shape=(m * n, self.Annz_k.size))

        # Setting sparse matrix data
        self.Annz_k.value = A_block.data

        # Now we use this sparse version instead of the old A_ block matrix
        self.Ak_ = cvxpy.reshape(Indexer @ self.Annz_k, (m, n), order="C")

        # Same as A
        m, n = B_block.shape
        self.Bnnz_k = cvxpy.Parameter(B_block.nnz)
        data = np.ones(self.Bnnz_k.size)
        rows = B_block.row * n + B_block.col
        cols = np.arange(self.Bnnz_k.size)
        Indexer = csc_matrix((data, (rows, cols)), shape=(m * n, self.Bnnz_k.size))
        self.Bk_ = cvxpy.reshape(Indexer @ self.Bnnz_k, (m, n), order="C")
        self.Bnnz_k.value = B_block.data

        # No need for sparse matrices for C as most values are parameters
        self.Ck_ = cvxpy.Parameter(C_block.shape)
        self.Ck_.value = C_block

        # -------------------------------------------------------------
        # TODO: Constraint part 1:
        #       Add dynamics constraints to the optimization problem
        #       This constraint should be based on a few variables:
        #       self.xk, self.Ak_, self.Bk_, self.uk, and self.Ck_
        constraints+=[cvxpy.vec(self.xk[:,1:],order='F')==self.Ak_ @(cvxpy.vec(self.xk[:,:-1],order='F'))+self.Bk_ @(cvxpy.vec(self.uk,order='F')) + self.Ck_]
        constraints += [self.xk[:, 0] == self.x0k]
        constraints += [self.xk[2,:]<=self.config.MAX_SPEED]
        constraints += [self.xk[2,:]>=self.config.MIN_SPEED]
        constraints += [self.uk[0,:]<=self.config.MAX_ACCEL]
        constraints += [self.uk[0,:]>=-self.max_decel]
        constraints += [cvxpy.abs(self.uk[1,:])<=self.config.MAX_STEER]
        constraints += [cvxpy.abs(self.uk[1,1:]-self.uk[1,:-1])<= self.config.MAX_DSTEER * self.config.DTK]
        # legătura cu virajul trimis la tura trecută: limită de viteză a volanului + cost pe salt (ca Rd)
        constraints += [cvxpy.abs(self.uk[1,0]-self.dprev_k)<= self.config.MAX_DSTEER * self.config.DTK]
        objective += self.config.Rdk[1,1] * cvxpy.square(self.uk[1,0]-self.dprev_k)
        # TODO: Constraint part 2:
        #       Add constraints on steering, change in steering angle
        #       cannot exceed steering angle speed limit. Should be based on:
        #       self.uk, self.config.MAX_DSTEER, self.config.DTK
        
        # TODO: Constraint part 3:
        #       Add constraints on upper and lower bounds of states and inputs
        #       and initial state constraint, should be based on:
        #       self.xk, self.x0k, self.config.MAX_SPEED, self.config.MIN_SPEED,
        #       self.uk, self.config.MAX_ACCEL, self.config.MAX_STEER
        
        # -------------------------------------------------------------

        # Create the optimization problem in CVXPY and setup the workspace
        # Optimization goal: minimize the objective function
        self.MPC_prob = cvxpy.Problem(cvxpy.Minimize(objective), constraints)

    def calc_ref_trajectory(self, state, cx, cy, cyaw, sp):
        """
        Calculate interpolated reference trajectory for T steps: [x, y, v, yaw]

        Uses proper linear interpolation between waypoints based on velocity
        propagation, rather than snapping to discrete waypoint indices.

        :param state: Current vehicle state
        :param cx: Course X-Position
        :param cy: Course y-Position
        :param cyaw: Course Heading
        :param sp: speed profile
        :return: reference trajectory ref_traj (NXK x TK+1)
        """
        return calc_interpolated_ref_trajectory(
            state.x, state.y,
            cx, cy, sp, cyaw,
            self.config.DTK,
            self.config.TK
        )

    def predict_motion(self, x0, oa, od, xref):
        path_predict = xref * 0.0
        for i, _ in enumerate(x0):
            path_predict[i, 0] = x0[i]

        state = State(x=x0[0], y=x0[1], yaw=x0[3], v=x0[2])
        for (ai, di, i) in zip(oa, od, range(1, self.config.TK + 1)):
            state = self.update_state(state, ai, di)
            path_predict[0, i] = state.x
            path_predict[1, i] = state.y
            path_predict[2, i] = state.v
            path_predict[3, i] = state.yaw

        return path_predict

    def update_state(self, state, a, delta):

        # input check
        if delta >= self.config.MAX_STEER:
            delta = self.config.MAX_STEER
        elif delta <= -self.config.MAX_STEER:
            delta = -self.config.MAX_STEER

        state.x = state.x + state.v * math.cos(state.yaw) * self.config.DTK
        state.y = state.y + state.v * math.sin(state.yaw) * self.config.DTK
        state.yaw = (
            state.yaw + (state.v / self.config.WB) * math.tan(delta) * self.config.DTK
        )
        state.v = state.v + a * self.config.DTK

        if state.v > self.config.MAX_SPEED:
            state.v = self.config.MAX_SPEED
        elif state.v < self.config.MIN_SPEED:
            state.v = self.config.MIN_SPEED

        return state

    def get_model_matrix(self, v, phi, delta):
        """
        Calc linear and discrete time dynamic model-> Explicit discrete time-invariant
        Linear System: Xdot = Ax +Bu + C
        State vector: x=[x, y, v, yaw]
        :param v: speed
        :param phi: heading angle of the vehicle
        :param delta: steering angle: delta_bar
        :return: A, B, C
        """

        # State (or system) matrix A, 4x4
        A = np.zeros((self.config.NXK, self.config.NXK))
        A[0, 0] = 1.0
        A[1, 1] = 1.0
        A[2, 2] = 1.0
        A[3, 3] = 1.0
        A[0, 2] = self.config.DTK * math.cos(phi)
        A[0, 3] = -self.config.DTK * v * math.sin(phi)
        A[1, 2] = self.config.DTK * math.sin(phi)
        A[1, 3] = self.config.DTK * v * math.cos(phi)
        A[3, 2] = self.config.DTK * math.tan(delta) / self.config.WB

        # Input Matrix B; 4x2
        B = np.zeros((self.config.NXK, self.config.NU))
        B[2, 0] = self.config.DTK
        B[3, 1] = self.config.DTK * v / (self.config.WB * math.cos(delta) ** 2)

        C = np.zeros(self.config.NXK)
        C[0] = self.config.DTK * v * math.sin(phi) * phi
        C[1] = -self.config.DTK * v * math.cos(phi) * phi
        C[3] = -self.config.DTK * v * delta / (self.config.WB * math.cos(delta) ** 2)

        return A, B, C

    def mpc_prob_solve(self, ref_traj, path_predict, x0):
        self.x0k.value = x0
        self.dprev_k.value = 0.0 if self.odelta is None else float(self.odelta[0])

        A_block = []
        B_block = []
        C_block = []
        for t in range(self.config.TK):
            A, B, C = self.get_model_matrix(
                path_predict[2, t], path_predict[3, t], 0.0
            )
            A_block.append(A)
            B_block.append(B)
            C_block.extend(C)

        A_block = block_diag(tuple(A_block))
        B_block = block_diag(tuple(B_block))
        C_block = np.array(C_block)

        self.Annz_k.value = A_block.data
        self.Bnnz_k.value = B_block.data
        self.Ck_.value = C_block

        self.ref_traj_k.value = ref_traj

        # Solve the optimization problem in CVXPY
        # Solver selections: cvxpy.OSQP; cvxpy.GUROBI
        self.MPC_prob.solve(solver=cvxpy.OSQP, verbose=False, warm_start=False)

        if (
            self.MPC_prob.status == cvxpy.OPTIMAL
            or self.MPC_prob.status == cvxpy.OPTIMAL_INACCURATE
        ):
            ox = np.array(self.xk.value[0, :]).flatten()
            oy = np.array(self.xk.value[1, :]).flatten()
            ov = np.array(self.xk.value[2, :]).flatten()
            oyaw = np.array(self.xk.value[3, :]).flatten()
            oa = np.array(self.uk.value[0, :]).flatten()
            odelta = np.array(self.uk.value[1, :]).flatten()

        else:
            print("Error: Cannot solve mpc..")
            oa, odelta, ox, oy, oyaw, ov = None, None, None, None, None, None

        return oa, odelta, ox, oy, oyaw, ov

    def linear_mpc_control(self, ref_path, x0, oa, od):
        """
        MPC contorl with updating operational point iteraitvely
        :param ref_path: reference trajectory in T steps
        :param x0: initial state vector
        :param oa: acceleration of T steps of last time
        :param od: delta of T steps of last time
        """

        if oa is None or od is None:
            oa = [0.0] * self.config.TK
            od = [0.0] * self.config.TK

        # Call the Motion Prediction function: Predict the vehicle motion for x-steps
        path_predict = self.predict_motion(x0, oa, od, ref_path)
        poa, pod = oa[:], od[:]

        # Run the MPC optimization: Create and solve the optimization problem
        mpc_a, mpc_delta, mpc_x, mpc_y, mpc_yaw, mpc_v = self.mpc_prob_solve(
            ref_path, path_predict, x0
        )

        return mpc_a, mpc_delta, mpc_x, mpc_y, mpc_yaw, mpc_v, path_predict

def main(args=None):
    rclpy.init(args=args)
    print("MPC Initialized")
    mpc_node = MPC()
    try:
        rclpy.spin(mpc_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl-C: stop quietly
    finally:
        mpc_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

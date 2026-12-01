"""What the autograder runs on Spielberg (one lap):

    ros2 launch mpc spielberg_launch.py

Everything the graded run needs goes here: one node or several, Python or
C++, the waypoints to follow and the parameter values that suit Spielberg
(levine_launch.py is Levine's). Start your own nodes only: the
simulator is already running.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

# 'mpc_node.py' is scripts/mpc_node.py, 'mpc_node' is the C++
# src/mpc_node.cpp: name the one you wrote
EXECUTABLE = 'mpc_node.py'

# cea mai bună configurație pe Spielberg (raceline safe 0.6): ~40.0 s pe tur, fără atingeri
# (toate rulările în docs/rezultate_mpc.md); start în sim.yaml: 14.76, 3.35, -2.851
PARAMETERS = {
    'track': 'spielberg',
    # profilul de viteză
    'vmax': 12.0,
    'vmin': 3.0,
    'a_lat': 7.0,
    'a_brake': 3.0,
    'a_acc': 3.0,
    # limitele și ponderile MPC
    'max_speed': 13.0,
    'max_accel': 6.0,
    'q_v': 15.0,
}


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mpc',
            executable=EXECUTABLE,
            output='screen',
            parameters=[PARAMETERS],
        ),
    ])

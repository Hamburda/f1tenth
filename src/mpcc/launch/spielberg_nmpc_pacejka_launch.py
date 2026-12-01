"""MPC neliniar cu model dinamic pe Spielberg, pentru anvelopele realiste ale simulatorului.

    ros2 launch mpcc spielberg_nmpc_pacejka_launch.py

Cere tire_model: 'pacejka' în sim.yaml (cu 'linear' merge, dar e mai lent decât spielberg_nmpc_launch.py).
Start în sim.yaml: 14.76, 3.35, -2.851. Markere în Foxglove pe /nmpc/markers.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

# cea mai bună configurație cu anvelope Pacejka (forța laterală plafonată la μ·F_z): 33.06 / 32.90 s;
# a_lat 8 lasă ~20% marjă față de limita de ~10 m/s² (cu a_lat 10 alunecă și lovește).
# Toate rulările în docs/rezultate_nmpc.md
PARAMETERS = {
    'track': 'spielberg',
    'vmax': 20.0,
    'vmin': 3.0,
    'a_lat': 8.0,
    'a_brake': 5.0,
    'a_acc': 5.0,
}


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mpcc',
            executable='nmpc_node',
            output='screen',
            parameters=[PARAMETERS],
        ),
    ])

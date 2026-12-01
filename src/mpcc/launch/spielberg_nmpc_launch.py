"""MPC neliniar cu model dinamic pe Spielberg (faza 3).

    ros2 launch mpcc spielberg_nmpc_launch.py

Cere tire_model: 'linear' în sim.yaml. Cu 'pacejka' alunecă: folosește spielberg_nmpc_pacejka_launch.py.
Start în sim.yaml: 14.76, 3.35, -2.851. Markere în Foxglove pe /nmpc/markers.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

# cea mai rapidă configurație cu anvelopele LINIARE ale simulatorului (tire_model 'linear' în sim.yaml):
# 27.16 / 26.97 s. Peste a_lat ≈ μ·g ≈ 10 nu e realist (anvelopa liniară nu are limită de aderență);
# toate rulările și interpretarea în docs/rezultate_nmpc.md
PARAMETERS = {
    'track': 'spielberg',
    'vmax': 20.0,
    'vmin': 3.0,
    'a_lat': 20.0,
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

"""MPCC pe Spielberg (faza 4): mașina își alege singură linia între marginile pistei.

    ros2 launch mpcc spielberg_mpcc_launch.py

Cea mai bună configurație pe anvelope Pacejka: 28.75 s, 0 atingeri (docs/rezultate_mpcc.md).
Start în sim.yaml: 14.76, 3.35, -2.851. Markere în Foxglove pe /mpcc/markers.
'tire' trebuie să fie la fel ca tire_model din sim.yaml.
"""
from launch import LaunchDescription
from launch_ros.actions import Node

PARAMETERS = {
    'track': 'spielberg',
    'tire': 'pacejka',
    'vs_max': 20.0,
    'N': 40,
    'tf': 2.0,
    'a_lat': 9.0,
}


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mpcc',
            executable='mpcc_node',
            output='screen',
            parameters=[PARAMETERS],
        ),
    ])

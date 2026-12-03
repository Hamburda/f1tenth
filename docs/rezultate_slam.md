# Rezultate SLAM (`slam_toolbox`, Spielberg)

`slam_toolbox` 2.8 (ROS2 Jazzy), mod `online_async`, configurația în `config/slam_spielberg.yaml` (pornită din
`f1tenth_gym_ros/launch/slam/f1tenth_gym_online_async.yaml`). Cadre: simulatorul publică `map → ego_racecar/base_link`
(poziția reală), folosit ca odometrie (`odom_frame: map`); harta SLAM e în `slam_map`, pe topicul `/slam_map`.
LiDAR simulat: 819 raze, 270°, 25 m, zgomot σ = 0.01 m, 250 Hz.

Tura de cartografiere: gap follow (Lab 4), `max_speed` 2.5 m/s, o tură completă + ~20 m peste linia de start.
Evaluare: harta SLAM suprapusă peste `Spielberg.png` din simulator; „corecția” = transformarea `slam_map → map` la
final (cât consideră SLAM-ul că s-a abătut odometria; aici odometria e exactă, deci ideal 0).

| tura | configurație (față de cea anterioară) | corecție la final | loop closure | obs. |
|---|---|---|---|---|
| 1 | originală (variance penalty 0.5 / 1.0, travel 0.5 m / 0.5 rad, loop search 3 m) | ~3–5 m, rotită | nu | deriva începe după acul de păr |
| 2 | variance penalty 1.0 / 2.0, travel 0.2 m / 0.1 rad, loop search 5 m | 11.3 m, 8.4° | nu | varianță mai mare = penalizare mai mică pentru abaterea de la odometrie |
| 3 | variance penalty 0.3 / 0.3, minimum_angle_penalty 0.5, coarse_search_angle_offset 0.175, travel 0.3 m / 0.2 rad | 2.1 m, 2.5° | nu | eroarea în S-urile de după acul de păr |
| 4 | variance penalty 0.1 / 0.1, minimum penalties 0.3 / 0.3, loop response 0.30 / 0.40 | 2.6 m, 2.7° | nu | curbele corecte; dreapta lungă dinaintea ultimei curbe rotită |
| 5 | `use_scan_matching: false` (doar odometria) | 0 | – | pereți: mediană 3.6 cm, 95% 8.9 cm, maxim 12 cm față de harta reală |

Harta finală (tura 5): `maps/spielberg_slam.yaml` / `.pgm`, rezoluție 0.05 m.

## Concluzie
- Datele simulatorului (scan, poziție, poziția LiDAR-ului) sunt consistente: fără scan matching, harta coincide cu
  cea reală la nivelul rezoluției.
- Scan matching-ul din `slam_toolbox` derivează pe Spielberg chiar cu odometrie exactă: pereți lungi și netezi, fără
  repere, unde potriviri rotite cu 2–8° au scor apropiat de cea corectă. Mărirea încrederii în odometrie reduce
  deriva (11.3 m → 2.1 m), dar nu o elimină și nu duce la loop closure.
- Pe mașina reală odometria nu e exactă, deci scan matching-ul trebuie folosit și reglat pe date înregistrate
  (rosbag), eventual cu odometrie fuzionată cu IMU sau cu Cartographer.

# Comenzi de rulare (pure pursuit)

## Terminal 1: simulatorul
```bash
cd ~/f1tenth && source .venv/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```

## Terminal 2: nodul pure pursuit

### 1. Mediul (la fiecare terminal nou)
Intră în venv și încarcă ROS + workspace-ul:
```bash
cd ~/f1tenth && source .venv/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
```

### 2. Build (doar după ce modifici codul, launch file-urile sau waypoint-urile)
```bash
colcon build --packages-select pure_pursuit && source install/setup.bash
```
După ce schimbi `sim.yaml` (harta sau startul), fă build complet, apoi repornește simulatorul:
```bash
colcon build && source install/setup.bash
```

### 3. Pornire, câte un launch file pe hartă
```bash
ros2 launch pure_pursuit spielberg_launch.py      # Spielberg, raceline safe 0.6, ~38.8 s
ros2 launch pure_pursuit levine_launch.py         # levine_blocked, 4 m/s constant
ros2 launch pure_pursuit levine_obs_launch.py     # levine_obs, 2 m/s constant
```

## MPC (Lab 7)
Build: `colcon build --packages-select mpc && source install/setup.bash`
```bash
ros2 launch mpc spielberg_launch.py      # Spielberg, raceline safe 0.6, cea mai bună configurație, ~40.0 s
```
Reglaj fără launch file (aceiași parametri; în Foxglove se vede topicul `/mpc/markers`):
```bash
ros2 run mpc mpc_node.py --ros-args -p track:=spielberg -p vmax:=12.0 -p max_speed:=13.0 -p a_lat:=7.0 -p a_brake:=3.0 -p a_acc:=3.0 -p max_accel:=6.0 -p q_v:=15.0
```
Alți parametri: `q_xy`, `q_yaw`, `r_steer`, `rd_steer`, `max_decel`, `horizon` (vezi `docs/rezultate_mpc.md`).

## MPC neliniar cu model dinamic (pachetul `mpcc`, acados)
Build: `colcon build --packages-select mpcc && source install/setup.bash`
```bash
ros2 run mpcc validate_model                  # modelul dinamic față de simulator (5 scenarii)
ros2 launch mpcc spielberg_nmpc_launch.py     # Spielberg, cea mai rapidă configurație cu anvelope liniare (~27.0 s)
```
Reglaj (markere în Foxglove pe `/nmpc/markers`; rezultatele în `docs/rezultate_nmpc.md`):
```bash
ros2 run mpcc nmpc_node --ros-args -p track:=spielberg -p vmax:=12.0 -p a_lat:=10.0 -p a_brake:=3.0 -p a_acc:=3.0
```
Alți parametri: `N`, `tf`, `w_xy`, `w_psi`, `w_v`, `w_v_delta`, `w_a`, `a_max`, `a_min`, `speed_mode`, `vehicle` (`f1tenth` / `fullscale`).

## Anvelopele simulatorului
În `sim.yaml`, `tire_model: 'linear'` (originalul) sau `'pacejka'` (plafonate la μ·F_z, realist; modificare locală,
vezi `patches/README.md`). După schimbare: `colcon build` complet și repornești simulatorul.

## Harta și startul, în `src/f1tenth_gym_ros/config/sim.yaml`
Launch file-ul trebuie să se potrivească cu harta pornită în simulator. Valorile cu punct zecimal (`-12.0`, nu `-12`).

| launch | map_path | sx | sy | stheta |
|---|---|---|---|---|
| spielberg_launch.py | `'maps/Spielberg'` | 14.76 | 3.35 | -2.851 |
| levine_launch.py | `'maps/levine_blocked'` | -12.0 | 0.0 | 0.0 |
| levine_obs_launch.py | `'maps/levine_obs'` | 9.96 | 2.8 | 1.5708 |

## Reglaj fără launch file
Aceiași parametri, dați direct din comandă (fiecare `-p nume:=valoare`, cu punct zecimal):
```bash
ros2 run pure_pursuit pure_pursuit_node --ros-args -p csv_name:=Spielberg_raceline_safe_0.6.csv -p vmax:=12.0 -p vmin:=4.0 -p a_lat:=7.5 -p a_brake:=3.0 -p a_acc:=4.0 -p k:=0.3 -p L0:=-0.6 -p L_min:=1.5 -p L_max:=4.0
```

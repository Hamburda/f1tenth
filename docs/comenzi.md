# Comenzi de rulare (pure pursuit)

## Lucru de pe Mac (prin SSH + Tailscale)
- VS Code pe Mac, extensia Remote - SSH → `Connect to Host` → `rares@rares-rog-strix` → folderul `/home/rares/f1tenth`.
- Claude Code: în terminalul din VS Code, `cd ~/f1tenth && claude --continue` (închide întâi sesiunea de pe laptop).
- Simulatorul: cu `open_foxglove:=false`; în VS Code, tab-ul Ports → forward `8765`; pe Mac, app.foxglove.dev →
  Foxglove WebSocket → `ws://localhost:8765`. Layout: `src/f1tenth_gym_ros/config/foxglove/gym_bridge_foxglove.json`
  (Download din VS Code, apoi Import from file în Foxglove).
- Fără VS Code, tunelul pentru Foxglove: `ssh -L 8765:localhost:8765 rares@rares-rog-strix`.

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
ros2 run mpcc validate_model                  # modelul dinamic față de simulator (8 scenarii)
ros2 launch mpcc spielberg_nmpc_launch.py           # anvelope 'linear' în sim.yaml, ~27.0 s
ros2 launch mpcc spielberg_nmpc_pacejka_launch.py   # anvelope 'pacejka' în sim.yaml, ~32.9 s
```
Reglaj (markere în Foxglove pe `/nmpc/markers`; rezultatele în `docs/rezultate_nmpc.md`):
```bash
ros2 run mpcc nmpc_node --ros-args -p track:=spielberg -p vmax:=12.0 -p a_lat:=10.0 -p a_brake:=3.0 -p a_acc:=3.0
```
Alți parametri: `N`, `tf`, `w_xy`, `w_psi`, `w_v`, `w_v_delta`, `w_a`, `a_max`, `a_min`, `speed_mode`, `vehicle` (`f1tenth` / `fullscale`).

## MPCC (pachetul `mpcc`, acados)
Simulatorul pornit separat (Terminal 1), cu `tire_model: 'pacejka'` în `sim.yaml`. În Terminal 2:
```bash
cd ~/f1tenth && source .venv/bin/activate && source /opt/ros/jazzy/setup.bash
colcon build --packages-select mpcc
source install/setup.bash
ros2 launch mpcc spielberg_mpcc_launch.py   # vs_max 20, N 40, tf 2.0, a_lat 9: ~28.75 s
```
Markere în Foxglove pe `/mpcc/markers`: linia de mijloc (gri), marginile pistei (albastru), predicția (roșu).
Reglaj (rezultatele în `docs/rezultate_mpcc.md`):
```bash
ros2 run mpcc mpcc_node --ros-args -p track:=spielberg -p tire:=pacejka -p vs_max:=20.0 -p N:=40 -p tf:=2.0 -p a_lat:=9.0
```
Alți parametri: `w_c`, `w_l`, `w_vs`, `w_v_delta`, `w_a`, `a_max`, `a_min`, `margin`, `vehicle`.

## SLAM (hartă cu `slam_toolbox`)
Instalare, o singură dată, într-un terminal normal (cere parola): `sudo apt install -y ros-jazzy-slam-toolbox`.

Terminal 1, simulatorul (Spielberg):
```bash
cd ~/f1tenth && source .venv/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py
```
Terminal 2, SLAM-ul (harta pe `/slam_map`, ca să nu se suprapună cu `/map` din simulator):
```bash
cd ~/f1tenth && source .venv/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file config/slam_spielberg.yaml -r map:=/slam_map
```
`slam_toolbox` e lifecycle node: pornește „unconfigured” și nu publică nimic până nu e activat. În alt terminal (cu ROS încărcat):
```bash
ros2 lifecycle set /slam_toolbox configure && ros2 lifecycle set /slam_toolbox activate
```
Terminal 3, tura de cartografiere cu gap follow, încet (o tură completă + ~20 m, apoi Ctrl+C):
```bash
cd ~/f1tenth && source .venv/bin/activate && source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 run gap_follow reactive_node --ros-args -p max_speed:=2.5
```
În Foxglove: topicul `/slam_map` în panoul 3D.

La final oprește DOAR gap follow-ul (harta e în memoria SLAM-ului) și salvează harta din alt terminal:
```bash
mkdir -p ~/f1tenth/maps
ros2 run nav2_map_server map_saver_cli -f ~/f1tenth/maps/spielberg_slam -t /slam_map
```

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

# Modificări locale ale simulatorului

Simulatorul (`f1tenth_gym_ros`, branch `dev-jazzy`, și `f1tenth_gym`, branch `dev-jax`) nu face parte din repo.
Modificările făcute în el sunt salvate aici ca patch-uri, ca rezultatele să poată fi reproduse.

| patch | repo | versiunea de bază | ce face |
|---|---|---|---|
| `f1tenth_gym_pacejka_tires.patch` | `src/f1tenth_gym_ros/f1tenth_gym` | `ec3b1a4` | adaugă `tire_model` în `VehicleParameters` și o variantă a modelului ST cu anvelope Pacejka simplificate: forța laterală se plafonează la μ·F_z, cu aceeași pantă în origine ca anvelopa liniară; fără alunecare combinată (cercul de frecare) |
| `f1tenth_gym_ros_tire_model.patch` | `src/f1tenth_gym_ros` | `2c01981` | parametrul `tire_model` (`'linear'` sau `'pacejka'`) în bridge, citit din `config/sim.yaml` |

Aplicare, după clonarea simulatorului:

```bash
cd ~/f1tenth/src/f1tenth_gym_ros && git apply ~/f1tenth/patches/f1tenth_gym_ros_tire_model.patch
cd f1tenth_gym && git apply ~/f1tenth/patches/f1tenth_gym_pacejka_tires.patch
```

Apoi în `config/sim.yaml`, sub `vehicle_params`: `tire_model: 'pacejka'` și un `colcon build` complet.

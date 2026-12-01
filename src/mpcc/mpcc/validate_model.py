"""Validarea modelului dinamic: același start și aceleași comenzi pentru modelul tău și pentru cel din simulator.

    ros2 run mpcc validate_model

Ambele modele se integrează cu RK4 la 0.01 s (ca simulatorul). Dacă f_dyn e corect, traiectoriile
coincid până la erori de rotunjire. Pe mașina reală, în locul simulatorului vin datele înregistrate.
"""
import numpy as np
from f1tenth_gym.envs.dynamic_models import (
    F1TENTH_VEHICLE_PARAMETERS,
    FULLSCALE_VEHICLE_PARAMETERS,
)
from f1tenth_gym.envs.dynamic_models.single_track import vehicle_dynamics_st

from mpcc.dynamic_model import F1TENTH, FULLSCALE, make_function, with_tire

DT = 0.01
NAMES = ['X', 'Y', 'delta', 'v', 'psi', 'r', 'beta']

# (nume, parametri model, parametri simulator, starea inițială, comanda în funcție de t, durata)
# starea: [X, Y, delta, v, psi, r, beta]; comanda: [v_delta, a]; v rămâne peste 0.5 m/s
SCENARIOS = [
    ('intrare în curbă, 5 m/s', F1TENTH, F1TENTH_VEHICLE_PARAMETERS,
     [0, 0, 0, 5.0, 0, 0, 0], lambda t: [0.5 if t < 0.2 else 0.0, 0.0], 2.0),
    ('accelerare în curbă, +3 m/s²', F1TENTH, F1TENTH_VEHICLE_PARAMETERS,
     [0, 0, 0.06, 6.0, 0, 0, 0], lambda t: [0.0, 3.0], 2.0),
    ('frânare în curbă, −4 m/s²', F1TENTH, F1TENTH_VEHICLE_PARAMETERS,
     [0, 0, 0.04, 10.0, 0, 0, 0], lambda t: [0.0, -4.0], 2.0),
    ('slalom, 8 m/s', F1TENTH, F1TENTH_VEHICLE_PARAMETERS,
     [0, 0, 0, 8.0, 0, 0, 0], lambda t: [0.8 * np.sin(2 * np.pi * t), 0.0], 2.0),
    ('mașina mare, 20 m/s, frânare în curbă', FULLSCALE, FULLSCALE_VEHICLE_PARAMETERS,
     [0, 0, 0.03, 20.0, 0, 0, 0], lambda t: [0.05, -3.0], 3.0),
    # anvelope Pacejka (tire_model 'pacejka' în sim.yaml): la limită forța laterală se plafonează
    ('Pacejka: curbă la limită, 8 m/s', with_tire(F1TENTH, 'pacejka'),
     F1TENTH_VEHICLE_PARAMETERS.with_updates(tire_model=1.0),
     [0, 0, 0, 8.0, 0, 0, 0], lambda t: [0.4 if t < 0.25 else 0.0, 0.0], 1.5),
    ('Pacejka: frânare în curbă, −6 m/s²', with_tire(F1TENTH, 'pacejka'),
     F1TENTH_VEHICLE_PARAMETERS.with_updates(tire_model=1.0),
     [0, 0, 0.08, 9.0, 0, 0, 0], lambda t: [0.0, -6.0], 1.0),
    ('Pacejka: mașina mare, 20 m/s', with_tire(FULLSCALE, 'pacejka'),
     FULLSCALE_VEHICLE_PARAMETERS.with_updates(tire_model=1.0),
     [0, 0, 0.0, 20.0, 0, 0, 0], lambda t: [0.15 if t < 0.5 else 0.0, 0.0], 2.0),
]


def rk4(f, x, u, dt):
    k1 = f(x, u)
    k2 = f(x + dt / 2 * k1, u)
    k3 = f(x + dt / 2 * k2, u)
    k4 = f(x + dt * k3, u)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simulate(f, x0, u_of_t, duration):
    xs = [np.array(x0, dtype=float)]
    for i in range(int(round(duration / DT))):
        u = np.array(u_of_t(i * DT), dtype=float)
        xs.append(rk4(f, xs[-1], u, DT))
    return np.array(xs)


def main():
    print(f'{"scenariu":42s} {"eroare poziție":>15s} {"eroare yaw":>11s} {"eroare r":>10s}  rezultat')
    for name, p_model, p_sim, x0, u_of_t, duration in SCENARIOS:
        sim_params = p_sim.to_array()
        f_sim = lambda x, u: vehicle_dynamics_st(x, u, sim_params)  # noqa: E731
        try:
            f_casadi = make_function(p_model)
        except NotImplementedError as e:
            print(f'{name:42s} {"—":>15s} {"—":>11s} {"—":>10s}  {e}')
            continue
        f_mine = lambda x, u: np.array(f_casadi(x, u)).flatten()  # noqa: E731

        ref = simulate(f_sim, x0, u_of_t, duration)
        mine = simulate(f_mine, x0, u_of_t, duration)

        pos = np.max(np.hypot(mine[:, 0] - ref[:, 0], mine[:, 1] - ref[:, 1]))
        yaw = np.max(np.abs(mine[:, 4] - ref[:, 4]))
        rr = np.max(np.abs(mine[:, 5] - ref[:, 5]))
        ok = pos < 0.01 and yaw < 0.01
        print(f'{name:42s} {pos:12.4f} m {yaw:8.4f} rad {rr:7.4f} r/s  {"OK" if ok else "DIFERĂ"}')
        if not ok:
            worst = np.argmax(np.max(np.abs(mine - ref), axis=0))
            print(f'{"":42s} cea mai mare diferență e la {NAMES[worst]}')


if __name__ == '__main__':
    main()

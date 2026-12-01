# Rezultate MPC (pentru licență)

MPC liniar de urmărire (Lab 7): model cinematic de bicicletă liniarizat la fiecare pas, orizont 8 × 0.1 s,
QP rezolvat cu cvxpy + OSQP (~5 ms pe rezolvare). Referință: aceeași linie ca la pure pursuit, cu profil de viteză.
Simulator: f1tenth_gym_ros (dev-jazzy) + f1tenth_gym (dev-jax). Un tur, timp raportat de simulator.

## Spielberg, `Spielberg_raceline_safe_0.6.csv`

Ponderi implicite din template: Qk = Qfk = diag(13.5, 13.5, 5.5, 13.0), Rk = Rdk = diag(0.01, 100.0).
Limite: MAX_SPEED 6.0, MAX_ACCEL 3.0, MAX_STEER 0.4189, MAX_DSTEER 180°/s.

| vmax | vmin | a_lat | a_brake | a_acc | tur [s] | atingeri | obs. |
|---|---|---|---|---|---|---|---|
| 5 | 3 | 6 | 3 | 3 | 66.28 | 0 | primul tur complet, stabil |
| 8 | 3 | 6 | 3 | 3 | 48.82 | 0 | MAX_SPEED 10; oscilează puțin |
| 10 | 3 | 6 | 3 | 3 | – | multe | virează stânga–dreapta la maxim de la start, lovește peretele |
| 10 | 3 | 6 | 3 | 3 | 45.35 | 0 | după fix-ul de referință (test headless; o atingere în turul 2 la (−61.5, 37.8)) |
| 10 | 3 | 6 | 3 | 3 | 45.34 / 44.78 | ? | rulat de Rareș, 2 ture; după fix-ul de referință |

## Probleme rezolvate pe parcurs
- OSQP: `new number of elements out of bounds` la pornirea de pe loc (v = 0 dă zerouri în A, B, iar structura memorată la prima rezolvare nu mai încape). Rezolvat cu `warm_start=False`.
- Unghiul yaw sare de la −π la +π; eroarea de ~2π făcea MPC-ul să vireze în perete. Rezolvat aducând referința de yaw lângă unghiul mașinii (`arctan2(sin d, cos d)`).
- Referința era întinsă cu viteza din profil: la start (v = 0, profil 10 m/s) punctele erau la 8 m în față, iar MPC-ul dădea viraj maxim stânga–dreapta. Rezolvat: pozițiile de referință se întind cu viteza actuală (minim 1 m/s), iar viteza de referință rămâne din profil.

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
| 10 | 3 | 6 | 3 | 3 | 45.35 | 0 | după fix-ul de referință; o atingere în turul 2 la (−61.5, 37.8) |
| 10 | 3 | 6 | 3 | 3 | 45.34 / 44.78 | ? | 2 ture; după fix-ul de referință |
| 10 | 3 | 7.5 | 3 | 4 | 45.42 / 44.78 | 0 | max_speed 13, max_accel 3; aproape fără oscilații |
| 12 | 3 | 7.5 | 3 | 6 | 43.12 / 42.10 | 0 | max_speed 13, max_accel 6 |
| 12 | 3 | 7.5 | 4.5 | 6 | 43.22 | 2 | max_speed 13, max_accel 6; atingeri la intrarea în cea mai strânsă curbă (−75.01, 51.76) și în penultima curbă (17.03, 24.29) |
| 12 | 3 | 8.5 | 3 | 6 | – | 6 | max_speed 13, max_accel 6; pierde controlul la viteze mari, oscilează pe drepte (predicția face bucle); atingeri la (−69.33, 43.60), (−74.95, 51.69), (−21.2, 48.97) |
| 12 | 3 | 7.5 | 3 | 6 | 42.07 | 3 | max_speed 13, max_accel 6, q_v 15; atingeri la (−73.12, 54.33), (−12.66, 42.66), (22.11, 19.60) |
| 12 | 3 | 7.5 | 3 | 6 | – | multe | max_speed 13, max_accel 6, q_v 15, q_xy 25; oscilează foarte puternic, nu termină turul |
| 12 | 3 | 7.5 | 3 | 6 | 42.19 | 3 | max_speed 13, max_accel 6, q_v 15; cu legătura la virajul anterior (dprev); oscilații doar la frânare; aceleași 3 atingeri, toate pe exteriorul curbei la ieșire |
| 12 | 3 | 7.0 | 3 | 6 | 41.89 | 4 | max_speed 13, max_accel 6, q_v 15, dprev; atingeri tot la ieșirea din curbe: (−73.15, 54.32), (−12.65, 42.68), (18.17, 23.63), (22.09, 19.68) |
| 12 | 3 | 7.0 | 3 | 4 | 41.06 | 2 | max_speed 13, max_accel 6, q_v 15, dprev; atingerea de la ieșirea din cea mai strânsă curbă a dispărut; rămân (−13.02, 42.10), (22.40, 18.63) |
| 12 | 3 | 7.0 | 3 | 3 | **40.27** / 40.02 / 40.02 | 0 / 1 / 0 | max_speed 13, max_accel 6, q_v 15, dprev; 3 ture; o atingere în turul 2 la intrarea în cea mai strânsă curbă (−75.00, 51.91); oscilează puțin la frânări |
| 12 | 3 | 7.5 | 3 | 3 | 39.74 / 40.09 | 1 / 1 | max_speed 13, max_accel 6, q_v 15, dprev; în penultima curbă oscilează, pierde controlul și lovește cu spatele la ieșire (22.40, 18.62), (22.30, 19.01) |
| 12 | 3 | 7.5 | 3 | 3 | 40.57 / 40.75 | 4 / 4 | max_speed 13, max_accel 6, q_v 15, dprev, rd_steer 200; taie curbele; atingeri în aceleași 4 locuri pe ambele ture: (−75.0, 51.75), (−13.85, 41.0), (−47.65, 26.55), (22.33, 18.9) |
| 12 | 3 | 7.0 | 3 | 3 | 40.26 / 40.02 | 0 / 0 | max_speed 13, max_accel 6, max_decel 4, q_v 15, dprev; oscilații mari la frânare |
| 12 | 3 | 7.0 | 3 | 3 | – | – | max_speed 13, max_accel 6, q_v 15, dprev, horizon 10; oscilații mari pe tot turul |

## Probleme rezolvate pe parcurs
- OSQP: `new number of elements out of bounds` la pornirea de pe loc (v = 0 dă zerouri în A, B, iar structura memorată la prima rezolvare nu mai încape). Rezolvat cu `warm_start=False`.
- Unghiul yaw sare de la −π la +π; eroarea de ~2π făcea MPC-ul să vireze în perete. Rezolvat aducând referința de yaw lângă unghiul mașinii (`arctan2(sin d, cos d)`).
- Referința era întinsă cu viteza din profil: la start (v = 0, profil 10 m/s) punctele erau la 8 m în față, iar MPC-ul dădea viraj maxim stânga–dreapta. Rezolvat: pozițiile de referință se întind cu viteza actuală (minim 1 m/s), iar viteza de referință rămâne din profil.

## Limite găsite
- a_lat 8.5: peste ~7.5 m/s² lateral, modelul cinematic (fără alunecare) nu mai descrie mașina din simulator (model dinamic cu anvelope). MPC-ul prezice greșit, corecțiile se amplifică și mașina pierde controlul. Motivație pentru MPC cu model dinamic.
- a_brake 4.5: nu câștigă timp față de 3; mașina intră prea repede în curbele strânse și iese larg.
- q_xy 25 (cu q_v 15): pondere prea mare pe poziție față de penalizarea virajului; corecții prea agresive, oscilații mari.
- rd_steer 200: virajul devine prea leneș, mașina taie curbele.
- a_acc 6 / 4: accelerarea tare cât mașina încă virează depășește aderența (cercul de frecare) și o scoate pe exteriorul curbei la ieșire. a_acc 3 e și mai rapid, și curat.
- max_decel: nu are efect real. Nodul trimite o viteză-țintă (v + a·DTK), iar regulatorul de viteză al simulatorului frânează cât poate (~8.7 m/s²), indiferent de frânarea planificată. Nepotrivirea predicție–realitate produce oscilații la frânare.
- Viteza trimisă ca inversul regulatorului P al simulatorului (v + a/k, k = 4.76 la accelerare, 19.02 la frânare), ca mașina să facă exact accelerația planificată: mult mai prost decât v + a·DTK, abandonat. Reglajul (a_acc 3, max_accel 6) era făcut pe comportamentul vechi.
- horizon 10 (1.0 s): oscilații pe tot turul; horizon 12 lovește peretele la start. Orizontul de 8 pași rămâne cel mai bun pentru modelul liniarizat.

## Configurația cea mai bună
vmax 12, vmin 3, a_lat 7.0, a_brake 3, a_acc 3, max_speed 13, max_accel 6, q_v 15 (restul ponderilor implicite), legătura cu virajul anterior → **40.27 / 40.02 / 40.02 s**.
Față de pure pursuit (38.8 s, aceeași linie): ~1.2 s mai lent, dar repetabil la sutimă de la un tur la altul.

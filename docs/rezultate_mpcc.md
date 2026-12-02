# Rezultate MPCC (Model Predictive Contouring Control)

MPCC cu modelul dinamic single-track (8 stări: cele 7 ale modelului + progresul s pe linia de mijloc), rezolvat cu
acados (SQP-RTI, HPIPM, cod C generat). Fără raceline și fără profil de viteză: controllerul primește doar linia de
mijloc și lățimea pistei și maximizează progresul. Linia de cursă rezultă din optimizare.

Cost (cele mai mici pătrate): e_c (contur) 0.1, e_l (lag) 100, v_s spre 25 m/s cu pondere 0.5, v_delta 1, a 0.1.
Constrângeri: |v_delta| ≤ 3.2 rad/s, a ∈ [−6, 6] m/s², |δ| ≤ 0.4189, 0 ≤ v_s ≤ vs_max,
−(w_left − 0.30) ≤ e_c ≤ (w_right − 0.30), |v·r| ≤ a_lat (ultimele două moi, cu slack).
Simulator: f1tenth_gym_ros (dev-jazzy) + f1tenth_gym (dev-jax), model ST, `tire_model: 'pacejka'`; modelul din MPCC
tot cu anvelope Pacejka.

## Spielberg, `Spielberg_centerline.csv` (343.3 m, lățime 2.2 m)

| vs_max | N | tf [s] | a_lat | tur [s] | atingeri | obs. |
|---|---|---|---|---|---|---|
| 8 | 20 | 1.0 | 8 | 44.20 / 44.20 / 44.21 | ? | taie curbele, folosește lățimea pistei |
| 12 | 20 | 1.0 | 8 | – | da | ratează primele două curbe: orizontul (12 m la 12 m/s) e mai scurt decât distanța de frânare |
| 12 | 30 | 1.5 | 8 | **32.72** | ? | |
| 12 | 40 | 2.0 | 8 | 32.49 / **32.50** | ? | |
| 20 | 40 | 2.0 | 8 | 29.27 / 29.14 / **29.14** | ? | |
| 20 | 40 | 2.0 | 9 | 28.86 / **28.75** | 0 | cea mai bună configurație (`spielberg_mpcc_launch.py`); alunecă, dar controlat |
| 20 | 40 | 2.0 | 10 | ? | ? | alunecă, controlat |

Timp de rezolvare (N = 40, Ryzen 9 9955HX): medie 0.55–0.87 ms, maxim 1.91 ms.

## Comparație pe anvelope Pacejka

| controller | linie | tur [s] |
|---|---|---|
| pure pursuit | raceline safe 0.6 + profil de viteză | – (se rotește înainte de a doua curbă) |
| MPC cinematic | raceline safe 0.6 + profil de viteză | – (se rotește înainte de a doua curbă) |
| NMPC | raceline safe 0.6 + profil de viteză (a_lat 8) | 32.90 |
| MPCC | doar linia de mijloc și lățimea pistei | **28.75** |

## Probleme rezolvate pe parcurs
- Fără constrângerea de aderență |v·r| ≤ a_lat, MPCC-ul împinge anvelopele dincolo de vârful curbei Pacejka, unde
  forța laterală scade, iar mașina se rotește la intrarea în prima curbă strânsă.
- La vs_max 12 cu orizont de 1 s, curba intră în orizont prea târziu pentru frânare. Rezolvat cu orizont de 1.5–2 s
  (pas de 50 ms).

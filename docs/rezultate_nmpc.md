# Rezultate MPC neliniar cu model dinamic (pentru licență)

MPC neliniar de urmărire (faza 3 din planul MPCC): model dinamic single-track (anvelope liniare, transfer de sarcină,
7 stări), scris în CasADi și validat față de simulator (`ros2 run mpcc validate_model`), rezolvat cu acados
(SQP-RTI, HPIPM, cod C generat). Orizont 20 × 0.05 s. Referință: aceeași linie și același profil de viteză ca la
pure pursuit și MPC-ul cinematic. Simulator: f1tenth_gym_ros (dev-jazzy) + f1tenth_gym (dev-jax), model ST.

## Spielberg, `Spielberg_raceline_safe_0.6.csv`

Ponderi implicite: xy 10, psi 5, v 2, v_delta 1, a 0.1. Limite: |v_delta| ≤ 3.2 rad/s, a ∈ [−6, 6] m/s², |δ| ≤ 0.4189.

| vmax | vmin | a_lat | a_brake | a_acc | tur [s] | atingeri | obs. |
|---|---|---|---|---|---|---|---|
| 8 | 3 | 6 | 3 | 3 | 47.10 / 47.10 | 0 / 0 | primul tur; MPC cinematic la vmax 8: 48.82 s |
| 12 | 3 | 7.0 | 3 | 3 | 39.76 / 39.63 | 0 / 0 | același profil ca cel mai bun MPC cinematic (40.27 / 40.02 s) |
| 12 | 3 | 8.0 | 3 | 3 | 38.71 / **38.59** | 0 / 0 | mai rapid decât pure pursuit (38.8 s); la a_lat 8 pure pursuit aluneca |
| 12 | 3 | 8.5 | 3 | 3 | 38.25 / **38.11** | 0 / 0 | aproape fără alunecare, aproape tot timpul pe linie; la a_lat 8.5 MPC-ul cinematic pierdea controlul |
| 12 | 3 | 9.0 | 3 | 3 | 37.82 / **37.68** | 0 / 0 | |
| 12 | 3 | 11.0 | 3 | 3 | 36.38 / **36.24** | 0 / 0 | |
| 12 | 3 | 20.0 | 3 | 3 | 32.70 / **32.56** | 0 / 0 | alunecă, dar controller-ul o ține |
| 15 | 3 | 20.0 | 3 | 3 | 31.35 / **31.04** | 0 / 0 | |
| 18 | 3 | 20.0 | 3 | 3 | 31.35 / 31.04 | 0 / 0 | identic cu vmax 15: cu a_acc 3 profilul ajunge doar la 16.9 m/s; limita e accelerarea |
| 20 | 3 | 20.0 | 3 | 5 | 29.13 / **29.05** | 0 / 0 | |
| 20 | 3 | 20.0 | 5 | 5 | 27.16 / **26.97** | ? | |

Timp de rezolvare: medie 0.10 ms, maxim 0.27 ms (MPC cinematic cu cvxpy + OSQP: ~5 ms).

Toate rulările de mai sus: `tire_model: 'linear'` (anvelopele originale ale simulatorului).

Atenție la interpretare: anvelopele modelului ST din simulator sunt liniare (forța laterală crește fără limită cu unghiul
de alunecare; μ doar scalează rigiditatea). Peste a_lat ≈ μ·g ≈ 10 m/s² rezultatele arată limita controller-ului în
simulator, nu ce ar putea face o mașină reală. Varianta realistă de comparat cu pure pursuit e a_lat ≈ 10.

## Simulator cu anvelope realiste (`tire_model: 'pacejka'`)

Modificare locală a simulatorului (patch-uri și explicații în `patches/`): forța laterală
F_y = D·sin(C·atan(B·α)), cu C = 1.5, B = C_S/C (aceeași pantă în origine ca anvelopa liniară) și D = μ·F_z.
Fără alunecare combinată: o primă variantă cu cercul de frecare, D = μ·F_z·√(1 − (a/(μ·g))²), făcea toate
controllerele să alunece „ca pe gheață”, pentru că regulatorul de viteză al simulatorului frânează și accelerează
în impulsuri de ~9 m/s², care consumau aproape toată aderența. Verificare în regim staționar, F1TENTH: accelerația laterală
maximă stabilă e ~9.9 m/s² (μ·g ≈ 10.3); peste, mașina derapează și se rotește. Modelul din MPC rămâne liniar,
deci aici există o nepotrivire model–realitate, ca pe mașina reală.

| controller | configurație | tur [s] | atingeri | obs. |
|---|---|---|---|---|
| NMPC (model cu anvelope liniare) | vmax 20, a_lat 10, a_brake 5, a_acc 5 | – | multe | alunecă și lovește în curba de la (−12…−15, 39…44); după impact solverul eșuează (status 4) |
| NMPC (model cu anvelope liniare) | vmax 20, a_lat 8, a_brake 5, a_acc 5 | 33.06 / **32.90** | ? | |
| pure pursuit | `spielberg_launch.py` (vmax 12, a_lat 7.5, a_brake 3, a_acc 4) | – | – | se rotește înainte de a doua curbă |
| MPC cinematic | `spielberg_launch.py` (vmax 12, a_lat 7.0, a_brake 3, a_acc 3) | – | – | se rotește înainte de a doua curbă |

Observație: pure pursuit și MPC-ul cinematic trimit viteza-țintă direct, iar regulatorul de viteză al simulatorului
frânează atunci cu ~9 m/s², indiferent de a_brake din profil. Transferul de sarcină descarcă spatele cu ~40%, iar
cu anvelope plafonate spatele scapă la intrarea în curbă (supravirare la frânare). NMPC-ul trimite viteza astfel
încât simulatorul să frâneze exact cât a planificat (speed_mode 'inverse') și are transferul de sarcină în model.

## Probleme rezolvate pe parcurs
- Ghicirea inițială implicită a acados are v = 0, unde modelul dinamic (termenii 1/v) nu e definit, iar solverul se bloca. Rezolvat punând ghicirea pe starea curentă, cu v ≥ 1 m/s.
- Unghiul roților nu e în odometrie. Folosirea valorii prezise peste un pas de orizont (50 ms), la mesaje care vin la 1–4 ms, umfla unghiul de la un mesaj la altul și mașina vira brusc la stânga. Rezolvat estimând unghiul cu regulatorul de direcție al simulatorului pe timpul real scurs.
- Pornirea de pe loc: sub ~1 m/s modelul dinamic nu e valid. Rezolvat cu „launch control”: drept, cu viteză-țintă fixă, până la 1.5 m/s, apoi preia MPC-ul. Comenzile de viteză negative sunt interzise.
- Orientarea sare cu 2π la ±π, iar acados pornește de la soluția precedentă: predicția făcea o buclă completă și mașina atingea peretele. Rezolvat ținând orientarea continuă.

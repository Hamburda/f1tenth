"""Modelul dinamic single-track (bicicletă cu anvelope liniare și transfer de sarcină).

Același model ca simulatorul (f1tenth_gym, dynamic_models/single_track.py, ramura v >= 0.5),
scris cu CasADi ca acados să-l poată deriva automat.
Explicațiile: https://claude.ai/artifact/2UnxoX1q78WivHLSmDF5oN

Starea x (7), în aceeași ordine ca simulatorul:
    x[0] X      poziția x a centrului de greutate [m]
    x[1] Y      poziția y [m]
    x[2] delta  unghiul roților din față [rad]
    x[3] v      viteza [m/s]
    x[4] psi    orientarea (yaw) [rad]
    x[5] r      viteza de rotire (yaw rate) [rad/s]
    x[6] beta   unghiul de derapaj [rad]
Comanda u (2):
    u[0] v_delta  viteza de rotire a volanului [rad/s]
    u[1] a        accelerația longitudinală [m/s^2]
"""
import casadi as ca

# parametrii din simulator (f1tenth_gym, dynamic_models/__init__.py)
F1TENTH = {
    'mu': 1.0489,   # coeficientul de frecare
    'C_Sf': 4.718,  # rigiditatea la viraj față, pe newton de sarcină [1/rad]
    'C_Sr': 5.4562, # rigiditatea la viraj spate [1/rad]
    'lf': 0.15875,  # centrul de greutate -> puntea față [m]
    'lr': 0.17145,  # centrul de greutate -> puntea spate [m]
    'h': 0.074,     # înălțimea centrului de greutate [m]
    'm': 3.74,      # masa [kg]
    'I': 0.04712,   # momentul de inerție la rotire [kg m^2]
    'g': 9.81,
    'tire': 'linear',  # 'linear' sau 'pacejka', ca tire_model din sim.yaml
    'pacejka_C': 1.5,  # factorul de formă Pacejka (același ca în simulator)
}

FULLSCALE = {
    'mu': 1.0489,
    'C_Sf': 20.89,
    'C_Sr': 20.89,
    'lf': 0.88392,
    'lr': 1.50876,
    'h': 0.557784,
    'm': 1225.8878467253344,
    'I': 1538.8533713561394,
    'g': 9.81,
    'tire': 'linear',
    'pacejka_C': 1.5,
}


def with_tire(p, tire):
    """O copie a parametrilor p cu alt model de anvelopă ('linear' sau 'pacejka')."""
    return {**p, 'tire': tire}


def f_dyn(x, u, p):
    """Derivatele stării: întoarce ca.vertcat(X_dot, Y_dot, delta_dot, v_dot, psi_dot, r_dot, beta_dot).

    x, u sunt vectori CasADi (sau numpy); p e unul din dicționarele de mai sus.
    Folosește ca.cos, ca.sin etc. (nu math/numpy), ca funcția să meargă și simbolic.
    """
    # 1. stările, comenzile și parametrii cu nume
    X = x[0]
    Y = x[1]
    delta = x[2]
    v = x[3]
    psi = x[4]
    r = x[5]
    beta = x[6]
    v_delta = u[0]
    a = u[1]

    mu = p['mu']
    C_Sf = p['C_Sf']
    C_Sr = p['C_Sr']
    lf = p['lf']
    lr = p['lr']
    h = p['h']
    m = p['m']
    I = p['I']
    g = p['g']
    l = lf + lr

    # TODO 2. sarcinile pe punți F_zf, F_zr (cu transferul de sarcină)
    F_zf=m*(g*lr-a*h)/l
    F_zr=m*(g*lf + a*h)/l
    # TODO 3. unghiurile de alunecare alpha_f, alpha_r
    alpha_f=delta-beta-(lf*r)/v
    alpha_r=-beta+(lr*r)/v
    # TODO 4. forțele laterale F_yf, F_yr
    if p['tire'] == 'pacejka':
        C=p['pacejka_C']
        F_yf=mu*F_zf*ca.sin(C*ca.atan(C_Sf/C * alpha_f))  
        F_yr=mu*F_zr*ca.sin(C*ca.atan(C_Sr/C * alpha_r))
    else: 
        F_yf=mu*C_Sf*F_zf*alpha_f
        F_yr=mu*C_Sr*F_zr*alpha_r
    # TODO 5. cele 7 derivate, în ordinea stărilor
    X_dot=v*ca.cos(psi+beta)
    Y_dot=v*ca.sin(psi+beta)
    delta_dot=v_delta
    v_dot=a
    psi_dot=r
    r_dot=(lf*F_yf - lr*F_yr)/I
    beta_dot=(F_yf +F_yr)/(m*v) - r
    return ca.vertcat(X_dot, Y_dot, delta_dot, v_dot, psi_dot, r_dot, beta_dot)



def make_function(p):
    """Împachetează f_dyn într-o ca.Function f(x, u) -> x_dot, pentru parametrii p."""
    x = ca.SX.sym('x', 7)
    u = ca.SX.sym('u', 2)
    return ca.Function('f_dyn', [x, u], [f_dyn(x, u, p)], ['x', 'u'], ['x_dot'])

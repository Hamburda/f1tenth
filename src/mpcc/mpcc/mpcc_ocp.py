"""MPCC (Model Predictive Contouring Control) cu modelul dinamic, rezolvat de acados (faza 4).

Diferența față de nmpc_ocp.py: nu mai urmărim un raceline. Primim doar pista (linia de mijloc,
parametrizată după lungimea de arc s, și lățimea ei) și cerem să avansăm cât mai mult pe ea.

Starea:  x = [X, Y, delta, v, psi, r, beta, s]   (indicii 0..7; s = progresul pe linia de mijloc [m])
Comanda: u = [v_delta, a, v_s]                  (indicii 0..2; v_s = viteza de progres, ds/dt = v_s)

La fiecare pas k nodul dă parametrii pistei în jurul progresului prezis s_c (vezi P_* mai jos);
linia de mijloc e aproximată local ca o dreaptă prin (X_c, Y_c), cu direcția phi:
    X_ref(s) = X_c + cos(phi) * (s - s_c)
    Y_ref(s) = Y_c + sin(phi) * (s - s_c)
Erorile:
    e_c =  sin(phi) * (X - X_ref) - cos(phi) * (Y - Y_ref)    (contur: cât de departe lateral; + = dreapta)
    e_l = -cos(phi) * (X - X_ref) - sin(phi) * (Y - Y_ref)    (lag: cât nu se potrivește s cu poziția)

Costul, ca cele mai mici pătrate (merge cu Gauss-Newton, ca la nmpc_ocp.py):
    y    = [e_c, e_l, v_s, v_delta, a]      yref = [0, 0, VS_TARGET, 0, 0]
    v_s comparat cu o valoare mare (VS_TARGET) = „recompensează progresul”: cu cât v_s e mai mare, cu atât mai bine
Constrângerea pistei:  -(w_left - margin) <= e_c <= (w_right - margin), moale (cu slack), ca solverul să nu cadă
dacă mașina iese puțin.
Constrângerea de aderență:  |v * r| <= a_lat  (accelerația laterală). Fără ea, MPCC-ul împinge anvelopele dincolo
de vârful curbei Pacejka, unde forța scade și mașina se rotește (testat: se învârtea la intrarea în prima curbă
strânsă, chiar cu modelul identic cu simulatorul).
"""
import os

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

from mpcc.dynamic_model import f_dyn

NX = 8
NU = 3
NY = 5
NY_E = 2
# parametrii pistei la fiecare pas: [X_c, Y_c, phi, s_c, w_left, w_right]
NP = 6
P_XC, P_YC, P_PHI, P_SC, P_WL, P_WR = range(NP)
# v_s e „tras” spre o valoare mai mare decât poate merge mașina, ca să vrea mereu să avanseze
VS_TARGET = 25.0


def build_solver(p, N=20, tf=1.0, weights=None, limits=None, margin=0.25, build_dir='/tmp/mpcc_acados'):
    """Construiește și compilează solverul MPCC. Întoarce un AcadosOcpSolver.

    p       parametrii mașinii (dynamic_model.F1TENTH, cu 'tire' ales)
    margin  cât păstrăm de la marginea pistei până la centrul mașinii [m] (jumătate de lățime + siguranță)
    """
    w = {'c': 0.1, 'l': 100.0, 'vs': 0.5, 'v_delta': 1.0, 'a': 0.1, 'slack': 1000.0}
    w.update(weights or {})
    lim = {'v_delta': 3.2, 'a_max': 6.0, 'a_min': -6.0, 'delta': 0.4189, 'vs_max': 20.0, 'a_lat': 8.0}
    lim.update(limits or {})

    ocp = AcadosOcp()
    x = ca.SX.sym('x', NX)
    u = ca.SX.sym('u', NU)
    track = ca.SX.sym('track', NP)

    # ------------------------------------------------------------------
    # TODO 1. Modelul extins
    model=AcadosModel()
    #   - primele 7 derivate sunt cele din f_dyn: f_dyn(x[:7], u[:2], p)
    dyn= f_dyn(x[:7],u[:2],p)
    #   - a 8-a: ds/dt = v_s, adică u[2]
    v_s=u[2]
    #   - model.f_expl_expr = ca.vertcat(<cele 7>, <a 8-a>)
    model.f_expl_expr=ca.vertcat(dyn,v_s)
    #   - model.x = x; model.u = u; model.p = track (parametrii pistei, schimbați la fiecare pas)
    model.x=x
    model.u=u
    model.p= track
    #   - model.name = 'mpcc_dyn'; ocp.model = model
    model.name='mpcc_dyn'
    ocp.model=model

    # ------------------------------------------------------------------
    # TODO 2. Erorile de contur și de lag (formulele de sus)
    #   - X, Y, s din x; X_c, Y_c, phi, s_c din track[P_XC], track[P_YC], ...
    #   - X_ref, Y_ref, apoi e_c și e_l
    X=x[0]
    Y=x[1]
    s=x[7]
    X_c=track[P_XC]
    Y_c=track[P_YC]
    phi=track[P_PHI]
    s_c=track[P_SC]
    X_ref=X_c+ ca.cos(phi)*(s-s_c)
    Y_ref=Y_c+ ca.sin(phi)*(s-s_c)
    e_c=ca.sin(phi)*(X-X_ref) - ca.cos(phi)*(Y-Y_ref)
    e_l=-ca.cos(phi)*(X-X_ref) - ca.sin(phi)*(Y-Y_ref)


    # ------------------------------------------------------------------
    # TODO 3. Orizontul și costul
    #   - ocp.solver_options.N_horizon = N; ocp.solver_options.tf = tf
    #   - cost_type și cost_type_e = 'NONLINEAR_LS'
    #   - model.cost_y_expr   = ca.vertcat(e_c, e_l, v_s, v_delta, a)       (5, ca NY)
    #   - model.cost_y_expr_e = ca.vertcat(e_c, e_l)                         (2, ca NY_E)
    #   - W = diag(w['c'], w['l'], w['vs'], w['v_delta'], w['a']); W_e = diag(w['c'], w['l'])
    #   - yref = [0, 0, VS_TARGET, 0, 0]; yref_e = [0, 0]
    ocp.solver_options.N_horizon = N
    ocp.solver_options.tf = tf
    
    ocp.cost.cost_type = 'NONLINEAR_LS' 
    ocp.cost.cost_type_e = 'NONLINEAR_LS'
    v_delta=u[0]
    a=u[1]
    model.cost_y_expr   = ca.vertcat(e_c,e_l,v_s,v_delta,a) 
    model.cost_y_expr_e = ca.vertcat(e_c,e_l)  
    ocp.cost.W   = np.diag([w['c'],w['l'],w['vs'],w['v_delta'],w['a']])  
    ocp.cost.W_e = np.diag([w['c'],w['l']])  
    ocp.cost.yref = np.array([0,0,VS_TARGET,0,0])
    ocp.cost.yref_e = np.zeros(NY_E)  
    # ------------------------------------------------------------------
    # TODO 4. Constrângerile
    #   - comenzi: idxbu = [0, 1, 2]; lbu = [-v_delta, a_min, 0]; ubu = [v_delta, a_max, vs_max]
    #     (v_s >= 0: nu mergem înapoi pe pistă)
    ocp.constraints.idxbu = np.array([0, 1,2])
    ocp.constraints.lbu = np.array([-lim['v_delta'], lim['a_min'],0])
    ocp.constraints.ubu = np.array([lim['v_delta'], lim['a_max'],lim['vs_max']])
    #   - delta: idxbx = [2]; lbx/ubx = ±lim['delta']
    ocp.constraints.idxbx = np.array([2])      
    ocp.constraints.lbx  = np.array([-lim['delta']]) 
    ocp.constraints.ubx = np.array([lim['delta']])
    #   - starea inițială: ocp.constraints.x0 = np.zeros(NX)
    ocp.constraints.x0 = np.zeros(NX)
    #   - pista și aderența, ca o constrângere neliniară h cu 2 componente:
    v = x[3] 
    r = x[5]
    model.con_h_expr = ca.vertcat(e_c, v * r)          
    #   v*r = accelerația laterală)
   
    ocp.constraints.lh = np.array([-10.0, -lim['a_lat']])
    ocp.constraints.uh = np.array([10.0, lim['a_lat']])
    #       (pentru e_c, valorile reale ±(lățime - margin) le pune nodul la fiecare pas, din lățimile pistei)

    # ------------------------------------------------------------------
    # constrângerea pistei e „moale”: o poți încălca, dar plătești mult (slack). Așa solverul nu cade
    # dacă mașina e deja puțin peste margine (gata scris)
    ocp.constraints.idxsh = np.array([0, 1])
    ocp.cost.zl = np.array([w['slack']] * 2)
    ocp.cost.zu = np.array([w['slack']] * 2)
    ocp.cost.Zl = np.array([w['slack']] * 2)
    ocp.cost.Zu = np.array([w['slack']] * 2)
    ocp.parameter_values = np.zeros(NP)

    so = ocp.solver_options
    so.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    so.hessian_approx = 'GAUSS_NEWTON'
    so.integrator_type = 'ERK'
    so.nlp_solver_type = 'SQP_RTI'

    os.makedirs(build_dir, exist_ok=True)
    ocp.code_export_directory = os.path.join(build_dir, 'c_generated_code')
    return AcadosOcpSolver(ocp, json_file=os.path.join(build_dir, 'mpcc_ocp.json'), verbose=False)

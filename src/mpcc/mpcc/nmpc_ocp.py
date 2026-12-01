"""MPC neliniar de urmărire cu modelul dinamic, rezolvat de acados (faza 3).

Aceeași idee ca în Lab 7 (urmărește raceline-ul cu profilul de viteză), dar:
  - modelul e f_dyn (dinamic, cu alunecare), nu cel cinematic liniarizat de mână;
  - acados lucrează direct cu modelul neliniar și generează cod C (rezolvare în ~0.1 ms).

Legătura cu Lab 7:
  Lab 7 (cvxpy)                         aici (acados)
  self.xk, self.uk (variabile)          ocp.model.x, ocp.model.u (simboluri CasADi)
  x[k+1] = A x + B u + C                ocp.model.f_expl_expr = f_dyn(x, u, p)   (acados integrează singur)
  quad_form(x - ref, Q) + quad_form(u, R)   cost NONLINEAR_LS: (y - yref)^T W (y - yref)
  constraints += [...]                  ocp.constraints.lbu/ubu, lbx/ubx
  x[0] == x0                            ocp.constraints.x0 (și la fiecare pas solver.set(0, 'lbx'/'ubx', x0))
  TK = 8, DTK = 0.1                     N_horizon, tf (pas = tf / N)

Starea și comanda: vezi dynamic_model.py.
  x = [X, Y, delta, v, psi, r, beta]   (indicii 0..6)
  u = [v_delta, a]                     (indicii 0..1)
"""
import os

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver

from mpcc.dynamic_model import f_dyn

# vectorul y din cost: ce mărimi comparăm cu referința, în ordinea asta
#   la fiecare pas:  y   = [X, Y, psi, v, v_delta, a]   (6)
#   la ultimul pas:  y_e = [X, Y, psi, v]               (4)
NY = 6
NY_E = 4


def build_solver(p, N=20, tf=1.0, weights=None, limits=None, build_dir='/tmp/nmpc_acados'):
    """Construiește și compilează solverul. Întoarce un AcadosOcpSolver.

    p        parametrii mașinii (F1TENTH sau FULLSCALE din dynamic_model.py)
    N, tf    numărul de pași și orizontul în secunde (pasul = tf / N)
    weights  ponderile costului (dict), vezi mai jos
    limits   limitele (dict), vezi mai jos
    """
    w = {'xy': 10.0, 'psi': 5.0, 'v': 2.0, 'v_delta': 1.0, 'a': 0.1}
    w.update(weights or {})
    lim = {'v_delta': 3.2, 'a_max': 6.0, 'a_min': -6.0, 'delta': 0.4189}
    lim.update(limits or {})

    ocp = AcadosOcp()

    # ------------------------------------------------------------------
    # TODO 1. Modelul
    #   - simbolurile: x = ca.SX.sym('x', 7), u = ca.SX.sym('u', 2)
    x = ca.SX.sym('x', 7)
    u = ca.SX.sym('u', 2)
    #   - model = AcadosModel(); model.name = 'nmpc_dyn'
    model = AcadosModel()
    model.name = 'nmpc_dyn'
    #   - model.x = x; model.u = u
    #   - model.f_expl_expr = f_dyn(x, u, p)     (derivatele: acados integrează singur)
    model.x = x
    model.u = u
    model.f_expl_expr = f_dyn(x, u, p)
    #   - ocp.model = model
    ocp.model = model
    # ------------------------------------------------------------------
    # TODO 2. Orizontul
    ocp.solver_options.N_horizon = N
    ocp.solver_options.tf = tf

    # ------------------------------------------------------------------
    # TODO 3. Costul (cele mai mici pătrate neliniare)
    ocp.cost.cost_type = 'NONLINEAR_LS' 
    ocp.cost.cost_type_e = 'NONLINEAR_LS'
    model.cost_y_expr   = ca.vertcat(x[0],x[1],x[4],x[3], u[0],u[1]) 
    model.cost_y_expr_e = ca.vertcat(x[0],x[1],x[4],x[3])  
    ocp.cost.W   = np.diag([w['xy'],w['xy'],w['psi'],w['v'],w['v_delta'],w['a']])  
    ocp.cost.W_e = np.diag([w['xy'],w['xy'],w['psi'],w['v']])  
    ocp.cost.yref = np.zeros(NY)
    ocp.cost.yref_e = np.zeros(NY_E)  

    # ------------------------------------------------------------------
    # TODO 4. Constrângerile
    ocp.constraints.idxbu = np.array([0, 1])   
    ocp.constraints.lbu = np.array([-lim['v_delta'], lim['a_min']])
    ocp.constraints.ubu = np.array([lim['v_delta'], lim['a_max']])
    ocp.constraints.idxbx = np.array([2])      
    ocp.constraints.lbx  = np.array([-lim['delta']]) 
    ocp.constraints.ubx = np.array([lim['delta']])
    ocp.constraints.x0 = np.zeros(7)        

    # ------------------------------------------------------------------
    # setările solverului (gata scrise)
    so = ocp.solver_options
    so.qp_solver = 'PARTIAL_CONDENSING_HPIPM'
    so.hessian_approx = 'GAUSS_NEWTON'
    so.integrator_type = 'ERK'          # Runge-Kutta explicit, ca la validare
    so.nlp_solver_type = 'SQP_RTI'      # o singură iterație pe mesaj de odometrie: real-time

    os.makedirs(build_dir, exist_ok=True)
    ocp.code_export_directory = os.path.join(build_dir, 'c_generated_code')
    return AcadosOcpSolver(ocp, json_file=os.path.join(build_dir, 'nmpc_ocp.json'), verbose=False)

#!/usr/bin/env python3
"""Precompute deterministic teaching data for the MPC Speed & Steering wireframe.

All cubic spline courses (`CubicSpline2D`), yaw unwrapping (`smooth_yaw`),
horizon reference extraction (`calc_ref_trajectory`), affine Taylor vehicle
linearization (`get_linear_model_matrix`), iterative linear MPC QP solves
(`iterative_linear_mpc_control` + `linear_mpc_control` solved to < 1e-12 exact
KKT optimality via Goldfarb-Idnani dual active-set QP), and closed-loop
switchback simulations strictly mirror:
  - PathTracking/model_predictive_speed_and_steer_control/model_predictive_speed_and_steer_control.py
  - PathPlanning/CubicSpline/cubic_spline_planner.py
and are verified (< 1e-11) against the repository module.
"""

from __future__ import annotations

import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import types

# Repository default constants in model_predictive_speed_and_steer_control.py
NX = 4  # [x, y, v, yaw]
NU = 2  # [accel, steer]
DEFAULT_T = 5
DEFAULT_R = [0.01, 0.01]
DEFAULT_RD = [0.01, 1.0]
DEFAULT_Q = [1.0, 1.0, 0.5, 0.5]
DEFAULT_QF = [1.0, 1.0, 0.5, 0.5]

GOAL_DIS = 1.5
STOP_SPEED = 0.5 / 3.6
MAX_TIME = 500.0
MAX_ITER = 3
DU_TH = 0.1
TARGET_SPEED = 10.0 / 3.6  # 2.7778 m/s
N_IND_SEARCH = 10
DT = 0.2

LENGTH = 4.5
WIDTH = 2.0
BACKTOWHEEL = 1.0
WB = 2.5

MAX_STEER = math.radians(45.0)
MAX_DSTEER = math.radians(30.0)  # MAX_DSTEER * DT = 6.0 deg/step!
MAX_SPEED = 55.0 / 3.6
MIN_SPEED = -20.0 / 3.6
MAX_ACCEL = 1.0


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def pi_2_pi_pure(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def np_arange_pure(start: float, stop: float, step: float) -> list[float]:
    if stop <= start:
        return []
    n = int(math.ceil((stop - start) / step))
    vals = [start + i * step for i in range(max(0, n))]
    while vals and vals[-1] >= stop:
        vals.pop()
    return vals


# ---------- Pure-Python Dense Linear Algebra & Exact Dual Active-Set QP ----------


def mat_zeros(rows: int, cols: int) -> list[list[float]]:
    return [[0.0 for _ in range(cols)] for _ in range(rows)]


def mat_eye(n: int) -> list[list[float]]:
    m = mat_zeros(n, n)
    for i in range(n):
        m[i][i] = 1.0
    return m


def mat_transpose(a: list[list[float]]) -> list[list[float]]:
    rows, cols = len(a), len(a[0])
    return [[a[r][c] for r in range(rows)] for c in range(cols)]


def mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    ra, ca = len(a), len(a[0])
    rb, cb = len(b), len(b[0])
    if ca != rb:
        raise ValueError(f"Shape mismatch: ({ra},{ca}) @ ({rb},{cb})")
    out = mat_zeros(ra, cb)
    for i in range(ra):
        row_out = out[i]
        for k in range(ca):
            aik = a[i][k]
            if aik == 0.0:
                continue
            bk = b[k]
            for j in range(cb):
                row_out[j] += aik * bk[j]
    return out


def mat_vec(a: list[list[float]], x: list[float]) -> list[float]:
    return [sum(aij * xj for aij, xj in zip(row, x)) for row in a]


def vec_dot(a: list[float], b: list[float]) -> float:
    return sum(x * y for x, y in zip(a, b))


def solve_linear_system(a: list[list[float]], b_vec: list[float]) -> list[float]:
    """Gaussian elimination with partial pivoting for A x = b."""
    n = len(a)
    aug = [list(map(float, a[i])) + [float(b_vec[i])] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-14:
            raise ValueError("Singular matrix in solve_linear_system")
        aug[col], aug[piv] = aug[piv], aug[col]
        div = aug[col][col]
        for j in range(col, n + 1):
            aug[col][j] /= div
        for r in range(n):
            if r != col and aug[r][col] != 0.0:
                factor = aug[r][col]
                for j in range(col, n + 1):
                    aug[r][j] -= factor * aug[col][j]
    return [aug[i][n] for i in range(n)]


def solve_strictly_convex_qp(
    h_mat: list[list[float]],
    g_vec: list[float],
    g_ineq: list[list[float]],
    h_ineq: list[float],
) -> tuple[list[float], list[float], float]:
    """Goldfarb-Idnani exact dual active-set solver for:
        min_u  0.5 * u^T H u + g^T u   subject to   G u <= h
    where H is symmetric strictly positive definite.
    Returns (u_opt, dual_lambda, max_kkt_error).
    """
    n = len(g_vec)
    m = len(h_ineq)

    # Unconstrained optimum: H u = -g
    u = solve_linear_system(h_mat, [-v for v in g_vec])
    active: list[int] = []
    lam_active: list[float] = []

    for _outer in range(8 * (n + m) + 40):
        # Find most violated inequality
        best_p = -1
        max_viol = 1e-11
        active_set = set(active)
        for i in range(m):
            if i in active_set:
                continue
            viol = vec_dot(g_ineq[i], u) - h_ineq[i]
            if viol > max_viol:
                max_viol = viol
                best_p = i

        if best_p < 0:
            break

        lam_p = 0.0
        while True:
            k_act = len(active)
            # Assemble KKT system of size (n + k_act):
            # [ H    G_W^T ] [ du ]   [ -g_p ]
            # [ G_W    0   ] [ dr ] = [   0  ]
            kkt_dim = n + k_act
            kkt = mat_zeros(kkt_dim, kkt_dim)
            rhs = [0.0] * kkt_dim
            for r in range(n):
                for c in range(n):
                    kkt[r][c] = h_mat[r][c]
                rhs[r] = -g_ineq[best_p][r]
            for idx_a, act_row in enumerate(active):
                gw = g_ineq[act_row]
                for c in range(n):
                    kkt[n + idx_a][c] = gw[c]
                    kkt[c][n + idx_a] = gw[c]

            sol = solve_linear_system(kkt, rhs)
            du = sol[:n]
            dr = sol[n:]  # d(lam_active) / d(lam_p)

            # Dual blocking step t1 to keep lam_active + t * dr >= 0
            t1 = math.inf
            drop_local_idx = -1
            for idx_a in range(k_act):
                if dr[idx_a] < -1e-14:
                    cand_t = -lam_active[idx_a] / dr[idx_a]
                    if cand_t < t1:
                        t1 = cand_t
                        drop_local_idx = idx_a

            # Primal step t2 to satisfy G_p (u + t2 * du) = h_p
            gp_du = vec_dot(g_ineq[best_p], du)
            if abs(gp_du) < 1e-13:
                t2 = math.inf
            else:
                t2 = (h_ineq[best_p] - vec_dot(g_ineq[best_p], u)) / gp_du

            t_step = min(t1, t2)
            if not math.isfinite(t_step):
                raise RuntimeError("Dual unbounded => primal QP infeasible!")

            for j in range(n):
                u[j] += t_step * du[j]
            for idx_a in range(k_act):
                lam_active[idx_a] = max(0.0, lam_active[idx_a] + t_step * dr[idx_a])
            lam_p += t_step

            if t2 <= t1 + 1e-14:
                # Full step: best_p enters active set!
                active.append(best_p)
                lam_active.append(max(0.0, lam_p))
                break
            else:
                # Partial step: drop blocking constraint from active set and continue
                active.pop(drop_local_idx)
                lam_active.pop(drop_local_idx)

    # Assemble full dual vector and verify exact KKT conditions!
    lam_full = [0.0] * m
    for idx_a, act_row in enumerate(active):
        lam_full[act_row] = lam_active[idx_a]

    # 1. Stationarity: H u + g + G^T lam == 0
    hu = mat_vec(h_mat, u)
    stat_err = 0.0
    for j in range(n):
        gt_lam_j = sum(g_ineq[i][j] * lam_full[i] for i in range(m) if lam_full[i] > 0.0)
        stat_err = max(stat_err, abs(hu[j] + g_vec[j] + gt_lam_j))

    # 2. Primal feasibility: G u - h <= 0
    prim_err = max(0.0, *(vec_dot(g_ineq[i], u) - h_ineq[i] for i in range(m)))
    # 3. Dual feasibility: lam >= 0
    dual_err = max(0.0, *(-v for v in lam_full))
    # 4. Complementary slackness: |lam_i * (G_i u - h_i)| == 0
    comp_err = max(
        abs(lam_full[i] * (vec_dot(g_ineq[i], u) - h_ineq[i])) for i in range(m)
    )
    kkt_err = max(stat_err, prim_err, dual_err, comp_err)
    if kkt_err > 1e-8:
        raise AssertionError(f"QP KKT residual too large: {kkt_err:.3e}")

    return u, lam_full, kkt_err


# ---------- Pure-Python CubicSpline2D Mirror ----------


class PureCubicSpline1D:
    def __init__(self, x: list[float], y: list[float]) -> None:
        h = [x[i + 1] - x[i] for i in range(len(x) - 1)]
        if any(v < 0 for v in h):
            raise ValueError("x coordinates must be sorted in ascending order")
        self.x = list(x)
        self.y = list(y)
        self.nx = len(x)
        self.a = [float(iy) for iy in y]

        a_mat = mat_zeros(self.nx, self.nx)
        a_mat[0][0] = 1.0
        for i in range(self.nx - 1):
            if i != self.nx - 2:
                a_mat[i + 1][i + 1] = 2.0 * (h[i] + h[i + 1])
            a_mat[i + 1][i] = h[i]
            a_mat[i][i + 1] = h[i]
        a_mat[0][1] = 0.0
        a_mat[self.nx - 1][self.nx - 2] = 0.0
        a_mat[self.nx - 1][self.nx - 1] = 1.0

        b_vec = [0.0] * self.nx
        for i in range(self.nx - 2):
            b_vec[i + 1] = (
                3.0 * (self.a[i + 2] - self.a[i + 1]) / h[i + 1]
                - 3.0 * (self.a[i + 1] - self.a[i]) / h[i]
            )

        self.c = solve_linear_system(a_mat, b_vec)
        self.b: list[float] = []
        self.d: list[float] = []
        for i in range(self.nx - 1):
            d_val = (self.c[i + 1] - self.c[i]) / (3.0 * h[i])
            b_val = (self.a[i + 1] - self.a[i]) / h[i] - h[i] * (
                2.0 * self.c[i] + self.c[i + 1]
            ) / 3.0
            self.d.append(d_val)
            self.b.append(b_val)

    def _search_index(self, x: float) -> int:
        return bisect.bisect(self.x, x) - 1

    def calc_position(self, x: float) -> float:
        i = self._search_index(x)
        dx = x - self.x[i]
        return (
            self.a[i]
            + self.b[i] * dx
            + self.c[i] * (dx**2)
            + self.d[i] * (dx**3)
        )

    def calc_first_derivative(self, x: float) -> float:
        i = self._search_index(x)
        dx = x - self.x[i]
        return self.b[i] + 2.0 * self.c[i] * dx + 3.0 * self.d[i] * (dx**2)

    def calc_second_derivative(self, x: float) -> float:
        i = self._search_index(x)
        dx = x - self.x[i]
        return 2.0 * self.c[i] + 6.0 * self.d[i] * dx


class PureCubicSpline2D:
    def __init__(self, x: list[float], y: list[float]) -> None:
        s = [0.0]
        acc = 0.0
        for i in range(len(x) - 1):
            acc += math.hypot(x[i + 1] - x[i], y[i + 1] - y[i])
            s.append(acc)
        self.s = s
        self.sx = PureCubicSpline1D(self.s, x)
        self.sy = PureCubicSpline1D(self.s, y)

    def calc_position(self, s: float) -> tuple[float, float]:
        return self.sx.calc_position(s), self.sy.calc_position(s)

    def calc_curvature(self, s: float) -> float:
        dx = self.sx.calc_first_derivative(s)
        ddx = self.sx.calc_second_derivative(s)
        dy = self.sy.calc_first_derivative(s)
        ddy = self.sy.calc_second_derivative(s)
        return (ddy * dx - ddx * dy) / ((dx**2 + dy**2) ** 1.5)

    def calc_yaw(self, s: float) -> float:
        dx = self.sx.calc_first_derivative(s)
        dy = self.sy.calc_first_derivative(s)
        return math.atan2(dy, dx)


def calc_spline_course_pure(
    x: list[float], y: list[float], ds: float = 1.0
) -> tuple[list[float], list[float], list[float], list[float], list[float]]:
    sp = PureCubicSpline2D(x, y)
    s_list = np_arange_pure(0.0, sp.s[-1], ds)
    rx, ry, ryaw, rk = [], [], [], []
    for i_s in s_list:
        ix, iy = sp.calc_position(i_s)
        rx.append(ix)
        ry.append(iy)
        ryaw.append(sp.calc_yaw(i_s))
        rk.append(sp.calc_curvature(i_s))
    return rx, ry, ryaw, rk, s_list


# ---------- Pure-Python MPC Speed & Steering Mirror ----------


@dataclass
class PureMPCConfig:
    horizon: int = DEFAULT_T
    dt: float = DT
    wb: float = WB
    q_diag: tuple[float, float, float, float] = (1.0, 1.0, 0.5, 0.5)
    qf_diag: tuple[float, float, float, float] = (1.0, 1.0, 0.5, 0.5)
    r_diag: tuple[float, float] = (0.01, 0.01)
    rd_diag: tuple[float, float] = (0.01, 1.0)
    max_steer: float = MAX_STEER
    max_dsteer: float = MAX_DSTEER
    max_speed: float = MAX_SPEED
    min_speed: float = MIN_SPEED
    max_accel: float = MAX_ACCEL
    max_iter: int = MAX_ITER
    du_th: float = DU_TH


@dataclass
class PureState:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0


def get_linear_model_matrix_pure(
    v: float, phi: float, delta: float, dt: float = DT, wb: float = WB
) -> tuple[list[list[float]], list[list[float]], list[float]]:
    a = mat_eye(NX)
    a[0][2] = dt * math.cos(phi)
    a[0][3] = -dt * v * math.sin(phi)
    a[1][2] = dt * math.sin(phi)
    a[1][3] = dt * v * math.cos(phi)
    a[3][2] = dt * math.tan(delta) / wb

    b = mat_zeros(NX, NU)
    b[2][0] = dt
    b[3][1] = dt * v / (wb * (math.cos(delta) ** 2))

    c = [
        dt * v * math.sin(phi) * phi,
        -dt * v * math.cos(phi) * phi,
        0.0,
        -dt * v * delta / (wb * (math.cos(delta) ** 2)),
    ]
    return a, b, c


def update_state_pure(
    state: PureState, a_cmd: float, delta_cmd: float, cfg: PureMPCConfig
) -> PureState:
    dl = max(-cfg.max_steer, min(cfg.max_steer, delta_cmd))
    nx = state.x + state.v * math.cos(state.yaw) * cfg.dt
    ny = state.y + state.v * math.sin(state.yaw) * cfg.dt
    nyaw = state.yaw + state.v / cfg.wb * math.tan(dl) * cfg.dt
    nv = state.v + a_cmd * cfg.dt
    nv = max(cfg.min_speed, min(cfg.max_speed, nv))
    return PureState(x=nx, y=ny, yaw=nyaw, v=nv)


def smooth_yaw_pure(yaw_list: list[float]) -> list[float]:
    yaw = list(yaw_list)
    for i in range(len(yaw) - 1):
        dyaw = yaw[i + 1] - yaw[i]
        while dyaw >= math.pi / 2.0:
            yaw[i + 1] -= math.pi * 2.0
            dyaw = yaw[i + 1] - yaw[i]
        while dyaw <= -math.pi / 2.0:
            yaw[i + 1] += math.pi * 2.0
            dyaw = yaw[i + 1] - yaw[i]
    return yaw


def calc_speed_profile_pure(
    cx: list[float], cy: list[float], cyaw: list[float], target_speed: float
) -> list[float]:
    speed_profile = [target_speed] * len(cx)
    direction = 1.0
    for i in range(len(cx) - 1):
        dx = cx[i + 1] - cx[i]
        dy = cy[i + 1] - cy[i]
        move_dir = math.atan2(dy, dx)
        if dx != 0.0 and dy != 0.0:
            dangle = abs(pi_2_pi_pure(move_dir - cyaw[i]))
            direction = -1.0 if dangle >= math.pi / 4.0 else 1.0
        speed_profile[i] = -target_speed if direction != 1.0 else target_speed
    speed_profile[-1] = 0.0
    return speed_profile


def get_switch_back_course_pure(
    dl: float = 1.0,
) -> tuple[list[float], list[float], list[float], list[float]]:
    ax1 = [0.0, 30.0, 6.0, 20.0, 35.0]
    ay1 = [0.0, 0.0, 20.0, 35.0, 20.0]
    cx, cy, cyaw, ck, _ = calc_spline_course_pure(ax1, ay1, ds=dl)

    ax2 = [35.0, 10.0, 0.0, 0.0]
    ay2 = [20.0, 30.0, 5.0, 0.0]
    cx2, cy2, cyaw2, ck2, _ = calc_spline_course_pure(ax2, ay2, ds=dl)
    cyaw2 = [yaw - math.pi for yaw in cyaw2]

    cx.extend(cx2)
    cy.extend(cy2)
    cyaw.extend(cyaw2)
    ck.extend(ck2)
    return cx, cy, cyaw, ck


def calc_nearest_index_pure(
    state: PureState,
    cx: list[float],
    cy: list[float],
    cyaw: list[float],
    pind: int,
) -> tuple[int, float]:
    end_i = min(len(cx), pind + N_IND_SEARCH)
    dx = [state.x - icx for icx in cx[pind:end_i]]
    dy = [state.y - icy for icy in cy[pind:end_i]]
    d = [ix * ix + iy * iy for ix, iy in zip(dx, dy)]
    mind = min(d)
    ind = d.index(mind) + pind
    dist = math.sqrt(mind)
    dxl = cx[ind] - state.x
    dyl = cy[ind] - state.y
    angle = pi_2_pi_pure(cyaw[ind] - math.atan2(dyl, dxl))
    if angle < 0.0:
        dist *= -1.0
    return ind, dist


def calc_ref_trajectory_pure(
    state: PureState,
    cx: list[float],
    cy: list[float],
    cyaw: list[float],
    ck: list[float],
    sp: list[float],
    dl: float,
    pind: int,
    horizon: int = DEFAULT_T,
    dt: float = DT,
) -> tuple[list[list[float]], int, list[list[float]]]:
    xref = mat_zeros(NX, horizon + 1)
    dref = mat_zeros(1, horizon + 1)
    ncourse = len(cx)

    ind, _ = calc_nearest_index_pure(state, cx, cy, cyaw, pind)
    if pind >= ind:
        ind = pind

    xref[0][0] = cx[ind]
    xref[1][0] = cy[ind]
    xref[2][0] = sp[ind]
    xref[3][0] = cyaw[ind]
    dref[0][0] = 0.0

    travel = 0.0
    for i in range(1, horizon + 1):
        travel += abs(state.v) * dt
        dind = int(round(travel / dl))
        t_idx = min(ncourse - 1, ind + dind)
        xref[0][i] = cx[t_idx]
        xref[1][i] = cy[t_idx]
        xref[2][i] = sp[t_idx]
        xref[3][i] = cyaw[t_idx]
        dref[0][i] = 0.0
        _ = ck

    return xref, ind, dref


def predict_motion_pure(
    x0: list[float],
    oa: list[float],
    od: list[float],
    cfg: PureMPCConfig,
) -> list[list[float]]:
    xbar = mat_zeros(NX, cfg.horizon + 1)
    for i in range(NX):
        xbar[i][0] = x0[i]
    st = PureState(x=x0[0], y=x0[1], v=x0[2], yaw=x0[3])
    for t_step in range(cfg.horizon):
        st = update_state_pure(st, oa[t_step], od[t_step], cfg)
        xbar[0][t_step + 1] = st.x
        xbar[1][t_step + 1] = st.y
        xbar[2][t_step + 1] = st.v
        xbar[3][t_step + 1] = st.yaw
    return xbar


def linear_mpc_control_pure(
    xref: list[list[float]],
    xbar: list[list[float]],
    x0: list[float],
    dref: list[list[float]],
    cfg: PureMPCConfig,
) -> tuple[
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    float,
]:
    """Condense equality dynamics x_{t+1} = A_t x_t + B_t u_t + C_t and solve exact QP."""
    hz = cfg.horizon
    nu_total = NU * hz

    # x_t = f_aff[t] + s_mat[t] @ U
    f_aff: list[list[float]] = [list(x0)]
    s_mat: list[list[list[float]]] = [mat_zeros(NX, nu_total)]

    for t in range(hz):
        a_t, b_t, c_t = get_linear_model_matrix_pure(
            xbar[2][t], xbar[3][t], dref[0][t], dt=cfg.dt, wb=cfg.wb
        )
        af = mat_vec(a_t, f_aff[t])
        f_next = [af[r] + c_t[r] for r in range(NX)]
        s_next = mat_mul(a_t, s_mat[t])
        for r in range(NX):
            s_next[r][2 * t] += b_t[r][0]
            s_next[r][2 * t + 1] += b_t[r][1]
        f_aff.append(f_next)
        s_mat.append(s_next)

    # Objective: cost = U^T P U + q^T U + const  =>  0.5 * U^T (2P) U + q^T U
    h_mat = mat_zeros(nu_total, nu_total)
    g_vec = [0.0] * nu_total

    # 1. State tracking cost for t = 1..hz
    for t in range(1, hz + 1):
        w_diag = cfg.qf_diag if t == hz else cfg.q_diag
        st = s_mat[t]
        res = [f_aff[t][k] - xref[k][t] for k in range(NX)]
        for k in range(NX):
            wk = w_diag[k]
            if wk == 0.0:
                continue
            row_s = st[k]
            rk = res[k]
            for i in range(nu_total):
                si = row_s[i]
                if si == 0.0:
                    continue
                g_vec[i] += 2.0 * wk * rk * si
                for j in range(nu_total):
                    h_mat[i][j] += 2.0 * wk * si * row_s[j]

    # 2. Control effort u_t^T R u_t for t = 0..hz-1
    for t in range(hz):
        h_mat[2 * t][2 * t] += 2.0 * cfg.r_diag[0]
        h_mat[2 * t + 1][2 * t + 1] += 2.0 * cfg.r_diag[1]

    # 3. Control difference (u_{t+1} - u_t)^T Rd (u_{t+1} - u_t) for t = 0..hz-2
    for t in range(hz - 1):
        for ch in range(NU):
            w_rd = 2.0 * cfg.rd_diag[ch]
            i0 = 2 * t + ch
            i1 = 2 * (t + 1) + ch
            h_mat[i0][i0] += w_rd
            h_mat[i1][i1] += w_rd
            h_mat[i0][i1] -= w_rd
            h_mat[i1][i0] -= w_rd

    # Assemble linear inequalities G U <= h
    g_ineq: list[list[float]] = []
    h_ineq: list[float] = []

    def add_ineq(row: list[float], rhs: float) -> None:
        g_ineq.append(row)
        h_ineq.append(rhs)

    # Speed bounds on x[2, t] for t = 1..hz (x[2, 0] == x0[2] has zero gradient)
    for t in range(1, hz + 1):
        row_v = list(s_mat[t][2])
        add_ineq(row_v, cfg.max_speed - f_aff[t][2])
        add_ineq([-v for v in row_v], -cfg.min_speed + f_aff[t][2])

    # Input box bounds |a_t| <= max_accel, |delta_t| <= max_steer
    for t in range(hz):
        ra_pos = [0.0] * nu_total
        ra_pos[2 * t] = 1.0
        add_ineq(ra_pos, cfg.max_accel)
        ra_neg = [0.0] * nu_total
        ra_neg[2 * t] = -1.0
        add_ineq(ra_neg, cfg.max_accel)

        rd_pos = [0.0] * nu_total
        rd_pos[2 * t + 1] = 1.0
        add_ineq(rd_pos, cfg.max_steer)
        rd_neg = [0.0] * nu_total
        rd_neg[2 * t + 1] = -1.0
        add_ineq(rd_neg, cfg.max_steer)

    # Steer rate bounds |delta_{t+1} - delta_t| <= max_dsteer * dt
    dsteer_lim = cfg.max_dsteer * cfg.dt
    for t in range(hz - 1):
        rr_pos = [0.0] * nu_total
        rr_pos[2 * (t + 1) + 1] = 1.0
        rr_pos[2 * t + 1] = -1.0
        add_ineq(rr_pos, dsteer_lim)

        rr_neg = [0.0] * nu_total
        rr_neg[2 * (t + 1) + 1] = -1.0
        rr_neg[2 * t + 1] = 1.0
        add_ineq(rr_neg, dsteer_lim)

    u_opt, _, kkt_err = solve_strictly_convex_qp(h_mat, g_vec, g_ineq, h_ineq)

    oa = [u_opt[2 * t] for t in range(hz)]
    odelta = [u_opt[2 * t + 1] for t in range(hz)]

    ox, oy, ov, oyaw = [], [], [], []
    for t in range(hz + 1):
        xt = [
            f_aff[t][k] + vec_dot(s_mat[t][k], u_opt) for k in range(NX)
        ]
        ox.append(xt[0])
        oy.append(xt[1])
        ov.append(xt[2])
        oyaw.append(xt[3])

    return oa, odelta, ox, oy, oyaw, ov, kkt_err


def iterative_linear_mpc_control_pure(
    xref: list[list[float]],
    x0: list[float],
    dref: list[list[float]],
    oa: list[float] | None,
    od: list[float] | None,
    cfg: PureMPCConfig,
) -> tuple[
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    list[float],
    list[dict],
]:
    if oa is None or od is None or len(oa) != cfg.horizon:
        oa = [0.0] * cfg.horizon
        od = [0.0] * cfg.horizon
    else:
        oa = list(oa)
        od = list(od)

    ox: list[float] = []
    oy: list[float] = []
    oyaw: list[float] = []
    ov: list[float] = []
    iter_logs: list[dict] = []

    for it in range(cfg.max_iter):
        xbar = predict_motion_pure(x0, oa, od, cfg)
        poa, pod = list(oa), list(od)
        oa, od, ox, oy, oyaw, ov, kkt_err = linear_mpc_control_pure(
            xref, xbar, x0, dref, cfg
        )
        du = sum(abs(a - b) for a, b in zip(oa, poa)) + sum(
            abs(a - b) for a, b in zip(od, pod)
        )
        iter_logs.append(
            {
                "iter": it + 1,
                "du": round(du, 4),
                "kkt_err": kkt_err,
                "xbar_xy": [pt3(xbar[0][k], xbar[1][k]) for k in range(cfg.horizon + 1)],
                "opt_xy": [pt3(ox[k], oy[k]) for k in range(cfg.horizon + 1)],
                "oa": [r4(v) for v in oa],
                "od_deg": [r3(math.degrees(v)) for v in od],
            }
        )
        if du <= cfg.du_th:
            break

    return oa, od, ox, oy, oyaw, ov, iter_logs


def check_goal_pure(
    state: PureState, goal: list[float], tind: int, nind: int
) -> bool:
    d = math.hypot(state.x - goal[0], state.y - goal[1])
    isgoal = d <= GOAL_DIS
    if abs(tind - nind) >= 5:
        isgoal = False
    isstop = abs(state.v) <= STOP_SPEED
    return bool(isgoal and isstop)


def run_mpc_simulation_pure(
    cx: list[float],
    cy: list[float],
    cyaw_raw: list[float],
    ck: list[float],
    sp: list[float],
    dl: float,
    initial_state: PureState,
    cfg: PureMPCConfig | None = None,
    max_time: float = 120.0,
) -> dict:
    if cfg is None:
        cfg = PureMPCConfig()

    goal = [cx[-1], cy[-1]]
    state = PureState(
        initial_state.x, initial_state.y, initial_state.yaw, initial_state.v
    )
    cyaw = smooth_yaw_pure(cyaw_raw)

    if state.yaw - cyaw[0] >= math.pi:
        state.yaw -= math.pi * 2.0
    elif state.yaw - cyaw[0] <= -math.pi:
        state.yaw += math.pi * 2.0

    time_val = 0.0
    xs = [state.x]
    ys = [state.y]
    yaws = [state.yaw]
    vs = [state.v]
    ts = [0.0]
    ds = [0.0]
    accs = [0.0]
    target_ind, _ = calc_nearest_index_pure(state, cx, cy, cyaw, 0)

    odelta: list[float] | None = None
    oa: list[float] | None = None
    steps_log: list[dict] = []
    max_kkt = 0.0
    reached = False

    while max_time >= time_val:
        xref, target_ind, dref = calc_ref_trajectory_pure(
            state,
            cx,
            cy,
            cyaw,
            ck,
            sp,
            dl,
            target_ind,
            horizon=cfg.horizon,
            dt=cfg.dt,
        )
        x0 = [state.x, state.y, state.v, state.yaw]
        oa, odelta, ox, oy, oyaw, ov, iter_logs = (
            iterative_linear_mpc_control_pure(xref, x0, dref, oa, odelta, cfg)
        )
        max_kkt = max(max_kkt, *(lg["kkt_err"] for lg in iter_logs))

        di, ai = odelta[0], oa[0]
        # Track lateral distance to nearest course point for metrics
        e_lat = math.hypot(state.x - cx[target_ind], state.y - cy[target_ind])

        steps_log.append(
            {
                "t": round(time_val, 2),
                "pose": [r3(state.x), r3(state.y), r3(state.yaw)],
                "v": r3(state.v),
                "a": r3(ai),
                "delta_deg": r3(math.degrees(di)),
                "target_ind": target_ind,
                "e_abs": round(e_lat, 4),
                "xref_xy": [pt3(xref[0][k], xref[1][k]) for k in range(cfg.horizon + 1)],
                "xref_v": [r3(xref[2][k]) for k in range(cfg.horizon + 1)],
                "pred_xy": [pt3(ox[k], oy[k]) for k in range(cfg.horizon + 1)],
                "oa": [r3(v) for v in oa],
                "od_deg": [r3(math.degrees(v)) for v in odelta],
                "iters": len(iter_logs),
            }
        )

        state = update_state_pure(state, ai, di, cfg)
        time_val = round(time_val + cfg.dt, 6)

        xs.append(state.x)
        ys.append(state.y)
        yaws.append(state.yaw)
        vs.append(state.v)
        ts.append(round(time_val, 2))
        ds.append(di)
        accs.append(ai)

        if check_goal_pure(state, goal, target_ind, len(cx)):
            reached = True
            break

    e_vals = [s["e_abs"] for s in steps_log]
    rmse = math.sqrt(sum(e * e for e in e_vals) / max(1, len(e_vals)))
    max_e = max(e_vals) if e_vals else 0.0
    dsteer_steps = [
        abs(math.degrees(ds[i] - ds[i - 1])) for i in range(2, len(ds))
    ]
    rate_hit_count = sum(1 for dv in dsteer_steps if dv >= 5.95)
    steer_tv = sum(abs(ds[i] - ds[i - 1]) for i in range(1, len(ds)))

    return {
        "reached": reached,
        "t": ts,
        "x": xs,
        "y": ys,
        "yaw": yaws,
        "v": vs,
        "d": ds,
        "a": accs,
        "steps": steps_log,
        "sim_time": round(ts[-1], 1),
        "rmse": round(rmse, 4),
        "max_e": round(max_e, 4),
        "max_dsteer_deg": round(max(dsteer_steps) if dsteer_steps else 0.0, 2),
        "rate_hit_count": rate_hit_count,
        "steer_tv": round(steer_tv, 3),
        "max_kkt_err": max_kkt,
    }


# ---------- Verification Against Actual Repository Module ----------


def verify_against_repository_module() -> None:
    """Import actual repository model_predictive_speed_and_steer_control with a symbolic
    CVXPY expression compiler that compiles cvxpy.Problem directly into exact KKT QP!
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class MiniArray:
        def __init__(self, data):
            if isinstance(data, MiniArray):
                data = data.data
            if isinstance(data, list) and data and isinstance(data[0], list):
                self.data = [[float(v) for v in row] for row in data]
                self.ndim = 2
                self.shape = (len(self.data), len(self.data[0]))
            elif isinstance(data, (list, tuple)):
                self.data = [float(v) for v in data]
                self.ndim = 1
                self.shape = (len(self.data),)
            else:
                self.data = [float(data)]
                self.ndim = 1
                self.shape = (1,)

        def flatten(self):
            if self.ndim == 1:
                return MiniArray(list(self.data))
            return MiniArray([v for row in self.data for v in row])

        def item(self):
            return self.data[0] if self.ndim == 1 else self.data[0][0]

        def __len__(self):
            return len(self.data)

        def __iter__(self):
            return iter(self.data)

        def __getitem__(self, idx):
            if isinstance(idx, tuple):
                r, c = idx
                if isinstance(r, slice) and isinstance(c, int):
                    return MiniArray([row[c] for row in self.data[r]])
                if isinstance(r, int) and isinstance(c, slice):
                    return MiniArray(self.data[r][c])
                return self.data[r][c]
            if isinstance(idx, slice):
                return MiniArray(self.data[idx])
            return self.data[idx]

        def __setitem__(self, idx, val):
            if isinstance(idx, tuple):
                r, c = idx
                self.data[r][c] = float(val)
            else:
                self.data[idx] = float(val)

        def _binop(self, other, op):
            if isinstance(other, (list, tuple)):
                other = MiniArray(other)
            if isinstance(other, MiniArray):
                if self.ndim == 2:
                    return MiniArray(
                        [
                            [
                                op(self.data[r][c], other.data[r][c])
                                for c in range(self.shape[1])
                            ]
                            for r in range(self.shape[0])
                        ]
                    )
                return MiniArray([op(a, b) for a, b in zip(self.data, other.data)])
            s = float(other)
            if self.ndim == 2:
                return MiniArray([[op(v, s) for v in row] for row in self.data])
            return MiniArray([op(v, s) for v in self.data])

        def __add__(self, other):
            if isinstance(other, CvxExpr):
                return other.__radd__(self)
            return self._binop(other, lambda a, b: a + b)

        def __sub__(self, other):
            if isinstance(other, CvxExpr):
                return other.__rsub__(self)
            return self._binop(other, lambda a, b: a - b)

        def __mul__(self, other):
            return self._binop(other, lambda a, b: a * b)

        def __mod__(self, other):
            return self._binop(other, lambda a, b: a % b)

        def __lt__(self, other):
            return self._binop(other, lambda a, b: 1.0 if a < b else 0.0)

        def __abs__(self):
            if self.ndim == 2:
                return MiniArray([[abs(v) for v in row] for row in self.data])
            return MiniArray([abs(v) for v in self.data])

        def __matmul__(self, other):
            if isinstance(other, CvxExpr):
                return other.__rmatmul__(self)
            other_m = other if isinstance(other, MiniArray) else MiniArray(other)
            return MiniArray(mat_mul(self.data, other_m.data))

    # Minimal symbolic CVXPY AST for compiling `linear_mpc_control` directly!
    class CvxExpr:
        """Vector of affine forms: each element k is (coeffs_dict {var_id: weight}, const_float)."""

        def __init__(self, elems: list[tuple[dict[int, float], float]]):
            self.elems = elems

        @staticmethod
        def from_any(obj) -> CvxExpr:
            if isinstance(obj, CvxExpr):
                return obj
            if isinstance(obj, MiniArray):
                flat = obj.flatten().data
                return CvxExpr([({}, float(v)) for v in flat])
            if isinstance(obj, (list, tuple)):
                return CvxExpr([({}, float(v)) for v in obj])
            return CvxExpr([({}, float(obj))])

        def __add__(self, other):
            o = CvxExpr.from_any(other)
            out = []
            for (c1, b1), (c2, b2) in zip(self.elems, o.elems):
                merged = dict(c1)
                for k, v in c2.items():
                    merged[k] = merged.get(k, 0.0) + v
                out.append((merged, b1 + b2))
            return CvxExpr(out)

        def __radd__(self, other):
            return CvxExpr.from_any(other).__add__(self)

        def __sub__(self, other):
            o = CvxExpr.from_any(other)
            out = []
            for (c1, b1), (c2, b2) in zip(self.elems, o.elems):
                merged = dict(c1)
                for k, v in c2.items():
                    merged[k] = merged.get(k, 0.0) - v
                out.append((merged, b1 - b2))
            return CvxExpr(out)

        def __rsub__(self, other):
            return CvxExpr.from_any(other).__sub__(self)

        def __rmatmul__(self, mat_arr):
            m_data = mat_arr.data
            out = []
            for row in m_data:
                merged: dict[int, float] = {}
                b_sum = 0.0
                for mij, (cj, bj) in zip(row, self.elems):
                    if mij == 0.0:
                        continue
                    b_sum += mij * bj
                    for k, v in cj.items():
                        merged[k] = merged.get(k, 0.0) + mij * v
                out.append((merged, b_sum))
            return CvxExpr(out)

        def __eq__(self, other):  # type: ignore[override]
            return ("eq", self - CvxExpr.from_any(other))

        def __le__(self, other):
            o = other if isinstance(other, CvxExpr) else CvxExpr([({}, float(other))] * len(self.elems))
            return ("le", self - o)

        def __ge__(self, other):
            o = other if isinstance(other, CvxExpr) else CvxExpr([({}, float(other))] * len(self.elems))
            return ("le", o - self)

    class CvxAbs:
        def __init__(self, expr: CvxExpr):
            self.expr = expr

        def __le__(self, bound):
            b_expr = CvxExpr([({}, float(bound))] * len(self.expr.elems))
            return ("abs_le", self.expr, b_expr)

    class CvxVariable:
        _next_id = 0

        def __init__(self, shape: tuple[int, int]):
            self.rows, self.cols = shape
            self.ids = [
                [self._alloc() for _ in range(self.cols)]
                for _ in range(self.rows)
            ]
            self.value = None

        @classmethod
        def _alloc(cls) -> int:
            vid = cls._next_id
            cls._next_id += 1
            return vid

        def __getitem__(self, idx):
            r, c = idx
            if isinstance(r, slice) and isinstance(c, int):
                return CvxExpr([({self.ids[ri][c]: 1.0}, 0.0) for ri in range(self.rows)[r]])
            if isinstance(r, int) and isinstance(c, slice):
                return CvxExpr([({self.ids[r][ci]: 1.0}, 0.0) for ci in range(self.cols)[c]])
            return CvxExpr([({self.ids[r][c]: 1.0}, 0.0)])

    class CvxQuadCost:
        def __init__(self, terms: list[tuple[CvxExpr, list[list[float]]]]):
            self.terms = terms

        def __add__(self, other):
            if isinstance(other, (int, float)) and other == 0:
                return self
            return CvxQuadCost(self.terms + other.terms)

        def __radd__(self, other):
            if isinstance(other, (int, float)) and other == 0:
                return self
            return CvxQuadCost(other.terms + self.terms)

    class CvxProblem:
        def __init__(self, objective, constraints):
            self.cost: CvxQuadCost = objective
            self.constraints = constraints
            self.status = None

        def solve(self, solver=None, verbose=False):
            _ = (solver, verbose)
            # Substitute equality constraints sequentially (x[:,0]==x0, x[:,t+1]==A x_t + B u_t + C)
            # to express dependent variables in terms of free u variables!
            subst: dict[int, tuple[dict[int, float], float]] = {}
            # Process x[:, 0] == x0 first, then t=0..T-1
            eq_exprs = [c[1] for c in self.constraints if c[0] == "eq"]
            # x[:, 0] == x0 is placed after the loop in repo code, so reverse-scan or iterative Gauss elimination!
            remaining = [elem for eq in eq_exprs for elem in eq.elems]
            for _pass in range(len(remaining) + 2):
                next_rem = []
                for coeffs, b_val in remaining:
                    # Apply known substitutions
                    cur_c: dict[int, float] = {}
                    cur_b = b_val
                    for vid, w in coeffs.items():
                        if vid in subst:
                            sc, sb = subst[vid]
                            cur_b += w * sb
                            for svid, sw in sc.items():
                                cur_c[svid] = cur_c.get(svid, 0.0) + w * sw
                        else:
                            cur_c[vid] = cur_c.get(vid, 0.0) + w
                    cur_c = {k: v for k, v in cur_c.items() if abs(v) > 1e-15}
                    if len(cur_c) == 1:
                        only_v, only_w = next(iter(cur_c.items()))
                        subst[only_v] = ({}, -cur_b / only_w)
                    else:
                        next_rem.append((cur_c, cur_b))
                remaining = next_rem

            # Remaining equalities define x_{t+1} (each appears with coeff -1.0 in x[:,t+1] - A x_t - B u_t - C == 0)
            for coeffs, b_val in remaining:
                cur_c = {}
                cur_b = b_val
                for vid, w in coeffs.items():
                    if vid in subst:
                        sc, sb = subst[vid]
                        cur_b += w * sb
                        for svid, sw in sc.items():
                            cur_c[svid] = cur_c.get(svid, 0.0) + w * sw
                    else:
                        cur_c[vid] = cur_c.get(vid, 0.0) + w
                # Pick smallest-id unsolved x variable (x was allocated before u!)
                target_vid = min(cur_c.keys())
                tw = cur_c.pop(target_vid)
                subst[target_vid] = (
                    {k: -v / tw for k, v in cur_c.items() if abs(v) > 1e-15},
                    -cur_b / tw,
                )

            def resolve_elem(coeffs: dict[int, float], b_val: float) -> tuple[dict[int, float], float]:
                rc: dict[int, float] = {}
                rb = b_val
                for vid, w in coeffs.items():
                    if vid in subst:
                        sc, sb = subst[vid]
                        rb += w * sb
                        for svid, sw in sc.items():
                            rc[svid] = rc.get(svid, 0.0) + w * sw
                    else:
                        rc[vid] = rc.get(vid, 0.0) + w
                return rc, rb

            # Identify free variables (u's 10 variables)
            free_ids_set: set[int] = set()
            for expr, _ in self.cost.terms:
                for c, b in expr.elems:
                    rc, _ = resolve_elem(c, b)
                    free_ids_set.update(rc.keys())
            free_ids = sorted(free_ids_set)
            id_to_col = {vid: idx for idx, vid in enumerate(free_ids)}
            nf = len(free_ids)

            h_qp = mat_zeros(nf, nf)
            g_qp = [0.0] * nf
            for expr, w_mat in self.cost.terms:
                resolved = [resolve_elem(c, b) for c, b in expr.elems]
                dim = len(resolved)
                for r in range(dim):
                    for c_idx in range(dim):
                        wrc = w_mat[r][c_idx]
                        if wrc == 0.0:
                            continue
                        cr, br = resolved[r]
                        cc, bc = resolved[c_idx]
                        for vid1, v1 in cr.items():
                            i1 = id_to_col[vid1]
                            g_qp[i1] += wrc * v1 * bc
                            for vid2, v2 in cc.items():
                                i2 = id_to_col[vid2]
                                h_qp[i1][i2] += 2.0 * wrc * v1 * v2
                        for vid2, v2 in cc.items():
                            i2 = id_to_col[vid2]
                            g_qp[i2] += wrc * br * v2

            g_in: list[list[float]] = []
            h_in: list[float] = []
            for con in self.constraints:
                kind = con[0]
                if kind == "eq":
                    continue
                if kind == "le":
                    pairs = [(c, b) for c, b in con[1].elems]
                else:  # abs_le
                    _, ex, bnd = con
                    pairs = []
                    for (ce, be), (_, bb) in zip(ex.elems, bnd.elems):
                        pairs.append((ce, be - bb))
                        pairs.append(({k: -v for k, v in ce.items()}, -be - bb))
                for ce, be in pairs:
                    rc, rb = resolve_elem(ce, be)
                    if not rc:
                        continue
                    row = [0.0] * nf
                    for vid, val in rc.items():
                        row[id_to_col[vid]] = val
                    g_in.append(row)
                    h_in.append(-rb)

            u_sol, _, _ = solve_strictly_convex_qp(h_qp, g_qp, g_in, h_in)
            val_map = {free_ids[i]: u_sol[i] for i in range(nf)}
            for vid, (sc, sb) in subst.items():
                val_map[vid] = sb + sum(w * val_map.get(sv, 0.0) for sv, w in sc.items())

            for var_obj in _ACTIVE_VARS:
                if var_obj.ids[0][0] in val_map:
                    var_obj.value = MiniArray(
                        [
                            [val_map[var_obj.ids[r][c]] for c in range(var_obj.cols)]
                            for r in range(var_obj.rows)
                        ]
                    )
            self.status = "optimal"

    _ACTIVE_VARS: list[CvxVariable] = []

    def make_var(shape):
        v = CvxVariable(shape)
        _ACTIVE_VARS.append(v)
        return v

    cvx_stub = types.ModuleType("cvxpy")
    cvx_stub.Variable = make_var
    cvx_stub.quad_form = lambda expr, w: CvxQuadCost([(CvxExpr.from_any(expr), w.data)])
    cvx_stub.abs = lambda expr: CvxAbs(CvxExpr.from_any(expr))
    cvx_stub.Minimize = lambda cost: cost
    cvx_stub.Problem = CvxProblem
    cvx_stub.CLARABEL = "CLARABEL"
    cvx_stub.OPTIMAL = "optimal"
    cvx_stub.OPTIMAL_INACCURATE = "optimal_inaccurate"

    np_stub = types.ModuleType("numpy")
    np_stub.pi = math.pi
    np_stub.deg2rad = lambda x: math.radians(float(x))
    np_stub.rad2deg = lambda x: math.degrees(float(x))
    np_stub.asarray = lambda x: MiniArray(x)
    np_stub.array = lambda x: MiniArray(x)
    np_stub.diag = lambda vals: MiniArray(
        [[float(vals[i]) if i == j else 0.0 for j in range(len(vals))] for i in range(len(vals))]
    )
    np_stub.zeros = lambda shape: (
        MiniArray(mat_zeros(shape[0], shape[1]))
        if isinstance(shape, tuple)
        else MiniArray([0.0] * int(shape))
    )
    np_stub.diff = lambda arr: MiniArray([arr[i + 1] - arr[i] for i in range(len(arr) - 1)])
    np_stub.any = lambda arr: any(bool(v) for v in (arr.data if isinstance(arr, MiniArray) else arr))
    np_stub.hypot = lambda dx, dy: MiniArray([math.hypot(a, b) for a, b in zip(dx, dy)])
    np_stub.cumsum = lambda arr: MiniArray([sum(list(arr)[: i + 1]) for i in range(len(arr))])
    np_stub.arange = np_arange_pure

    linalg_mod = types.ModuleType("numpy.linalg")
    linalg_mod.solve = lambda a, b: solve_linear_system(a.data, b.data)
    np_stub.linalg = linalg_mod

    scipy_mod = types.ModuleType("scipy")
    scipy_spatial = types.ModuleType("scipy.spatial")
    scipy_transform = types.ModuleType("scipy.spatial.transform")
    scipy_transform.Rotation = object
    scipy_spatial.transform = scipy_transform
    scipy_mod.spatial = scipy_spatial

    plt_mod = types.ModuleType("matplotlib")
    pyplot_mod = types.ModuleType("matplotlib.pyplot")
    for fn in ("cla", "gcf", "plot", "axis", "grid", "title", "pause", "close", "subplots", "xlabel", "ylabel", "legend", "show"):
        setattr(pyplot_mod, fn, lambda *a, **kw: None)
    plt_mod.pyplot = pyplot_mod

    saved = {}
    injected = {
        "cvxpy": cvx_stub,
        "numpy": np_stub,
        "numpy.linalg": linalg_mod,
        "scipy": scipy_mod,
        "scipy.spatial": scipy_spatial,
        "scipy.spatial.transform": scipy_transform,
        "matplotlib": plt_mod,
        "matplotlib.pyplot": pyplot_mod,
    }
    for k, mod in injected.items():
        saved[k] = sys.modules.get(k)
        sys.modules[k] = mod

    try:
        from PathTracking.model_predictive_speed_and_steer_control import (
            model_predictive_speed_and_steer_control as repo_mpc,
        )

        repo_mpc.show_animation = False
        repo_mpc.MAX_TIME = 12.0  # 60 closed-loop ticks (180 symbolic CVXPY solves!)
        rcx, rcy, rcyaw, rck = repo_mpc.get_switch_back_course(1.0)
        rsp = repo_mpc.calc_speed_profile(rcx, rcy, rcyaw, repo_mpc.TARGET_SPEED)
        init_r = repo_mpc.State(x=rcx[0], y=rcy[0], yaw=rcyaw[0], v=0.0)
        rt, rx, ry, ryaw, rv, rd, ra = repo_mpc.do_simulation(
            rcx, rcy, list(rcyaw), rck, rsp, 1.0, init_r
        )

        pcx, pcy, pcyaw, pck = get_switch_back_course_pure(1.0)
        psp = calc_speed_profile_pure(pcx, pcy, pcyaw, TARGET_SPEED)
        pure_res = run_mpc_simulation_pure(
            pcx,
            pcy,
            pcyaw,
            pck,
            psp,
            1.0,
            PureState(x=pcx[0], y=pcy[0], yaw=pcyaw[0], v=0.0),
            max_time=12.0,
        )

        n_cmp = len(rx)
        max_diff = max(
            max(abs(rx[i] - pure_res["x"][i]) for i in range(n_cmp)),
            max(abs(ry[i] - pure_res["y"][i]) for i in range(n_cmp)),
            max(abs(ryaw[i] - pure_res["yaw"][i]) for i in range(n_cmp)),
            max(abs(rv[i] - pure_res["v"][i]) for i in range(n_cmp)),
            max(abs(rd[i] - pure_res["d"][i]) for i in range(n_cmp)),
            max(abs(ra[i] - pure_res["a"][i]) for i in range(n_cmp)),
        )
        if max_diff > 1e-11:
            raise AssertionError(f"MPC trajectory mismatch vs repo module: {max_diff}")

        print(
            f"[VERIFY] Repo CVXPY-AST vs Condensed MPC ({n_cmp} ticks): "
            f"max_diff = {max_diff:.3e} | max_kkt = {pure_res['max_kkt_err']:.3e}"
        )
    finally:
        for k, orig in saved.items():
            if orig is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = orig


# ---------- Chapter Teaching Payload Builders ----------


def build_chapter1_horizon_and_yaw(
    cx: list[float],
    cy: list[float],
    cyaw_raw: list[float],
    ck: list[float],
    sp: list[float],
) -> dict:
    cyaw_smooth = smooth_yaw_pure(cyaw_raw)

    # Find exact index where raw yaw jumps across +/-pi or switchback!
    cusp_ind = next(i for i in range(len(sp) - 1) if sp[i] > 0 and sp[i + 1] < 0)

    presets = []
    for key, title, badge, ind_pick, v_pick in [
        (
            "curve_preview",
            "① 入急弯前预瞄 (脚下平直，视野已进左弯!)",
            "提前 5 步看见航向爬升",
            25,
            TARGET_SPEED,
        ),
        (
            "cusp_preview",
            "② 折返尖点预瞄 (脚下前进，前方切换倒挡!)",
            "v_ref 从 +2.78 翻为 -2.78",
            max(0, cusp_ind - 1),
            TARGET_SPEED,
        ),
        (
            "yaw_unwrap",
            "③ smooth_yaw 解卷绕 (跨越 ±180° 航向接缝)",
            "消除 -1.1°→-356.4° 假跳变!",
            123,
            -TARGET_SPEED,
        ),
    ]:
        st = PureState(x=cx[ind_pick], y=cy[ind_pick], yaw=cyaw_smooth[ind_pick], v=v_pick)
        xref_s, _, _ = calc_ref_trajectory_pure(
            st, cx, cy, cyaw_smooth, ck, sp, 1.0, ind_pick
        )
        xref_raw, _, _ = calc_ref_trajectory_pure(
            st, cx, cy, cyaw_raw, ck, sp, 1.0, ind_pick
        )
        presets.append(
            {
                "key": key,
                "title": title,
                "badge": badge,
                "car_pose": [r3(st.x), r3(st.y), r3(st.yaw)],
                "v": r3(st.v),
                "xref_pts": [pt3(xref_s[0][k], xref_s[1][k]) for k in range(DEFAULT_T + 1)],
                "xref_v": [r3(xref_s[2][k]) for k in range(DEFAULT_T + 1)],
                "xref_yaw_smooth_deg": [
                    r3(math.degrees(xref_s[3][k])) for k in range(DEFAULT_T + 1)
                ],
                "xref_yaw_raw_deg": [
                    r3(math.degrees(xref_raw[3][k])) for k in range(DEFAULT_T + 1)
                ],
            }
        )

    return {
        "horizon": DEFAULT_T,
        "dt": DT,
        "cusp_ind": cusp_ind,
        "cusp_pt": pt3(cx[cusp_ind], cy[cusp_ind]),
        "presets": presets,
    }


def build_chapter2_affine_linearization_and_sqp(
    cx: list[float],
    cy: list[float],
    cyaw_raw: list[float],
    ck: list[float],
    sp: list[float],
) -> dict:
    """Demonstrate z_{t+1} = A z_t + B u_t + C (with vs without +C!) and MAX_ITER=3 convergence."""
    cyaw = smooth_yaw_pure(cyaw_raw)
    cfg = PureMPCConfig()
    # Choose an operating point in a non-zero heading & non-zero steering curve!
    ind0 = 33
    st0 = PureState(
        x=cx[ind0] + 0.55,
        y=cy[ind0] - 0.65,
        yaw=cyaw[ind0] - math.radians(14.0),
        v=2.65,
    )
    xref, _, dref = calc_ref_trajectory_pure(st0, cx, cy, cyaw, ck, sp, 1.0, ind0)
    x0 = [st0.x, st0.y, st0.v, st0.yaw]

    # Run iterative_linear_mpc_control starting from cold [0]*T so all 3 iterations show clear refinement!
    oa_opt, od_opt, _, _, _, _, iter_logs = iterative_linear_mpc_control_pure(
        xref, x0, dref, None, None, cfg
    )

    # Compare 5-step rollout around operating point (v_bar, phi_bar, delta_bar) WITH +C vs WITHOUT +C!
    v_bar = st0.v
    phi_bar = st0.yaw
    delta_bar = od_opt[0]
    a_mat, b_mat, c_vec = get_linear_model_matrix_pure(v_bar, phi_bar, delta_bar)

    true_pts = [pt3(st0.x, st0.y)]
    aff_pts = [pt3(st0.x, st0.y)]
    noc_pts = [pt3(st0.x, st0.y)]

    st_nl = PureState(st0.x, st0.y, st0.yaw, st0.v)
    z_aff = list(x0)
    z_noc = list(x0)

    for k in range(DEFAULT_T):
        uk = [oa_opt[k], od_opt[k]]
        st_nl = update_state_pure(st_nl, uk[0], uk[1], cfg)
        true_pts.append(pt3(st_nl.x, st_nl.y))

        ak, bk, ck_v = get_linear_model_matrix_pure(
            z_aff[2], z_aff[3], delta_bar if k == 0 else od_opt[k - 1]
        )
        az = mat_vec(ak, z_aff)
        bu = mat_vec(bk, uk)
        z_aff = [az[r] + bu[r] + ck_v[r] for r in range(NX)]
        aff_pts.append(pt3(z_aff[0], z_aff[1]))

        az0 = mat_vec(ak, z_noc)
        z_noc = [az0[r] + bu[r] for r in range(NX)]  # Missing + C!
        noc_pts.append(pt3(z_noc[0], z_noc[1]))

    noc_err = math.hypot(true_pts[-1][0] - noc_pts[-1][0], true_pts[-1][1] - noc_pts[-1][1])
    aff_err = math.hypot(true_pts[-1][0] - aff_pts[-1][0], true_pts[-1][1] - aff_pts[-1][1])

    return {
        "x0": [r3(v) for v in x0],
        "phi_bar_deg": r3(math.degrees(phi_bar)),
        "delta_bar_deg": r3(math.degrees(delta_bar)),
        "A": [[r3(v) for v in row] for row in a_mat],
        "B": [[r3(v) for v in row] for row in b_mat],
        "C": [r3(v) for v in c_vec],
        "xref_xy": [pt3(xref[0][k], xref[1][k]) for k in range(DEFAULT_T + 1)],
        "true_pts": true_pts,
        "affine_pts": aff_pts,
        "no_c_pts": noc_pts,
        "affine_end_err": r3(aff_err),
        "no_c_end_err": r3(noc_err),
        "iter_logs": iter_logs,
    }


def build_chapter3_qp_hit_test() -> dict:
    """4 candidate 5-step (1.0s) horizon plans entering a tight curve:
    - Cand_A: Violates |delta_{t+1} - delta_t| <= 6 deg/step hard rate constraint!
    - Cand_B: Exact MPC QP solution (feasible on all 38 inequalities + lowest J)!
    - Cand_C: Feasible lazy steering (drifts wide, high Q + Qf tracking penalty)
    - Cand_D: Feasible sawtooth steering (chatters delta, high Rd rate penalty)
    """
    # Build a crisp local sharp left turn spline with finer spacing so 5 steps span a clear curve
    ax = [0.0, 5.0, 9.0, 10.5]
    ay = [0.0, 0.2, 3.2, 7.5]
    cx, cy, cyaw_raw, ck, _ = calc_spline_course_pure(ax, ay, ds=0.25)
    cyaw = smooth_yaw_pure(cyaw_raw)
    sp = [3.6] * len(cx)

    cfg = PureMPCConfig(
        q_diag=(2.0, 2.0, 0.5, 1.0),
        qf_diag=(3.0, 3.0, 0.5, 1.5),
        r_diag=(0.02, 0.05),
        rd_diag=(0.05, 18.0),
    )

    ind0 = 12  # right at curve entry!
    st0 = PureState(
        x=cx[ind0] + 0.25,
        y=cy[ind0] - 0.55,
        yaw=cyaw[ind0] - math.radians(8.0),
        v=3.8,
    )
    xref, _, dref = calc_ref_trajectory_pure(st0, cx, cy, cyaw, ck, sp, 0.25, ind0)
    x0 = [st0.x, st0.y, st0.v, st0.yaw]

    oa_qp, od_qp, _, _, _, _, _ = iterative_linear_mpc_control_pure(
        xref, x0, dref, None, None, cfg
    )

    # Evaluate exact 4-term MPC cost + hard constraint feasibility on the final xbar linear model
    xbar_ref = predict_motion_pure(x0, oa_qp, od_qp, cfg)

    def eval_plan(oa_seq: list[float], od_seq: list[float], tip_idx: int) -> dict:
        # Roll out linear equality dynamics x_{t+1} = A_t x_t + B_t u_t + C_t (exact QP objective!)
        xt = list(x0)
        pts = [pt3(xt[0], xt[1])]
        j_q = 0.0
        j_qf = 0.0
        j_r = 0.0
        j_rd = 0.0
        max_rate_deg = 0.0
        violated_reason = None

        for t in range(cfg.horizon):
            u_a, u_d = oa_seq[t], od_seq[t]
            if abs(u_a) > cfg.max_accel + 1e-6 and violated_reason is None:
                violated_reason = f"|a_{t}|={abs(u_a):.2f} > 1.0 m/s²"
            if abs(u_d) > cfg.max_steer + 1e-6 and violated_reason is None:
                violated_reason = f"|δ_{t}|={math.degrees(abs(u_d)):.1f}° > 硬上限 45°!"

            j_r += cfg.r_diag[0] * (u_a**2) + cfg.r_diag[1] * (u_d**2)

            if t < cfg.horizon - 1:
                da = oa_seq[t + 1] - u_a
                dd = od_seq[t + 1] - u_d
                dd_deg = abs(math.degrees(dd))
                max_rate_deg = max(max_rate_deg, dd_deg)
                if abs(dd) > cfg.max_dsteer * cfg.dt + 1e-5 and violated_reason is None:
                    violated_reason = (
                        f"第{t}→{t+1}拍 |Δδ|={dd_deg:.1f}° > 硬上限 6.0°/拍!"
                    )
                j_rd += cfg.rd_diag[0] * (da**2) + cfg.rd_diag[1] * (dd**2)

            a_t, b_t, c_t = get_linear_model_matrix_pure(
                xbar_ref[2][t], xbar_ref[3][t], dref[0][t], dt=cfg.dt, wb=cfg.wb
            )
            az = mat_vec(a_t, xt)
            bu = mat_vec(b_t, [u_a, u_d])
            xt = [az[k] + bu[k] + c_t[k] for k in range(NX)]
            pts.append(pt3(xt[0], xt[1]))

            step_idx = t + 1
            err = [xref[k][step_idx] - xt[k] for k in range(NX)]
            if step_idx < cfg.horizon:
                j_q += sum(cfg.q_diag[k] * (err[k] ** 2) for k in range(NX))
            else:
                j_qf += sum(cfg.qf_diag[k] * (err[k] ** 2) for k in range(NX))

        feasible = violated_reason is None
        j_total = j_q + j_qf + j_r + j_rd
        return {
            "trace": pts,
            "tip": pts[tip_idx],
            "oa": [r3(v) for v in oa_seq],
            "od_deg": [r3(math.degrees(v)) for v in od_seq],
            "max_rate_deg": r3(max_rate_deg),
            "feasible": feasible,
            "violated_reason": violated_reason,
            "j_track": r3(j_q + j_qf),
            "j_r": r3(j_r),
            "j_rd": r3(j_rd),
            "j_total": r3(j_total),
        }

    # Cand_A: Breaks hard steering angle & slew-rate bounds (+56 deg & -18 deg/step) to cut inside!
    c_viol = eval_plan(
        [-1.0, -1.0, -0.5, 0.0, 0.0],
        [math.radians(d) for d in [56.0, 52.0, 34.0, 22.0, 18.0]],
        tip_idx=4,
    )
    # Cand_B: True exact QP optimal sequence!
    c_opt = eval_plan(oa_qp, od_qp, tip_idx=5)
    # Cand_C: Feasible but under-steers & accelerates (drifts wide outside curve)
    c_wide = eval_plan(
        [0.4, 0.3, 0.2, 0.1, 0.0],
        [math.radians(d) for d in [6.0, 9.0, 12.0, 14.0, 15.0]],
        tip_idx=5,
    )
    # Cand_D: Strictly feasible (every |Delta delta| = 5.8 deg <= 6.0 deg!) but sawtooth chatters -> huge Rd!
    c_chat = eval_plan(
        oa_qp,
        [math.radians(d) for d in [42.0, 36.2, 42.0, 36.2, 42.0]],
        tip_idx=3,
    )

    candidates = [
        {
            "id": "Cand_A",
            "label": "候选 A · 超限猛打 56° 强拐",
            "short": "越过 ±45° 与 ±6°/拍 物理红线，硬约束否决!",
            **c_viol,
        },
        {
            "id": "Cand_B",
            "label": "候选 B · QP 联合减速渐转",
            "short": "严守 ±6°/拍 斜率上限并同步减速入弯",
            **c_opt,
        },
        {
            "id": "Cand_C",
            "label": "候选 C · 加速硬冲外漂",
            "short": "满足约束但未减速配舵，偏离参考珠串",
            **c_wide,
        },
        {
            "id": "Cand_D",
            "label": "候选 D · 可行但锯齿抖舵",
            "short": "虽未越界但频繁来回拧舵，Rd 惩罚高",
            **c_chat,
        },
    ]

    return {
        "course_seg": [pt3(x, y) for x, y in zip(cx[8:28], cy[8:28])],
        "xref_xy": [pt3(xref[0][k], xref[1][k]) for k in range(cfg.horizon + 1)],
        "start_pose": [r3(st0.x), r3(st0.y), r3(st0.yaw)],
        "best_id": "Cand_B",
        "candidates": candidates,
    }


def build_chapter4_and_5_switchback(
    cx: list[float],
    cy: list[float],
    cyaw_raw: list[float],
    ck: list[float],
    sp: list[float],
) -> tuple[dict, dict]:
    init_st = PureState(x=cx[0], y=cy[0], yaw=cyaw_raw[0], v=0.0)
    full_run = run_mpc_simulation_pure(
        cx, cy, cyaw_raw, ck, sp, 1.0, init_st, max_time=90.0
    )
    steps = full_run["steps"]
    n = len(steps)

    # Locate exact switchback cusp step where v crosses from >0 to <0!
    rev_step = next(
        (i for i in range(1, n) if steps[i - 1]["v"] >= 0.0 and steps[i]["v"] < 0.0),
        n // 2,
    )
    # Pre-cusp braking step (~6 ticks before reversal, where car is still moving forward
    # while xref already sees negative reverse speed!)
    pre_cusp_step = max(4, rev_step - 5)

    ch4_switchback = {
        "cusp_pos": pt3(35.0, 20.0),
        "pre_cusp": steps[pre_cusp_step],
        "at_cusp": steps[rev_step],
        "backing_cruise": steps[min(n - 5, rev_step + 18)],
    }

    snap_indices = [
        3,
        max(10, pre_cusp_step // 2),
        pre_cusp_step,
        min(n - 10, rev_step + 18),
        n - 1,
    ]
    snap_labels = [
        "① 起步满加速爬升",
        "② 前进大 S 弯预瞄",
        "③ (35,20) 预刹换倒挡",
        "④ 倒车曲线稳态巡航",
        "⑤ 终点 (0,0) 精准驻车",
    ]
    snapshots = [
        {"label": snap_labels[idx], "step_idx": s_i, **steps[s_i]}
        for idx, s_i in enumerate(snap_indices)
    ]

    time_series = [
        [
            s["t"],
            s["v"],
            s["a"],
            s["delta_deg"],
            s["xref_v"][min(3, len(s["xref_v"]) - 1)],
        ]
        for s in steps[::2]
    ] + [
        [
            steps[-1]["t"],
            steps[-1]["v"],
            steps[-1]["a"],
            steps[-1]["delta_deg"],
            steps[-1]["xref_v"][-1],
        ]
    ]

    ch5_closed_loop = {
        "sim_time": full_run["sim_time"],
        "total_steps": n,
        "rmse": full_run["rmse"],
        "max_e": full_run["max_e"],
        "max_dsteer_deg": full_run["max_dsteer_deg"],
        "full_trace": [pt3(x, y) for x, y in zip(full_run["x"], full_run["y"])],
        "snapshots": snapshots,
        "time_series": time_series,
    }
    return ch4_switchback, ch5_closed_loop


def build_chapter6_experiments_and_lqr_duel(
    cx: list[float],
    cy: list[float],
    cyaw_raw: list[float],
    ck: list[float],
    sp: list[float],
) -> dict:
    init_st = PureState(x=cx[0], y=cy[0], yaw=cyaw_raw[0], v=0.0)

    r_t2 = run_mpc_simulation_pure(
        cx,
        cy,
        cyaw_raw,
        ck,
        sp,
        1.0,
        init_st,
        cfg=PureMPCConfig(horizon=2),
        max_time=95.0,
    )
    r_base = run_mpc_simulation_pure(
        cx,
        cy,
        cyaw_raw,
        ck,
        sp,
        1.0,
        init_st,
        cfg=PureMPCConfig(horizon=5),
        max_time=95.0,
    )
    r_low_rd = run_mpc_simulation_pure(
        cx,
        cy,
        cyaw_raw,
        ck,
        sp,
        1.0,
        init_st,
        cfg=PureMPCConfig(horizon=5, rd_diag=(0.01, 0.005)),
        max_time=95.0,
    )

    # Duel 4: Exact Lesson 16 42.5m 7-waypoint Hairpin Course at 25 km/h (6.94 m/s)!
    # Standard myopic LQR blew out 6.76m (32 saturated ticks); MPC previews + brakes cleanly!
    hx = [0.0, 6.0, 12.5, 10.0, 7.5, 3.0, -1.0]
    hy = [0.0, -3.0, -5.0, 6.5, 3.0, 5.0, -2.0]
    hcx, hcy, hcyaw_raw, hck, _ = calc_spline_course_pure(hx, hy, ds=0.2)
    v_high = 25.0 / 3.6  # 6.944 m/s

    hsp_mpc = []
    for i in range(len(hcx)):
        k_win = max(abs(hck[j]) for j in range(i, min(len(hcx), i + 12)))
        v_cap = min(v_high, max(2.2, math.sqrt(3.2 / (k_win + 0.05))))
        hsp_mpc.append(v_cap)
    for j in range(1, min(12, len(hsp_mpc))):
        hsp_mpc[-j] = min(hsp_mpc[-j], 0.35 * (j - 1))
    hsp_mpc[-1] = 0.0

    duel_cfg = PureMPCConfig(
        horizon=7,
        dt=0.1,
        wb=0.5,
        q_diag=(3.5, 3.5, 0.8, 1.2),
        qf_diag=(5.0, 5.0, 1.2, 2.0),
        r_diag=(0.01, 0.02),
        rd_diag=(0.01, 0.5),
        max_accel=3.5,
        max_dsteer=math.radians(90.0),
    )
    r_duel_mpc = run_mpc_simulation_pure(
        hcx,
        hcy,
        hcyaw_raw,
        hck,
        hsp_mpc,
        0.2,
        PureState(x=0.2, y=-1.25, yaw=math.radians(-18.0), v=1.5),
        cfg=duel_cfg,
        max_time=22.0,
    )
    mpc_curve_max_e = max(s["e_abs"] for s in r_duel_mpc["steps"][25:])

    # Exact Lesson 16 myopic LQR + 25km/h PID trajectory on the identical course (ds=0.1)
    lcx, lcy, lcyaw, lck, _ = calc_spline_course_pure(hx, hy, ds=0.1)
    lqr_st = PureState(x=0.2, y=-1.25, yaw=math.radians(-18.0), v=1.5)
    lqr_pts = [pt3(lqr_st.x, lqr_st.y)]
    lqr_d_deg = []
    # Match Lesson 16 initial error state
    dists0 = [(lqr_st.x - ix) ** 2 + (lqr_st.y - iy) ** 2 for ix, iy in zip(lcx, lcy)]
    ind0 = dists0.index(min(dists0))
    ang0 = pi_2_pi_pure(lcyaw[ind0] - math.atan2(lcy[ind0] - lqr_st.y, lcx[ind0] - lqr_st.x))
    pe = -math.sqrt(dists0[ind0]) if ang0 < 0 else math.sqrt(dists0[ind0])
    pth = pi_2_pi_pure(lqr_st.yaw - lcyaw[ind0])
    lqr_sat = 0
    lqr_max_e = 0.0

    def dlqr_gain_1d(v_cur: float) -> list[float]:
        # Exact 150-iter DARE from lqr_steer_control.py for Q=I4, R=I1, dt=0.1, L=0.5
        a_m = [[1.0, 0.1, 0.0, 0.0], [0.0, 0.0, v_cur, 0.0], [0.0, 0.0, 1.0, 0.1], [0.0, 0.0, 0.0, 0.0]]
        b_m = [[0.0], [0.0], [0.0], [v_cur / 0.5]]
        at_m = mat_transpose(a_m)
        bt_m = mat_transpose(b_m)
        x_m = mat_eye(4)
        for _ in range(150):
            at_x = mat_mul(at_m, x_m)
            at_x_a = mat_mul(at_x, a_m)
            at_x_b = mat_mul(at_x, b_m)
            bt_x_a = mat_mul(mat_mul(bt_m, x_m), a_m)
            bt_x_b = mat_mul(mat_mul(bt_m, x_m), b_m)[0][0]
            inv_s = 1.0 / (1.0 + bt_x_b)
            xn = [
                [
                    at_x_a[r][c] - at_x_b[r][0] * inv_s * bt_x_a[0][c] + (1.0 if r == c else 0.0)
                    for c in range(4)
                ]
                for r in range(4)
            ]
            if max(abs(xn[r][c] - x_m[r][c]) for r in range(4) for c in range(4)) < 0.01:
                x_m = xn
                break
            x_m = xn
        bt_x_b = mat_mul(mat_mul(bt_m, x_m), b_m)[0][0]
        bt_x_a = mat_mul(mat_mul(bt_m, x_m), a_m)[0]
        return [val / (1.0 + bt_x_b) for val in bt_x_a]

    for _step in range(181):
        dists = [(lqr_st.x - ix) ** 2 + (lqr_st.y - iy) ** 2 for ix, iy in zip(lcx, lcy)]
        ind = dists.index(min(dists))
        e_mag = math.sqrt(dists[ind])
        ang = pi_2_pi_pure(lcyaw[ind] - math.atan2(lcy[ind] - lqr_st.y, lcx[ind] - lqr_st.x))
        e_signed = -e_mag if ang < 0 else e_mag
        lqr_max_e = max(lqr_max_e, e_mag)
        th_e = pi_2_pi_pure(lqr_st.yaw - lcyaw[ind])

        kg = dlqr_gain_1d(lqr_st.v)
        e_dot = (e_signed - pe) / 0.1
        th_dot = (th_e - pth) / 0.1
        ff = math.atan2(0.5 * lck[ind], 1.0)
        fb = pi_2_pi_pure(-(kg[0] * e_signed + kg[1] * e_dot + kg[2] * th_e + kg[3] * th_dot))
        dl_raw = ff + fb
        if abs(dl_raw) >= MAX_STEER - 1e-6:
            lqr_sat += 1
        dl_clip = max(-MAX_STEER, min(MAX_STEER, dl_raw))
        lqr_d_deg.append(r3(math.degrees(dl_clip)))
        pe, pth = e_signed, th_e

        acc_pid = 1.0 * ((0.0 if ind == len(lcx) - 1 else v_high) - lqr_st.v)
        lqr_st = PureState(
            x=lqr_st.x + lqr_st.v * math.cos(lqr_st.yaw) * 0.1,
            y=lqr_st.y + lqr_st.v * math.sin(lqr_st.yaw) * 0.1,
            yaw=lqr_st.yaw + lqr_st.v / 0.5 * math.tan(dl_clip) * 0.1,
            v=lqr_st.v + acc_pid * 0.1,
        )
        lqr_pts.append(pt3(lqr_st.x, lqr_st.y))
        if math.hypot(lqr_st.x - hx[-1], lqr_st.y - hy[-1]) <= 0.3:
            break

    def pack_sw_case(key: str, title: str, sub: str, res: dict) -> dict:
        return {
            "key": key,
            "mode": "switchback",
            "title": title,
            "sub": sub,
            "reached": res["reached"],
            "sim_time": res["sim_time"],
            "rmse": res["rmse"],
            "max_e": res["max_e"],
            "steer_tv": res["steer_tv"],
            "rate_hit_count": res["rate_hit_count"],
            "trace": [pt3(x, y) for x, y in zip(res["x"][::2], res["y"][::2])]
            + [pt3(res["x"][-1], res["y"][-1])],
            "d_series": [
                [round(res["t"][i], 1), r3(math.degrees(res["d"][i]))]
                for i in range(0, len(res["t"]), 2)
            ],
        }

    return {
        "cases": [
            pack_sw_case(
                "short_t2",
                "① 短视预测时域 (T=2 · 仅看 0.4s)",
                f"RMSE {r_t2['rmse']*100:.1f}cm · 弯顶迟钝极值 {r_t2['max_e']:.2f}m",
                r_t2,
            ),
            pack_sw_case(
                "default_t5",
                "② 仓库默认配置 (T=5 · Rd_δ=1.0)",
                f"RMSE {r_base['rmse']*100:.1f}cm · 柔顺平直 · 极值 {r_base['max_e']:.2f}m",
                r_base,
            ),
            pack_sw_case(
                "low_rd",
                "③ 弱化速率惩罚 (T=5 · Rd_δ=0.005)",
                f"触发 ±6°/拍 硬限斜率 {r_low_rd['rate_hit_count']} 次 · 舵变 {r_low_rd['steer_tv']:.1f}rad",
                r_low_rd,
            ),
            {
                "key": "duel_25kmh",
                "mode": "duel",
                "title": "④ 终极对决：25km/h 发卡急弯 LQR vs MPC!",
                "sub": f"MPC 预瞄减速完赛 (弯差 {mpc_curve_max_e*100:.1f}cm) vs LQR 外甩 {lqr_max_e:.2f}m",
                "reached": r_duel_mpc["reached"],
                "sim_time": r_duel_mpc["sim_time"],
                "rmse": r_duel_mpc["rmse"],
                "max_e": round(mpc_curve_max_e, 4),
                "steer_tv": r_duel_mpc["steer_tv"],
                "rate_hit_count": r_duel_mpc["rate_hit_count"],
                "duel_course": [pt3(x, y) for x, y in zip(hcx, hcy)],
                "trace": [
                    pt3(x, y)
                    for x, y in zip(r_duel_mpc["x"][::2], r_duel_mpc["y"][::2])
                ]
                + [pt3(r_duel_mpc["x"][-1], r_duel_mpc["y"][-1])],
                "lqr_trace": lqr_pts[::2] + [lqr_pts[-1]],
                "lqr_max_e": round(lqr_max_e, 2),
                "lqr_sat": lqr_sat,
                "d_series": [
                    [
                        round(r_duel_mpc["t"][i], 1),
                        r3(math.degrees(r_duel_mpc["d"][i])),
                    ]
                    for i in range(0, len(r_duel_mpc["t"]), 2)
                ],
                "lqr_d_series": [
                    [round(i * 0.1, 1), lqr_d_deg[i]]
                    for i in range(0, len(lqr_d_deg), 2)
                ],
            },
        ]
    }


def main() -> None:
    verify_against_repository_module()

    cx, cy, cyaw_raw, ck = get_switch_back_course_pure(1.0)
    sp = calc_speed_profile_pure(cx, cy, cyaw_raw, TARGET_SPEED)

    ch1 = build_chapter1_horizon_and_yaw(cx, cy, cyaw_raw, ck, sp)
    ch2 = build_chapter2_affine_linearization_and_sqp(cx, cy, cyaw_raw, ck, sp)
    ch3 = build_chapter3_qp_hit_test()
    ch4, ch5 = build_chapter4_and_5_switchback(cx, cy, cyaw_raw, ck, sp)
    ch6 = build_chapter6_experiments_and_lqr_duel(cx, cy, cyaw_raw, ck, sp)

    payload = {
        "meta": {
            "algorithm_id": "path_tracking.mpc_speed_steer",
            "course_id": "mpc_speed_steer_basics",
            "source_module": "PathTracking/model_predictive_speed_and_steer_control/model_predictive_speed_and_steer_control.py",
            "nx": NX,
            "nu": NU,
            "horizon": DEFAULT_T,
            "dt": DT,
            "wb": WB,
            "length": LENGTH,
            "width": WIDTH,
            "max_steer_deg": 45.0,
            "max_dsteer_deg_per_s": 30.0,
            "max_dsteer_deg_per_step": 6.0,
            "max_accel": MAX_ACCEL,
            "target_speed_mps": round(TARGET_SPEED, 4),
            "course_fwd": [
                pt3(cx[i], cy[i]) for i in range(len(cx)) if sp[i] >= 0 and i < ch1["cusp_ind"] + 1
            ],
            "course_rev": [
                pt3(cx[i], cy[i]) for i in range(ch1["cusp_ind"], len(cx))
            ],
            "course_all": [pt3(x, y) for x, y in zip(cx, cy)],
        },
        "chapter1_horizon": ch1,
        "chapter2_linearization": ch2,
        "chapter3_qp_hit_test": ch3,
        "chapter4_switchback": ch4,
        "chapter5_closed_loop": ch5,
        "chapter6_experiments": ch6,
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.MPC_SPEED_STEER_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"Switchback={ch5['sim_time']}s (RMSE={ch5['rmse']}m, max_dsteer={ch5['max_dsteer_deg']}deg) | "
        f"Ch3={[(c['id'], c['feasible'], c['j_total']) for c in ch3['candidates']]} | "
        f"Duel MPC={ch6['cases'][3]['max_e']}m vs LQR={ch6['cases'][3]['lqr_max_e']}m"
    )


if __name__ == "__main__":
    main()

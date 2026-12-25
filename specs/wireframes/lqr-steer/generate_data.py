#!/usr/bin/env python3
"""Precompute deterministic teaching data for the LQR Steering Control wireframe.

All cubic spline courses (`CubicSpline2D`), nearest-point signed Frenet errors
(`calc_nearest_index`), discrete-time Algebraic Riccati iterations (`solve_DARE`),
optimal feedback gains & closed-loop eigenvalues (`dlqr`), two-degree-of-freedom
steering commands (`ff + fb` in `lqr_steering_control`), and closed-loop tracking
trajectories strictly mirror:
  - PathTracking/lqr_steer_control/lqr_steer_control.py
  - PathPlanning/CubicSpline/cubic_spline_planner.py
and are verified (< 1e-12) against the repository modules.
"""

from __future__ import annotations

import bisect
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import types

# Repository default parameters in lqr_steer_control.py
DEFAULT_KP = 1.0
DEFAULT_DT = 0.1
DEFAULT_L = 0.5
DEFAULT_MAX_STEER = math.radians(45.0)
DEFAULT_TARGET_SPEED = 10.0 / 3.6  # 2.7778 m/s (10 km/h)
DEFAULT_WAYPOINTS_X = [0.0, 6.0, 12.5, 10.0, 7.5, 3.0, -1.0]
DEFAULT_WAYPOINTS_Y = [0.0, -3.0, -5.0, 6.5, 3.0, 5.0, -2.0]


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def pi_2_pi_pure(angle: float) -> float:
    """Exact mirror of utils.angle.angle_mod(angle) -> [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def np_arange_pure(start: float, stop: float, step: float) -> list[float]:
    if stop <= start:
        return []
    n = int(math.ceil((stop - start) / step))
    vals = [start + i * step for i in range(max(0, n))]
    while vals and vals[-1] >= stop:
        vals.pop()
    return vals


# ---------- Pure-Python Linear Algebra (4x4 / NxN) ----------


def mat_zeros(rows: int, cols: int) -> list[list[float]]:
    return [[0.0 for _ in range(cols)] for _ in range(rows)]


def mat_eye(n: int) -> list[list[float]]:
    m = mat_zeros(n, n)
    for i in range(n):
        m[i][i] = 1.0
    return m


def mat_diag(vals: list[float]) -> list[list[float]]:
    n = len(vals)
    m = mat_zeros(n, n)
    for i, v in enumerate(vals):
        m[i][i] = float(v)
    return m


def mat_transpose(a: list[list[float]]) -> list[list[float]]:
    rows, cols = len(a), len(a[0])
    return [[a[r][c] for r in range(rows)] for c in range(cols)]


def mat_add(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [a[r][c] + b[r][c] for c in range(len(a[0]))] for r in range(len(a))
    ]


def mat_sub(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [a[r][c] - b[r][c] for c in range(len(a[0]))] for r in range(len(a))
    ]


def mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    ra, ca = len(a), len(a[0])
    rb, cb = len(b), len(b[0])
    if ca != rb:
        raise ValueError(f"Shape mismatch: ({ra},{ca}) @ ({rb},{cb})")
    out = mat_zeros(ra, cb)
    for i in range(ra):
        for k in range(ca):
            aik = a[i][k]
            if aik == 0.0:
                continue
            for j in range(cb):
                out[i][j] += aik * b[k][j]
    return out


def mat_max_abs_diff(a: list[list[float]], b: list[list[float]]) -> float:
    return max(
        abs(a[r][c] - b[r][c]) for r in range(len(a)) for c in range(len(a[0]))
    )


def solve_linear_system(a: list[list[float]], b_vec: list[float]) -> list[float]:
    """Gaussian elimination with partial pivoting for A x = b."""
    n = len(a)
    aug = [list(map(float, a[i])) + [float(b_vec[i])] for i in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[piv][col]) < 1e-15:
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


def mat_inv(a: list[list[float]]) -> list[list[float]]:
    n = len(a)
    cols = []
    for j in range(n):
        e_j = [1.0 if i == j else 0.0 for i in range(n)]
        cols.append(solve_linear_system(a, e_j))
    return [[cols[c][r] for c in range(n)] for r in range(n)]


def eigvals_4x4_closed_loop(m: list[list[float]]) -> list[tuple[float, float]]:
    """Exact eigenvalues of 4x4 real matrix via Faddeev-LeVerrier + Durand-Kerner."""
    # Characteristic polynomial: p(z) = z^4 + c1 z^3 + c2 z^2 + c3 z + c4
    def trace(mat: list[list[float]]) -> float:
        return sum(mat[i][i] for i in range(4))

    i4 = mat_eye(4)
    b1 = m
    c1 = -trace(b1)
    b2 = mat_mul(m, mat_add(b1, [[c1 * i4[r][c] for c in range(4)] for r in range(4)]))
    c2 = -0.5 * trace(b2)
    b3 = mat_mul(m, mat_add(b2, [[c2 * i4[r][c] for c in range(4)] for r in range(4)]))
    c3 = -(1.0 / 3.0) * trace(b3)
    b4 = mat_mul(m, mat_add(b3, [[c3 * i4[r][c] for c in range(4)] for r in range(4)]))
    c4 = -0.25 * trace(b4)

    def poly(z: complex) -> complex:
        return (((z + c1) * z + c2) * z + c3) * z + c4

    # Durand-Kerner root finder on degree-4 polynomial
    roots = [
        complex(0.4, 0.9) ** k * complex(0.73, 0.31) + (-0.25 * c1)
        for k in range(4)
    ]
    for _ in range(200):
        nxt = []
        max_step = 0.0
        for i in range(4):
            zi = roots[i]
            denom = complex(1.0, 0.0)
            for j in range(4):
                if i != j:
                    diff = zi - roots[j]
                    if abs(diff) < 1e-14:
                        diff = complex(1e-12, 1e-12)
                    denom *= diff
            dz = poly(zi) / denom
            nxt.append(zi - dz)
            max_step = max(max_step, abs(dz))
        roots = nxt
        if max_step < 1e-14:
            break

    # Clean tiny imaginary noise on real roots and sort deterministically
    cleaned: list[tuple[float, float]] = []
    for z in roots:
        re = float(z.real)
        im = 0.0 if abs(z.imag) < 1e-9 else float(z.imag)
        cleaned.append((re, im))
    cleaned.sort(key=lambda p: (-round(math.hypot(p[0], p[1]), 8), -p[0], -p[1]))
    return cleaned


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
    x: list[float], y: list[float], ds: float = 0.1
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


# ---------- Pure-Python LQR Steering Mirror ----------


@dataclass
class PureState:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0


def build_ab_matrices(
    v: float, dt: float = DEFAULT_DT, wheelbase: float = DEFAULT_L
) -> tuple[list[list[float]], list[list[float]]]:
    a = mat_zeros(4, 4)
    a[0][0] = 1.0
    a[0][1] = dt
    a[1][2] = v
    a[2][2] = 1.0
    a[2][3] = dt

    b = mat_zeros(4, 1)
    b[3][0] = v / wheelbase
    return a, b


def solve_dare_pure(
    a: list[list[float]],
    b: list[list[float]],
    q: list[list[float]],
    r: list[list[float]],
    max_iter: int = 150,
    eps: float = 0.01,
    record_history: bool = False,
) -> tuple[list[list[float]], list[dict]]:
    """Exact mirror of solve_DARE(A, B, Q, R) in lqr_steer_control.py."""
    x_mat = [list(row) for row in q]
    xn = [list(row) for row in q]
    at = mat_transpose(a)
    bt = mat_transpose(b)
    history: list[dict] = []

    if record_history:
        k0 = mat_mul(mat_inv(mat_add(mat_mul(mat_mul(bt, x_mat), b), r)), mat_mul(mat_mul(bt, x_mat), a))
        history.append(
            {
                "iter": 0,
                "max_diff": None,
                "X": [[r4(v) for v in row] for row in x_mat],
                "K": [r4(v) for v in k0[0]],
            }
        )

    for i in range(max_iter):
        at_x = mat_mul(at, x_mat)
        at_x_a = mat_mul(at_x, a)
        at_x_b = mat_mul(at_x, b)
        bt_x_a = mat_mul(mat_mul(bt, x_mat), a)
        bt_x_b = mat_mul(mat_mul(bt, x_mat), b)
        inv_term = mat_inv(mat_add(r, bt_x_b))
        corr = mat_mul(mat_mul(at_x_b, inv_term), bt_x_a)
        xn = mat_add(mat_sub(at_x_a, corr), q)
        diff = mat_max_abs_diff(xn, x_mat)
        if record_history:
            kn = mat_mul(
                mat_inv(mat_add(mat_mul(mat_mul(bt, xn), b), r)),
                mat_mul(mat_mul(bt, xn), a),
            )
            history.append(
                {
                    "iter": i + 1,
                    "max_diff": r4(diff),
                    "X": [[r4(v) for v in row] for row in xn],
                    "K": [r4(v) for v in kn[0]],
                }
            )
        if diff < eps:
            break
        x_mat = xn

    return xn, history


def dlqr_pure(
    a: list[list[float]],
    b: list[list[float]],
    q: list[list[float]],
    r: list[list[float]],
) -> tuple[list[list[float]], list[list[float]], list[tuple[float, float]]]:
    x_mat, _ = solve_dare_pure(a, b, q, r)
    bt = mat_transpose(b)
    inv_term = mat_inv(mat_add(mat_mul(mat_mul(bt, x_mat), b), r))
    k_mat = mat_mul(inv_term, mat_mul(mat_mul(bt, x_mat), a))
    acl = mat_sub(a, mat_mul(b, k_mat))
    eigs = eigvals_4x4_closed_loop(acl)
    return k_mat, x_mat, eigs


def calc_nearest_index_pure(
    state: PureState, cx: list[float], cy: list[float], cyaw: list[float]
) -> tuple[int, float]:
    d = [(state.x - icx) ** 2 + (state.y - icy) ** 2 for icx, icy in zip(cx, cy)]
    mind = min(d)
    ind = d.index(mind)
    dist = math.sqrt(mind)
    dxl = cx[ind] - state.x
    dyl = cy[ind] - state.y
    angle = pi_2_pi_pure(cyaw[ind] - math.atan2(dyl, dxl))
    if angle < 0.0:
        dist *= -1.0
    return ind, dist


def lqr_steering_control_pure(
    state: PureState,
    cx: list[float],
    cy: list[float],
    cyaw: list[float],
    ck: list[float],
    pe: float,
    pth_e: float,
    q: list[list[float]],
    r: list[list[float]],
    dt: float = DEFAULT_DT,
    wheelbase: float = DEFAULT_L,
    use_feedforward: bool = True,
    use_feedback: bool = True,
) -> dict:
    ind, e = calc_nearest_index_pure(state, cx, cy, cyaw)
    k_curv = ck[ind]
    v = state.v
    th_e = pi_2_pi_pure(state.yaw - cyaw[ind])

    a, b = build_ab_matrices(v, dt=dt, wheelbase=wheelbase)
    k_mat, _, _ = dlqr_pure(a, b, q, r)

    e_dot = (e - pe) / dt
    th_e_dot = (th_e - pth_e) / dt
    x_vec = [[e], [e_dot], [th_e], [th_e_dot]]

    ff = math.atan2(wheelbase * k_curv, 1.0) if use_feedforward else 0.0
    kx = mat_mul(k_mat, x_vec)[0][0]
    fb = pi_2_pi_pure(-kx) if use_feedback else 0.0
    delta_raw = ff + fb
    delta_clipped = max(-DEFAULT_MAX_STEER, min(DEFAULT_MAX_STEER, delta_raw))

    return {
        "delta": delta_raw,
        "delta_clipped": delta_clipped,
        "ff": ff,
        "fb": fb,
        "ind": ind,
        "e": e,
        "e_dot": e_dot,
        "th_e": th_e,
        "th_e_dot": th_e_dot,
        "k_gain": [k_mat[0][j] for j in range(4)],
        "curv": k_curv,
    }


def update_state_pure(
    state: PureState,
    accel: float,
    delta: float,
    dt: float = DEFAULT_DT,
    wheelbase: float = DEFAULT_L,
    max_steer: float = DEFAULT_MAX_STEER,
) -> PureState:
    dl = max(-max_steer, min(max_steer, delta))
    return PureState(
        x=state.x + state.v * math.cos(state.yaw) * dt,
        y=state.y + state.v * math.sin(state.yaw) * dt,
        yaw=state.yaw + state.v / wheelbase * math.tan(dl) * dt,
        v=state.v + accel * dt,
    )


def calc_speed_profile_pure(
    cx: list[float], cy: list[float], cyaw: list[float], target_speed: float
) -> list[float]:
    speed_profile = [target_speed] * len(cx)
    direction = 1.0
    for i in range(len(cx) - 1):
        dyaw = abs(cyaw[i + 1] - cyaw[i])
        switch = math.pi / 4.0 <= dyaw < math.pi / 2.0
        if switch:
            direction *= -1.0
        speed_profile[i] = -target_speed if direction != 1.0 else target_speed
        if switch:
            speed_profile[i] = 0.0
    speed_profile[-1] = 0.0
    return speed_profile


def run_closed_loop_pure(
    cx: list[float],
    cy: list[float],
    cyaw: list[float],
    ck: list[float],
    speed_profile: list[float],
    goal: list[float],
    q: list[list[float]],
    r: list[list[float]],
    init_state: PureState | None = None,
    use_feedforward: bool = True,
    use_feedback: bool = True,
    max_time: float = 50.0,
) -> dict:
    goal_dis = 0.3
    stop_speed = 0.05
    state = (
        PureState(0.0, 0.0, 0.0, 0.0)
        if init_state is None
        else PureState(init_state.x, init_state.y, init_state.yaw, init_state.v)
    )

    # Initial error baseline: match repository (0.0, 0.0) when starting at origin,
    # or initialize cleanly to initial geometric error when starting offset so step 0
    # finite-difference derivative does not suffer an artificial 1/dt impulse.
    if init_state is None:
        e, e_th = 0.0, 0.0
    else:
        ind0, e = calc_nearest_index_pure(state, cx, cy, cyaw)
        e_th = pi_2_pi_pure(state.yaw - cyaw[ind0])

    time = 0.0
    xs = [state.x]
    ys = [state.y]
    yaws = [state.yaw]
    vs = [state.v]
    ts = [0.0]
    steps_log: list[dict] = []
    reached = False

    while max_time >= time:
        info = lqr_steering_control_pure(
            state,
            cx,
            cy,
            cyaw,
            ck,
            e,
            e_th,
            q=q,
            r=r,
            use_feedforward=use_feedforward,
            use_feedback=use_feedback,
        )
        dl = info["delta"]
        target_ind = info["ind"]
        e = info["e"]
        e_th = info["th_e"]

        ai = DEFAULT_KP * (speed_profile[target_ind] - state.v)
        next_state = update_state_pure(state, ai, dl)

        steps_log.append(
            {
                "t": round(time, 2),
                "x": state.x,
                "y": state.y,
                "yaw": state.yaw,
                "v": state.v,
                "ind": target_ind,
                "e": e,
                "e_dot": info["e_dot"],
                "th_e": e_th,
                "th_e_dot": info["th_e_dot"],
                "ff": info["ff"],
                "fb": info["fb"],
                "delta_raw": dl,
                "delta_clipped": info["delta_clipped"],
                "curv": info["curv"],
                "k_gain": info["k_gain"],
            }
        )

        state = next_state
        if abs(state.v) <= stop_speed:
            target_ind += 1

        time = time + DEFAULT_DT

        if math.hypot(state.x - goal[0], state.y - goal[1]) <= goal_dis:
            xs.append(state.x)
            ys.append(state.y)
            yaws.append(state.yaw)
            vs.append(state.v)
            ts.append(time)
            reached = True
            break

        xs.append(state.x)
        ys.append(state.y)
        yaws.append(state.yaw)
        vs.append(state.v)
        ts.append(time)

    abs_e = [abs(s["e"]) for s in steps_log]
    rmse_e = math.sqrt(sum(v * v for v in abs_e) / max(1, len(abs_e)))
    max_abs_e = max(abs_e) if abs_e else 0.0
    steer_energy = sum(s["delta_clipped"] ** 2 for s in steps_log) * DEFAULT_DT
    steer_tv = sum(
        abs(steps_log[i]["delta_clipped"] - steps_log[i - 1]["delta_clipped"])
        for i in range(1, len(steps_log))
    )
    sat_count = sum(
        1 for s in steps_log if abs(s["delta_raw"]) >= DEFAULT_MAX_STEER - 1e-6
    )

    return {
        "reached": reached,
        "t": ts,
        "x": xs,
        "y": ys,
        "yaw": yaws,
        "v": vs,
        "steps": steps_log,
        "sim_time": round(ts[-1], 1),
        "rmse_e": round(rmse_e, 4),
        "max_abs_e": round(max_abs_e, 4),
        "steer_energy": round(steer_energy, 4),
        "steer_tv": round(steer_tv, 3),
        "sat_count": sat_count,
    }


# ---------- Verification Against Repository Modules ----------


def verify_against_repository_module() -> None:
    """Import actual repository CubicSpline & lqr_steer_control with minimal array stubs."""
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

        @property
        def T(self):
            if self.ndim == 2:
                return MiniArray(mat_transpose(self.data))
            return MiniArray(list(self.data))

        def __len__(self):
            return len(self.data)

        def __iter__(self):
            return iter(self.data)

        def __getitem__(self, idx):
            if isinstance(idx, tuple):
                r, c = idx
                return self.data[r][c]
            return self.data[idx]

        def __setitem__(self, idx, val):
            if isinstance(idx, tuple):
                r, c = idx
                self.data[r][c] = float(val)
            else:
                self.data[idx] = float(val)

        def _binop(self, other, op):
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
            return self._binop(other, lambda a, b: a + b)

        def __sub__(self, other):
            return self._binop(other, lambda a, b: a - b)

        def __neg__(self):
            return self._binop(0.0, lambda a, _: -a)

        def __mod__(self, other):
            return self._binop(other, lambda a, b: a % b)

        def __lt__(self, other):
            return self._binop(other, lambda a, b: 1.0 if a < b else 0.0)

        def __abs__(self):
            if self.ndim == 2:
                return MiniArray([[abs(v) for v in row] for row in self.data])
            return MiniArray([abs(v) for v in self.data])

        def max(self):
            if self.ndim == 2:
                return max(max(row) for row in self.data)
            return max(self.data)

        def __matmul__(self, other):
            other_m = other if isinstance(other, MiniArray) else MiniArray(other)
            return MiniArray(mat_mul(self.data, other_m.data))

    np_stub = types.ModuleType("numpy")
    np_stub.pi = math.pi
    np_stub.deg2rad = lambda x: (
        MiniArray([math.radians(v) for v in x])
        if isinstance(x, MiniArray)
        else math.radians(float(x))
    )
    np_stub.rad2deg = lambda x: (
        MiniArray([math.degrees(v) for v in x])
        if isinstance(x, MiniArray)
        else math.degrees(float(x))
    )
    np_stub.asarray = lambda x: MiniArray(x)
    np_stub.eye = lambda n: MiniArray(mat_eye(n))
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
    scipy_la = types.ModuleType("scipy.linalg")
    scipy_la.inv = lambda a: MiniArray(mat_inv(a.data))
    scipy_la.eig = lambda a: (eigvals_4x4_closed_loop(a.data), None)
    scipy_spatial = types.ModuleType("scipy.spatial")
    scipy_transform = types.ModuleType("scipy.spatial.transform")
    scipy_transform.Rotation = object
    scipy_spatial.transform = scipy_transform
    scipy_mod.linalg = scipy_la
    scipy_mod.spatial = scipy_spatial

    plt_mod = types.ModuleType("matplotlib")
    pyplot_mod = types.ModuleType("matplotlib.pyplot")
    for fn in ("cla", "gcf", "plot", "axis", "grid", "title", "pause", "close", "subplots", "xlabel", "ylabel", "legend", "show"):
        setattr(pyplot_mod, fn, lambda *a, **kw: None)
    plt_mod.pyplot = pyplot_mod

    saved = {}
    injected = {
        "numpy": np_stub,
        "numpy.linalg": linalg_mod,
        "scipy": scipy_mod,
        "scipy.linalg": scipy_la,
        "scipy.spatial": scipy_spatial,
        "scipy.spatial.transform": scipy_transform,
        "matplotlib": plt_mod,
        "matplotlib.pyplot": pyplot_mod,
    }
    for k, mod in injected.items():
        saved[k] = sys.modules.get(k)
        sys.modules[k] = mod

    try:
        from PathPlanning.CubicSpline import cubic_spline_planner as repo_cs
        from PathTracking.lqr_steer_control import lqr_steer_control as repo_lqr

        repo_lqr.show_animation = False
        rcx, rcy, rcyaw, rck, rs = repo_cs.calc_spline_course(
            DEFAULT_WAYPOINTS_X, DEFAULT_WAYPOINTS_Y, ds=0.1
        )
        pcx, pcy, pcyaw, pck, ps = calc_spline_course_pure(
            DEFAULT_WAYPOINTS_X, DEFAULT_WAYPOINTS_Y, ds=0.1
        )
        spline_diff = max(
            max(abs(a - b) for a, b in zip(rcx, pcx)),
            max(abs(a - b) for a, b in zip(rcy, pcy)),
            max(abs(a - b) for a, b in zip(rcyaw, pcyaw)),
            max(abs(a - b) for a, b in zip(rck, pck)),
        )
        if spline_diff > 1e-12:
            raise AssertionError(f"CubicSpline mismatch: {spline_diff}")

        rsp = repo_lqr.calc_speed_profile(rcx, rcy, rcyaw, DEFAULT_TARGET_SPEED)
        rt, rx, ry, ryaw, rv = repo_lqr.closed_loop_prediction(
            rcx, rcy, rcyaw, rck, rsp, [DEFAULT_WAYPOINTS_X[-1], DEFAULT_WAYPOINTS_Y[-1]]
        )

        psp = calc_speed_profile_pure(pcx, pcy, pcyaw, DEFAULT_TARGET_SPEED)
        pure_res = run_closed_loop_pure(
            pcx,
            pcy,
            pcyaw,
            pck,
            psp,
            [DEFAULT_WAYPOINTS_X[-1], DEFAULT_WAYPOINTS_Y[-1]],
            q=mat_eye(4),
            r=mat_eye(1),
        )
        # Note: repo closed_loop_prediction breaks BEFORE appending the final goal-hit step;
        # align slice length and compare every single state entry!
        n_cmp = len(rx)
        traj_diff = max(
            max(abs(rx[i] - pure_res["x"][i]) for i in range(n_cmp)),
            max(abs(ry[i] - pure_res["y"][i]) for i in range(n_cmp)),
            max(abs(ryaw[i] - pure_res["yaw"][i]) for i in range(n_cmp)),
            max(abs(rv[i] - pure_res["v"][i]) for i in range(n_cmp)),
        )
        if traj_diff > 1e-12:
            raise AssertionError(f"LQR closed-loop mismatch: {traj_diff}")

        print(
            f"[VERIFY] CubicSpline max_diff = {spline_diff:.3e} | "
            f"LQR {n_cmp}-step closed-loop max_diff = {traj_diff:.3e} | "
            f"sim_time = {rt[-1]:.1f}s"
        )
    finally:
        for k, orig in saved.items():
            if orig is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = orig


# ---------- Chapter Teaching Payload Builders ----------


def build_chapter1_state_space() -> dict:
    v_ref = round(DEFAULT_TARGET_SPEED, 3)  # 2.778 m/s
    a_mat, b_mat = build_ab_matrices(DEFAULT_TARGET_SPEED)
    k_mat, _, _ = dlqr_pure(a_mat, b_mat, mat_eye(4), mat_eye(1))
    k_gain = [r4(k_mat[0][j]) for j in range(4)]

    cases = [
        {
            "id": "fleeing",
            "title": "① 偏左且继续外逃 (e > 0, ė > 0)",
            "badge": "同号叠加重刹",
            "e": 0.75,
            "e_dot": 0.65,
            "th_e_deg": 13.5,
            "th_e_dot_deg": 18.0,
            "desc": "车身在路径左侧 +0.75 m，且车头左偏 +13.5° 正往外越飞越远——位置项与变化率项同号合力向右重打舵！",
        },
        {
            "id": "returning",
            "title": "② 偏左但正快速回线 (e > 0, ė < 0)",
            "badge": "异号提前阻尼",
            "e": 0.75,
            "e_dot": -0.65,
            "th_e_deg": -13.5,
            "th_e_dot_deg": -12.0,
            "desc": "同样偏在左侧 +0.75 m，但车头已向右切（-13.5°）快速回扑——导数项与航向项自动反向提前收舵甚至回扳，防止冲过中心线画龙！",
        },
        {
            "id": "on_line_tilted",
            "title": "③ 刚压上中心线但斜穿 (e = 0, θ_e > 0)",
            "badge": "靠 ė 与 θ_e 预判",
            "e": 0.0,
            "e_dot": 0.65,
            "th_e_deg": 13.5,
            "th_e_dot_deg": 10.0,
            "desc": "此刻位置误差 e = 0.00 m！若只看位置会以为大功告成，但 ė = +0.65 m/s 与 θ_e = +13.5° 立即预警下一拍即将穿出左侧，提前右打舵锁在线上！",
        },
        {
            "id": "large_angle",
            "title": "④ 大偏角线性近似边界 (θ_e = +42°)",
            "badge": "小角度近似误差",
            "e": 0.60,
            "e_dot": 1.86,
            "th_e_deg": 42.0,
            "th_e_dot_deg": 0.0,
            "desc": "当航向偏差高达 42° 时，线性模型 v·θ_e = 2.036 m/s 高估了真实横向速度 v·sin(42°) = 1.859 m/s（相差 9.5%），揭示局部线性化的适用前提！",
        },
    ]

    enriched = []
    for c in cases:
        th_rad = math.radians(c["th_e_deg"])
        thd_rad = math.radians(c["th_e_dot_deg"])
        x_vec = [c["e"], c["e_dot"], th_rad, thd_rad]
        terms = [-k_mat[0][j] * x_vec[j] for j in range(4)]
        fb_rad = pi_2_pi_pure(sum(terms))
        fb_clipped = max(-DEFAULT_MAX_STEER, min(DEFAULT_MAX_STEER, fb_rad))
        edot_true = DEFAULT_TARGET_SPEED * math.sin(th_rad)
        edot_lin = DEFAULT_TARGET_SPEED * th_rad
        enriched.append(
            {
                **c,
                "x_vec": [r3(x_vec[0]), r3(x_vec[1]), r4(x_vec[2]), r4(x_vec[3])],
                "term_deg": [r3(math.degrees(t)) for t in terms],
                "fb_deg": r3(math.degrees(fb_rad)),
                "fb_clipped_deg": r3(math.degrees(fb_clipped)),
                "edot_true": r3(edot_true),
                "edot_lin": r3(edot_lin),
            }
        )

    return {
        "v_ref": v_ref,
        "dt": DEFAULT_DT,
        "wheelbase": DEFAULT_L,
        "A": [[r3(v) for v in row] for row in a_mat],
        "B": [r3(row[0]) for row in b_mat],
        "K": k_gain,
        "cases": enriched,
    }


def build_chapter2_quadratic_cost_hit_test() -> dict:
    """4 candidate recovery trajectories on a 22 m straight road evaluated under Q=I4, R=I1."""
    cx = [round(0.1 * i, 2) for i in range(241)]  # 0.0 .. 24.0 m
    cy = [0.0] * len(cx)
    cyaw = [0.0] * len(cx)
    ck = [0.0] * len(cx)

    v_const = DEFAULT_TARGET_SPEED
    init_st = PureState(x=0.3, y=1.15, yaw=0.0, v=v_const)
    n_steps = 78  # 7.8 s (~21.6 m along x)

    def rollout_policy(mode: str, tip_idx: int) -> dict:
        st = PureState(init_st.x, init_st.y, init_st.yaw, init_st.v)
        _, e = calc_nearest_index_pure(st, cx, cy, cyaw)
        th_e = pi_2_pi_pure(st.yaw - 0.0)
        q_eval = mat_eye(4)
        r_eval = mat_eye(1)

        pts = [pt3(st.x, st.y)]
        j_e = 0.0
        j_edot = 0.0
        j_the = 0.0
        j_thedot = 0.0
        j_u = 0.0
        max_steer_used = 0.0

        for _ in range(n_steps):
            if mode == "optimal_lqr":
                info = lqr_steering_control_pure(
                    st, cx, cy, cyaw, ck, e, th_e, q=q_eval, r=r_eval
                )
                dl = info["delta_clipped"]
                cur_e, e_dot, cur_th, th_dot = (
                    info["e"],
                    info["e_dot"],
                    info["th_e"],
                    info["th_e_dot"],
                )
            elif mode == "lazy_high_r":
                # Ultra-high R=1800: barely turns the wheel (max ~2 deg), lingers off-path
                info = lqr_steering_control_pure(
                    st, cx, cy, cyaw, ck, e, th_e, q=q_eval, r=[[1800.0]]
                )
                dl = info["delta_clipped"]
                cur_e, e_dot, cur_th, th_dot = (
                    info["e"],
                    info["e_dot"],
                    info["th_e"],
                    info["th_e_dot"],
                )
            elif mode == "over_aggressive":
                # Aggressive dive with smooth actuator ramp (avoids 1-tick finite-diff spike)
                ind, cur_e = calc_nearest_index_pure(st, cx, cy, cyaw)
                cur_th = pi_2_pi_pure(st.yaw - cyaw[ind])
                e_dot = (cur_e - e) / DEFAULT_DT
                th_dot = (cur_th - th_e) / DEFAULT_DT
                raw_dl = -0.46 * cur_e - 0.04 * e_dot - 0.92 * cur_th - 0.08 * th_dot
                dl = max(-math.radians(26.0), min(math.radians(26.0), raw_dl))
            else:  # "undamped_p" — pure position gain without derivative/heading damping!
                ind, cur_e = calc_nearest_index_pure(st, cx, cy, cyaw)
                cur_th = pi_2_pi_pure(st.yaw - cyaw[ind])
                e_dot = (cur_e - e) / DEFAULT_DT
                th_dot = (cur_th - th_e) / DEFAULT_DT
                raw_dl = -0.22 * cur_e - 0.16 * cur_th
                dl = max(-DEFAULT_MAX_STEER, min(DEFAULT_MAX_STEER, raw_dl))

            # Accumulate exact repository quadratic objective J = sum (x^T Q x + u^T R u)
            j_e += cur_e * cur_e
            j_edot += e_dot * e_dot
            j_the += cur_th * cur_th
            j_thedot += th_dot * th_dot
            j_u += dl * dl
            max_steer_used = max(max_steer_used, abs(dl))

            e, th_e = cur_e, cur_th
            st = update_state_pure(st, 0.0, dl)
            pts.append(pt3(st.x, st.y))

        j_state = j_e + j_edot + j_the + j_thedot
        j_total = j_state + j_u
        return {
            "trace": pts,
            "tip": pts[tip_idx],
            "j_e": r3(j_e),
            "j_edot": r3(j_edot),
            "j_the": r3(j_the),
            "j_thedot": r3(j_thedot),
            "j_rates": r3(j_edot + j_thedot),
            "j_state": r3(j_state),
            "j_u": r3(j_u),
            "j_total": r3(j_total),
            "final_e": r3(st.y),
            "max_steer_deg": r3(math.degrees(max_steer_used)),
        }

    c_lazy = rollout_policy("lazy_high_r", tip_idx=26)
    c_opt = rollout_policy("optimal_lqr", tip_idx=18)
    c_agg = rollout_policy("over_aggressive", tip_idx=36)
    c_osc = rollout_policy("undamped_p", tip_idx=18)

    candidates = [
        {
            "id": "Cand_A",
            "label": "候选 A · 佛系缓打舵",
            "short": "打角极省，但长期赖在路外累积大误差",
            **c_lazy,
        },
        {
            "id": "Cand_B",
            "label": "候选 B · LQR 最优均衡",
            "short": "适度右切后阻尼回正，四维平方和最低",
            **c_opt,
        },
        {
            "id": "Cand_C",
            "label": "候选 C · 猛打舵急扑",
            "short": "位置降得快，但变化率与打角代价暴增",
            **c_agg,
        },
        {
            "id": "Cand_D",
            "label": "候选 D · 缺阻尼画龙",
            "short": "轻视航向与导数阻尼，冲过中心线振荡",
            **c_osc,
        },
    ]

    best = min(candidates, key=lambda c: c["j_total"])
    return {
        "init_pose": [r3(init_st.x), r3(init_st.y), r3(math.degrees(init_st.yaw))],
        "v_const": r3(v_const),
        "n_steps": n_steps,
        "best_id": best["id"],
        "candidates": candidates,
    }


def build_chapter3_dare_and_eigenvalues() -> dict:
    a_ref, b_ref = build_ab_matrices(DEFAULT_TARGET_SPEED)
    q_ref = mat_eye(4)
    r_ref = mat_eye(1)
    _, history = solve_dare_pure(
        a_ref, b_ref, q_ref, r_ref, record_history=True
    )
    _, _, cl_eigs = dlqr_pure(a_ref, b_ref, q_ref, r_ref)
    ol_eigs = eigvals_4x4_closed_loop(a_ref)

    speed_Presets = []
    for label, v_val in [
        ("v = 0.00 m/s (静止起步)", 0.0),
        ("v = 1.20 m/s (低速起步)", 1.2),
        ("v = 2.78 m/s (仓库默认 10km/h)", DEFAULT_TARGET_SPEED),
        ("v = 6.00 m/s (高速巡航 21.6km/h)", 6.0),
    ]:
        av, bv = build_ab_matrices(v_val)
        _, hist_v = solve_dare_pure(av, bv, q_ref, r_ref, record_history=True)
        kv, xv, eig_v = dlqr_pure(av, bv, q_ref, r_ref)
        speed_Presets.append(
            {
                "label": label,
                "v": r3(v_val),
                "iters": len(hist_v) - 1,
                "K": [r4(kv[0][j]) for j in range(4)],
                "X": [[r3(val) for val in row] for row in xv],
                "cl_eigs": [
                    {
                        "re": r4(re),
                        "im": r4(im),
                        "mag": r4(math.hypot(re, im)),
                    }
                    for re, im in eig_v
                ],
            }
        )

    return {
        "dare_history": history,
        "open_loop_eigs": [
            {"re": r4(re), "im": r4(im), "mag": r4(math.hypot(re, im))}
            for re, im in ol_eigs
        ],
        "closed_loop_eigs": [
            {"re": r4(re), "im": r4(im), "mag": r4(math.hypot(re, im))}
            for re, im in cl_eigs
        ],
        "speed_presets": speed_Presets,
    }


def build_chapter4_feedforward_vs_feedback(
    cx: list[float],
    cy: list[float],
    cyaw: list[float],
    ck: list[float],
    sp: list[float],
    goal: list[float],
) -> dict:
    q0 = mat_eye(4)
    r0 = mat_eye(1)

    res_both = run_closed_loop_pure(
        cx, cy, cyaw, ck, sp, goal, q=q0, r=r0, use_feedforward=True, use_feedback=True
    )
    res_fb_only = run_closed_loop_pure(
        cx, cy, cyaw, ck, sp, goal, q=q0, r=r0, use_feedforward=False, use_feedback=True
    )
    res_ff_only = run_closed_loop_pure(
        cx,
        cy,
        cyaw,
        ck,
        sp,
        goal,
        q=q0,
        r=r0,
        use_feedforward=True,
        use_feedback=False,
        max_time=16.0,
    )

    # Find peak curvature point along reference course for geometric inset
    peak_idx = max(range(len(ck)), key=lambda i: abs(ck[i]))
    peak_k = ck[peak_idx]
    peak_ff_deg = math.degrees(math.atan2(DEFAULT_L * peak_k, 1.0))

    def pack_mode(key: str, title: str, sub: str, res: dict) -> dict:
        return {
            "key": key,
            "title": title,
            "sub": sub,
            "reached": res["reached"],
            "rmse_e": res["rmse_e"],
            "max_abs_e": res["max_abs_e"],
            "trace": [pt3(x, y) for x, y in zip(res["x"][::2], res["y"][::2])]
            + [pt3(res["x"][-1], res["y"][-1])],
            "e_series": [
                [round(s["t"], 1), r4(s["e"])] for s in res["steps"][::2]
            ],
        }

    return {
        "peak_curv": {
            "ind": peak_idx,
            "pos": pt3(cx[peak_idx], cy[peak_idx]),
            "yaw_deg": r3(math.degrees(cyaw[peak_idx])),
            "curv": r4(peak_k),
            "radius": r3(1.0 / abs(peak_k)),
            "ff_deg": r3(peak_ff_deg),
        },
        "modes": [
            pack_mode(
                "both",
                "① 前馈 + 反馈 (δ = ff + fb)",
                f"RMSE = {res_both['rmse_e']*100:.1f} cm · 极值 {res_both['max_abs_e']*100:.1f} cm",
                res_both,
            ),
            pack_mode(
                "fb_only",
                "② 仅反馈 (删掉 ff，δ = -Kx)",
                f"弯道必先外漂才打舵 · 极值 {res_fb_only['max_abs_e']*100:.1f} cm",
                res_fb_only,
            ),
            pack_mode(
                "ff_only",
                "③ 仅开环前馈 (删掉 fb，δ = ff)",
                f"离散与加速微差无限累积 · 偏离 {res_ff_only['max_abs_e']:.2f} m",
                res_ff_only,
            ),
        ],
    }


def build_chapter5_closed_loop(
    cx: list[float],
    cy: list[float],
    cyaw: list[float],
    ck: list[float],
    sp: list[float],
    goal: list[float],
) -> dict:
    res = run_closed_loop_pure(
        cx, cy, cyaw, ck, sp, goal, q=mat_eye(4), r=mat_eye(1)
    )
    steps = res["steps"]
    n = len(steps)
    # Pick 5 pedagogically meaningful moments:
    # 0: Start acceleration, 1: First right-left curve, 2: Hairpin peak curvature,
    # 3: Upper S-bend reversal, 4: Final approach & braking
    hairpin_step = max(range(n), key=lambda i: abs(steps[i]["curv"]))
    snap_indices = sorted(
        {
            2,
            max(10, hairpin_step // 2),
            hairpin_step,
            min(n - 10, (hairpin_step + n) // 2),
            n - 2,
        }
    )

    snapshots = []
    labels = [
        "① 起步对准入弯",
        "② 右弯下坡跟进",
        "③ 发卡急弯峰值",
        "④ S 弯反向回切",
        "⑤ 直线冲线抵达",
    ]
    for idx_pos, s_idx in enumerate(snap_indices):
        st = steps[s_idx]
        snapshots.append(
            {
                "step": s_idx,
                "label": labels[idx_pos],
                "t": st["t"],
                "pose": [r3(st["x"]), r3(st["y"]), r3(st["yaw"])],
                "target_pt": pt3(cx[st["ind"]], cy[st["ind"]]),
                "v": r3(st["v"]),
                "curv": r4(st["curv"]),
                "x_vec": [
                    r4(st["e"]),
                    r4(st["e_dot"]),
                    r3(math.degrees(st["th_e"])),
                    r3(math.degrees(st["th_e_dot"])),
                ],
                "k_gain": [r3(v) for v in st["k_gain"]],
                "ff_deg": r3(math.degrees(st["ff"])),
                "fb_deg": r3(math.degrees(st["fb"])),
                "delta_deg": r3(math.degrees(st["delta_clipped"])),
            }
        )

    time_series = [
        [
            round(s["t"], 1),
            r4(s["e"]),
            r3(math.degrees(s["ff"])),
            r3(math.degrees(s["fb"])),
            r3(math.degrees(s["delta_clipped"])),
            r3(s["v"]),
        ]
        for s in steps[::2]
    ]

    return {
        "sim_time": res["sim_time"],
        "total_steps": n,
        "rmse_e": res["rmse_e"],
        "max_abs_e": res["max_abs_e"],
        "full_trace": [pt3(x, y) for x, y in zip(res["x"], res["y"])],
        "snapshots": snapshots,
        "time_series": time_series,
    }


def build_chapter6_experiments(
    cx: list[float],
    cy: list[float],
    cyaw: list[float],
    ck: list[float],
    goal: list[float],
) -> dict:
    """Controlled experiments starting with an entry offset (0.2, -1.25, -18 deg) onto the spline."""
    init_offset = PureState(x=0.2, y=-1.25, yaw=math.radians(-18.0), v=1.5)
    sp_default = calc_speed_profile_pure(cx, cy, cyaw, DEFAULT_TARGET_SPEED)
    sp_fast = calc_speed_profile_pure(cx, cy, cyaw, 25.0 / 3.6)  # 6.944 m/s

    r_balanced = run_closed_loop_pure(
        cx,
        cy,
        cyaw,
        ck,
        sp_default,
        goal,
        q=mat_eye(4),
        r=mat_eye(1),
        init_state=init_offset,
    )
    r_high_q = run_closed_loop_pure(
        cx,
        cy,
        cyaw,
        ck,
        sp_default,
        goal,
        q=mat_diag([40.0, 2.0, 4.0, 1.0]),
        r=[[0.05]],
        init_state=init_offset,
    )
    r_high_r = run_closed_loop_pure(
        cx,
        cy,
        cyaw,
        ck,
        sp_default,
        goal,
        q=mat_eye(4),
        r=[[500.0]],
        init_state=init_offset,
    )
    r_high_speed = run_closed_loop_pure(
        cx,
        cy,
        cyaw,
        ck,
        sp_fast,
        goal,
        q=mat_eye(4),
        r=mat_eye(1),
        init_state=init_offset,
        max_time=18.0,
    )

    def pack_exp(key: str, title: str, sub: str, res: dict) -> dict:
        # Settle time: first time |e| stays <= 0.15 m for 5 consecutive steps
        settle_t = None
        for idx in range(len(res["steps"]) - 5):
            if all(abs(res["steps"][idx + k]["e"]) <= 0.15 for k in range(5)):
                settle_t = res["steps"][idx]["t"]
                break
        return {
            "key": key,
            "title": title,
            "sub": sub,
            "reached": res["reached"],
            "sim_time": res["sim_time"],
            "rmse_e": res["rmse_e"],
            "max_abs_e": res["max_abs_e"],
            "settle_t": settle_t,
            "steer_energy": res["steer_energy"],
            "steer_tv": res["steer_tv"],
            "sat_count": res["sat_count"],
            "trace": [pt3(x, y) for x, y in zip(res["x"][::2], res["y"][::2])]
            + [pt3(res["x"][-1], res["y"][-1])],
            "series": [
                [
                    round(s["t"], 1),
                    r4(s["e"]),
                    r3(math.degrees(s["delta_clipped"])),
                ]
                for s in res["steps"][::2]
            ],
        }

    p_bal = pack_exp("balanced", "", "", r_balanced)
    p_hq = pack_exp("high_q", "", "", r_high_q)
    p_hr = pack_exp("high_r", "", "", r_high_r)
    p_hs = pack_exp("high_speed", "", "", r_high_speed)

    p_bal["title"] = "① 默认均衡权重 (Q=I₄, R=1.0)"
    p_bal["sub"] = f"RMSE {p_bal['rmse_e']*100:.1f}cm · 汇入 {p_bal['settle_t']}s · 舵耗 {p_bal['steer_energy']:.2f}"

    p_hq["title"] = "② 重罚误差·激进拉回 (Q_e=40, R=0.05)"
    p_hq["sub"] = f"RMSE {p_hq['rmse_e']*100:.1f}cm · 闪电汇入 {p_hq['settle_t']}s · 限幅 {p_hq['sat_count']} 拍"

    p_hr["title"] = "③ 重罚打舵·佛系省力 (Q=I₄, R=500)"
    p_hr["sub"] = f"RMSE {p_hr['rmse_e']*100:.1f}cm · 汇入迟缓 · 舵变仅 {p_hr['steer_tv']:.1f}rad"

    p_hs["title"] = "④ 高速过发卡弯边界 (25km/h · 无前瞻饱和)"
    p_hs["sub"] = f"触发 ±45° 限幅 {p_hs['sat_count']} 拍 · 极值误差 {p_hs['max_abs_e']:.2f}m!"

    return {
        "init_offset": [0.2, -1.25, -18.0],
        "cases": [p_bal, p_hq, p_hr, p_hs],
    }


def main() -> None:
    verify_against_repository_module()

    cx, cy, cyaw, ck, s_list = calc_spline_course_pure(
        DEFAULT_WAYPOINTS_X, DEFAULT_WAYPOINTS_Y, ds=0.1
    )
    goal = [DEFAULT_WAYPOINTS_X[-1], DEFAULT_WAYPOINTS_Y[-1]]
    sp = calc_speed_profile_pure(cx, cy, cyaw, DEFAULT_TARGET_SPEED)

    ch1 = build_chapter1_state_space()
    ch2 = build_chapter2_quadratic_cost_hit_test()
    ch3 = build_chapter3_dare_and_eigenvalues()
    ch4 = build_chapter4_feedforward_vs_feedback(cx, cy, cyaw, ck, sp, goal)
    ch5 = build_chapter5_closed_loop(cx, cy, cyaw, ck, sp, goal)
    ch6 = build_chapter6_experiments(cx, cy, cyaw, ck, goal)

    payload = {
        "meta": {
            "algorithm_id": "path_tracking.lqr_steer",
            "course_id": "lqr_steer_basics",
            "source_module": "PathTracking/lqr_steer_control/lqr_steer_control.py",
            "dt": DEFAULT_DT,
            "wheelbase": DEFAULT_L,
            "max_steer_deg": 45.0,
            "target_speed_mps": round(DEFAULT_TARGET_SPEED, 4),
            "target_speed_kmh": 10.0,
            "waypoints": [
                pt3(x, y) for x, y in zip(DEFAULT_WAYPOINTS_X, DEFAULT_WAYPOINTS_Y)
            ],
            "course_len": round(s_list[-1], 2),
            "course": [pt3(x, y) for x, y in zip(cx[::2], cy[::2])]
            + [pt3(cx[-1], cy[-1])],
        },
        "chapter1_state": ch1,
        "chapter2_hit_test": ch2,
        "chapter3_dare": ch3,
        "chapter4_ff_fb": ch4,
        "chapter5_closed_loop": ch5,
        "chapter6_experiments": ch6,
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.LQR_STEER_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"Ch2 costs={[(c['id'], c['j_total']) for c in ch2['candidates']]} | "
        f"Ch3 DARE iters={len(ch3['dare_history'])-1} | "
        f"Ch4 both={ch4['modes'][0]['max_abs_e']}m vs fb_only={ch4['modes'][1]['max_abs_e']}m | "
        f"Ch6 high_speed sat={ch6['cases'][3]['sat_count']}"
    )


if __name__ == "__main__":
    main()

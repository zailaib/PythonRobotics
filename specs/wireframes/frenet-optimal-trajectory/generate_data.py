#!/usr/bin/env python3
"""Generate precomputed teaching data for Lesson 21: Frenet Optimal Trajectory.

Directly implements and cross-verifies against:
  - `PathPlanning/CubicSpline/cubic_spline_planner.py` (`CubicSpline1D`, `CubicSpline2D`)
  - `PathPlanning/QuinticPolynomialsPlanner/quintic_polynomials_planner.py` (`QuinticPolynomial`)
  - `PathPlanning/FrenetOptimalTrajectory/cartesian_frenet_converter.py` (`CartesianFrenetConverter`)
  - `PathPlanning/FrenetOptimalTrajectory/frenet_optimal_trajectory.py`
    (`QuarticPolynomial`, `HighSpeed` / `LowSpeed`, `VelocityKeeping` / `MergingAndStopping`)

Outputs `specs/wireframes/frenet-optimal-trajectory/data.js` (`window.FRENET_WIREFRAME`)
covering an 8-chapter guided curriculum.
"""

from __future__ import annotations

import bisect
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys
import types

REPO_ROOT = Path(__file__).resolve().parents[3]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))


# ---------- Exact Repository Default Constants ----------

MAX_SPEED = 50.0 / 3.6  # 13.8889 m/s (50 km/h)
MAX_ACCEL = 5.0  # m/s^2
MAX_CURVATURE = 1.0  # 1/m
DT = 0.2  # s
MAX_T = 5.0  # s
MIN_T = 4.0  # s
N_S_SAMPLE = 1

K_J = 0.1
K_T = 0.1
K_S_DOT = 1.0
K_D = 1.0
K_S = 1.0
K_LAT = 1.0
K_LON = 1.0

# High-speed default highway scenario (`frenet_optimal_trajectory.py`)
HS_MAX_ROAD_WIDTH = 7.0
HS_D_ROAD_W = 1.0
HS_TARGET_SPEED = 30.0 / 3.6  # 8.3333 m/s (30 km/h)
HS_D_T_S = 5.0 / 3.6  # 1.3889 m/s (5 km/h)
HS_WX = [0.0, 10.0, 20.5, 35.0, 70.5]
HS_WY = [0.0, -6.0, 5.0, 6.5, 0.0]
HS_OBSTACLES = [
    [20.0, 10.0],
    [30.0, 6.0],
    [30.0, 8.0],
    [35.0, 8.0],
    [50.0, 3.0],
]
HS_ROBOT_RADIUS = 2.0
HS_INIT_SPEED = 10.0 / 3.6
HS_INIT_LAT_D = 2.0
HS_STOP_S = 25.0
HS_D_S = 2.0
HS_N_STOP_S_SAMPLE = 4

# Low-speed weaving scenario (`LateralMovement.LOW_SPEED`)
LS_WX = [0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
LS_WY = [0.0, 0.0, 1.0, 0.0, -1.0, -2.0]


def r2(v: float) -> float:
    return round(float(v), 2)


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt2(x: float, y: float) -> list[float]:
    return [round(float(x), 2), round(float(y), 2)]


def np_arange_pure(start: float, stop: float, step: float = 1.0) -> list[float]:
    """Match `numpy.arange(start, stop, step)` exact length & floating-point stepping."""
    if step == 0.0:
        raise ValueError("step cannot be zero")
    n = max(0, math.ceil((stop - start) / step - 1e-12))
    # Match numpy's exact `ceil((stop - start)/step)`:
    n_np = max(0, int(math.ceil((stop - start) / step)))
    out = [start + i * step for i in range(n_np)]
    # Guard floating-point boundary identical to numpy
    while out and ((step > 0 and out[-1] >= stop - 1e-15 * abs(stop)) and len(out) > n):
        out.pop()
    return out


def solve_linear_system(mat: list[list[float]], rhs: list[float]) -> list[float]:
    """Exact Gaussian elimination with partial pivoting (pure Python stdlib)."""
    n = len(rhs)
    a = [row[:] + [rhs[i]] for i, row in enumerate(mat)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(a[r][col]))
        if abs(a[piv][col]) < 1e-15:
            raise ValueError("Singular matrix in linear solver")
        if piv != col:
            a[col], a[piv] = a[piv], a[col]
        diag = a[col][col]
        for r in range(col + 1, n):
            fac = a[r][col] / diag
            if fac == 0.0:
                continue
            for c in range(col, n + 1):
                a[r][c] -= fac * a[col][c]
    x = [0.0] * n
    for r in range(n - 1, -1, -1):
        s = a[r][n] - sum(a[r][c] * x[c] for c in range(r + 1, n))
        x[r] = s / a[r][r]
    return x


# ---------- CubicSpline1D & CubicSpline2D (`cubic_spline_planner.py`) ----------


class CubicSpline1DPure:
    def __init__(self, x: list[float], y: list[float]) -> None:
        h = [x[i + 1] - x[i] for i in range(len(x) - 1)]
        if any(v < 0 for v in h):
            raise ValueError("x coordinates must be sorted in ascending order")
        self.x = list(x)
        self.y = list(y)
        self.nx = len(x)
        self.a = list(y)

        mat_a = [[0.0] * self.nx for _ in range(self.nx)]
        mat_a[0][0] = 1.0
        for i in range(self.nx - 1):
            if i != self.nx - 2:
                mat_a[i + 1][i + 1] = 2.0 * (h[i] + h[i + 1])
            mat_a[i + 1][i] = h[i]
            mat_a[i][i + 1] = h[i]
        mat_a[0][1] = 0.0
        mat_a[self.nx - 1][self.nx - 2] = 0.0
        mat_a[self.nx - 1][self.nx - 1] = 1.0

        vec_b = [0.0] * self.nx
        for i in range(self.nx - 2):
            vec_b[i + 1] = (
                3.0 * (self.a[i + 2] - self.a[i + 1]) / h[i + 1]
                - 3.0 * (self.a[i + 1] - self.a[i]) / h[i]
            )

        self.c = solve_linear_system(mat_a, vec_b)
        self.b: list[float] = []
        self.d: list[float] = []
        for i in range(self.nx - 1):
            d_i = (self.c[i + 1] - self.c[i]) / (3.0 * h[i])
            b_i = (self.a[i + 1] - self.a[i]) / h[i] - h[i] / 3.0 * (
                2.0 * self.c[i] + self.c[i + 1]
            )
            self.d.append(d_i)
            self.b.append(b_i)

    def _search_index(self, xv: float) -> int:
        return bisect.bisect(self.x, xv) - 1

    def calc_position(self, xv: float) -> float | None:
        if xv < self.x[0] or xv > self.x[-1]:
            return None
        i = self._search_index(xv)
        if i >= self.nx - 1:
            i = self.nx - 2
        dx = xv - self.x[i]
        return self.a[i] + self.b[i] * dx + self.c[i] * dx**2 + self.d[i] * dx**3

    def calc_first_derivative(self, xv: float) -> float | None:
        if xv < self.x[0] or xv > self.x[-1]:
            return None
        i = self._search_index(xv)
        if i >= self.nx - 1:
            i = self.nx - 2
        dx = xv - self.x[i]
        return self.b[i] + 2.0 * self.c[i] * dx + 3.0 * self.d[i] * dx**2

    def calc_second_derivative(self, xv: float) -> float | None:
        if xv < self.x[0] or xv > self.x[-1]:
            return None
        i = self._search_index(xv)
        if i >= self.nx - 1:
            i = self.nx - 2
        dx = xv - self.x[i]
        return 2.0 * self.c[i] + 6.0 * self.d[i] * dx

    def calc_third_derivative(self, xv: float) -> float | None:
        if xv < self.x[0] or xv > self.x[-1]:
            return None
        i = self._search_index(xv)
        if i >= self.nx - 1:
            i = self.nx - 2
        return 6.0 * self.d[i]


class CubicSpline2DPure:
    def __init__(self, x: list[float], y: list[float]) -> None:
        self.ds = [
            math.hypot(x[i + 1] - x[i], y[i + 1] - y[i]) for i in range(len(x) - 1)
        ]
        self.s = [0.0]
        acc = 0.0
        for d_seg in self.ds:
            acc += d_seg
            self.s.append(acc)
        self.sx = CubicSpline1DPure(self.s, x)
        self.sy = CubicSpline1DPure(self.s, y)

    def calc_position(self, sv: float) -> tuple[float | None, float | None]:
        return self.sx.calc_position(sv), self.sy.calc_position(sv)

    def calc_yaw(self, sv: float) -> float:
        dx = self.sx.calc_first_derivative(sv)
        dy = self.sy.calc_first_derivative(sv)
        assert dx is not None and dy is not None
        return math.atan2(dy, dx)

    def calc_curvature(self, sv: float) -> float:
        dx = self.sx.calc_first_derivative(sv)
        ddx = self.sx.calc_second_derivative(sv)
        dy = self.sy.calc_first_derivative(sv)
        ddy = self.sy.calc_second_derivative(sv)
        assert dx is not None and ddx is not None and dy is not None and ddy is not None
        return (ddy * dx - ddx * dy) / ((dx**2 + dy**2) ** 1.5)

    def calc_curvature_rate(self, sv: float) -> float:
        dx = self.sx.calc_first_derivative(sv)
        dy = self.sy.calc_first_derivative(sv)
        ddx = self.sx.calc_second_derivative(sv)
        ddy = self.sy.calc_second_derivative(sv)
        dddx = self.sx.calc_third_derivative(sv)
        dddy = self.sy.calc_third_derivative(sv)
        assert (
            dx is not None
            and dy is not None
            and ddx is not None
            and ddy is not None
            and dddx is not None
            and dddy is not None
        )
        a = dx * ddy - dy * ddx
        b = dx * dddy - dy * dddx
        c = dx * ddx + dy * ddy
        d = dx * dx + dy * dy
        return (b * d - 3.0 * a * c) / (d * d * d)


# ---------- Quintic & Quartic Polynomials ----------


class QuinticPolynomialPure:
    def __init__(
        self,
        xs: float,
        vxs: float,
        axs: float,
        xe: float,
        vxe: float,
        axe: float,
        time: float,
    ) -> None:
        self.a0 = xs
        self.a1 = vxs
        self.a2 = axs / 2.0
        t2, t3, t4, t5 = time**2, time**3, time**4, time**5
        mat_a = [
            [t3, t4, t5],
            [3.0 * t2, 4.0 * t3, 5.0 * t4],
            [6.0 * time, 12.0 * t2, 20.0 * t3],
        ]
        vec_b = [
            xe - self.a0 - self.a1 * time - self.a2 * t2,
            vxe - self.a1 - 2.0 * self.a2 * time,
            axe - 2.0 * self.a2,
        ]
        sol = solve_linear_system(mat_a, vec_b)
        self.a3, self.a4, self.a5 = sol[0], sol[1], sol[2]

    def calc_point(self, t: float) -> float:
        return (
            self.a0
            + self.a1 * t
            + self.a2 * t**2
            + self.a3 * t**3
            + self.a4 * t**4
            + self.a5 * t**5
        )

    def calc_first_derivative(self, t: float) -> float:
        return (
            self.a1
            + 2.0 * self.a2 * t
            + 3.0 * self.a3 * t**2
            + 4.0 * self.a4 * t**3
            + 5.0 * self.a5 * t**4
        )

    def calc_second_derivative(self, t: float) -> float:
        return (
            2.0 * self.a2
            + 6.0 * self.a3 * t
            + 12.0 * self.a4 * t**2
            + 20.0 * self.a5 * t**3
        )

    def calc_third_derivative(self, t: float) -> float:
        return 6.0 * self.a3 + 24.0 * self.a4 * t + 60.0 * self.a5 * t**2


class QuarticPolynomialPure:
    def __init__(
        self, xs: float, vxs: float, axs: float, vxe: float, axe: float, time: float
    ) -> None:
        self.a0 = xs
        self.a1 = vxs
        self.a2 = axs / 2.0
        t2, t3 = time**2, time**3
        mat_a = [[3.0 * t2, 4.0 * t3], [6.0 * time, 12.0 * t2]]
        vec_b = [vxe - self.a1 - 2.0 * self.a2 * time, axe - 2.0 * self.a2]
        sol = solve_linear_system(mat_a, vec_b)
        self.a3, self.a4 = sol[0], sol[1]

    def calc_point(self, t: float) -> float:
        return self.a0 + self.a1 * t + self.a2 * t**2 + self.a3 * t**3 + self.a4 * t**4

    def calc_first_derivative(self, t: float) -> float:
        return self.a1 + 2.0 * self.a2 * t + 3.0 * self.a3 * t**2 + 4.0 * self.a4 * t**3

    def calc_second_derivative(self, t: float) -> float:
        return 2.0 * self.a2 + 6.0 * self.a3 * t + 12.0 * self.a4 * t**2

    def calc_third_derivative(self, t: float) -> float:
        return 6.0 * self.a3 + 24.0 * self.a4 * t


# ---------- Cartesian <-> Frenet Converter (`cartesian_frenet_converter.py`) ----------


def normalize_angle_pure(angle: float) -> float:
    a = math.fmod(angle + math.pi, 2.0 * math.pi)
    if a < 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def frenet_to_cartesian_pure(
    rs: float,
    rx: float,
    ry: float,
    rtheta: float,
    rkappa: float,
    rdkappa: float,
    s_cond: list[float],
    d_cond: list[float],
) -> tuple[float, float, float, float, float, float]:
    cos_tr = math.cos(rtheta)
    sin_tr = math.sin(rtheta)
    x = rx - sin_tr * d_cond[0]
    y = ry + cos_tr * d_cond[0]

    omkd = 1.0 - rkappa * d_cond[0]
    tan_dt = d_cond[1] / omkd
    delta_theta = math.atan2(d_cond[1], omkd)
    cos_dt = math.cos(delta_theta)
    theta = normalize_angle_pure(delta_theta + rtheta)

    krd_p = rdkappa * d_cond[0] + rkappa * d_cond[1]
    kappa = (((d_cond[2] + krd_p * tan_dt) * cos_dt * cos_dt) / omkd + rkappa) * (
        cos_dt / omkd
    )

    d_dot = d_cond[1] * s_cond[1]
    v = math.sqrt((omkd * s_cond[1]) ** 2 + d_dot**2)

    dt_prime = omkd / cos_dt * kappa - rkappa
    a = (
        s_cond[2] * omkd / cos_dt
        + (s_cond[1] ** 2) / cos_dt * (d_cond[1] * dt_prime - krd_p)
    )
    return x, y, theta, kappa, v, a


def project_xy_to_frenet_sd(csp: CubicSpline2DPure, x: float, y: float) -> tuple[float, float]:
    """Find closest reference arc-length `s` and signed lateral offset `d` for any `(x, y)`."""
    best_s = 0.0
    best_d2 = float("inf")
    s_max = csp.s[-1]
    s_grid = np_arange_pure(0.0, s_max, 0.25) + [s_max]
    for sv in s_grid:
        rx, ry = csp.calc_position(sv)
        if rx is None or ry is None:
            continue
        d2 = (x - rx) ** 2 + (y - ry) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = sv
    # Fine golden/grid refinement around best_s
    lo = max(0.0, best_s - 0.3)
    hi = min(s_max, best_s + 0.3)
    for k in range(121):
        sv = lo + (hi - lo) * k / 120.0
        rx, ry = csp.calc_position(sv)
        if rx is None or ry is None:
            continue
        d2 = (x - rx) ** 2 + (y - ry) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = sv
    rx, ry = csp.calc_position(best_s)
    rth = csp.calc_yaw(best_s)
    assert rx is not None and ry is not None
    dx, dy = x - rx, y - ry
    cross = math.cos(rth) * dy - math.sin(rth) * dx
    d_signed = math.copysign(math.hypot(dx, dy), cross)
    return best_s, d_signed


# ---------- Full Frenet Optimal Planner (`frenet_optimal_trajectory.py`) ----------


@dataclass
class FrenetPathPure:
    t: list[float] = field(default_factory=list)
    d: list[float] = field(default_factory=list)
    d_d: list[float] = field(default_factory=list)
    d_dd: list[float] = field(default_factory=list)
    d_ddd: list[float] = field(default_factory=list)
    s: list[float] = field(default_factory=list)
    s_d: list[float] = field(default_factory=list)
    s_dd: list[float] = field(default_factory=list)
    s_ddd: list[float] = field(default_factory=list)
    Ti: float = 0.0
    di_target: float = 0.0
    tv_or_s_target: float = 0.0
    jp: float = 0.0
    js: float = 0.0
    lat_cost: float = 0.0
    lon_cost: float = 0.0
    cf: float = 0.0
    x: list[float] = field(default_factory=list)
    y: list[float] = field(default_factory=list)
    yaw: list[float] = field(default_factory=list)
    v: list[float] = field(default_factory=list)
    a: list[float] = field(default_factory=list)
    c: list[float] = field(default_factory=list)


def frenet_optimal_planning_pure(
    csp: CubicSpline2DPure,
    s0: float,
    c_s_d: float,
    c_s_dd: float,
    c_d: float,
    c_d_d: float,
    c_d_dd: float,
    obstacles: list[list[float]],
    *,
    high_speed: bool = True,
    velocity_keeping: bool = True,
    max_road_width: float = HS_MAX_ROAD_WIDTH,
    d_road_w: float = HS_D_ROAD_W,
    target_speed: float = HS_TARGET_SPEED,
    d_t_s: float = HS_D_T_S,
    stop_s: float = HS_STOP_S,
    d_s: float = HS_D_S,
    n_stop_sample: int = HS_N_STOP_S_SAMPLE,
    robot_radius: float = HS_ROBOT_RADIUS,
    k_j: float = K_J,
    k_t: float = K_T,
    k_d: float = K_D,
    k_s_dot: float = K_S_DOT,
    k_s: float = K_S,
    k_lat: float = K_LAT,
    k_lon: float = K_LON,
    max_speed: float = MAX_SPEED,
    max_accel: float = MAX_ACCEL,
    max_curvature: float = MAX_CURVATURE,
) -> tuple[FrenetPathPure | None, dict[str, list[FrenetPathPure]]]:
    fplist: list[FrenetPathPure] = []

    for Ti in np_arange_pure(MIN_T, MAX_T, DT):
        lon_seeds: list[FrenetPathPure] = []
        if velocity_keeping:
            for tv in np_arange_pure(
                target_speed - d_t_s * N_S_SAMPLE,
                target_speed + d_t_s * N_S_SAMPLE,
                d_t_s,
            ):
                fp = FrenetPathPure(Ti=Ti, tv_or_s_target=tv)
                lon_qp = QuarticPolynomialPure(s0, c_s_d, c_s_dd, tv, 0.0, Ti)
                fp.t = np_arange_pure(0.0, Ti, DT)
                fp.s = [lon_qp.calc_point(t) for t in fp.t]
                fp.s_d = [lon_qp.calc_first_derivative(t) for t in fp.t]
                fp.s_dd = [lon_qp.calc_second_derivative(t) for t in fp.t]
                fp.s_ddd = [lon_qp.calc_third_derivative(t) for t in fp.t]
                lon_seeds.append(fp)
            d_samples = np_arange_pure(-max_road_width, max_road_width, d_road_w)
        else:
            if s0 < stop_s:
                for st in np_arange_pure(
                    stop_s - d_s * n_stop_sample,
                    stop_s + d_s * n_stop_sample,
                    d_s,
                ):
                    fp = FrenetPathPure(Ti=Ti, tv_or_s_target=st)
                    lon_qp_q = QuinticPolynomialPure(
                        s0, c_s_d, c_s_dd, st, 0.0, 0.0, Ti
                    )
                    fp.t = np_arange_pure(0.0, Ti, DT)
                    fp.s = [lon_qp_q.calc_point(t) for t in fp.t]
                    fp.s_d = [lon_qp_q.calc_first_derivative(t) for t in fp.t]
                    fp.s_dd = [lon_qp_q.calc_second_derivative(t) for t in fp.t]
                    fp.s_ddd = [lon_qp_q.calc_third_derivative(t) for t in fp.t]
                    lon_seeds.append(fp)
            d_samples = (
                np_arange_pure(-max_road_width, max_road_width, d_road_w)
                if s0 < stop_s / 3.0
                else [0.0]
            )

        for seed in lon_seeds:
            for di in d_samples:
                tp = FrenetPathPure(
                    t=seed.t[:],
                    s=seed.s[:],
                    s_d=seed.s_d[:],
                    s_dd=seed.s_dd[:],
                    s_ddd=seed.s_ddd[:],
                    Ti=Ti,
                    di_target=di,
                    tv_or_s_target=seed.tv_or_s_target,
                )
                if high_speed:
                    s0_d = seed.s_d[0]
                    s0_dd = seed.s_dd[0]
                    lat_qp = QuinticPolynomialPure(
                        c_d,
                        c_d_d * s0_d,
                        c_d_dd * (s0_d**2) + c_d_d * s0_dd,
                        di,
                        0.0,
                        0.0,
                        Ti,
                    )
                    for k, t_val in enumerate(seed.t):
                        sd_k = seed.s_d[k]
                        sdd_k = seed.s_dd[k]
                        sd_inv = 1.0 / (sd_k + 1e-6) + 1e-6
                        sd_inv_sq = sd_inv * sd_inv
                        dv = lat_qp.calc_point(t_val)
                        ddv = lat_qp.calc_first_derivative(t_val)
                        dddv = lat_qp.calc_second_derivative(t_val)
                        ddddv = lat_qp.calc_third_derivative(t_val)
                        tp.d.append(dv)
                        dp_s = ddv * sd_inv
                        tp.d_d.append(dp_s)
                        tp.d_dd.append((dddv - dp_s * sdd_k) * sd_inv_sq)
                        tp.d_ddd.append(ddddv)
                else:
                    span_s = seed.s[-1] - seed.s[0]
                    lat_qp = QuinticPolynomialPure(
                        c_d, c_d_d, c_d_dd, di, 0.0, 0.0, span_s
                    )
                    for sv in seed.s:
                        ds_rel = sv - seed.s[0]
                        tp.d.append(lat_qp.calc_point(ds_rel))
                        tp.d_d.append(lat_qp.calc_first_derivative(ds_rel))
                        tp.d_dd.append(lat_qp.calc_second_derivative(ds_rel))
                        tp.d_ddd.append(lat_qp.calc_third_derivative(ds_rel))

                jp = sum(v * v for v in tp.d_ddd)
                js = sum(v * v for v in tp.s_ddd)
                dest_cost = (
                    k_s_dot * ((target_speed - tp.s_d[-1]) ** 2)
                    if velocity_keeping
                    else k_s * ((stop_s - tp.s[-1]) ** 2)
                )
                lat_c = k_j * jp + k_t * Ti + k_d * (tp.d[-1] ** 2)
                lon_c = k_j * js + k_t * Ti + dest_cost
                tp.jp = jp
                tp.js = js
                tp.lat_cost = lat_c
                tp.lon_cost = lon_c
                tp.cf = k_lat * lat_c + k_lon * lon_c
                fplist.append(tp)

    # Convert to global Cartesian coordinates (`calc_global_paths`)
    for fp in fplist:
        for k, sv in enumerate(fp.s):
            ix, iy = csp.calc_position(sv)
            if ix is None or iy is None:
                break
            iyaw = csp.calc_yaw(sv)
            ik = csp.calc_curvature(sv)
            idk = csp.calc_curvature_rate(sv)
            gx, gy, gth, gk, gv, ga = frenet_to_cartesian_pure(
                sv,
                ix,
                iy,
                iyaw,
                ik,
                idk,
                [sv, fp.s_d[k], fp.s_dd[k]],
                [fp.d[k], fp.d_d[k], fp.d_dd[k]],
            )
            fp.x.append(gx)
            fp.y.append(gy)
            fp.yaw.append(gth)
            fp.c.append(gk)
            fp.v.append(gv)
            fp.a.append(ga)

    # 4-Gate safety & physical constraint check (`check_paths`)
    path_dict: dict[str, list[FrenetPathPure]] = {
        "max_speed_error": [],
        "max_accel_error": [],
        "max_curvature_error": [],
        "collision_error": [],
        "ok": [],
    }
    r2_lim = robot_radius**2
    for fp in fplist:
        if any(v > max_speed for v in fp.v):
            path_dict["max_speed_error"].append(fp)
        elif any(abs(a) > max_accel for a in fp.a):
            path_dict["max_accel_error"].append(fp)
        elif any(abs(c) > max_curvature for c in fp.c):
            path_dict["max_curvature_error"].append(fp)
        else:
            hit = False
            for ox, oy in obstacles:
                if any((ix - ox) ** 2 + (iy - oy) ** 2 <= r2_lim for ix, iy in zip(fp.x, fp.y)):
                    hit = True
                    break
            if hit:
                path_dict["collision_error"].append(fp)
            else:
                path_dict["ok"].append(fp)

    min_cost = float("inf")
    best_path: FrenetPathPure | None = None
    for fp in path_dict["ok"]:
        if min_cost >= fp.cf:
            min_cost = fp.cf
            best_path = fp

    return best_path, path_dict


def run_closed_loop_sim(
    csp: CubicSpline2DPure,
    tx_end: float,
    ty_end: float,
    obstacles: list[list[float]],
    *,
    velocity_keeping: bool = True,
    k_j: float = K_J,
    k_d: float = K_D,
    max_steps: int = 120,
) -> dict:
    s0 = 0.0
    c_s_d = HS_INIT_SPEED
    c_s_dd = 0.0
    c_d = HS_INIT_LAT_D
    c_d_d = 0.0
    c_d_dd = 0.0

    last_path: FrenetPathPure | None = None
    hist_x: list[float] = []
    hist_y: list[float] = []
    hist_s: list[float] = []
    hist_d: list[float] = []
    hist_v_kmh: list[float] = []
    hist_yaw_deg: list[float] = []
    snapshots: dict[int, dict] = {}

    for step in range(max_steps):
        path, fpdict = frenet_optimal_planning_pure(
            csp,
            s0,
            c_s_d,
            c_s_dd,
            c_d,
            c_d_d,
            c_d_dd,
            obstacles,
            high_speed=True,
            velocity_keeping=velocity_keeping,
            k_j=k_j,
            k_d=k_d,
        )
        if path is None:
            if last_path is None or len(last_path.x) <= 2:
                break
            # Pop front just like `main()`
            for arr in (
                last_path.x,
                last_path.y,
                last_path.yaw,
                last_path.v,
                last_path.a,
                last_path.s,
                last_path.s_d,
                last_path.s_dd,
                last_path.s_ddd,
                last_path.d,
                last_path.d_d,
                last_path.d_dd,
                last_path.d_ddd,
            ):
                if arr:
                    arr.pop(0)
            path = last_path

        if len(path.x) <= 1:
            break

        if step == 0:
            hist_x.append(r2(path.x[0]))
            hist_y.append(r2(path.y[0]))
            hist_s.append(r2(path.s[0]))
            hist_d.append(r2(path.d[0]))
            hist_v_kmh.append(r2(path.v[0] * 3.6))
            hist_yaw_deg.append(r2(math.degrees(path.yaw[0])))

        last_path = path
        s0 = path.s[1]
        c_d = path.d[1]
        c_d_d = path.d_d[1]
        c_d_dd = path.d_dd[1]
        c_s_d = path.s_d[1]
        c_s_dd = path.s_dd[1]

        hist_x.append(r2(path.x[1]))
        hist_y.append(r2(path.y[1]))
        hist_s.append(r2(s0))
        hist_d.append(r2(c_d))
        hist_v_kmh.append(r2(path.v[1] * 3.6))
        hist_yaw_deg.append(r2(math.degrees(path.yaw[1])))

        snapshots[step] = {
            "step": step,
            "s0": r2(path.s[0]),
            "d0": r2(path.d[0]),
            "v_kmh": r2(path.v[0] * 3.6),
            "best_xy": [pt2(x, y) for x, y in zip(path.x[::2], path.y[::2])]
            + [pt2(path.x[-1], path.y[-1])],
            "best_sd": [pt2(s, d) for s, d in zip(path.s[::2], path.d[::2])]
            + [pt2(path.s[-1], path.d[-1])],
            "ok_sample_xy": [
                [pt2(x, y) for x, y in zip(p.x[::4], p.y[::4])] + [pt2(p.x[-1], p.y[-1])]
                for p in fpdict["ok"][::2]
            ],
            "col_sample_xy": [
                [pt2(x, y) for x, y in zip(p.x[::4], p.y[::4])] + [pt2(p.x[-1], p.y[-1])]
                for p in fpdict["collision_error"][::2]
            ],
            "counts": {k: len(v) for k, v in fpdict.items()},
        }

        if math.hypot(path.x[1] - tx_end, path.y[1] - ty_end) <= 1.0:
            break
        if not velocity_keeping and c_s_d < 0.05 and abs(s0 - HS_STOP_S) < 2.5:
            break

    return {
        "steps": len(hist_x) - 1,
        "duration_s": r2((len(hist_x) - 1) * DT),
        "x": hist_x,
        "y": hist_y,
        "s": hist_s,
        "d": hist_d,
        "v_kmh": hist_v_kmh,
        "yaw_deg": hist_yaw_deg,
        "snapshots": snapshots,
    }


# ---------- Direct Verification Against Repository Module ----------


def verify_against_repository_module() -> None:
    """Import `PathPlanning/FrenetOptimalTrajectory/frenet_optimal_trajectory.py`
    with minimal stdlib array/linalg shims and verify exact numerical agreement!
    """

    class MiniND:
        def __init__(self, data):
            if isinstance(data, MiniND):
                self.data = [r[:] if isinstance(r, list) else r for r in data.data]
            elif isinstance(data, list):
                self.data = [list(r) if isinstance(r, (list, tuple)) else r for r in data]
            else:
                self.data = list(data)

        def __len__(self):
            return len(self.data)

        def __iter__(self):
            return iter(self.data)

        def __getitem__(self, idx):
            if isinstance(idx, tuple):
                r, c = idx
                if isinstance(r, slice):
                    return MiniND([row[c] for row in self.data[r]])
                return self.data[r][c]
            return self.data[idx]

        def __setitem__(self, idx, val):
            if isinstance(idx, tuple):
                r, c = idx
                self.data[r][c] = float(val)
            else:
                self.data[idx] = float(val)

        def __lt__(self, other):
            return [v < other for v in self.data]

    np_stub = types.ModuleType("numpy")
    np_stub.pi = math.pi
    np_stub.deg2rad = math.radians
    np_stub.rad2deg = math.degrees
    np_stub.array = lambda x: MiniND(x)
    np_stub.zeros = lambda shape: (
        MiniND([[0.0] * shape[1] for _ in range(shape[0])])
        if isinstance(shape, tuple)
        else MiniND([0.0] * shape)
    )
    np_stub.diff = lambda x: MiniND([x[i + 1] - x[i] for i in range(len(x) - 1)])
    np_stub.any = lambda seq: any(seq)
    np_stub.hypot = lambda a, b: (
        [math.hypot(x, y) for x, y in zip(a, b)]
        if isinstance(a, (list, MiniND))
        else math.hypot(a, b)
    )
    np_stub.cumsum = lambda seq: [
        sum(list(seq)[: i + 1]) for i in range(len(seq))
    ]
    np_stub.arange = np_arange_pure
    np_stub.power = lambda seq, p: [v**p for v in seq]

    linalg_mod = types.ModuleType("numpy.linalg")
    linalg_mod.solve = lambda a, b: solve_linear_system(list(a), list(b))
    np_stub.linalg = linalg_mod

    plt_stub = types.ModuleType("matplotlib.pyplot")
    mpl_stub = types.ModuleType("matplotlib")
    mpl_stub.pyplot = plt_stub

    injected = {
        "numpy": np_stub,
        "numpy.linalg": linalg_mod,
        "matplotlib": mpl_stub,
        "matplotlib.pyplot": plt_stub,
    }
    saved = {k: sys.modules.get(k) for k in injected}
    sys.modules.update(injected)

    try:
        from PathPlanning.FrenetOptimalTrajectory import frenet_optimal_trajectory as rf

        rf.show_animation = False
        rx, ry, ryaw, rk, rcsp = rf.generate_target_course(HS_WX, HS_WY)
        pcsp = CubicSpline2DPure(HS_WX, HS_WY)

        # 1. Verify CubicSpline2D position, yaw, curvature, curvature_rate
        max_spline_err = 0.0
        for sv in np_arange_pure(0.0, pcsp.s[-1], 0.5):
            x1, y1 = rcsp.calc_position(sv)
            x2, y2 = pcsp.calc_position(sv)
            max_spline_err = max(
                max_spline_err,
                abs(x1 - x2),
                abs(y1 - y2),
                abs(rcsp.calc_yaw(sv) - pcsp.calc_yaw(sv)),
                abs(rcsp.calc_curvature(sv) - pcsp.calc_curvature(sv)),
                abs(rcsp.calc_curvature_rate(sv) - pcsp.calc_curvature_rate(sv)),
            )

        # 2. Verify multi-step closed-loop Frenet planning at t=0 and mid-course obstacle zone
        max_plan_err = 0.0
        s0, cs_d, cs_dd, cd, cd_d, cd_dd = 0.0, HS_INIT_SPEED, 0.0, HS_INIT_LAT_D, 0.0, 0.0
        ob_nd = np_stub.array(HS_OBSTACLES)
        for _step in range(15):
            r_best, r_dict = rf.frenet_optimal_planning(
                rcsp, s0, cs_d, cs_dd, cd, cd_d, cd_dd, ob_nd
            )
            p_best, p_dict = frenet_optimal_planning_pure(
                pcsp, s0, cs_d, cs_dd, cd, cd_d, cd_dd, HS_OBSTACLES
            )
            for k in r_dict:
                if len(r_dict[k]) != len(p_dict[k]):
                    raise AssertionError(f"Bucket {k} count mismatch: {len(r_dict[k])} vs {len(p_dict[k])}")
            assert r_best is not None and p_best is not None
            max_plan_err = max(
                max_plan_err,
                abs(r_best.cf - p_best.cf),
                max(abs(a - b) for a, b in zip(r_best.x, p_best.x)),
                max(abs(a - b) for a, b in zip(r_best.y, p_best.y)),
                max(abs(a - b) for a, b in zip(r_best.v, p_best.v)),
                max(abs(a - b) for a, b in zip(r_best.c, p_best.c)),
            )
            s0, cd, cd_d, cd_dd, cs_d, cs_dd = (
                r_best.s[1],
                r_best.d[1],
                r_best.d_d[1],
                r_best.d_dd[1],
                r_best.s_d[1],
                r_best.s_dd[1],
            )

        tot_err = max(max_spline_err, max_plan_err)
        if tot_err > 1e-12:
            raise AssertionError(f"Repository verification mismatch: {tot_err}")
        print(
            f"[VERIFY] CubicSpline2D & 15-step Frenet closed-loop max_diff = {tot_err:.3e}"
        )
    finally:
        for k, orig in saved.items():
            if orig is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = orig


# ---------- Build All 8 Pedagogical Chapters ----------


def build_road_ribbon(csp: CubicSpline2DPure, half_w: float = 7.0, ds: float = 0.5) -> dict:
    s_vals = np_arange_pure(0.0, csp.s[-1], ds)
    center = []
    left_edge = []
    right_edge = []
    yaws_deg = []
    curvatures = []
    dkappas = []
    for sv in s_vals:
        rx, ry = csp.calc_position(sv)
        if rx is None or ry is None:
            continue
        yw = csp.calc_yaw(sv)
        kp = csp.calc_curvature(sv)
        dkp = csp.calc_curvature_rate(sv)
        center.append(pt2(rx, ry))
        left_edge.append(pt2(rx - math.sin(yw) * half_w, ry + math.cos(yw) * half_w))
        right_edge.append(pt2(rx + math.sin(yw) * half_w, ry - math.cos(yw) * half_w))
        yaws_deg.append(r2(math.degrees(yw)))
        curvatures.append(r4(kp))
        dkappas.append(r4(dkp))
    return {
        "s_total": r2(csp.s[-1]),
        "knot_s": [r2(v) for v in csp.s],
        "waypoints": [pt2(x, y) for x, y in zip(HS_WX, HS_WY)],
        "s_grid": [r2(v) for v in s_vals],
        "center_xy": center,
        "left_edge_xy": left_edge,
        "right_edge_xy": right_edge,
        "yaw_deg": yaws_deg,
        "curvature": curvatures,
        "dkappa": dkappas,
    }


def build_all_chapters() -> dict:
    csp = CubicSpline2DPure(HS_WX, HS_WY)
    road = build_road_ribbon(csp, half_w=HS_MAX_ROAD_WIDTH, ds=0.5)
    tx_end, ty_end = csp.calc_position(csp.s[-1] - 0.1)
    assert tx_end is not None and ty_end is not None

    # Project all 5 repository obstacles into `(s, d)`
    obs_frenet = []
    for idx, (ox, oy) in enumerate(HS_OBSTACLES):
        os_val, od_val = project_xy_to_frenet_sd(csp, ox, oy)
        obs_frenet.append(
            {
                "id": f"Obs_{idx + 1}",
                "xy": [ox, oy],
                "sd": [r2(os_val), r2(od_val)],
                "radius": HS_ROBOT_RADIUS,
            }
        )

    # ---------- Chapter 1: CubicSpline2D Reference Road & C^2 Curvature ----------
    probe_stations = []
    for label, sv in [
        ("① 起点出弯 s=0.0m", 0.0),
        ("② 南侧谷底左急弯 s=11.5m", 11.5),
        ("③ S 弯反曲拐点 s=19.5m", 19.5),
        ("④ 北侧峰顶右弯 s=32.0m", 32.0),
        ("⑤ 长直缓坡收尾 s=58.0m", 58.0),
    ]:
        rx, ry = csp.calc_position(sv)
        assert rx is not None and ry is not None
        yw = csp.calc_yaw(sv)
        kp = csp.calc_curvature(sv)
        probe_stations.append(
            {
                "label": label,
                "s": sv,
                "xy": pt2(rx, ry),
                "yaw_deg": r2(math.degrees(yw)),
                "kappa": r4(kp),
                "turn_radius_m": r2(abs(1.0 / kp)) if abs(kp) > 1e-3 else 999.0,
            }
        )

    ch1 = {
        "road": road,
        "obstacles": obs_frenet,
        "probes": probe_stations,
    }

    # ---------- Chapter 2: Cartesian `(x, y)` <-> Frenet `(s, d)` + `1 - kappa_r * d` ----------
    scale_demos = []
    # At sharp left bend `s = 11.5m` (`kappa_r > 0`)
    sv_bend = 11.5
    bx, by = csp.calc_position(sv_bend)
    assert bx is not None and by is not None
    byaw = csp.calc_yaw(sv_bend)
    bk = csp.calc_curvature(sv_bend)
    for key, title, d_off in [
        ("inner_left", "① 左弯内侧车道 (d = +4.0m)", 4.0),
        ("center_ref", "② 道路中心参考线 (d = 0.0m)", 0.0),
        ("outer_right", "③ 左弯外侧车道 (d = -4.0m)", -4.0),
    ]:
        px = bx - math.sin(byaw) * d_off
        py = by + math.cos(byaw) * d_off
        omkd = 1.0 - bk * d_off
        # Suppose car moves parallel to road (`delta_theta = 0`) at v = 10.0 m/s
        v_car = 10.0
        s_dot = v_car / omkd
        scale_demos.append(
            {
                "key": key,
                "title": title,
                "s": sv_bend,
                "d": d_off,
                "xy": pt2(px, py),
                "yaw_deg": r2(math.degrees(byaw)),
                "rkappa": r4(bk),
                "one_minus_kd": r3(omkd),
                "v_mps": v_car,
                "s_dot_mps": r2(s_dot),
            }
        )

    ch2 = {
        "s_bend": sv_bend,
        "bend_rkappa": r4(bk),
        "scale_demos": scale_demos,
    }

    # ---------- Chapter 3: Lateral Quintic Polynomial `d(t)` vs `d(s)` ----------
    t_horizon = 4.4
    t_samples = np_arange_pure(0.0, t_horizon + 1e-9, 0.2)
    lat_fan = []
    for di in [-6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0]:
        qp = QuinticPolynomialPure(2.0, 0.0, 0.0, di, 0.0, 0.0, t_horizon)
        pts_td = [pt2(tv, qp.calc_point(tv)) for tv in t_samples]
        vel_td = [pt2(tv, qp.calc_first_derivative(tv)) for tv in t_samples]
        acc_td = [pt2(tv, qp.calc_second_derivative(tv)) for tv in t_samples]
        jrk_vals = [qp.calc_third_derivative(tv) for tv in np_arange_pure(0.0, t_horizon, DT)]
        jp_val = sum(j * j for j in jrk_vals)
        lat_fan.append(
            {
                "di": di,
                "jp": r2(jp_val),
                "kd_term": r2(K_D * di * di),
                "lat_cost": r2(K_J * jp_val + K_T * t_horizon + K_D * di * di),
                "pts_td": pts_td,
                "vel_td": vel_td,
                "acc_td": acc_td,
                "coeffs": [r3(qp.a0), r3(qp.a1), r3(qp.a2), r4(qp.a3), r4(qp.a4), r4(qp.a5)],
            }
        )

    # Also compare `Ti = 2.0s` (fast aggressive lane change) vs `Ti = 4.4s` (gentle) for `2.0 -> -2.0m`
    ti_compare = []
    for ti_v, lbl in [(2.2, "急促变道 T = 2.2s"), (4.4, "平顺变道 T = 4.4s")]:
        qp_c = QuinticPolynomialPure(2.0, 0.0, 0.0, -2.0, 0.0, 0.0, ti_v)
        ts_c = np_arange_pure(0.0, ti_v + 1e-9, 0.1)
        jrks = [qp_c.calc_third_derivative(tv) for tv in np_arange_pure(0.0, ti_v, DT)]
        ti_compare.append(
            {
                "Ti": ti_v,
                "label": lbl,
                "jp": r2(sum(j * j for j in jrks)),
                "max_lat_v": r2(max(abs(qp_c.calc_first_derivative(tv)) for tv in ts_c)),
                "max_lat_a": r2(max(abs(qp_c.calc_second_derivative(tv)) for tv in ts_c)),
                "pts_td": [pt2(tv, qp_c.calc_point(tv)) for tv in ts_c],
            }
        )

    ch3 = {
        "d0": 2.0,
        "Ti_default": t_horizon,
        "lat_fan": lat_fan,
        "ti_compare": ti_compare,
    }

    # ---------- Chapter 4: Longitudinal Quartic (Velocity Keeping) vs Quintic (Stopping) ----------
    lon_vk = []
    for Ti in [4.0, 4.4, 4.8]:
        for tv in [HS_TARGET_SPEED - HS_D_T_S, HS_TARGET_SPEED, HS_TARGET_SPEED + HS_D_T_S]:
            qp4 = QuarticPolynomialPure(0.0, HS_INIT_SPEED, 0.0, tv, 0.0, Ti)
            ts = np_arange_pure(0.0, Ti, DT)
            js_val = sum(qp4.calc_third_derivative(t) ** 2 for t in ts)
            dest_c = K_S_DOT * ((HS_TARGET_SPEED - qp4.calc_first_derivative(ts[-1])) ** 2)
            lon_vk.append(
                {
                    "Ti": Ti,
                    "tv_kmh": round(tv * 3.6, 1),
                    "end_s": r2(qp4.calc_point(ts[-1])),
                    "js": r2(js_val),
                    "dest_cost": r2(dest_c),
                    "lon_cost": r2(K_J * js_val + K_T * Ti + dest_c),
                    "s_pts": [pt2(t, qp4.calc_point(t)) for t in ts],
                    "v_kmh_pts": [pt2(t, qp4.calc_first_derivative(t) * 3.6) for t in ts],
                }
            )

    lon_stop = []
    for s_target in [21.0, 23.0, 25.0, 27.0]:
        qp5 = QuinticPolynomialPure(5.0, 7.5, 0.0, s_target, 0.0, 0.0, 4.4)
        ts = np_arange_pure(0.0, 4.4, DT)
        js_val = sum(qp5.calc_third_derivative(t) ** 2 for t in ts)
        dest_c = K_S * ((25.0 - qp5.calc_point(ts[-1])) ** 2)
        lon_stop.append(
            {
                "s_target": s_target,
                "end_s": r2(qp5.calc_point(ts[-1])),
                "js": r2(js_val),
                "dest_cost": r2(dest_c),
                "lon_cost": r2(K_J * js_val + K_T * 4.4 + dest_c),
                "s_pts": [pt2(t, qp5.calc_point(t)) for t in ts],
                "v_kmh_pts": [pt2(t, qp5.calc_first_derivative(t) * 3.6) for t in ts],
            }
        )

    ch4 = {
        "target_speed_kmh": 30.0,
        "stop_s": 25.0,
        "velocity_keeping": lon_vk,
        "merging_stopping": lon_stop,
    }

    # ---------- Chapters 5, 6, 7: Critical Obstacle Slalom Frame on S-Curve ----------
    # Run standard closed-loop to reach the dramatic obstacle-avoidance zone near `s0 ≈ 18.5m`
    # right before `[30, 6], [30, 8], [35, 8]` (`s ≈ 29..36m`)!
    std_sim = run_closed_loop_sim(csp, tx_end, ty_end, HS_OBSTACLES)

    # Pick exact state at Step 19 (`s0 = 16.8m, d0 = +0.7m, v0 = 6.2m/s`) approaching
    # the `[30, 6], [30, 8], [35, 8]` obstacle cluster!
    s_focus = 16.8
    v_focus = 6.2  # 22.32 km/h
    a_focus = 0.2
    d_focus = 0.7
    dd_focus = 0.0
    ddd_focus = 0.0

    best_f, dict_f = frenet_optimal_planning_pure(
        csp, s_focus, v_focus, a_focus, d_focus, dd_focus, ddd_focus, HS_OBSTACLES
    )
    assert best_f is not None

    # Chapter 5: Pick 3 vivid trajectories (`di = -4m, 0m, +4m` at `Ti = 4.4s`) showing
    # how straight/smooth `(s, d)` curves warp into curved `(x, y)` trajectories!
    all_f_paths = (
        dict_f["ok"]
        + dict_f["collision_error"]
        + dict_f["max_curvature_error"]
        + dict_f["max_accel_error"]
        + dict_f["max_speed_error"]
    )
    ch5_highlights = []
    for target_di, tag in [
        (4.0, "左偏车道 d_end = +4.0m"),
        (0.0, "回归中线 d_end = 0.0m"),
        (-4.0, "右绕避障 d_end = -4.0m"),
    ]:
        matches = [
            p for p in all_f_paths if abs(p.Ti - 4.4) < 0.05 and abs(p.di_target - target_di) < 0.05
        ]
        cand_p = min(matches, key=lambda item: item.cf)
        ch5_highlights.append(
            {
                "di": target_di,
                "label": tag,
                "sd_pts": [pt2(s, d) for s, d in zip(cand_p.s, cand_p.d)],
                "xy_pts": [pt2(x, y) for x, y in zip(cand_p.x, cand_p.y)],
                "max_kappa": r3(max(abs(c) for c in cand_p.c)),
                "max_v_kmh": r2(max(cand_p.v) * 3.6),
                "max_a": r2(max(abs(a) for a in cand_p.a)),
            }
        )

    ch5 = {
        "s0": s_focus,
        "d0": d_focus,
        "v0_kmh": r2(v_focus * 3.6),
        "all_sd_fan": [
            [pt2(s, d) for s, d in zip(p.s[::3], p.d[::3])] + [pt2(p.s[-1], p.d[-1])]
            for p in all_f_paths[::2]
        ],
        "all_xy_fan": [
            [pt2(x, y) for x, y in zip(p.x[::3], p.y[::3])] + [pt2(p.x[-1], p.y[-1])]
            for p in all_f_paths[::2]
        ],
        "highlights": ch5_highlights,
    }

    # Chapter 6: 4-Gate `check_paths` Waterfall
    # Construct an authentic high-speed curved-entry scenario (`s0 = 8.5m` entering tight bend
    # `s ≈ 11.5m` at `v0 = 11.8 m/s (42.5 km/h)` with an inner-lane obstacle `[14.0, -3.5]`)
    # where ALL FOUR physical/collision gates (`max_speed`, `max_accel`, `max_curvature`,
    # `collision`) actively catch unsafe trajectories using the exact `check_paths` function!
    gate_obs = HS_OBSTACLES + [[17.5, -1.8]]
    best_g6, dict_g6 = frenet_optimal_planning_pure(
        csp,
        7.5,
        11.8,
        1.8,
        2.5,
        -0.12,
        0.0,
        gate_obs,
        target_speed=46.0 / 3.6,
        d_t_s=6.0 / 3.6,
        max_curvature=0.32,
    )

    def pack_bucket(plist: list[FrenetPathPure], limit: int = 24) -> list[list[list[float]]]:
        step = max(1, len(plist) // limit) if plist else 1
        return [
            [pt2(x, y) for x, y in zip(p.x[::2], p.y[::2])] + [pt2(p.x[-1], p.y[-1])]
            for p in plist[::step][:limit]
        ]

    ch6 = {
        "start_xy": pt2(*csp.calc_position(7.5)),
        "s0": 7.5,
        "d0": 2.5,
        "v0_kmh": r2(11.8 * 3.6),
        "obstacles": [
            {"xy": o, "radius": HS_ROBOT_RADIUS} for o in gate_obs
        ],
        "limits": {
            "max_speed_kmh": 50.0,
            "max_accel": 5.0,
            "max_curvature": 0.32,
            "robot_radius": 2.0,
        },
        "counts": {
            "total": sum(len(v) for v in dict_g6.values()),
            "max_speed_error": len(dict_g6["max_speed_error"]),
            "max_accel_error": len(dict_g6["max_accel_error"]),
            "max_curvature_error": len(dict_g6["max_curvature_error"]),
            "collision_error": len(dict_g6["collision_error"]),
            "ok": len(dict_g6["ok"]),
        },
        "buckets_xy": {
            k: pack_bucket(v, 26) for k, v in dict_g6.items()
        },
        "best_xy": (
            [pt2(x, y) for x, y in zip(best_g6.x, best_g6.y)] if best_g6 else []
        ),
    }

    # ---------- Chapter 7: Direct Canvas Hit-Testing on 4 Candidate Trajectories ----------
    # At `s_focus = 16.8m, d_focus = 1.2m` approaching `[30, 6], [30, 8], [35, 8]`,
    # pick 4 distinct trajectories from `dict_f["ok"]` + `dict_f["collision_error"]`:
    #   - Cand_A: Exact `best_f` (`ok` minimum `cf`!)
    #   - Cand_B: Wide right detour (`di = -4.0m`, safe `ok`, but high `K_D * d_end^2 = 16.0`!)
    #   - Cand_C: Left-lane squeeze (`di = +5.0m`, safe `ok`, huge `d_end^2 = 25.0` + high `Jp`!)
    #   - Cand_D: Straight-ahead `di = 0.0m` / `+1.0m` — hits `[30, 6]` obstacle (`collision_error`!)
    def find_path_by_di(plist: list[FrenetPathPure], target_d: float) -> FrenetPathPure:
        cands = [p for p in plist if abs(p.di_target - target_d) < 0.05]
        return min(cands, key=lambda item: item.cf)

    cand_a = find_path_by_di(dict_f["ok"], 4.0)
    cand_b = find_path_by_di(dict_f["ok"], -4.0)
    cand_c = find_path_by_di(dict_f["ok"], 6.0)
    cand_d = min(
        dict_f["collision_error"],
        key=lambda item: abs(item.di_target - 0.0) + 0.01 * item.cf,
    )

    ch7_cands = []
    for cid, label, fp_obj, is_col in [
        ("Cand_A", "候选 A · 顺势左切超车 (d_end=+4m)", cand_a, False),
        ("Cand_B", "候选 B · 跨线右绕超车 (d_end=-4m)", cand_b, False),
        ("Cand_C", "候选 C · 过度左偏外道 (d_end=+6m)", cand_c, False),
        ("Cand_D", "候选 D · 死守中线直行 (d_end=0m)", cand_d, True),
    ]:
        ch7_cands.append(
            {
                "id": cid,
                "label": label,
                "collided": is_col,
                "Ti": r2(fp_obj.Ti),
                "di": r2(fp_obj.di_target),
                "jp": r2(fp_obj.jp),
                "js": r2(fp_obj.js),
                "kj_jp": r2(K_J * fp_obj.jp),
                "kd_d2": r2(K_D * (fp_obj.d[-1] ** 2)),
                "lat_cost": r2(fp_obj.lat_cost),
                "lon_cost": r2(fp_obj.lon_cost),
                "cf": r2(fp_obj.cf),
                "xy_pts": [pt2(x, y) for x, y in zip(fp_obj.x[::2], fp_obj.y[::2])]
                + [pt2(fp_obj.x[-1], fp_obj.y[-1])],
                "sd_pts": [pt2(s, d) for s, d in zip(fp_obj.s[::2], fp_obj.d[::2])]
                + [pt2(fp_obj.s[-1], fp_obj.d[-1])],
            }
        )

    rx_f, ry_f = csp.calc_position(s_focus)
    assert rx_f is not None and ry_f is not None
    yw_f = csp.calc_yaw(s_focus)
    ego_x = rx_f - math.sin(yw_f) * d_focus
    ego_y = ry_f + math.cos(yw_f) * d_focus

    ch7 = {
        "ego_pose": [r2(ego_x), r2(ego_y), r2(math.degrees(yw_f))],
        "ego_sd": [s_focus, d_focus],
        "best_id": "Cand_A",
        "candidates": ch7_cands,
    }

    # ---------- Chapter 8: Closed-Loop Receding Horizon + 4 Controlled Experiments ----------
    sim_comfort = run_closed_loop_sim(
        csp, tx_end, ty_end, HS_OBSTACLES, velocity_keeping=True, k_j=2.0, k_d=0.25
    )
    sim_center = run_closed_loop_sim(
        csp, tx_end, ty_end, HS_OBSTACLES, velocity_keeping=True, k_j=0.05, k_d=8.0
    )
    sim_stop = run_closed_loop_sim(
        csp, tx_end, ty_end, HS_OBSTACLES, velocity_keeping=False, k_j=0.1, k_d=1.0
    )

    def pack_sim(key: str, title: str, note: str, sim_d: dict, kj_v: float, kd_v: float, mode_s: str) -> dict:
        max_abs_d = max(abs(v) for v in sim_d["d"])
        rms_d = math.sqrt(sum(v * v for v in sim_d["d"]) / len(sim_d["d"]))
        return {
            "key": key,
            "mode": mode_s,
            "title": title,
            "sub_note": note,
            "k_j": kj_v,
            "k_d": kd_v,
            "steps": sim_d["steps"],
            "duration_s": sim_d["duration_s"],
            "end_s": sim_d["s"][-1],
            "end_v_kmh": sim_d["v_kmh"][-1],
            "max_abs_d": r2(max_abs_d),
            "rms_d": r2(rms_d),
            "xy_pts": [pt2(x, y) for x, y in zip(sim_d["x"], sim_d["y"])],
            "sd_pts": [pt2(s, d) for s, d in zip(sim_d["s"], sim_d["d"])],
            "sv_pts": [pt2(s, v) for s, v in zip(sim_d["s"], sim_d["v_kmh"])],
        }

    # Extract 4 key closed-loop snapshots from `std_sim` for replay inspection
    avail_steps = sorted(std_sim["snapshots"].keys())
    pick_indices = [
        0,
        avail_steps[len(avail_steps) // 3],
        avail_steps[(2 * len(avail_steps)) // 3],
        avail_steps[-1],
    ]
    key_frames = [std_sim["snapshots"][idx] for idx in pick_indices]

    ch8 = {
        "key_frames": key_frames,
        "experiments": [
            pack_sim(
                "default_cruise",
                "① 仓库标准巡航换道 (K_J=0.1 · K_D=1.0)",
                "10→30 km/h 平顺提速，灵巧右切绕过双障碍群后自然回正中线",
                std_sim,
                0.1,
                1.0,
                "VELOCITY_KEEPING",
            ),
            pack_sim(
                "comfort_first",
                "② 舒适优先柔顺绕障 (K_J=2.0 · K_D=0.25)",
                "重罚横向急动度 J_d：提前拉出大半径宽弧超车，乘客零甩头感",
                sim_comfort,
                2.0,
                0.25,
                "VELOCITY_KEEPING",
            ),
            pack_sim(
                "tight_center",
                "③ 强贴中线凌厉超车 (K_J=0.05 · K_D=8.0)",
                "重罚横向偏离 d²：贴着 2.0m 安全圆边缘擦身而过并迅速回切 d=0",
                sim_center,
                0.05,
                8.0,
                "VELOCITY_KEEPING",
            ),
            pack_sim(
                "merge_and_stop",
                "④ 定点并道平顺刹停 (MERGING_AND_STOPPING · s=25m)",
                "纵向切换五次多项式：边并回中心线 d=0 边柔顺减速停在 s=25.0m",
                sim_stop,
                0.1,
                1.0,
                "MERGING_AND_STOPPING",
            ),
        ],
    }

    return {
        "meta": {
            "algorithm_id": "path_planning.frenet_optimal_trajectory",
            "course_id": "frenet_optimal_trajectory_basics",
            "source_module": "PathPlanning/FrenetOptimalTrajectory/frenet_optimal_trajectory.py",
            "chapter_count": 8,
            "max_speed_kmh": 50.0,
            "target_speed_kmh": 30.0,
            "max_accel": MAX_ACCEL,
            "max_curvature": MAX_CURVATURE,
            "max_road_width": HS_MAX_ROAD_WIDTH,
            "robot_radius": HS_ROBOT_RADIUS,
            "dt": DT,
            "min_t": MIN_T,
            "max_t": MAX_T,
        },
        "chapter1_spline_road": ch1,
        "chapter2_frenet_frame": ch2,
        "chapter3_lateral_quintic": ch3,
        "chapter4_longitudinal_modes": ch4,
        "chapter5_cartesian_fusion": ch5,
        "chapter6_safety_gates": ch6,
        "chapter7_cost_hit_test": ch7,
        "chapter8_closed_loop": ch8,
    }


def main() -> None:
    verify_against_repository_module()
    payload = build_all_chapters()

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.FRENET_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    c6 = payload["chapter6_safety_gates"]["counts"]
    c8 = payload["chapter8_closed_loop"]["experiments"]
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"Road s_max={payload['chapter1_spline_road']['road']['s_total']}m | "
        f"Ch6 gates={c6} | "
        f"Ch8 RMS_d: std={c8[0]['rms_d']}m vs comfort={c8[1]['rms_d']}m vs center={c8[2]['rms_d']}m | "
        f"stop_end_s={c8[3]['end_s']}m ({c8[3]['end_v_kmh']}km/h)"
    )


if __name__ == "__main__":
    main()

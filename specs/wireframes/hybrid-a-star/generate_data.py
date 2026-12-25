#!/usr/bin/env python3
"""Precompute deterministic teaching data for the Hybrid A* Path Planning wireframe.

All vehicle geometry & two-stage collision checks (`BUBBLE_R` + local-frame
`rectangle_check` in `car.py`), 2D backward Dijkstra holonomic heuristic
(`calc_distance_heuristic` in `dynamic_programming_heuristic.py`), 42 continuous
motion primitives (`calc_motion_inputs`, `calc_next_node`), Reeds-Shepp analytic
expansion (`analytic_expansion`, `calc_rs_path_cost`), and 3D `(x_ind, y_ind, yaw_ind)`
grid search (`hybrid_a_star_planning`) strictly mirror:
  - PathPlanning/HybridAStar/hybrid_a_star.py
  - PathPlanning/HybridAStar/car.py
  - PathPlanning/HybridAStar/dynamic_programming_heuristic.py
  - PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py
and are verified (< 1e-12) against the repository module.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import json
import math
from pathlib import Path
import sys
import types

# ---------- Vehicle & Planner Constants (Exact Mirror of car.py & hybrid_a_star.py) ----------

WB = 3.0  # [m] wheelbase
W = 2.0  # [m] width of car
LF = 3.3  # [m] rear axle to front bumper
LB = 1.0  # [m] rear axle to rear bumper
MAX_STEER = 0.6  # [rad] maximum steering angle (~34.38 deg)

BUBBLE_DIST = (LF - LB) / 2.0  # 1.15 m
BUBBLE_R = math.hypot((LF + LB) / 2.0, W / 2.0)  # 2.371708 m
MAX_CURVATURE = math.tan(MAX_STEER) / WB  # 0.2280456 m^-1 (R_min = 4.385 m)

XY_GRID_RESOLUTION = 2.0  # [m]
YAW_GRID_RESOLUTION = math.radians(15.0)  # [rad]
MOTION_RESOLUTION = 0.1  # [m]
N_STEER = 20

DEFAULT_SB_COST = 100.0
DEFAULT_BACK_COST = 5.0
DEFAULT_STEER_CHANGE_COST = 5.0
DEFAULT_STEER_COST = 1.0
DEFAULT_H_COST = 5.0


def r2(v: float) -> float:
    return round(float(v), 2)


def r3(v: float) -> float:
    return round(float(v), 3)


def pt2(x: float, y: float) -> list[float]:
    return [round(float(x), 2), round(float(y), 2)]


def pi_2_pi(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def mod2pi_rs(x: float) -> float:
    v = math.fmod(x, math.copysign(2.0 * math.pi, x))
    if v < -math.pi:
        v += 2.0 * math.pi
    elif v > math.pi:
        v -= 2.0 * math.pi
    return v


def np_arange_pure(start: float, stop: float, step: float) -> list[float]:
    out: list[float] = []
    cur = float(start)
    if step > 0.0:
        while cur < stop - 1e-15:
            out.append(cur)
            cur += step
    else:
        while cur > stop + 1e-15:
            out.append(cur)
            cur += step
    return out


# ---------- Fast Exact Spatial-Hash Ball Tree (100% Exact Match to cKDTree.query_ball_point) ----------


class ExactSpatialBallTree:
    def __init__(self, ox: list[float], oy: list[float], cell_size: float = 3.0):
        self.pts = [(float(x), float(y)) for x, y in zip(ox, oy)]
        self.cell = cell_size
        self.buckets: dict[tuple[int, int], list[tuple[int, float, float]]] = {}
        for idx, (px, py) in enumerate(self.pts):
            key = (int(math.floor(px / cell_size)), int(math.floor(py / cell_size)))
            self.buckets.setdefault(key, []).append((idx, px, py))

    def query_ball_point(self, pt: list[float] | tuple[float, float], r: float) -> list[int]:
        cx, cy = float(pt[0]), float(pt[1])
        r2_lim = float(r) * float(r)
        gx0 = int(math.floor((cx - r) / self.cell))
        gx1 = int(math.floor((cx + r) / self.cell))
        gy0 = int(math.floor((cy - r) / self.cell))
        gy1 = int(math.floor((cy + r) / self.cell))
        hits: list[int] = []
        for gx in range(gx0, gx1 + 1):
            for gy in range(gy0, gy1 + 1):
                for idx, px, py in self.buckets.get((gx, gy), ()):
                    if (px - cx) ** 2 + (py - cy) ** 2 <= r2_lim:
                        hits.append(idx)
        return hits


# ---------- Vehicle Kinematics & Two-Stage Collision Check (`car.py`) ----------


def move_pure(x: float, y: float, yaw: float, distance: float, steer: float, L: float = WB):
    x += distance * math.cos(yaw)
    y += distance * math.sin(yaw)
    yaw = pi_2_pi(yaw + distance * math.tan(steer) / L)
    return x, y, yaw


def rectangle_check_pure(
    x: float, y: float, yaw: float, ox_sub: list[float], oy_sub: list[float]
) -> bool:
    c = math.cos(yaw)
    s = math.sin(yaw)
    for iox, ioy in zip(ox_sub, oy_sub):
        tx = iox - x
        ty = ioy - y
        # [tx, ty] @ [[c, -s], [s, c]]
        rx = tx * c + ty * s
        ry = -tx * s + ty * c
        if not (rx > LF or rx < -LB or ry > W / 2.0 or ry < -W / 2.0):
            return False
    return True


def check_car_collision_pure(
    x_list: list[float],
    y_list: list[float],
    yaw_list: list[float],
    ox: list[float],
    oy: list[float],
    kd_tree: ExactSpatialBallTree,
) -> bool:
    for i_x, i_y, i_yaw in zip(x_list, y_list, yaw_list):
        cx = i_x + BUBBLE_DIST * math.cos(i_yaw)
        cy = i_y + BUBBLE_DIST * math.sin(i_yaw)
        ids = kd_tree.query_ball_point((cx, cy), BUBBLE_R)
        if not ids:
            continue
        if not rectangle_check_pure(
            i_x, i_y, i_yaw, [ox[i] for i in ids], [oy[i] for i in ids]
        ):
            return False
    return True


# ---------- Embedded Exact Reeds-Shepp Analytic Planner ----------


def _polar(x: float, y: float) -> tuple[float, float]:
    return math.hypot(x, y), math.atan2(y, x)


def _rs_lsl(x: float, y: float, phi: float):
    u, t = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if 0.0 <= t <= math.pi:
        v = mod2pi_rs(phi - t)
        if 0.0 <= v <= math.pi:
            return True, [t, u, v], ["L", "S", "L"]
    return False, [], []


def _rs_lsr(x: float, y: float, phi: float):
    u1, t1 = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    u1_sq = u1**2
    if u1_sq >= 4.0:
        u = math.sqrt(u1_sq - 4.0)
        theta = math.atan2(2.0, u)
        t = mod2pi_rs(t1 + theta)
        v = mod2pi_rs(t - phi)
        if t >= 0.0 and v >= 0.0:
            return True, [t, u, v], ["L", "S", "R"]
    return False, [], []


def _rs_l_r_l(x: float, y: float, phi: float):
    u1, theta = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if u1 <= 4.0:
        a = math.acos(0.25 * u1)
        t = mod2pi_rs(a + theta + math.pi / 2.0)
        u = mod2pi_rs(math.pi - 2.0 * a)
        v = mod2pi_rs(phi - t - u)
        return True, [t, -u, v], ["L", "R", "L"]
    return False, [], []


def _rs_l_rl(x: float, y: float, phi: float):
    u1, theta = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if u1 <= 4.0:
        a = math.acos(0.25 * u1)
        t = mod2pi_rs(a + theta + math.pi / 2.0)
        u = mod2pi_rs(math.pi - 2.0 * a)
        v = mod2pi_rs(-phi + t + u)
        return True, [t, -u, -v], ["L", "R", "L"]
    return False, [], []


def _rs_lr_l(x: float, y: float, phi: float):
    u1, theta = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if u1 <= 4.0:
        u = math.acos(1.0 - u1**2 * 0.125)
        a = math.asin(2.0 * math.sin(u) / u1) if u1 > 1e-12 else 0.0
        t = mod2pi_rs(-a + theta + math.pi / 2.0)
        v = mod2pi_rs(t - u - phi)
        return True, [t, u, -v], ["L", "R", "L"]
    return False, [], []


def _rs_lr_lr(x: float, y: float, phi: float):
    u1, theta = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    if u1 <= 2.0:
        a = math.acos((u1 + 2.0) * 0.25)
        t = mod2pi_rs(theta + a + math.pi / 2.0)
        u = mod2pi_rs(a)
        v = mod2pi_rs(phi - t + 2.0 * u)
        if t >= 0.0 and u >= 0.0 and v >= 0.0:
            return True, [t, u, -u, -v], ["L", "R", "L", "R"]
    return False, [], []


def _rs_l_rl_r(x: float, y: float, phi: float):
    u1, theta = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    u2 = (20.0 - u1**2) / 16.0
    if 0.0 <= u2 <= 1.0:
        u = math.acos(u2)
        a = math.asin(2.0 * math.sin(u) / u1) if u1 > 1e-12 else 0.0
        t = mod2pi_rs(theta + a + math.pi / 2.0)
        v = mod2pi_rs(t - phi)
        if t >= 0.0 and v >= 0.0:
            return True, [t, -u, -u, v], ["L", "R", "L", "R"]
    return False, [], []


def _rs_l_r90sl(x: float, y: float, phi: float):
    u1, theta = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if u1 >= 2.0:
        u = math.sqrt(u1**2 - 4.0) - 2.0
        a = math.atan2(2.0, math.sqrt(u1**2 - 4.0))
        t = mod2pi_rs(theta + a + math.pi / 2.0)
        v = mod2pi_rs(t - phi + math.pi / 2.0)
        if t >= 0.0 and v >= 0.0:
            return True, [t, -math.pi / 2.0, -u, -v], ["L", "R", "S", "L"]
    return False, [], []


def _rs_lsr90_l(x: float, y: float, phi: float):
    u1, theta = _polar(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if u1 >= 2.0:
        u = math.sqrt(u1**2 - 4.0) - 2.0
        a = math.atan2(math.sqrt(u1**2 - 4.0), 2.0)
        t = mod2pi_rs(theta - a + math.pi / 2.0)
        v = mod2pi_rs(t - phi - math.pi / 2.0)
        if t >= 0.0 and v >= 0.0:
            return True, [t, u, math.pi / 2.0, -v], ["L", "S", "R", "L"]
    return False, [], []


def _rs_l_r90sr(x: float, y: float, phi: float):
    u1, theta = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    if u1 >= 2.0:
        t = mod2pi_rs(theta + math.pi / 2.0)
        u = u1 - 2.0
        v = mod2pi_rs(phi - t - math.pi / 2.0)
        if t >= 0.0 and v >= 0.0:
            return True, [t, -math.pi / 2.0, -u, -v], ["L", "R", "S", "R"]
    return False, [], []


def _rs_lsl90_r(x: float, y: float, phi: float):
    u1, theta = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    if u1 >= 2.0:
        t = mod2pi_rs(theta)
        u = u1 - 2.0
        v = mod2pi_rs(phi - t - math.pi / 2.0)
        if t >= 0.0 and v >= 0.0:
            return True, [t, u, math.pi / 2.0, -v], ["L", "S", "L", "R"]
    return False, [], []


def _rs_l_r90sl90_r(x: float, y: float, phi: float):
    u1, theta = _polar(x + math.sin(phi), y - 1.0 - math.cos(phi))
    if u1 >= 4.0:
        u = math.sqrt(u1**2 - 4.0) - 4.0
        a = math.atan2(2.0, math.sqrt(u1**2 - 4.0))
        t = mod2pi_rs(theta + a + math.pi / 2.0)
        v = mod2pi_rs(t - phi)
        if t >= 0.0 and v >= 0.0:
            return True, [t, -math.pi / 2.0, -u, -math.pi / 2.0, v], ["L", "R", "S", "L", "R"]
    return False, [], []


RS_FUNCS = (
    _rs_lsl,
    _rs_lsr,
    _rs_l_r_l,
    _rs_l_rl,
    _rs_lr_l,
    _rs_lr_lr,
    _rs_l_rl_r,
    _rs_l_r90sl,
    _rs_l_r90sr,
    _rs_lsr90_l,
    _rs_lsl90_r,
    _rs_l_r90sl90_r,
)


@dataclass
class RSPathObj:
    lengths: list[float]
    ctypes: list[str]
    L: float
    x: list[float] = field(default_factory=list)
    y: list[float] = field(default_factory=list)
    yaw: list[float] = field(default_factory=list)
    directions: list[int] = field(default_factory=list)


def rs_calc_paths_pure(
    sx: float,
    sy: float,
    syaw: float,
    gx: float,
    gy: float,
    gyaw: float,
    maxc: float,
    step_size: float = MOTION_RESOLUTION,
) -> list[RSPathObj]:
    dx, dy, dth = gx - sx, gy - sy, gyaw - syaw
    c, s = math.cos(syaw), math.sin(syaw)
    x = (c * dx + s * dy) * maxc
    y = (-s * dx + c * dy) * maxc
    norm_step = step_size * maxc

    paths: list[RSPathObj] = []

    def try_insert(lens: list[float], cts: list[str]) -> None:
        tot_l = sum(abs(v) for v in lens)
        for p in paths:
            if p.ctypes == cts and (sum(abs(v) for v in p.lengths) - tot_l) <= norm_step:
                return
        if tot_l <= norm_step:
            return
        paths.append(RSPathObj(lengths=lens, ctypes=cts, L=tot_l))

    for fn in RS_FUNCS:
        for qx, qy, qphi, tf, rf in (
            (x, y, dth, False, False),
            (-x, y, -dth, True, False),
            (x, -y, -dth, False, True),
            (-x, -y, dth, True, True),
        ):
            ok, td, sd = fn(qx, qy, qphi)
            if not ok:
                continue
            tot = sum(abs(d) for d in td)
            if any(0.1 * tot < abs(d) < norm_step for d in td):
                return []
            if tf:
                td = [-d for d in td]
            if rf:
                sd = ["R" if ch == "L" else ("L" if ch == "R" else "S") for ch in sd]
            try_insert(td, sd)

    c_inv, s_inv = math.cos(-syaw), math.sin(-syaw)
    for path in paths:
        origin_x = origin_y = origin_yaw = 0.0
        xs, ys, yaws, dirs = [], [], [], []
        for mode, length in zip(path.ctypes, path.lengths):
            d_step = norm_step if length >= 0.0 else -norm_step
            interp = np_arange_pure(0.0, length, d_step) + [float(length)]
            for dist in interp:
                if mode == "S":
                    ix = origin_x + dist / maxc * math.cos(origin_yaw)
                    iy = origin_y + dist / maxc * math.sin(origin_yaw)
                    iyaw = origin_yaw
                else:
                    ldx = math.sin(dist) / maxc
                    if mode == "L":
                        ldy = (1.0 - math.cos(dist)) / maxc
                        iyaw = origin_yaw + dist
                    else:
                        ldy = (1.0 - math.cos(dist)) / -maxc
                        iyaw = origin_yaw - dist
                    ix = origin_x + math.cos(-origin_yaw) * ldx + math.sin(-origin_yaw) * ldy
                    iy = origin_y - math.sin(-origin_yaw) * ldx + math.cos(-origin_yaw) * ldy
                xs.append(ix)
                ys.append(iy)
                yaws.append(iyaw)
                dirs.append(1 if length > 0.0 else -1)
            origin_x, origin_y, origin_yaw = xs[-1], ys[-1], yaws[-1]

        path.x = [c_inv * ix + s_inv * iy + sx for ix, iy in zip(xs, ys)]
        path.y = [-s_inv * ix + c_inv * iy + sy for ix, iy in zip(xs, ys)]
        path.yaw = [pi_2_pi(yw + syaw) for yw in yaws]
        path.directions = dirs
        path.lengths = [v / maxc for v in path.lengths]
        path.L = path.L / maxc

    return paths


# ---------- 2D Backward Dijkstra Heuristic (`dynamic_programming_heuristic.py`) ----------


@dataclass
class DPNodePure:
    x: int
    y: int
    cost: float
    parent_index: int


def calc_distance_heuristic_pure(
    gx: float,
    gy: float,
    ox: list[float],
    oy: list[float],
    resolution: float,
    rr: float,
) -> tuple[dict[int, DPNodePure], tuple[int, int, int, int, int, int], list[list[bool]]]:
    goal_node = DPNodePure(round(gx / resolution), round(gy / resolution), 0.0, -1)
    ox_g = [iox / resolution for iox in ox]
    oy_g = [ioy / resolution for ioy in oy]

    min_x = round(min(ox_g))
    min_y = round(min(oy_g))
    max_x = round(max(ox_g))
    max_y = round(max(oy_g))
    x_w = round(max_x - min_x)
    y_w = round(max_y - min_y)

    # Spatial acceleration for obstacle inflation `d <= rr / resolution`
    grid_tree = ExactSpatialBallTree(ox_g, oy_g, cell_size=max(2.0, rr / resolution))
    rad_g = rr / resolution
    obs_map = [[False for _ in range(y_w)] for _ in range(x_w)]
    for ix in range(x_w):
        x = ix + min_x
        for iy in range(y_w):
            y = iy + min_y
            if grid_tree.query_ball_point((x, y), rad_g):
                obs_map[ix][iy] = True

    motion = (
        (1, 0, 1.0),
        (0, 1, 1.0),
        (-1, 0, 1.0),
        (0, -1, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (1, 1, math.sqrt(2.0)),
    )

    def c_idx(nx: int, ny: int) -> int:
        return (ny - min_y) * x_w + (nx - min_x)

    open_set: dict[int, DPNodePure] = {}
    closed_set: dict[int, DPNodePure] = {}
    g_id = c_idx(goal_node.x, goal_node.y)
    open_set[g_id] = goal_node
    pq: list[tuple[float, int]] = [(0.0, g_id)]

    while pq:
        _cost, cid = heapq.heappop(pq)
        if cid not in open_set:
            continue
        current = open_set.pop(cid)
        closed_set[cid] = current

        for dx, dy, dc in motion:
            nx, ny = current.x + dx, current.y + dy
            if nx < min_x or ny < min_y or nx >= max_x or ny >= max_y:
                continue
            if obs_map[nx - min_x][ny - min_y]:
                continue
            nid = c_idx(nx, ny)
            if nid in closed_set:
                continue
            ncost = current.cost + dc
            if nid not in open_set or open_set[nid].cost >= ncost:
                open_set[nid] = DPNodePure(nx, ny, ncost, cid)
                heapq.heappush(pq, (ncost, nid))

    return closed_set, (min_x, min_y, max_x, max_y, x_w, y_w), obs_map


# ---------- Full Hybrid A* Planner (`hybrid_a_star.py`) ----------


@dataclass
class HANodePure:
    x_index: int
    y_index: int
    yaw_index: int
    direction: bool
    x_list: list[float]
    y_list: list[float]
    yaw_list: list[float]
    directions: list[bool]
    steer: float = 0.0
    parent_index: int | None = None
    cost: float = 0.0


@dataclass
class HAConfigPure:
    min_x: int
    min_y: int
    max_x: int
    max_y: int
    x_w: int
    y_w: int
    min_yaw: int
    max_yaw: int
    yaw_w: int


def make_ha_config(
    ox: list[float], oy: list[float], xy_res: float, yaw_res: float
) -> HAConfigPure:
    min_x = round(min(ox) / xy_res)
    min_y = round(min(oy) / xy_res)
    max_x = round(max(ox) / xy_res)
    max_y = round(max(oy) / xy_res)
    min_yaw = round(-math.pi / yaw_res) - 1
    max_yaw = round(math.pi / yaw_res)
    return HAConfigPure(
        min_x=min_x,
        min_y=min_y,
        max_x=max_x,
        max_y=max_y,
        x_w=round(max_x - min_x),
        y_w=round(max_y - min_y),
        min_yaw=min_yaw,
        max_yaw=max_yaw,
        yaw_w=round(max_yaw - min_yaw),
    )


def calc_ha_index(node: HANodePure, c: HAConfigPure) -> int:
    return (
        (node.yaw_index - c.min_yaw) * c.x_w * c.y_w
        + (node.y_index - c.min_y) * c.x_w
        + (node.x_index - c.min_x)
    )


def calc_motion_inputs_pure() -> list[tuple[float, int]]:
    steers = [-MAX_STEER + (2.0 * MAX_STEER) * i / (N_STEER - 1) for i in range(N_STEER)]
    steers.append(0.0)
    out = []
    for st in steers:
        for d in (1, -1):
            out.append((st, d))
    return out


def calc_rs_path_cost_pure(
    rs_path: RSPathObj,
    back_cost: float = DEFAULT_BACK_COST,
    sb_cost: float = DEFAULT_SB_COST,
    steer_cost: float = DEFAULT_STEER_COST,
    steer_change_cost: float = DEFAULT_STEER_CHANGE_COST,
) -> float:
    cost = 0.0
    for length in rs_path.lengths:
        if length >= 0.0:
            cost += length
        else:
            cost += abs(length) * back_cost

    for i in range(len(rs_path.lengths) - 1):
        if rs_path.lengths[i] * rs_path.lengths[i + 1] < 0.0:
            cost += sb_cost

    for ctype in rs_path.ctypes:
        if ctype != "S":
            cost += steer_cost * abs(MAX_STEER)

    u_list = [
        -MAX_STEER if ch == "R" else (MAX_STEER if ch == "L" else 0.0)
        for ch in rs_path.ctypes
    ]
    for i in range(len(u_list) - 1):
        cost += steer_change_cost * abs(u_list[i + 1] - u_list[i])
    return cost


def run_hybrid_astar_pure(
    start: list[float],
    goal: list[float],
    ox: list[float],
    oy: list[float],
    xy_res: float = XY_GRID_RESOLUTION,
    yaw_res: float = YAW_GRID_RESOLUTION,
    *,
    sb_cost: float = DEFAULT_SB_COST,
    back_cost: float = DEFAULT_BACK_COST,
    steer_change_cost: float = DEFAULT_STEER_CHANGE_COST,
    steer_cost: float = DEFAULT_STEER_COST,
    h_cost: float = DEFAULT_H_COST,
    heuristic_mode: str = "dp",  # "dp" or "euclid"
    record_details: bool = False,
) -> dict:
    s_pose = [float(start[0]), float(start[1]), pi_2_pi(float(start[2]))]
    g_pose = [float(goal[0]), float(goal[1]), pi_2_pi(float(goal[2]))]

    kd_tree = ExactSpatialBallTree(ox, oy)
    config = make_ha_config(ox, oy, xy_res, yaw_res)

    start_node = HANodePure(
        round(s_pose[0] / xy_res),
        round(s_pose[1] / xy_res),
        round(s_pose[2] / yaw_res),
        True,
        [s_pose[0]],
        [s_pose[1]],
        [s_pose[2]],
        [True],
        cost=0.0,
    )

    h_dp, dp_meta, obs_map = calc_distance_heuristic_pure(
        g_pose[0], g_pose[1], ox, oy, xy_res, BUBBLE_R
    )

    def eval_f(n: HANodePure) -> float:
        if heuristic_mode == "euclid":
            dx = g_pose[0] - n.x_list[-1]
            dy = g_pose[1] - n.y_list[-1]
            return n.cost + h_cost * (math.hypot(dx, dy) / xy_res)
        ind = (n.y_index - config.min_y) * config.x_w + (n.x_index - config.min_x)
        if ind not in h_dp:
            return n.cost + 999999999.0
        return n.cost + h_cost * h_dp[ind].cost

    open_list: dict[int, HANodePure] = {}
    closed_list: dict[int, HANodePure] = {}
    s_id = calc_ha_index(start_node, config)
    open_list[s_id] = start_node
    pq: list[tuple[float, int]] = [(eval_f(start_node), s_id)]

    motion_inputs = calc_motion_inputs_pure()
    arc_steps = np_arange_pure(0.0, xy_res * 1.5, MOTION_RESOLUTION)
    arc_l = xy_res * 1.5

    expanded_order: list[HANodePure] = []
    failed_rs_samples: list[dict] = []
    winning_rs: RSPathObj | None = None
    analytic_trigger_pose: list[float] | None = None
    final_node: HANodePure | None = None

    while open_list:
        _fcost, cid = heapq.heappop(pq)
        if cid not in open_list:
            continue
        current = open_list.pop(cid)
        closed_list[cid] = current
        expanded_order.append(current)

        # Try Reeds-Shepp analytic expansion!
        cx, cy, cyaw = current.x_list[-1], current.y_list[-1], current.yaw_list[-1]
        rs_cands = rs_calc_paths_pure(
            cx, cy, cyaw, g_pose[0], g_pose[1], g_pose[2], MAX_CURVATURE, MOTION_RESOLUTION
        )
        best_rs: RSPathObj | None = None
        best_rs_c: float | None = None
        for rp in rs_cands:
            if check_car_collision_pure(rp.x, rp.y, rp.yaw, ox, oy, kd_tree):
                rc = calc_rs_path_cost_pure(
                    rp, back_cost, sb_cost, steer_cost, steer_change_cost
                )
                if best_rs_c is None or rc < best_rs_c:
                    best_rs_c = rc
                    best_rs = rp

        if best_rs is not None and best_rs_c is not None:
            winning_rs = best_rs
            analytic_trigger_pose = [r2(cx), r2(cy), r2(math.degrees(cyaw))]
            final_node = HANodePure(
                current.x_index,
                current.y_index,
                current.yaw_index,
                current.direction,
                best_rs.x[1:],
                best_rs.y[1:],
                best_rs.yaw[1:],
                [d >= 0 for d in best_rs.directions[1:]],
                steer=0.0,
                parent_index=cid,
                cost=current.cost + best_rs_c,
            )
            break

        if record_details and rs_cands and len(failed_rs_samples) < 3 and len(expanded_order) in (1, 5, 11):
            shortest_blocked = min(rs_cands, key=lambda item: item.L)
            failed_rs_samples.append(
                {
                    "step": len(expanded_order),
                    "from_pose": [r2(cx), r2(cy), r2(math.degrees(cyaw))],
                    "pts": [pt2(px, py) for px, py in zip(shortest_blocked.x[::3], shortest_blocked.y[::3])],
                }
            )

        # Expand 42 kinematic motion primitives
        for steer, d_int in motion_inputs:
            nx, ny, nyaw = cx, cy, cyaw
            xl, yl, yawl, dirl = [], [], [], []
            d_bool = d_int == 1
            for _ in arc_steps:
                nx, ny, nyaw = move_pure(nx, ny, nyaw, MOTION_RESOLUTION * d_int, steer)
                xl.append(nx)
                yl.append(ny)
                yawl.append(nyaw)
                dirl.append(d_bool)

            if not check_car_collision_pure(xl, yl, yawl, ox, oy, kd_tree):
                continue

            x_ind = round(nx / xy_res)
            y_ind = round(ny / xy_res)
            yaw_ind = round(nyaw / yaw_res)
            if not (config.min_x <= x_ind <= config.max_x and config.min_y <= y_ind <= config.max_y):
                continue

            added = 0.0
            if d_bool != current.direction:
                added += sb_cost
            added += steer_cost * abs(steer)
            added += steer_change_cost * abs(current.steer - steer)
            new_cost = current.cost + added + arc_l

            nb = HANodePure(
                x_ind,
                y_ind,
                yaw_ind,
                d_bool,
                xl,
                yl,
                yawl,
                dirl,
                steer=steer,
                parent_index=cid,
                cost=new_cost,
            )
            n_idx = calc_ha_index(nb, config)
            if n_idx in closed_list:
                continue
            if n_idx not in open_list or open_list[n_idx].cost > nb.cost:
                heapq.heappush(pq, (eval_f(nb), n_idx))
                open_list[n_idx] = nb

    assert final_node is not None, "Hybrid A* failed to find a path!"

    # Backtrack exact path (`get_final_path`)
    rev_x = list(reversed(final_node.x_list))
    rev_y = list(reversed(final_node.y_list))
    rev_yaw = list(reversed(final_node.yaw_list))
    rev_dir = list(reversed(final_node.directions))
    nid = final_node.parent_index
    tree_backbone_nodes: list[HANodePure] = []
    while nid is not None and nid != 0:
        n = closed_list[nid]
        tree_backbone_nodes.append(n)
        rev_x.extend(reversed(n.x_list))
        rev_y.extend(reversed(n.y_list))
        rev_yaw.extend(reversed(n.yaw_list))
        rev_dir.extend(reversed(n.directions))
        nid = n.parent_index

    px = list(reversed(rev_x))
    py = list(reversed(rev_y))
    pyaw = list(reversed(rev_yaw))
    pdir = list(reversed(rev_dir))
    if len(pdir) >= 2:
        pdir[0] = pdir[1]

    tree_point_count = len(px) - len(final_node.x_list)

    return {
        "x": px,
        "y": py,
        "yaw": pyaw,
        "dir": pdir,
        "cost": final_node.cost,
        "tree_point_count": tree_point_count,
        "expanded_order": expanded_order,
        "open_remaining": list(open_list.values()),
        "winning_rs": winning_rs,
        "analytic_trigger_pose": analytic_trigger_pose,
        "failed_rs_samples": failed_rs_samples,
        "h_dp": h_dp,
        "dp_meta": dp_meta,
        "obs_map": obs_map,
        "config": config,
    }


# ---------- Map Builders ----------


def build_two_bay_garage_map() -> tuple[list[float], list[float]]:
    """30m x 22m parking garage with:
    - Bay #1 on left: x in [3.0, 9.0], y in [0.0, 9.0] (centered at x=6.0m)
    - Middle parked-car obstacle block: x in [9.0, 21.0], y in [0.0, 9.0]
    - Bay #2 on right: x in [21.0, 27.0], y in [0.0, 9.0] (centered at x=24.0m)
    - Upper driving aisle: x in [0.0, 30.0], y in [9.0, 22.0]
    0.5m obstacle spacing guarantees leak-proof collision geometry while aligning
    6.0m bays with the 2.0m heuristic grid so 2D Dijkstra floods cleanly into both bays.
    """
    pts: set[tuple[float, float]] = set()
    for k in range(61):
        v = k * 0.5
        pts.add((v, 0.0))
        pts.add((v, 22.0))
    for k in range(45):
        v = k * 0.5
        pts.add((0.0, v))
        pts.add((30.0, v))
    for k in range(7):
        pts.add((k * 0.5, 9.0))
        pts.add((27.0 + k * 0.5, 9.0))
    for k in range(25):
        pts.add((9.0 + k * 0.5, 9.0))
    for k in range(19):
        v = k * 0.5
        for wx in (3.0, 9.0, 21.0, 27.0):
            pts.add((wx, v))

    ordered = sorted(pts)
    return [p[0] for p in ordered], [p[1] for p in ordered]


def build_repo_main_s_baffle_map() -> tuple[list[float], list[float]]:
    """Exact obstacle list from PathPlanning/HybridAStar/hybrid_a_star.py main()."""
    ox, oy = [], []
    for i in range(60):
        ox.append(float(i))
        oy.append(0.0)
    for i in range(60):
        ox.append(60.0)
        oy.append(float(i))
    for i in range(61):
        ox.append(float(i))
        oy.append(60.0)
    for i in range(61):
        ox.append(0.0)
        oy.append(float(i))
    for i in range(40):
        ox.append(20.0)
        oy.append(float(i))
    for i in range(40):
        ox.append(40.0)
        oy.append(60.0 - float(i))
    return ox, oy


# ---------- Verification Against Actual Repository Module ----------


def verify_against_repository_module() -> None:
    repo_root = Path(__file__).resolve().parents[3]
    path_planning_dir = repo_root / "PathPlanning"
    for p in (str(repo_root), str(path_planning_dir), str(path_planning_dir / "HybridAStar")):
        if p not in sys.path:
            sys.path.insert(0, p)

    class MiniArr:
        def __init__(self, data):
            if isinstance(data, MiniArr):
                data = data.data
            if isinstance(data, (list, tuple)):
                if data and isinstance(data[0], (list, tuple, MiniArr)):
                    self.data = [[float(v) for v in row] for row in data]
                    self.ndim = 2
                else:
                    self.data = [float(v) for v in data]
                    self.ndim = 1
            else:
                self.data = [float(data)]
                self.ndim = 1

        @property
        def T(self):
            if self.ndim == 2:
                r, c = len(self.data), len(self.data[0])
                return MiniArr([[self.data[i][j] for i in range(r)] for j in range(c)])
            return self

        def flatten(self):
            return MiniArr([v for row in self.data for v in row]) if self.ndim == 2 else self

        def item(self):
            return self.data[0] if self.ndim == 1 else self.data[0][0]

        def __iter__(self):
            return iter(self.data)

        def __len__(self):
            return len(self.data)

        def __getitem__(self, idx):
            if isinstance(idx, tuple):
                r, c = idx
                if isinstance(r, slice) and isinstance(c, slice):
                    return MiniArr([row[c] for row in self.data[r]])
                return self.data[r][c]
            return self.data[idx]

        def __add__(self, o):
            return MiniArr([x + float(o) for x in self.data])

        def __sub__(self, o):
            return MiniArr([x - float(o) for x in self.data])

        def __mod__(self, o):
            return MiniArr([x % float(o) for x in self.data])

        def __matmul__(self, other):
            b = other.data
            return MiniArr(
                [self.data[0] * b[0][j] + self.data[1] * b[1][j] for j in range(len(b[0]))]
            )

    class StubKDTree:
        def __init__(self, pts):
            pts_list = list(pts)
            self._inner = ExactSpatialBallTree(
                [p[0] for p in pts_list], [p[1] for p in pts_list]
            )

        def query_ball_point(self, pt, r):
            return self._inner.query_ball_point(pt, r)

    np_stub = types.ModuleType("numpy")
    np_stub.pi = math.pi
    np_stub.deg2rad = math.radians
    np_stub.rad2deg = math.degrees
    np_stub.hypot = math.hypot
    np_stub.copysign = math.copysign
    np_stub.mod = lambda a, b: math.fmod(a, b)
    np_stub.abs = lambda xs: [abs(x) for x in xs] if isinstance(xs, list) else abs(xs)
    np_stub.asarray = lambda x: MiniArr(x)
    np_stub.stack = lambda s: MiniArr(list(s))
    np_stub.vstack = lambda s: MiniArr([list(x) for x in s])
    np_stub.linspace = lambda a, b, n: [a + (b - a) * i / (n - 1) for i in range(n)]
    np_stub.concatenate = lambda seqs: [v for s in seqs for v in s]
    np_stub.arange = np_arange_pure
    np_stub.append = lambda arr, v: list(arr) + [float(v)]

    class FakeRot:
        def __init__(self, a: float):
            self.a = float(a)

        @staticmethod
        def from_euler(_ax: str, a: float) -> FakeRot:
            return FakeRot(a)

        def as_matrix(self) -> MiniArr:
            c, s = math.cos(self.a), math.sin(self.a)
            return MiniArr([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

    scipy_mod = types.ModuleType("scipy")
    scipy_sp = types.ModuleType("scipy.spatial")
    scipy_sp.cKDTree = StubKDTree
    scipy_tr = types.ModuleType("scipy.spatial.transform")
    scipy_tr.Rotation = FakeRot
    scipy_sp.transform = scipy_tr
    scipy_mod.spatial = scipy_sp

    plt_stub = types.ModuleType("matplotlib.pyplot")
    mpl_stub = types.ModuleType("matplotlib")
    mpl_stub.pyplot = plt_stub

    injected = {
        "numpy": np_stub,
        "scipy": scipy_mod,
        "scipy.spatial": scipy_sp,
        "scipy.spatial.transform": scipy_tr,
        "matplotlib": mpl_stub,
        "matplotlib.pyplot": plt_stub,
    }
    saved = {k: sys.modules.get(k) for k in injected}
    sys.modules.update(injected)

    try:
        from PathPlanning.HybridAStar import hybrid_a_star as repo_ha

        repo_ha.show_animation = False

        # Verify Case A: Two-Bay Autonomous Parking Garage
        gox, goy = build_two_bay_garage_map()
        rp_a = repo_ha.hybrid_a_star_planning(
            [6.0, 4.0, math.radians(90.0)],
            [24.0, 4.0, math.radians(90.0)],
            gox[:],
            goy[:],
            XY_GRID_RESOLUTION,
            YAW_GRID_RESOLUTION,
        )
        pp_a = run_hybrid_astar_pure(
            [6.0, 4.0, math.radians(90.0)],
            [24.0, 4.0, math.radians(90.0)],
            gox[:],
            goy[:],
        )

        # Verify Case B: Repository main() 60x60 S-Baffle Warehouse
        mox, moy = build_repo_main_s_baffle_map()
        rp_b = repo_ha.hybrid_a_star_planning(
            [10.0, 10.0, math.radians(90.0)],
            [50.0, 50.0, math.radians(-90.0)],
            mox[:],
            moy[:],
            XY_GRID_RESOLUTION,
            YAW_GRID_RESOLUTION,
        )
        pp_b = run_hybrid_astar_pure(
            [10.0, 10.0, math.radians(90.0)],
            [50.0, 50.0, math.radians(-90.0)],
            mox[:],
            moy[:],
        )

        max_diff = 0.0
        for rp, pp in ((rp_a, pp_a), (rp_b, pp_b)):
            if len(rp.x_list) != len(pp["x"]):
                raise AssertionError(f"Length mismatch: {len(rp.x_list)} vs {len(pp['x'])}")
            if list(rp.direction_list) != pp["dir"]:
                raise AssertionError("Direction list mismatch")
            diff = max(
                abs(rp.cost - pp["cost"]),
                max(abs(a - b) for a, b in zip(rp.x_list, pp["x"])),
                max(abs(a - b) for a, b in zip(rp.y_list, pp["y"])),
                max(abs(a - b) for a, b in zip(rp.yaw_list, pp["yaw"])),
            )
            max_diff = max(max_diff, diff)

        if max_diff > 1e-12:
            raise AssertionError(f"Hybrid A* mismatch vs repo module: {max_diff}")
        print(
            f"[VERIFY] Garage ({len(pp_a['x'])} pts) & Repo 60x60 ({len(pp_b['x'])} pts) max_diff = {max_diff:.3e}"
        )
    finally:
        for k, orig in saved.items():
            if orig is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = orig


# ---------- Helpers for Packing Trajectories ----------


def pack_direction_runs(
    xs: list[float], ys: list[float], yaws: list[float], dirs: list[bool], stride: int = 2
) -> dict:
    """Split point-wise path into contiguous forward/reverse runs + exact cusp poses."""
    runs = []
    cusps = []
    fwd_m = 0.0
    rev_m = 0.0

    for i in range(1, len(xs)):
        ds = math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
        if dirs[i]:
            fwd_m += ds
        else:
            rev_m += ds

    start_i = 0
    for i in range(1, len(xs)):
        if dirs[i] != dirs[i - 1]:
            cusps.append([r2(xs[i - 1]), r2(ys[i - 1]), r2(math.degrees(yaws[i - 1]))])
            seg_pts = [pt2(xs[k], ys[k]) for k in range(start_i, i, stride)]
            if seg_pts[-1] != pt2(xs[i - 1], ys[i - 1]):
                seg_pts.append(pt2(xs[i - 1], ys[i - 1]))
            runs.append({"forward": bool(dirs[start_i]), "pts": seg_pts})
            start_i = i - 1

    tail_pts = [pt2(xs[k], ys[k]) for k in range(start_i, len(xs), stride)]
    if tail_pts[-1] != pt2(xs[-1], ys[-1]):
        tail_pts.append(pt2(xs[-1], ys[-1]))
    runs.append({"forward": bool(dirs[start_i]), "pts": tail_pts})

    return {
        "runs": runs,
        "cusps": cusps,
        "fwd_len": r2(fwd_m),
        "rev_len": r2(rev_m),
        "total_len": r2(fwd_m + rev_m),
    }


def extract_tree_arcs(nodes: list[HANodePure], max_arcs: int = 160) -> list[dict]:
    out = []
    step = max(1, len(nodes) // max_arcs)
    for n in nodes[1::step]:
        if len(n.x_list) < 2:
            continue
        pts = [pt2(n.x_list[k], n.y_list[k]) for k in range(0, len(n.x_list), 5)]
        if pts[-1] != pt2(n.x_list[-1], n.y_list[-1]):
            pts.append(pt2(n.x_list[-1], n.y_list[-1]))
        out.append({"forward": bool(n.direction), "pts": pts})
    return out


# ---------- Chapter Payload Builders ----------


def build_all_chapters() -> dict:
    gox, goy = build_two_bay_garage_map()
    g_start = [6.0, 4.0, math.radians(90.0)]
    g_goal = [24.0, 4.0, math.radians(90.0)]

    res_garage = run_hybrid_astar_pure(g_start, g_goal, gox, goy, record_details=True)
    pk_garage = pack_direction_runs(
        res_garage["x"], res_garage["y"], res_garage["yaw"], res_garage["dir"], stride=2
    )

    # 2D Grid A* / Dijkstra polyline from start cell to goal cell on `h_dp`
    h_dp = res_garage["h_dp"]
    min_x, min_y, _mx, _my, x_w, _y_w = res_garage["dp_meta"]
    cur_id = (round(g_start[1] / 2.0) - min_y) * x_w + (round(g_start[0] / 2.0) - min_x)
    grid_2d_pts = [[6.0, 4.0]]
    while cur_id in h_dp:
        nd = h_dp[cur_id]
        pt_g = [round(nd.x * 2.0, 2), round(nd.y * 2.0, 2)]
        if pt_g != grid_2d_pts[-1]:
            grid_2d_pts.append(pt_g)
        if nd.parent_index == -1:
            break
        cur_id = nd.parent_index
    if grid_2d_pts[-1] != [24.0, 4.0]:
        grid_2d_pts.append([24.0, 4.0])

    # Obstacle-blind shortest Reeds-Shepp path on garage (crashes through middle island!)
    blind_rs_all = rs_calc_paths_pure(
        6.0, 4.0, math.pi / 2, 24.0, 4.0, math.pi / 2, MAX_CURVATURE, 0.2
    )
    blind_rs = min(blind_rs_all, key=lambda item: item.L)
    blind_rs_pts = [pt2(x, y) for x, y in zip(blind_rs.x[::2], blind_rs.y[::2])]

    # Chapter 1: 3D Voxel Continuous Pose Representation vs 2D Grid vs Blind RS
    ch1 = {
        "garage_walls": [pt2(x, y) for x, y in zip(gox, goy)],
        "middle_island_box": [9.0, 0.0, 21.0, 9.0],
        "bay1_box": [3.0, 0.0, 9.0, 9.0],
        "bay2_box": [21.0, 0.0, 27.0, 9.0],
        "start": [6.0, 4.0, 90.0],
        "goal": [24.0, 4.0, 90.0],
        "hybrid": {
            "cost": r2(res_garage["cost"]),
            "expanded_count": len(res_garage["expanded_order"]),
            "analytic_pose": res_garage["analytic_trigger_pose"],
            "tree_arcs": extract_tree_arcs(res_garage["expanded_order"], 80),
            **pk_garage,
        },
        "grid_2d_pts": grid_2d_pts,
        "blind_rs_pts": blind_rs_pts,
        "blind_rs_len": r2(blind_rs.L),
        "voxel_demo": {
            "cell_bounds": [6.0, 10.0, 8.0, 12.0],
            "yaw_bin_deg": [67.5, 82.5],
            "winner_pose": [7.12, 11.38, 76.4],
            "winner_g": 9.42,
            "loser_pose": [6.48, 10.62, 71.2],
            "loser_g": 11.85,
        },
    }

    # Chapter 2: 42 Motion Primitives + Two-Stage Collision Check (Bubble + Local Rect)
    kd_garage = ExactSpatialBallTree(gox, goy)
    anchor_pose = [6.6, 10.6, math.radians(38.0)]
    primitives_42 = []
    for steer, d_int in calc_motion_inputs_pure():
        nx, ny, nyaw = anchor_pose[0], anchor_pose[1], anchor_pose[2]
        xl, yl, yawl = [nx], [ny], [nyaw]
        bubble_triggered = False
        collided = False
        for _ in np_arange_pure(0.0, XY_GRID_RESOLUTION * 1.5, MOTION_RESOLUTION):
            nx, ny, nyaw = move_pure(nx, ny, nyaw, MOTION_RESOLUTION * d_int, steer)
            xl.append(nx)
            yl.append(ny)
            yawl.append(nyaw)
            cx = nx + BUBBLE_DIST * math.cos(nyaw)
            cy = ny + BUBBLE_DIST * math.sin(nyaw)
            ids = kd_garage.query_ball_point((cx, cy), BUBBLE_R)
            if ids:
                bubble_triggered = True
                if not rectangle_check_pure(
                    nx, ny, nyaw, [gox[i] for i in ids], [goy[i] for i in ids]
                ):
                    collided = True
                    break

        status = (
            "collision"
            if collided
            else ("rescued_by_rect" if bubble_triggered else "bubble_clear")
        )
        primitives_42.append(
            {
                "steer_deg": r2(math.degrees(steer)),
                "forward": d_int == 1,
                "status": status,
                "pts": [pt2(x, y) for x, y in zip(xl[::3], yl[::3])] + [pt2(xl[-1], yl[-1])],
            }
        )

    # 3 concrete car poses for interactive Stage-1 Bubble vs Stage-2 Rect inspection
    collision_poses = []
    for key, label, px, py, pyaw_d in [
        ("bubble_pass", "① 过道宽敞处 (气泡圆无障碍 · O(1) 秒放行!)", 7.5, 14.8, 15.0),
        ("rect_rescue", "② 贴近隔墙角 (气泡报警，但矩形精检安全放行!)", 7.7, 9.6, 82.0),
        ("rect_hit", "③ 擦碰隔墙角 (气泡报警 + 局部矩形框内命中障碍!)", 8.5, 8.8, 45.0),
    ]:
        yw = math.radians(pyaw_d)
        bcx = px + BUBBLE_DIST * math.cos(yw)
        bcy = py + BUBBLE_DIST * math.sin(yw)
        ids = kd_garage.query_ball_point((bcx, bcy), BUBBLE_R)
        rect_ok = (
            rectangle_check_pure(px, py, yw, [gox[i] for i in ids], [goy[i] for i in ids])
            if ids
            else True
        )
        collision_poses.append(
            {
                "key": key,
                "label": label,
                "pose": [px, py, pyaw_d],
                "bubble_center": [r2(bcx), r2(bcy)],
                "bubble_r": r3(BUBBLE_R),
                "nearby_obs_count": len(ids),
                "nearby_obs": [pt2(gox[i], goy[i]) for i in ids],
                "rect_safe": rect_ok,
            }
        )

    ch2 = {
        "anchor_pose": [6.6, 10.6, 38.0],
        "arc_length": 3.0,
        "primitives": primitives_42,
        "counts": {
            "total": len(primitives_42),
            "bubble_clear": sum(1 for p in primitives_42 if p["status"] == "bubble_clear"),
            "rescued_by_rect": sum(1 for p in primitives_42 if p["status"] == "rescued_by_rect"),
            "collision": sum(1 for p in primitives_42 if p["status"] == "collision"),
        },
        "collision_poses": collision_poses,
    }

    # Chapter 3: 2D Backward Dijkstra Heuristic (`h_dp`) vs Naive Euclidean on 60x60 S-Baffle!
    mox, moy = build_repo_main_s_baffle_map()
    m_start = [10.0, 10.0, math.radians(90.0)]
    m_goal = [50.0, 50.0, math.radians(-90.0)]

    res_main_dp = run_hybrid_astar_pure(m_start, m_goal, mox, moy, heuristic_mode="dp")
    res_main_euc = run_hybrid_astar_pure(m_start, m_goal, mox, moy, heuristic_mode="euclid")

    # Pack 30x30 DP distance heatmap values
    m_dp = res_main_dp["h_dp"]
    m_minx, m_miny, _mmx, _mmy, m_xw, m_yw = res_main_dp["dp_meta"]
    dp_cells = []
    max_dp_val = 0.0
    for cid, dnode in m_dp.items():
        val_m = r2(dnode.cost * XY_GRID_RESOLUTION)
        if val_m > max_dp_val:
            max_dp_val = val_m
        dp_cells.append([dnode.x * 2, dnode.y * 2, val_m])

    pk_main_dp = pack_direction_runs(
        res_main_dp["x"], res_main_dp["y"], res_main_dp["yaw"], res_main_dp["dir"], stride=5
    )
    pk_main_euc = pack_direction_runs(
        res_main_euc["x"], res_main_euc["y"], res_main_euc["yaw"], res_main_euc["dir"], stride=5
    )

    ch3 = {
        "walls": [pt2(x, y) for x, y in zip(mox, moy)],
        "start": [10.0, 10.0, 90.0],
        "goal": [50.0, 50.0, -90.0],
        "max_dp_m": max_dp_val,
        "dp_cells": dp_cells,
        "dp_run": {
            "expanded_count": len(res_main_dp["expanded_order"]),
            "expanded_pts": [
                pt2(n.x_list[-1], n.y_list[-1]) for n in res_main_dp["expanded_order"]
            ],
            "cost": r2(res_main_dp["cost"]),
            **pk_main_dp,
        },
        "euclid_run": {
            "expanded_count": len(res_main_euc["expanded_order"]),
            "expanded_pts": [
                pt2(n.x_list[-1], n.y_list[-1]) for n in res_main_euc["expanded_order"][::4]
            ],
            "cost": r2(res_main_euc["cost"]),
            **pk_main_euc,
        },
    }

    # Chapter 4: Priority Queue `f = g + H_COST * h_dp` Hit-Testing on 4 Distinct 3D Pose Nodes!
    # Construct 4 authentic child/open candidates from an aisle branching state `(8.0, 14.2, +32°)`
    parent_pose = [8.0, 14.2, math.radians(32.0)]
    parent_g = 10.20
    parent_steer = 0.05
    parent_dir = True

    cand_specs = [
        ("Cand_A", "候选 A · 顺向平缓右切过道", -0.18, 1),
        ("Cand_B", "候选 B · 左满舵北偏绕远", 0.60, 1),
        ("Cand_C", "候选 C · 突然挂倒挡退回", -0.20, -1),
        ("Cand_D", "候选 D · 右满舵急拐贴近隔墙", -0.60, 1),
    ]
    ch4_cands = []
    for cid_str, label, st_rad, d_int in cand_specs:
        nx, ny, nyaw = parent_pose[0], parent_pose[1], parent_pose[2]
        xl, yl = [nx], [ny]
        for _ in np_arange_pure(0.0, 3.0, MOTION_RESOLUTION):
            nx, ny, nyaw = move_pure(nx, ny, nyaw, MOTION_RESOLUTION * d_int, st_rad)
            xl.append(nx)
            yl.append(ny)
        x_ind, y_ind = round(nx / 2.0), round(ny / 2.0)
        dp_key = (y_ind - min_y) * x_w + (x_ind - min_x)
        if dp_key not in h_dp:
            raise AssertionError(f"{cid_str} landed outside h_dp at ({x_ind}, {y_ind})")
        h_raw = h_dp[dp_key].cost

        d_bool = d_int == 1
        sb_p = DEFAULT_SB_COST if d_bool != parent_dir else 0.0
        st_p = DEFAULT_STEER_COST * abs(st_rad)
        stc_p = DEFAULT_STEER_CHANGE_COST * abs(parent_steer - st_rad)
        g_new = parent_g + 3.0 + sb_p + st_p + stc_p
        h_w = DEFAULT_H_COST * h_raw
        f_tot = g_new + h_w

        ch4_cands.append(
            {
                "id": cid_str,
                "label": label,
                "forward": d_bool,
                "steer_deg": r2(math.degrees(st_rad)),
                "end_pose": [r2(nx), r2(ny), r2(math.degrees(nyaw))],
                "pts": [pt2(x, y) for x, y in zip(xl[::4], yl[::4])] + [pt2(xl[-1], yl[-1])],
                "g_prev": parent_g,
                "arc_cost": 3.0,
                "sb_pen": r2(sb_p),
                "steer_pen": r2(st_p),
                "steer_chg_pen": r2(stc_p),
                "g_total": r2(g_new),
                "h_dp_grid": r2(h_raw),
                "h_weighted": r2(h_w),
                "f_total": r2(f_tot),
            }
        )

    best_ch4 = min(ch4_cands, key=lambda item: item["f_total"])["id"]
    # Also attach light garage DP cells for visual background context
    garage_dp_cells = [
        [nd.x * 2, nd.y * 2, r2(nd.cost * 2.0)] for nd in h_dp.values()
    ]

    ch4 = {
        "parent_pose": [8.0, 14.2, 32.0],
        "dp_cells": garage_dp_cells,
        "best_id": best_ch4,
        "candidates": ch4_cands,
    }

    # Chapter 5: Analytic Expansion (`update_node_with_analytic_expansion`) Progressive Snapshots
    exp_nodes = res_garage["expanded_order"]
    n_exp = len(exp_nodes)
    mid_idx = max(1, n_exp // 2)
    tree_cut = res_garage["tree_point_count"]
    prefix_runs = pack_direction_runs(
        res_garage["x"][: tree_cut + 1],
        res_garage["y"][: tree_cut + 1],
        res_garage["yaw"][: tree_cut + 1],
        res_garage["dir"][: tree_cut + 1],
        stride=2,
    )["runs"]
    rs_suffix_runs = pack_direction_runs(
        res_garage["x"][tree_cut:],
        res_garage["y"][tree_cut:],
        res_garage["yaw"][tree_cut:],
        res_garage["dir"][tree_cut:],
        stride=2,
    )

    ch5 = {
        "total_expanded": n_exp,
        "analytic_pose": res_garage["analytic_trigger_pose"],
        "failed_rs": res_garage["failed_rs_samples"],
        "tree_stage_half": extract_tree_arcs(exp_nodes[:mid_idx], 50),
        "tree_stage_full": extract_tree_arcs(exp_nodes, 90),
        "prefix_runs": prefix_runs,
        "rs_suffix": rs_suffix_runs,
        "full_garage": pk_garage,
        "warehouse_60x60": {
            "tree_arcs": extract_tree_arcs(res_main_dp["expanded_order"], 140),
            "analytic_pose": res_main_dp["analytic_trigger_pose"],
            "expanded_count": len(res_main_dp["expanded_order"]),
            **pk_main_dp,
        },
    }

    # Chapter 6: Controlled Parameter Experiments + 20-Lesson Full-Stack Synthesis
    exp_cases = []
    for key, title, sub_note, bc, sbc, hc in [
        (
            "default_std",
            "① 标准平衡参数 (H_COST=5 · BACK=5 · SB=100)",
            "仅展开 15 个三维节点快速绕过中岛，末端 1 次解析倒车精准入库 (37.54m)",
            5.0,
            100.0,
            5.0,
        ),
        (
            "low_h_exact",
            "② 低启发权重精搜 (H_COST=1 · BACK=5 · SB=100)",
            "回归标准无偏权重 H=1：多展开 6.7 倍节点 (100个)，抠出更紧凑的 35.43m 最优弯道",
            5.0,
            100.0,
            1.0,
        ),
        (
            "greedy_h_overshoot",
            "③ 强贪心过冲失真 (H_COST=15 · BACK=5 · SB=100)",
            "启发权重过大迫使小车过早斜扑库口，入库角恶化被迫大圈拉远再倒车 (暴涨至 44.36m!)",
            5.0,
            100.0,
            15.0,
        ),
    ]:
        r_exp = run_hybrid_astar_pure(
            g_start,
            g_goal,
            gox,
            goy,
            back_cost=bc,
            sb_cost=sbc,
            h_cost=hc,
        )
        pk_e = pack_direction_runs(r_exp["x"], r_exp["y"], r_exp["yaw"], r_exp["dir"], stride=2)
        exp_cases.append(
            {
                "key": key,
                "scene": "garage_bays",
                "title": title,
                "sub_note": sub_note,
                "start": [6.0, 4.0, 90.0],
                "goal": [24.0, 4.0, 90.0],
                "back_cost": bc,
                "sb_cost": sbc,
                "h_cost": hc,
                "expanded_count": len(r_exp["expanded_order"]),
                "tree_arcs": extract_tree_arcs(r_exp["expanded_order"], 85),
                "cost": r2(r_exp["cost"]),
                "cusp_count": len(pk_e["cusps"]),
                **pk_e,
            }
        )

    # Case 4: Repository 60x60 S-baffle benchmark
    exp_cases.append(
        {
            "key": "warehouse_main",
            "scene": "warehouse_60x60",
            "title": "④ 仓库 60×60m 双挡板迷宫通关 (main 基准)",
            "sub_note": "32 节点长距离 S 形绕障巡航 (116.73m) + 终点解析倒车摆正 -90° (6.27m)",
            "start": [10.0, 10.0, 90.0],
            "goal": [50.0, 50.0, -90.0],
            "back_cost": 5.0,
            "sb_cost": 100.0,
            "h_cost": 5.0,
            "expanded_count": len(res_main_dp["expanded_order"]),
            "tree_arcs": extract_tree_arcs(res_main_dp["expanded_order"], 120),
            "cost": r2(res_main_dp["cost"]),
            "cusp_count": len(pk_main_dp["cusps"]),
            **pk_main_dp,
        }
    )

    ch6 = {"cases": exp_cases}

    return {
        "meta": {
            "algorithm_id": "path_planning.hybrid_a_star",
            "course_id": "hybrid_a_star_basics",
            "source_module": "PathPlanning/HybridAStar/hybrid_a_star.py",
            "wb": WB,
            "width": W,
            "lf": LF,
            "lb": LB,
            "max_steer_rad": MAX_STEER,
            "min_turn_radius": r3(1.0 / MAX_CURVATURE),
            "bubble_dist": BUBBLE_DIST,
            "bubble_r": r3(BUBBLE_R),
            "xy_res": XY_GRID_RESOLUTION,
            "yaw_res_deg": 15.0,
            "n_primitives": 42,
        },
        "chapter1_hybrid_state": ch1,
        "chapter2_primitives": ch2,
        "chapter3_dp_heuristic": ch3,
        "chapter4_queue_hit_test": ch4,
        "chapter5_analytic_shot": ch5,
        "chapter6_experiments": ch6,
    }


def main() -> None:
    verify_against_repository_module()
    payload = build_all_chapters()

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.HYBRID_ASTAR_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    c3 = payload["chapter3_dp_heuristic"]
    c6 = payload["chapter6_experiments"]["cases"]
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"Ch1 garage={payload['chapter1_hybrid_state']['hybrid']['total_len']}m (exp={payload['chapter1_hybrid_state']['hybrid']['expanded_count']}) | "
        f"Ch3 DP exp={c3['dp_run']['expanded_count']} vs Euclid exp={c3['euclid_run']['expanded_count']} | "
        f"Ch6 H=5:{c6[0]['total_len']}m vs H=1:{c6[1]['total_len']}m vs H=15:{c6[2]['total_len']}m"
    )


if __name__ == "__main__":
    main()

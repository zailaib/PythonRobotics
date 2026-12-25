#!/usr/bin/env python3
"""Precompute deterministic teaching data for the Reeds-Shepp Path Planning wireframe.

All 12 canonical base path solvers (`left_straight_left` through
`left_x_right90_straight_left90_x_right`), 4-fold symmetry group expansion
(`Identity`, `timeflip`, `reflect`, `timeflip + reflect`), deduplication (`set_path`),
signed arc/line interpolation (`interpolate`, `generate_local_course`), and shortest
path selection (`reeds_shepp_path_planning`) strictly mirror:
  - PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py
  - utils/angle.py
and are verified (< 1e-12) against the repository module across 12 test scenarios.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys
import types


def r3(v: float) -> float:
    return round(float(v), 3)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def pi_2_pi_pure(x: float) -> float:
    """Exact mirror of utils.angle.angle_mod(x) -> [-pi, pi)."""
    return (x + math.pi) % (2.0 * math.pi) - math.pi


def mod2pi_pure(x: float) -> float:
    """Exact mirror of reeds_shepp_path_planning.mod2pi (C++ fmod into [-pi, pi])."""
    v = math.fmod(x, math.copysign(2.0 * math.pi, x))
    if v < -math.pi:
        v += 2.0 * math.pi
    elif v > math.pi:
        v -= 2.0 * math.pi
    return v


def polar_pure(x: float, y: float) -> tuple[float, float]:
    return math.hypot(x, y), math.atan2(y, x)


@dataclass
class RSPathPure:
    lengths: list[float] = field(default_factory=list)
    ctypes: list[str] = field(default_factory=list)
    L: float = 0.0
    x: list[float] = field(default_factory=list)
    y: list[float] = field(default_factory=list)
    yaw: list[float] = field(default_factory=list)
    directions: list[int] = field(default_factory=list)
    seg_breaks: list[int] = field(default_factory=list)
    family: str = ""


# ---------- 12 Canonical Reeds-Shepp Base Functions ----------


def left_straight_left(x: float, y: float, phi: float):
    u, t = polar_pure(x - math.sin(phi), y - 1.0 + math.cos(phi))
    if 0.0 <= t <= math.pi:
        v = mod2pi_pure(phi - t)
        if 0.0 <= v <= math.pi:
            return True, [t, u, v], ["L", "S", "L"]
    return False, [], []


def left_straight_right(x: float, y: float, phi: float):
    u1, t1 = polar_pure(x + math.sin(phi), y - 1.0 - math.cos(phi))
    u1_sq = u1**2
    if u1_sq >= 4.0:
        u = math.sqrt(u1_sq - 4.0)
        theta = math.atan2(2.0, u)
        t = mod2pi_pure(t1 + theta)
        v = mod2pi_pure(t - phi)
        if t >= 0.0 and v >= 0.0:
            return True, [t, u, v], ["L", "S", "R"]
    return False, [], []


def left_x_right_x_left(x: float, y: float, phi: float):
    zeta = x - math.sin(phi)
    eeta = y - 1.0 + math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 <= 4.0:
        a_ang = math.acos(0.25 * u1)
        t = mod2pi_pure(a_ang + theta + math.pi / 2.0)
        u = mod2pi_pure(math.pi - 2.0 * a_ang)
        v = mod2pi_pure(phi - t - u)
        return True, [t, -u, v], ["L", "R", "L"]
    return False, [], []


def left_x_right_left(x: float, y: float, phi: float):
    zeta = x - math.sin(phi)
    eeta = y - 1.0 + math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 <= 4.0:
        a_ang = math.acos(0.25 * u1)
        t = mod2pi_pure(a_ang + theta + math.pi / 2.0)
        u = mod2pi_pure(math.pi - 2.0 * a_ang)
        v = mod2pi_pure(-phi + t + u)
        return True, [t, -u, -v], ["L", "R", "L"]
    return False, [], []


def left_right_x_left(x: float, y: float, phi: float):
    zeta = x - math.sin(phi)
    eeta = y - 1.0 + math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 <= 4.0:
        u = math.acos(1.0 - u1**2 * 0.125)
        a_ang = math.asin(2.0 * math.sin(u) / u1) if u1 > 1e-12 else 0.0
        t = mod2pi_pure(-a_ang + theta + math.pi / 2.0)
        v = mod2pi_pure(t - u - phi)
        return True, [t, u, -v], ["L", "R", "L"]
    return False, [], []


def left_right_x_left_right(x: float, y: float, phi: float):
    zeta = x + math.sin(phi)
    eeta = y - 1.0 - math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 <= 2.0:
        a_ang = math.acos((u1 + 2.0) * 0.25)
        t = mod2pi_pure(theta + a_ang + math.pi / 2.0)
        u = mod2pi_pure(a_ang)
        v = mod2pi_pure(phi - t + 2.0 * u)
        if t >= 0.0 and u >= 0.0 and v >= 0.0:
            return True, [t, u, -u, -v], ["L", "R", "L", "R"]
    return False, [], []


def left_x_right_left_x_right(x: float, y: float, phi: float):
    zeta = x + math.sin(phi)
    eeta = y - 1.0 - math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    u2 = (20.0 - u1**2) / 16.0
    if 0.0 <= u2 <= 1.0:
        u = math.acos(u2)
        a_ang = math.asin(2.0 * math.sin(u) / u1) if u1 > 1e-12 else 0.0
        t = mod2pi_pure(theta + a_ang + math.pi / 2.0)
        v = mod2pi_pure(t - phi)
        if t >= 0.0 and v >= 0.0:
            return True, [t, -u, -u, v], ["L", "R", "L", "R"]
    return False, [], []


def left_x_right90_straight_left(x: float, y: float, phi: float):
    zeta = x - math.sin(phi)
    eeta = y - 1.0 + math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 >= 2.0:
        u = math.sqrt(u1**2 - 4.0) - 2.0
        a_ang = math.atan2(2.0, math.sqrt(u1**2 - 4.0))
        t = mod2pi_pure(theta + a_ang + math.pi / 2.0)
        v = mod2pi_pure(t - phi + math.pi / 2.0)
        if t >= 0.0 and v >= 0.0:
            return True, [t, -math.pi / 2.0, -u, -v], ["L", "R", "S", "L"]
    return False, [], []


def left_straight_right90_x_left(x: float, y: float, phi: float):
    zeta = x - math.sin(phi)
    eeta = y - 1.0 + math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 >= 2.0:
        u = math.sqrt(u1**2 - 4.0) - 2.0
        a_ang = math.atan2(math.sqrt(u1**2 - 4.0), 2.0)
        t = mod2pi_pure(theta - a_ang + math.pi / 2.0)
        v = mod2pi_pure(t - phi - math.pi / 2.0)
        if t >= 0.0 and v >= 0.0:
            return True, [t, u, math.pi / 2.0, -v], ["L", "S", "R", "L"]
    return False, [], []


def left_x_right90_straight_right(x: float, y: float, phi: float):
    zeta = x + math.sin(phi)
    eeta = y - 1.0 - math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 >= 2.0:
        t = mod2pi_pure(theta + math.pi / 2.0)
        u = u1 - 2.0
        v = mod2pi_pure(phi - t - math.pi / 2.0)
        if t >= 0.0 and v >= 0.0:
            return True, [t, -math.pi / 2.0, -u, -v], ["L", "R", "S", "R"]
    return False, [], []


def left_straight_left90_x_right(x: float, y: float, phi: float):
    zeta = x + math.sin(phi)
    eeta = y - 1.0 - math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 >= 2.0:
        t = mod2pi_pure(theta)
        u = u1 - 2.0
        v = mod2pi_pure(phi - t - math.pi / 2.0)
        if t >= 0.0 and v >= 0.0:
            return True, [t, u, math.pi / 2.0, -v], ["L", "S", "L", "R"]
    return False, [], []


def left_x_right90_straight_left90_x_right(x: float, y: float, phi: float):
    zeta = x + math.sin(phi)
    eeta = y - 1.0 - math.cos(phi)
    u1, theta = polar_pure(zeta, eeta)
    if u1 >= 4.0:
        u = math.sqrt(u1**2 - 4.0) - 4.0
        a_ang = math.atan2(2.0, math.sqrt(u1**2 - 4.0))
        t = mod2pi_pure(theta + a_ang + math.pi / 2.0)
        v = mod2pi_pure(t - phi)
        if t >= 0.0 and v >= 0.0:
            return (
                True,
                [t, -math.pi / 2.0, -u, -math.pi / 2.0, v],
                ["L", "R", "S", "L", "R"],
            )
    return False, [], []


BASE_SOLVERS = [
    ("CSC", "left_straight_left", left_straight_left),
    ("CSC", "left_straight_right", left_straight_right),
    ("CCC", "left_x_right_x_left", left_x_right_x_left),
    ("CCC", "left_x_right_left", left_x_right_left),
    ("CCC", "left_right_x_left", left_right_x_left),
    ("CCCC", "left_right_x_left_right", left_right_x_left_right),
    ("CCCC", "left_x_right_left_x_right", left_x_right_left_x_right),
    ("CCSC", "left_x_right90_straight_left", left_x_right90_straight_left),
    ("CCSC", "left_x_right90_straight_right", left_x_right90_straight_right),
    ("CSCC", "left_straight_right90_x_left", left_straight_right90_x_left),
    ("CSCC", "left_straight_left90_x_right", left_straight_left90_x_right),
    ("CCSCC", "left_x_right90_straight_left90_x_right", left_x_right90_straight_left90_x_right),
]


def timeflip_pure(travel_distances: list[float]) -> list[float]:
    return [-x for x in travel_distances]


def reflect_pure(steering_directions: list[str]) -> list[str]:
    return [
        "R" if d == "L" else ("L" if d == "R" else "S")
        for d in steering_directions
    ]


def set_path_pure(
    paths: list[RSPathPure],
    lengths: list[float],
    ctypes: list[str],
    step_size: float,
    family: str = "",
) -> list[RSPathPure]:
    path = RSPathPure(
        lengths=list(lengths),
        ctypes=list(ctypes),
        L=sum(abs(v) for v in lengths),
        family=family,
    )
    for i_path in paths:
        type_is_same = i_path.ctypes == path.ctypes
        length_is_close = (sum(abs(v) for v in i_path.lengths) - path.L) <= step_size
        if type_is_same and length_is_close:
            return paths
    if path.L <= step_size:
        return paths
    paths.append(path)
    return paths


def generate_path_pure(
    q0: list[float], q1: list[float], max_curvature: float, step_size: float
) -> list[RSPathPure]:
    dx = q1[0] - q0[0]
    dy = q1[1] - q0[1]
    dth = q1[2] - q0[2]
    c = math.cos(q0[2])
    s = math.sin(q0[2])
    x = (c * dx + s * dy) * max_curvature
    y = (-s * dx + c * dy) * max_curvature
    norm_step = step_size * max_curvature

    paths: list[RSPathPure] = []
    for fam, _fname, path_func in BASE_SOLVERS:
        for qx, qy, qphi, do_tf, do_rf in [
            (x, y, dth, False, False),
            (-x, y, -dth, True, False),
            (x, -y, -dth, False, True),
            (-x, -y, dth, True, True),
        ]:
            flag, travel_distances, steering_dirns = path_func(qx, qy, qphi)
            if not flag:
                continue
            tot = sum(abs(d) for d in travel_distances)
            for distance in travel_distances:
                if 0.1 * tot < abs(distance) < norm_step:
                    return []
            if do_tf:
                travel_distances = timeflip_pure(travel_distances)
            if do_rf:
                steering_dirns = reflect_pure(steering_dirns)
            paths = set_path_pure(paths, travel_distances, steering_dirns, norm_step, fam)

    return paths


def calc_interpolate_dists_list_pure(
    lengths: list[float], step_size: float
) -> list[list[float]]:
    out = []
    for length in lengths:
        d_dist = step_size if length >= 0.0 else -step_size
        dists: list[float] = []
        cur = 0.0
        # Exact mirror of np.arange(0.0, length, d_dist) + append(length)
        if d_dist > 0.0:
            while cur < length - 1e-15:
                dists.append(cur)
                cur += d_dist
        else:
            while cur > length + 1e-15:
                dists.append(cur)
                cur += d_dist
        dists.append(float(length))
        out.append(dists)
    return out


def interpolate_pure(
    dist: float,
    length: float,
    mode: str,
    max_curvature: float,
    origin_x: float,
    origin_y: float,
    origin_yaw: float,
) -> tuple[float, float, float, int]:
    if mode == "S":
        x = origin_x + dist / max_curvature * math.cos(origin_yaw)
        y = origin_y + dist / max_curvature * math.sin(origin_yaw)
        yaw = origin_yaw
    else:
        ldx = math.sin(dist) / max_curvature
        if mode == "L":
            ldy = (1.0 - math.cos(dist)) / max_curvature
            yaw = origin_yaw + dist
        else:
            ldy = (1.0 - math.cos(dist)) / -max_curvature
            yaw = origin_yaw - dist
        gdx = math.cos(-origin_yaw) * ldx + math.sin(-origin_yaw) * ldy
        gdy = -math.sin(-origin_yaw) * ldx + math.cos(-origin_yaw) * ldy
        x = origin_x + gdx
        y = origin_y + gdy

    return x, y, yaw, (1 if length > 0.0 else -1)


def generate_local_course_pure(
    lengths: list[float],
    modes: list[str],
    max_curvature: float,
    step_size: float,
) -> tuple[list[float], list[float], list[float], list[int], list[int]]:
    interp_lists = calc_interpolate_dists_list_pure(lengths, step_size * max_curvature)
    origin_x, origin_y, origin_yaw = 0.0, 0.0, 0.0
    xs: list[float] = []
    ys: list[float] = []
    yaws: list[float] = []
    directions: list[int] = []
    seg_breaks: list[int] = [0]

    for interp_dists, mode, length in zip(interp_lists, modes, lengths):
        for dist in interp_dists:
            x, y, yaw, direction = interpolate_pure(
                dist, length, mode, max_curvature, origin_x, origin_y, origin_yaw
            )
            xs.append(x)
            ys.append(y)
            yaws.append(yaw)
            directions.append(direction)
        origin_x = xs[-1]
        origin_y = ys[-1]
        origin_yaw = yaws[-1]
        seg_breaks.append(len(xs) - 1)

    return xs, ys, yaws, directions, seg_breaks


def calc_paths_pure(
    sx: float,
    sy: float,
    syaw: float,
    gx: float,
    gy: float,
    gyaw: float,
    maxc: float,
    step_size: float = 0.2,
) -> list[RSPathPure]:
    q0 = [sx, sy, syaw]
    q1 = [gx, gy, gyaw]
    paths = generate_path_pure(q0, q1, maxc, step_size)
    for path in paths:
        xs, ys, yaws, directions, seg_breaks = generate_local_course_pure(
            path.lengths, path.ctypes, maxc, step_size
        )
        path.x = [
            math.cos(-q0[2]) * ix + math.sin(-q0[2]) * iy + q0[0]
            for ix, iy in zip(xs, ys)
        ]
        path.y = [
            -math.sin(-q0[2]) * ix + math.cos(-q0[2]) * iy + q0[1]
            for ix, iy in zip(xs, ys)
        ]
        path.yaw = [pi_2_pi_pure(yaw + q0[2]) for yaw in yaws]
        path.directions = directions
        path.lengths = [length / maxc for length in path.lengths]
        path.L = path.L / maxc
        path.seg_breaks = seg_breaks
    return paths


def reeds_shepp_path_planning_pure(
    sx: float,
    sy: float,
    syaw: float,
    gx: float,
    gy: float,
    gyaw: float,
    maxc: float,
    step_size: float = 0.2,
):
    paths = calc_paths_pure(sx, sy, syaw, gx, gy, gyaw, maxc, step_size)
    if not paths:
        return None, None, None, None, None
    b_path = min(paths, key=lambda p: abs(p.L))
    return b_path.x, b_path.y, b_path.yaw, b_path.ctypes, b_path.lengths


# ---------- Minimal Forward-Only Dubins Baseline for Direct Contrast ----------


def _dubins_mod2pi(th: float) -> float:
    return th % (2.0 * math.pi)


def plan_dubins_baseline(
    sx: float, sy: float, syaw: float, gx: float, gy: float, gyaw: float, maxc: float, step: float = 0.15
) -> dict:
    dx, dy = gx - sx, gy - sy
    lx = math.cos(syaw) * dx + math.sin(syaw) * dy
    ly = -math.sin(syaw) * dx + math.cos(syaw) * dy
    lyaw = gyaw - syaw
    d = math.hypot(lx, ly) * maxc
    theta = _dubins_mod2pi(math.atan2(ly, lx))
    alpha = _dubins_mod2pi(-theta)
    beta = _dubins_mod2pi(lyaw - theta)
    sa, sb, ca, cb, cab = (
        math.sin(alpha),
        math.sin(beta),
        math.cos(alpha),
        math.cos(beta),
        math.cos(alpha - beta),
    )

    cands = []
    # LSL
    p2 = 2.0 + d**2 - 2.0 * cab + 2.0 * d * (sa - sb)
    if p2 >= 0.0:
        tmp = math.atan2(cb - ca, d + sa - sb)
        cands.append(([_dubins_mod2pi(-alpha + tmp), math.sqrt(p2), _dubins_mod2pi(beta - tmp)], ["L", "S", "L"]))
    # RSR
    p2 = 2.0 + d**2 - 2.0 * cab + 2.0 * d * (sb - sa)
    if p2 >= 0.0:
        tmp = math.atan2(ca - cb, d - sa + sb)
        cands.append(([_dubins_mod2pi(alpha - tmp), math.sqrt(p2), _dubins_mod2pi(-beta + tmp)], ["R", "S", "R"]))
    # LSR
    p2 = -2.0 + d**2 + 2.0 * cab + 2.0 * d * (sa + sb)
    if p2 >= 0.0:
        d1 = math.sqrt(p2)
        tmp = math.atan2(-ca - cb, d + sa + sb) - math.atan2(-2.0, d1)
        cands.append(([_dubins_mod2pi(-alpha + tmp), d1, _dubins_mod2pi(-_dubins_mod2pi(beta) + tmp)], ["L", "S", "R"]))
    # RSL
    p2 = d**2 - 2.0 + 2.0 * cab - 2.0 * d * (sa + sb)
    if p2 >= 0.0:
        d1 = math.sqrt(p2)
        tmp = math.atan2(ca + cb, d - sa - sb) - math.atan2(2.0, d1)
        cands.append(([_dubins_mod2pi(alpha - tmp), d1, _dubins_mod2pi(beta - tmp)], ["R", "S", "L"]))
    # RLR
    tmp = (6.0 - d**2 + 2.0 * cab + 2.0 * d * (sa - sb)) / 8.0
    if abs(tmp) <= 1.0:
        d2 = _dubins_mod2pi(2.0 * math.pi - math.acos(tmp))
        d1 = _dubins_mod2pi(alpha - math.atan2(ca - cb, d - sa + sb) + d2 / 2.0)
        d3 = _dubins_mod2pi(alpha - beta - d1 + d2)
        cands.append(([d1, d2, d3], ["R", "L", "R"]))
    # LRL
    tmp = (6.0 - d**2 + 2.0 * cab + 2.0 * d * (-sa + sb)) / 8.0
    if abs(tmp) <= 1.0:
        d2 = _dubins_mod2pi(2.0 * math.pi - math.acos(tmp))
        d1 = _dubins_mod2pi(-alpha - math.atan2(ca - cb, d + sa - sb) + d2 / 2.0)
        d3 = _dubins_mod2pi(_dubins_mod2pi(beta) - alpha - d1 + _dubins_mod2pi(d2))
        cands.append(([d1, d2, d3], ["L", "R", "L"]))

    best_lens, best_modes = min(cands, key=lambda item: sum(item[0]))
    xs, ys, _yaws, _dirs, _brks = generate_local_course_pure(best_lens, best_modes, maxc, step)
    gx_list = [math.cos(-syaw) * ix + math.sin(-syaw) * iy + sx for ix, iy in zip(xs, ys)]
    gy_list = [-math.sin(-syaw) * ix + math.cos(-syaw) * iy + sy for ix, iy in zip(xs, ys)]
    return {
        "word": "".join(best_modes),
        "total_len": r3(sum(best_lens) / maxc),
        "lengths": [r3(v / maxc) for v in best_lens],
        "pts": [pt3(px, py) for px, py in zip(gx_list, gy_list)],
    }


# ---------- Verification Against Actual Repository Module ----------


def verify_against_repository_module() -> None:
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class MiniArr(list):
        def flatten(self):
            return self

        def item(self):
            return self[0]

        def __add__(self, o):
            return MiniArr([x + o for x in self])

        def __sub__(self, o):
            return MiniArr([x - o for x in self])

        def __mod__(self, o):
            return MiniArr([x % o for x in self])

    def np_arange(start: float, stop: float, step: float) -> list[float]:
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

    np_stub = types.ModuleType("numpy")
    np_stub.pi = math.pi
    np_stub.deg2rad = math.radians
    np_stub.rad2deg = math.degrees
    np_stub.copysign = math.copysign
    np_stub.mod = lambda a, b: math.fmod(a, b)
    np_stub.abs = lambda xs: [abs(x) for x in xs] if isinstance(xs, list) else abs(xs)
    np_stub.asarray = lambda x: MiniArr([float(x)])
    np_stub.arange = np_arange
    np_stub.append = lambda arr, v: list(arr) + [float(v)]

    scipy_mod = types.ModuleType("scipy")
    scipy_sp = types.ModuleType("scipy.spatial")
    scipy_tr = types.ModuleType("scipy.spatial.transform")
    scipy_tr.Rotation = object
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
        from PathPlanning.ReedsSheppPath import reeds_shepp_path_planning as repo_rs

        test_cases = [
            # 1. Repository main() benchmark
            (-1.0, -4.0, math.radians(-20.0), 5.0, 5.0, math.radians(25.0), 0.1, 0.05),
            # 2. Straight reverse 1.0 m
            (0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.05),
            # 3. Parallel parking lateral shift (CCCC)
            (0.0, 0.0, 0.0, 0.0, 1.5, 0.0, 1.0, 0.05),
            # 4. In-place 180 deg K-turn (CCC L|R|L)
            (0.0, 0.0, 0.0, 0.0, 0.0, math.pi, 1.0, 0.05),
            # 5. Perpendicular bay transfer (CCSCC 5-seg & CCSC 4-seg)
            (0.0, 0.0, math.pi / 2.0, 4.5, 0.0, math.pi / 2.0, 1.0, 0.05),
            # 6. Diverse random-like poses across all quadrants & curvatures
            (-3.2, 2.4, -1.1, 4.1, -1.8, 2.2, 0.45, 0.1),
            (2.5, -1.2, 0.8, -2.0, 3.3, -2.5, 0.75, 0.08),
            (0.0, 0.0, 1.2, 1.4, -0.5, -1.4, 1.0, 0.05),
            (-4.5, 3.5, 0.0, 0.0, 0.0, math.pi / 2.0, 0.5, 0.1),
            (1.0, 1.0, math.radians(45.0), -3.0, -3.0, math.radians(-45.0), 1.0, 0.1),
            (0.6, 0.35, 0.0, 0.0, 0.0, math.radians(-135.0), 1.0, 0.05),
            (3.0, 2.0, -0.4, 0.5, 2.2, -0.35, 0.8, 0.05),
        ]

        max_diff = 0.0
        for sx, sy, syaw, gx, gy, gyaw, maxc, step in test_cases:
            rx, ry, ryaw, rmode, rlen = repo_rs.reeds_shepp_path_planning(
                sx, sy, syaw, gx, gy, gyaw, maxc, step
            )
            px, py, pyaw, pmode, plen = reeds_shepp_path_planning_pure(
                sx, sy, syaw, gx, gy, gyaw, maxc, step
            )
            if list(rmode) != list(pmode):
                raise AssertionError(f"Mode mismatch: {rmode} vs {pmode}")
            diff = max(
                max(abs(a - b) for a, b in zip(rx, px)),
                max(abs(a - b) for a, b in zip(ry, py)),
                max(abs(a - b) for a, b in zip(ryaw, pyaw)),
                max(abs(a - b) for a, b in zip(rlen, plen)),
            )
            # Also verify candidate count & lengths in calc_paths!
            rcands = repo_rs.calc_paths(sx, sy, syaw, gx, gy, gyaw, maxc, step)
            pcands = calc_paths_pure(sx, sy, syaw, gx, gy, gyaw, maxc, step)
            if len(rcands) != len(pcands):
                raise AssertionError(f"Candidate count mismatch: {len(rcands)} vs {len(pcands)}")
            for rc, pc in zip(rcands, pcands):
                diff = max(diff, abs(rc.L - pc.L))
            max_diff = max(max_diff, diff)

        if max_diff > 1e-12:
            raise AssertionError(f"Reeds-Shepp mismatch vs repo module: {max_diff}")
        print(f"[VERIFY] All 12 Reeds-Shepp test cases & candidate sets max_diff = {max_diff:.3e}")
    finally:
        for k, orig in saved.items():
            if orig is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = orig


# ---------- Helpers for Packing Path Segments & Gear-Shift Cusps ----------


def format_signed_word(ctypes: list[str], lengths: list[float]) -> str:
    """Format e.g. ['R','L','R'], [-5.2, 8.5, 5.9] -> 'R⁻ | L⁺ R⁺'."""
    parts: list[str] = []
    non_zero = [(c, d) for c, d in zip(ctypes, lengths) if abs(d) > 1e-4]
    if not non_zero:
        non_zero = list(zip(ctypes, lengths))
    for i, (c, d) in enumerate(non_zero):
        sup = "⁺" if d >= 0.0 else "⁻"
        if i > 0 and non_zero[i - 1][1] * d < 0.0:
            parts.append("|")
        parts.append(f"{c}{sup}")
    return "".join(parts)


def format_ascii_id(ctypes: list[str], lengths: list[float]) -> str:
    return "".join(f"{c}{'+' if d >= 0.0 else '-'}" for c, d in zip(ctypes, lengths))


def pack_rs_path(path: RSPathPure) -> dict:
    segs = []
    cusps = []
    brks = path.seg_breaks
    prev_gear: int | None = None

    for i, (mode, length) in enumerate(zip(path.ctypes, path.lengths)):
        if abs(length) <= 1e-5:
            continue
        i0, i1 = brks[i], brks[i + 1]
        gear = 1 if length >= 0.0 else -1
        pts = [pt3(path.x[k], path.y[k]) for k in range(i0, i1 + 1)]
        if prev_gear is not None and prev_gear * gear < 0:
            cusps.append(
                [
                    r3(path.x[i0]),
                    r3(path.y[i0]),
                    r3(math.degrees(path.yaw[i0])),
                ]
            )
        prev_gear = gear
        segs.append(
            {
                "mode": mode,
                "gear": gear,
                "len": r3(length),
                "abs_len": r3(abs(length)),
                "pts": pts,
            }
        )

    fwd_len = sum(s["abs_len"] for s in segs if s["gear"] > 0)
    rev_len = sum(s["abs_len"] for s in segs if s["gear"] < 0)
    return {
        "id": format_ascii_id(path.ctypes, path.lengths),
        "word": format_signed_word(path.ctypes, path.lengths),
        "family": path.family,
        "ctypes": path.ctypes,
        "lengths": [r3(v) for v in path.lengths],
        "total_len": r3(path.L),
        "fwd_len": r3(fwd_len),
        "rev_len": r3(rev_len),
        "cusp_count": len(cusps),
        "cusps": cusps,
        "segs": segs,
    }


def tangent_circles(x: float, y: float, yaw: float, radius: float) -> dict[str, list[float]]:
    return {
        "L": pt3(x - radius * math.sin(yaw), y + radius * math.cos(yaw)),
        "R": pt3(x + radius * math.sin(yaw), y - radius * math.cos(yaw)),
    }


# ---------- Chapter Payload Builders ----------


def build_chapter1_cusps_and_reverse() -> dict:
    scenes = []

    # Scene 0: Repository main() benchmark (-1, -4, -20°) -> (5, 5, +25°), curvature = 0.1 (R=10m)
    sx0, sy0, syaw0 = -1.0, -4.0, math.radians(-20.0)
    gx0, gy0, gyaw0 = 5.0, 5.0, math.radians(25.0)
    c0 = 0.1
    paths0 = calc_paths_pure(sx0, sy0, syaw0, gx0, gy0, gyaw0, c0, step_size=0.25)
    best0 = min(paths0, key=lambda p: p.L)
    dub0 = plan_dubins_baseline(sx0, sy0, syaw0, gx0, gy0, gyaw0, c0, step=0.4)
    pk0 = pack_rs_path(best0)
    scenes.append(
        {
            "key": "repo_main",
            "title": "① 仓库默认考题 (-1,-4,-20°) → (5,5,+25°)",
            "badge": f"R=10m · 省下 {dub0['total_len'] - pk0['total_len']:.1f}m (72.5%)!",
            "start": [-1.0, -4.0, -20.0],
            "goal": [5.0, 5.0, 25.0],
            "curvature": c0,
            "radius": 10.0,
            "start_circles": tangent_circles(sx0, sy0, syaw0, 10.0),
            "rs": pk0,
            "dubins": dub0,
            "saved_pct": r3((1.0 - pk0["total_len"] / dub0["total_len"]) * 100.0),
        }
    )

    # Scene 1: Lesson 18 cliffhanger: Back 1.0 m straight behind! (0, 0, 0°) -> (-1, 0, 0°), R=1m
    sx1, sy1, syaw1 = 0.0, 0.0, 0.0
    gx1, gy1, gyaw1 = -1.0, 0.0, 0.0
    c1 = 1.0
    paths1 = calc_paths_pure(sx1, sy1, syaw1, gx1, gy1, gyaw1, c1, step_size=0.05)
    best1 = min(paths1, key=lambda p: p.L)
    dub1 = plan_dubins_baseline(sx1, sy1, syaw1, gx1, gy1, gyaw1, c1, step=0.08)
    pk1 = pack_rs_path(best1)
    scenes.append(
        {
            "key": "back_1m",
            "title": "② 破解上课悬念：正后方退 1 米 (0,0,0°) → (-1,0,0°)",
            "badge": "7.28m 大绕圈一刀缩回 1.00m 直退!",
            "start": [0.0, 0.0, 0.0],
            "goal": [-1.0, 0.0, 0.0],
            "curvature": c1,
            "radius": 1.0,
            "start_circles": tangent_circles(0.0, 0.0, 0.0, 1.0),
            "rs": pk1,
            "dubins": dub1,
            "saved_pct": r3((1.0 - pk1["total_len"] / dub1["total_len"]) * 100.0),
        }
    )

    return {"scenes": scenes}


def build_chapter2_symmetry_group() -> dict:
    """Demonstrate how ONE base formula `left_x_right_x_left` generates 4 symmetric
    Reeds-Shepp paths (`L+R-L+`, `L-R+L-`, `R+L-R+`, `R-L+R-`) all landing at (0.6, 0.35, +135°)!
    """
    gx, gy, gphi_deg = 0.6, 0.35, 135.0
    gphi = math.radians(gphi_deg)

    sym_defs = [
        (
            "identity",
            "① 原式 Identity",
            "f(x, y, φ) → 原样输出",
            (gx, gy, gphi),
            False,
            False,
        ),
        (
            "timeflip",
            "② 时间反转 timeflip",
            "f(-x, y, -φ) → 段长全取反 (-d)",
            (-gx, gy, -gphi),
            True,
            False,
        ),
        (
            "reflect",
            "③ 左右镜像 reflect",
            "f(x, -y, -φ) → 左右互换 (L↔R)",
            (gx, -gy, -gphi),
            False,
            True,
        ),
        (
            "both",
            "④ 时空双反 timeflip+reflect",
            "f(-x, -y, φ) → 既取反又互换!",
            (-gx, -gy, gphi),
            True,
            True,
        ),
    ]

    variants = []
    for key, title, formula_desc, (qx, qy, qphi), do_tf, do_rf in sym_defs:
        ok, lens, cts = left_x_right_x_left(qx, qy, qphi)
        assert ok
        if do_tf:
            lens = timeflip_pure(lens)
        if do_rf:
            cts = reflect_pure(cts)
        xs, ys, yaws, dirs, brks = generate_local_course_pure(lens, cts, 1.0, 0.04)
        p = RSPathPure(
            lengths=lens,
            ctypes=cts,
            L=sum(abs(v) for v in lens),
            x=xs,
            y=ys,
            yaw=[pi_2_pi_pure(y0) for y0 in yaws],
            directions=dirs,
            seg_breaks=brks,
            family="CCC",
        )
        pk = pack_rs_path(p)
        pk.update(
            {
                "key": key,
                "title": title,
                "formula_desc": formula_desc,
                "query_pose": [r3(qx), r3(qy), r3(math.degrees(qphi))],
            }
        )
        variants.append(pk)

    families_summary = [
        {"family": "CSC", "base_count": 2, "total_slots": 8, "pattern": "LSL, LSR", "note": "圆—直—圆公切"},
        {"family": "CCC", "base_count": 3, "total_slots": 12, "pattern": "L|R|L, L|RL, LR|L", "note": "三圆换向调头"},
        {"family": "CCCC", "base_count": 2, "total_slots": 8, "pattern": "LR|LR, L|RL|R", "note": "等中间弧揉库"},
        {"family": "CCSC", "base_count": 2, "total_slots": 8, "pattern": "L|R₉₀SL, L|R₉₀SR", "note": "首尖点接 90° 直段"},
        {"family": "CSCC", "base_count": 2, "total_slots": 8, "pattern": "LSR₉₀|L, LSL₉₀|R", "note": "直段接 90° 末尖点"},
        {"family": "CCSCC", "base_count": 1, "total_slots": 4, "pattern": "L|R₉₀SL₉₀|R", "note": "双 90° 五段封顶"},
    ]

    return {
        "base_func": "left_x_right_x_left",
        "start": [0.0, 0.0, 0.0],
        "goal": [gx, gy, gphi_deg],
        "radius": 1.0,
        "variants": variants,
        "families": families_summary,
    }


def build_chapter3_tight_maneuvers() -> dict:
    cases = []

    # Case 0: In-place 180-deg K-turn (0, 0, 0°) -> (0, 0, +180°), R = 1.0 m
    paths_k = calc_paths_pure(0.0, 0.0, 0.0, 0.0, 0.0, math.pi, 1.0, step_size=0.04)
    # Pick L+R-L+ explicitly among tied [pi/3, -pi/3, pi/3]
    best_k = next(
        p for p in sorted(paths_k, key=lambda item: item.L) if p.ctypes == ["L", "R", "L"]
    )
    dub_k = plan_dubins_baseline(0.0, 0.0, 0.0, 0.0, 0.0, math.pi, 1.0, step=0.06)
    pk_k = pack_rs_path(best_k)
    # Companion circles used: Start L-circle (0, 1), Cusp-1 R-circle, End L-circle (0, -1)!
    c1_pos = pk_k["cusps"][0]
    cusp1_r_circle = tangent_circles(c1_pos[0], c1_pos[1], math.radians(c1_pos[2]), 1.0)["R"]
    cases.append(
        {
            "key": "k_turn_180",
            "title": "① 窄巷原地 180° 三点掉头 (L⁺|R⁻|L⁺)",
            "badge": "三把 60° 满舵 = π(3.14m) 原地转过 180°!",
            "start": [0.0, 0.0, 0.0],
            "goal": [0.0, 0.0, 180.0],
            "radius": 1.0,
            "rs": pk_k,
            "dubins": dub_k,
            "circles": [
                {"center": [0.0, 1.0], "side": "L", "label": "首段左圆 (0,+1)"},
                {"center": cusp1_r_circle, "side": "R", "label": "中段倒车右圆"},
                {"center": [0.0, -1.0], "side": "L", "label": "末段左圆 (0,-1)"},
            ],
            "why_note": "右打死倒车 R⁻(-60°) 让车尾向右下退、车头继续逆时针左转 +60°！三次 +60° 累加恰好原地转满 180°！",
        }
    )

    # Case 1: Parallel Parking lateral shift (0, 0, 0°) -> (0, 1.5, 0°), R = 1.0 m
    paths_p = calc_paths_pure(0.0, 0.0, 0.0, 0.0, 1.5, 0.0, 1.0, step_size=0.04)
    best_p = min(paths_p, key=lambda item: item.L)
    dub_p = plan_dubins_baseline(0.0, 0.0, 0.0, 0.0, 1.5, 0.0, 1.0, step=0.06)
    pk_p = pack_rs_path(best_p)
    cases.append(
        {
            "key": "parallel_park",
            "title": "② 侧方平行横移 1.5m 揉库 (R⁺|L⁻R⁻|L⁺)",
            "badge": "CCCC 家族等中间弧 [-u, -u] S 形丝滑入位!",
            "start": [0.0, 0.0, 0.0],
            "goal": [0.0, 1.5, 0.0],
            "radius": 1.0,
            "rs": pk_p,
            "dubins": dub_p,
            "circles": [
                {"center": [0.0, -1.0], "side": "R", "label": "起点右圆"},
                {"center": [0.0, 2.5], "side": "L", "label": "车位左圆"},
            ],
            "why_note": "先右前探头 30° 腾出切入角 → 挂倒挡连续走等长 S 弯 L⁻(-61°) + R⁻(-61°) 横移入库 → 前进左打正 30° 完美停平！",
        }
    )

    return {"cases": cases}


def build_chapter4_ninety_degree_family() -> dict:
    """Perpendicular parking bay transfer: Bay #1 (0, 0, +90°) -> Bay #2 (4.5, 0, +90°), R=1.0m.
    Showcases 5-segment CCSCC `L+ | R-90 S- L-90 | R+` (5.952m) vs 4-seg CCSC (6.094m) vs Dubins (6.496m).
    """
    sx, sy, syaw = 0.0, 0.0, math.pi / 2.0
    gx, gy, gyaw = 4.5, 0.0, math.pi / 2.0
    paths = calc_paths_pure(sx, sy, syaw, gx, gy, gyaw, 1.0, step_size=0.04)
    paths_sorted = sorted(paths, key=lambda p: p.L)

    p_ccscc = next(p for p in paths_sorted if len(p.ctypes) == 5)
    p_ccsc = next(p for p in paths_sorted if p.ctypes == ["L", "R", "S", "L"])
    p_csc = next(p for p in paths_sorted if p.ctypes == ["R", "S", "L"])

    pk5 = pack_rs_path(p_ccscc)
    pk4 = pack_rs_path(p_ccsc)
    pk3 = pack_rs_path(p_csc)

    # Extract exact circle centers for the two -pi/2 (90 deg) segments in CCSCC!
    c1 = pk5["cusps"][0]
    c2 = pk5["cusps"][1]
    r90_center = tangent_circles(c1[0], c1[1], math.radians(c1[2]), 1.0)["R"]
    l90_center = tangent_circles(c2[0], c2[1], math.radians(c2[2]), 1.0)["L"]

    return {
        "start": [0.0, 0.0, 90.0],
        "goal": [4.5, 0.0, 90.0],
        "radius": 1.0,
        "r90_center": r90_center,
        "l90_center": l90_center,
        "candidates": [
            {
                "key": "ccscc_5",
                "label": "CCSCC 五段双直角 (冠军 ★)",
                "data": pk5,
            },
            {
                "key": "ccsc_4",
                "label": "CCSC 四段单直角",
                "data": pk4,
            },
            {
                "key": "csc_3",
                "label": "CSC 纯前向 Dubins",
                "data": pk3,
            },
        ],
    }


def build_chapter5_candidate_hit_test() -> dict:
    """Repository `main()` benchmark (-1, -4, -20°) -> (5, 5, +25°), curvature = 0.1 (R=10m).
    All 5 distinct candidates returned by `calc_paths` for direct canvas hit-testing!
    """
    sx, sy, syaw = -1.0, -4.0, math.radians(-20.0)
    gx, gy, gyaw = 5.0, 5.0, math.radians(25.0)
    maxc = 0.1
    paths = calc_paths_pure(sx, sy, syaw, gx, gy, gyaw, maxc, step_size=0.25)
    paths_sorted = sorted(paths, key=lambda p: p.L)
    dub = plan_dubins_baseline(sx, sy, syaw, gx, gy, gyaw, maxc, step=0.4)

    tip_fracs = {
        "R-L+R+": 0.50,
        "R+L-R-L+": 0.52,
        "L-R-L+": 0.48,
        "L+R+L-R-": 0.48,
        "R+L-R+": 0.44,
    }

    candidates = []
    for p in paths_sorted:
        pk = pack_rs_path(p)
        pts = [pt3(x, y) for x, y in zip(p.x, p.y)]
        frac = tip_fracs.get(pk["id"], 0.5)
        t_idx = max(1, min(len(pts) - 2, int(round(len(pts) * frac))))
        pk["trace"] = pts
        pk["tip"] = pts[t_idx]
        candidates.append(pk)

    return {
        "start": [-1.0, -4.0, -20.0],
        "goal": [5.0, 5.0, 25.0],
        "curvature": maxc,
        "radius": 10.0,
        "dubins_len": dub["total_len"],
        "dubins_pts": dub["pts"],
        "best_id": candidates[0]["id"],
        "candidates": candidates,
    }


def build_chapter6_penalties_and_hybrid_bridge() -> dict:
    """Perpendicular parking bay transfer (0, 0, +90°) -> (4.5, 0, +90°), R=1.0m:
    1-3: Show how gear-shift penalty & reverse cost weight flip the winning word
         (`L+R-S-L-R+` 2 cusps -> `R+S+L+R-` 1 cusp -> `R+S+L+` 0 cusps);
    4: Place a parked neighbor car between Bay #1 and Bay #2 `[1.45, -1.20, 3.05, 0.95]`
       showing all obstacle-blind analytic Reeds-Shepp curves crashing through the neighbor car,
       motivating Lesson 20 Hybrid A*!
    """
    sx, sy, syaw = 0.0, 0.0, math.pi / 2.0
    gx, gy, gyaw = 4.5, 0.0, math.pi / 2.0
    paths = calc_paths_pure(sx, sy, syaw, gx, gy, gyaw, 1.0, step_size=0.05)

    # Keep distinct candidate representatives sorted by pure length
    packed_all = [pack_rs_path(p) for p in sorted(paths, key=lambda item: item.L)]

    obstacle_box = [1.45, -1.20, 3.05, 0.95]  # [xMin, yMin, xMax, yMax] parked neighbor car!

    def hits_box(pk: dict, box: list[float]) -> bool:
        x0, y0, x1, y1 = box
        for seg in pk["segs"]:
            for px, py in seg["pts"]:
                if (x0 - 0.25) <= px <= (x1 + 0.25) and (y0 - 0.25) <= py <= (y1 + 0.25):
                    return True
        return False

    for pk in packed_all:
        pk["hits_neighbor"] = hits_box(pk, obstacle_box)

    def eval_cost_mode(key: str, title: str, back_w: float, cusp_pen: float, has_obs: bool):
        scored = []
        for pk in packed_all:
            weighted_j = pk["fwd_len"] + back_w * pk["rev_len"] + cusp_pen * pk["cusp_count"]
            feasible = not (has_obs and pk["hits_neighbor"])
            scored.append(
                {
                    "id": pk["id"],
                    "word": pk["word"],
                    "total_len": pk["total_len"],
                    "fwd_len": pk["fwd_len"],
                    "rev_len": pk["rev_len"],
                    "cusp_count": pk["cusp_count"],
                    "weighted_cost": r3(weighted_j),
                    "feasible": feasible,
                }
            )
        valid = [s for s in scored if s["feasible"]]
        winner_id = min(valid, key=lambda s: s["weighted_cost"])["id"] if valid else None
        return {
            "key": key,
            "title": title,
            "back_weight": back_w,
            "cusp_penalty": cusp_pen,
            "has_obstacle": has_obs,
            "winner_id": winner_id,
            "scores": scored,
        }

    cases = [
        eval_cost_mode(
            "pure_length",
            "① 纯滚动弧长最优 (back=1.0 · 换挡=0)",
            1.0,
            0.0,
            False,
        ),
        eval_cost_mode(
            "moderate_gear",
            "② 轻度换挡顿挫代价 (back=1.05 · 换挡=0.25m)",
            1.05,
            0.25,
            False,
        ),
        eval_cost_mode(
            "heavy_reverse",
            "③ 重罚倒车与换向 (back=2.5 · 换挡=2.0m)",
            2.5,
            2.0,
            False,
        ),
        eval_cost_mode(
            "obstacle_crash",
            "④ 隔壁停有邻车障碍 (纯解析 RS 全员撞车!)",
            1.0,
            0.0,
            True,
        ),
    ]

    return {
        "start": [0.0, 0.0, 90.0],
        "goal": [4.5, 0.0, 90.0],
        "radius": 1.0,
        "obstacle_box": obstacle_box,
        "paths_pool": packed_all,
        "cases": cases,
    }


def main() -> None:
    verify_against_repository_module()

    ch1 = build_chapter1_cusps_and_reverse()
    ch2 = build_chapter2_symmetry_group()
    ch3 = build_chapter3_tight_maneuvers()
    ch4 = build_chapter4_ninety_degree_family()
    ch5 = build_chapter5_candidate_hit_test()
    ch6 = build_chapter6_penalties_and_hybrid_bridge()

    payload = {
        "meta": {
            "algorithm_id": "path_planning.reeds_shepp_path",
            "course_id": "reeds_shepp_basics",
            "source_module": "PathPlanning/ReedsSheppPath/reeds_shepp_path_planning.py",
            "base_solvers_count": 12,
            "symmetry_ops_count": 4,
            "total_word_slots": 48,
        },
        "chapter1_cusps": ch1,
        "chapter2_symmetries": ch2,
        "chapter3_maneuvers": ch3,
        "chapter4_ninety_deg": ch4,
        "chapter5_hit_test": ch5,
        "chapter6_experiments": ch6,
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.REEDS_SHEPP_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"Ch1 main={ch1['scenes'][0]['rs']['word']} ({ch1['scenes'][0]['rs']['total_len']}m vs Dubins {ch1['scenes'][0]['dubins']['total_len']}m) | "
        f"Ch3 K-turn={ch3['cases'][0]['rs']['total_len']}m | "
        f"Ch4 CCSCC={ch4['candidates'][0]['data']['total_len']}m"
    )


if __name__ == "__main__":
    main()

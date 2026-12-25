#!/usr/bin/env python3
"""Precompute deterministic teaching data for the Dubins Path Planning wireframe.

All 2D frame transformations (`rot_mat_2d`), `[0, 2*pi)` angle wrapping (`_mod2pi`),
six closed-form Dubins word solvers (`_LSL, _RSR, _LSR, _RSL, _RLR, _LRL`),
arc/line segment interpolation (`_interpolate`, `_generate_local_course`), and
global shortest-word selection (`plan_dubins_path`) strictly mirror:
  - PathPlanning/DubinsPath/dubins_path_planner.py
  - utils/angle.py
and are verified (< 1e-12) against the repository module across all 6 path types.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys
import types

PATH_TYPES = ("LSL", "RSR", "LSR", "RSL", "RLR", "LRL")


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def angle_mod_pure(x: float, zero_2_2pi: bool = False) -> float:
    """Exact mirror of utils.angle.angle_mod."""
    if zero_2_2pi:
        return x % (2.0 * math.pi)
    return (x + math.pi) % (2.0 * math.pi) - math.pi


def mod2pi_pure(theta: float) -> float:
    return angle_mod_pure(theta, zero_2_2pi=True)


def rot_mat_2d_pure(angle: float) -> list[list[float]]:
    """Exact mirror of utils.angle.rot_mat_2d(angle) = R_z(angle)[0:2, 0:2]."""
    c = math.cos(angle)
    s = math.sin(angle)
    return [[c, -s], [s, c]]


# ---------- Six Exact Closed-Form Dubins Word Solvers ----------


def _calc_trig_pure(alpha: float, beta: float) -> tuple[float, float, float, float, float]:
    return (
        math.sin(alpha),
        math.sin(beta),
        math.cos(alpha),
        math.cos(beta),
        math.cos(alpha - beta),
    )


def solve_lsl(alpha: float, beta: float, d: float) -> tuple[float | None, float | None, float | None, list[str]]:
    sin_a, sin_b, cos_a, cos_b, cos_ab = _calc_trig_pure(alpha, beta)
    mode = ["L", "S", "L"]
    p_sq = 2.0 + d**2 - 2.0 * cos_ab + 2.0 * d * (sin_a - sin_b)
    if p_sq < 0.0:
        return None, None, None, mode
    tmp = math.atan2(cos_b - cos_a, d + sin_a - sin_b)
    d1 = mod2pi_pure(-alpha + tmp)
    d2 = math.sqrt(p_sq)
    d3 = mod2pi_pure(beta - tmp)
    return d1, d2, d3, mode


def solve_rsr(alpha: float, beta: float, d: float) -> tuple[float | None, float | None, float | None, list[str]]:
    sin_a, sin_b, cos_a, cos_b, cos_ab = _calc_trig_pure(alpha, beta)
    mode = ["R", "S", "R"]
    p_sq = 2.0 + d**2 - 2.0 * cos_ab + 2.0 * d * (sin_b - sin_a)
    if p_sq < 0.0:
        return None, None, None, mode
    tmp = math.atan2(cos_a - cos_b, d - sin_a + sin_b)
    d1 = mod2pi_pure(alpha - tmp)
    d2 = math.sqrt(p_sq)
    d3 = mod2pi_pure(-beta + tmp)
    return d1, d2, d3, mode


def solve_lsr(alpha: float, beta: float, d: float) -> tuple[float | None, float | None, float | None, list[str]]:
    sin_a, sin_b, cos_a, cos_b, cos_ab = _calc_trig_pure(alpha, beta)
    p_sq = -2.0 + d**2 + 2.0 * cos_ab + 2.0 * d * (sin_a + sin_b)
    mode = ["L", "S", "R"]
    if p_sq < 0.0:
        return None, None, None, mode
    d1 = math.sqrt(p_sq)
    tmp = math.atan2(-cos_a - cos_b, d + sin_a + sin_b) - math.atan2(-2.0, d1)
    d2 = mod2pi_pure(-alpha + tmp)
    d3 = mod2pi_pure(-mod2pi_pure(beta) + tmp)
    return d2, d1, d3, mode


def solve_rsl(alpha: float, beta: float, d: float) -> tuple[float | None, float | None, float | None, list[str]]:
    sin_a, sin_b, cos_a, cos_b, cos_ab = _calc_trig_pure(alpha, beta)
    p_sq = d**2 - 2.0 + 2.0 * cos_ab - 2.0 * d * (sin_a + sin_b)
    mode = ["R", "S", "L"]
    if p_sq < 0.0:
        return None, None, None, mode
    d1 = math.sqrt(p_sq)
    tmp = math.atan2(cos_a + cos_b, d - sin_a - sin_b) - math.atan2(2.0, d1)
    d2 = mod2pi_pure(alpha - tmp)
    d3 = mod2pi_pure(beta - tmp)
    return d2, d1, d3, mode


def solve_rlr(alpha: float, beta: float, d: float) -> tuple[float | None, float | None, float | None, list[str]]:
    sin_a, sin_b, cos_a, cos_b, cos_ab = _calc_trig_pure(alpha, beta)
    mode = ["R", "L", "R"]
    tmp = (6.0 - d**2 + 2.0 * cos_ab + 2.0 * d * (sin_a - sin_b)) / 8.0
    if abs(tmp) > 1.0:
        return None, None, None, mode
    d2 = mod2pi_pure(2.0 * math.pi - math.acos(tmp))
    d1 = mod2pi_pure(alpha - math.atan2(cos_a - cos_b, d - sin_a + sin_b) + d2 / 2.0)
    d3 = mod2pi_pure(alpha - beta - d1 + d2)
    return d1, d2, d3, mode


def solve_lrl(alpha: float, beta: float, d: float) -> tuple[float | None, float | None, float | None, list[str]]:
    sin_a, sin_b, cos_a, cos_b, cos_ab = _calc_trig_pure(alpha, beta)
    mode = ["L", "R", "L"]
    tmp = (6.0 - d**2 + 2.0 * cos_ab + 2.0 * d * (-sin_a + sin_b)) / 8.0
    if abs(tmp) > 1.0:
        return None, None, None, mode
    d2 = mod2pi_pure(2.0 * math.pi - math.acos(tmp))
    d1 = mod2pi_pure(-alpha - math.atan2(cos_a - cos_b, d + sin_a - sin_b) + d2 / 2.0)
    d3 = mod2pi_pure(mod2pi_pure(beta) - alpha - d1 + mod2pi_pure(d2))
    return d1, d2, d3, mode


SOLVER_MAP = {
    "LSL": solve_lsl,
    "RSR": solve_rsr,
    "LSR": solve_lsr,
    "RSL": solve_rsl,
    "RLR": solve_rlr,
    "LRL": solve_lrl,
}


def interpolate_pure(
    length: float,
    mode: str,
    max_curvature: float,
    origin_x: float,
    origin_y: float,
    origin_yaw: float,
    path_x: list[float],
    path_y: list[float],
    path_yaw: list[float],
) -> None:
    if mode == "S":
        path_x.append(origin_x + length / max_curvature * math.cos(origin_yaw))
        path_y.append(origin_y + length / max_curvature * math.sin(origin_yaw))
        path_yaw.append(origin_yaw)
    else:
        ldx = math.sin(length) / max_curvature
        ldy = (
            (1.0 - math.cos(length)) / max_curvature
            if mode == "L"
            else (1.0 - math.cos(length)) / -max_curvature
        )
        gdx = math.cos(-origin_yaw) * ldx + math.sin(-origin_yaw) * ldy
        gdy = -math.sin(-origin_yaw) * ldx + math.cos(-origin_yaw) * ldy
        path_x.append(origin_x + gdx)
        path_y.append(origin_y + gdy)
        path_yaw.append(origin_yaw + length if mode == "L" else origin_yaw - length)


def generate_local_course_pure(
    lengths: list[float],
    modes: list[str],
    max_curvature: float,
    step_size: float = 0.1,
) -> tuple[list[float], list[float], list[float], list[int]]:
    p_x, p_y, p_yaw = [0.0], [0.0], [0.0]
    seg_breaks = [0]

    for mode, length in zip(modes, lengths):
        if length == 0.0:
            seg_breaks.append(len(p_x) - 1)
            continue
        origin_x, origin_y, origin_yaw = p_x[-1], p_y[-1], p_yaw[-1]
        cur_len = step_size
        while abs(cur_len + step_size) <= abs(length):
            interpolate_pure(
                cur_len, mode, max_curvature, origin_x, origin_y, origin_yaw, p_x, p_y, p_yaw
            )
            cur_len += step_size
        interpolate_pure(
            length, mode, max_curvature, origin_x, origin_y, origin_yaw, p_x, p_y, p_yaw
        )
        seg_breaks.append(len(p_x) - 1)

    return p_x, p_y, p_yaw, seg_breaks


def plan_dubins_path_pure(
    s_x: float,
    s_y: float,
    s_yaw: float,
    g_x: float,
    g_y: float,
    g_yaw: float,
    curvature: float,
    step_size: float = 0.1,
    selected_types: list[str] | None = None,
) -> dict:
    types_to_run = PATH_TYPES if selected_types is None else tuple(selected_types)

    # Local goal via rot_mat_2d(s_yaw): [dx, dy] @ [[cos, -sin], [sin, cos]]
    l_rot = rot_mat_2d_pure(s_yaw)
    dx_w = g_x - s_x
    dy_w = g_y - s_y
    local_x = dx_w * l_rot[0][0] + dy_w * l_rot[1][0]
    local_y = dx_w * l_rot[0][1] + dy_w * l_rot[1][1]
    local_yaw = g_yaw - s_yaw

    d = math.hypot(local_x, local_y) * curvature
    theta = mod2pi_pure(math.atan2(local_y, local_x))
    alpha = mod2pi_pure(-theta)
    beta = mod2pi_pure(local_yaw - theta)

    best_cost = math.inf
    b_d1 = b_d2 = b_d3 = None
    b_mode: list[str] | None = None
    all_words: dict[str, dict] = {}

    inv_rot = rot_mat_2d_pure(-s_yaw)

    def local_to_global(lx_list: list[float], ly_list: list[float], lyaw_list: list[float]):
        gx_list, gy_list, gyaw_list = [], [], []
        for lx, ly, lyaw in zip(lx_list, ly_list, lyaw_list):
            gx_list.append(lx * inv_rot[0][0] + ly * inv_rot[1][0] + s_x)
            gy_list.append(lx * inv_rot[0][1] + ly * inv_rot[1][1] + s_y)
            gyaw_list.append(angle_mod_pure(lyaw + s_yaw))
        return gx_list, gy_list, gyaw_list

    for ptype in types_to_run:
        d1, d2, d3, mode = SOLVER_MAP[ptype](alpha, beta, d)
        if d1 is None or d2 is None or d3 is None:
            all_words[ptype] = {"feasible": False, "mode": mode}
            continue

        norm_cost = abs(d1) + abs(d2) + abs(d3)
        phys_lengths = [d1 / curvature, d2 / curvature, d3 / curvature]
        lx_w, ly_w, lyaw_w, seg_breaks = generate_local_course_pure(
            [d1, d2, d3], mode, curvature, step_size
        )
        gx_w, gy_w, gyaw_w = local_to_global(lx_w, ly_w, lyaw_w)

        all_words[ptype] = {
            "feasible": True,
            "mode": mode,
            "norm_lengths": [d1, d2, d3],
            "lengths": phys_lengths,
            "total_len": sum(phys_lengths),
            "x": gx_w,
            "y": gy_w,
            "yaw": gyaw_w,
            "seg_breaks": seg_breaks,
            "local_pts": [pt3(x, y) for x, y in zip(lx_w, ly_w)],
        }

        if norm_cost < best_cost:
            best_cost = norm_cost
            b_d1, b_d2, b_d3 = d1, d2, d3
            b_mode = mode

    assert b_mode is not None and b_d1 is not None and b_d2 is not None and b_d3 is not None
    winner_key = "".join(b_mode)
    w = all_words[winner_key]

    return {
        "x": w["x"],
        "y": w["y"],
        "yaw": w["yaw"],
        "modes": b_mode,
        "word": winner_key,
        "lengths": w["lengths"],
        "total_len": w["total_len"],
        "seg_breaks": w["seg_breaks"],
        "local_goal": [local_x, local_y, local_yaw],
        "polar": {"d": d, "theta": theta, "alpha": alpha, "beta": beta},
        "all_words": all_words,
    }


def tangent_circles_for_pose(
    x: float, y: float, yaw: float, radius: float
) -> dict[str, list[float]]:
    """Return left (CCW) and right (CW) minimum-radius tangent circle centers."""
    return {
        "L": pt3(x - radius * math.sin(yaw), y + radius * math.cos(yaw)),
        "R": pt3(x + radius * math.sin(yaw), y - radius * math.cos(yaw)),
    }


# ---------- Verification Against Actual Repository Module ----------


def verify_against_repository_module() -> None:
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
                rows, cols = self.shape
                return MiniArray(
                    [[self.data[r][c] for r in range(rows)] for c in range(cols)]
                )
            return MiniArray(list(self.data))

        def __len__(self):
            return len(self.data)

        def __iter__(self):
            return iter(self.data)

        def __getitem__(self, idx):
            if isinstance(idx, tuple):
                r, c = idx
                if isinstance(r, slice) and isinstance(c, slice):
                    return MiniArray([row[c] for row in self.data[r]])
                if isinstance(r, slice) and isinstance(c, int):
                    return MiniArray([row[c] for row in self.data[r]])
                if isinstance(r, int) and isinstance(c, slice):
                    return MiniArray(self.data[r][c])
                return self.data[r][c]
            return self.data[idx]

        def _binop(self, other, op):
            if isinstance(other, MiniArray):
                return MiniArray([op(a, b) for a, b in zip(self.data, other.data)])
            s = float(other)
            return MiniArray([op(v, s) for v in self.data])

        def __add__(self, other):
            return self._binop(other, lambda a, b: a + b)

        def __sub__(self, other):
            return self._binop(other, lambda a, b: a - b)

        def __mod__(self, other):
            return self._binop(other, lambda a, b: a % b)

        def __matmul__(self, other):
            b = other.data
            if self.ndim == 1:
                return MiniArray(
                    [
                        self.data[0] * b[0][c] + self.data[1] * b[1][c]
                        for c in range(len(b[0]))
                    ]
                )
            return MiniArray(
                [
                    [
                        sum(self.data[r][k] * b[k][c] for k in range(len(b)))
                        for c in range(len(b[0]))
                    ]
                    for r in range(len(self.data))
                ]
            )

    def np_stack(seqs):
        first = seqs[0]
        if isinstance(first, (list, tuple, MiniArray)):
            return MiniArray([list(s) for s in seqs])
        return MiniArray([float(v) for v in seqs])

    np_stub = types.ModuleType("numpy")
    np_stub.pi = math.pi
    np_stub.deg2rad = lambda x: math.radians(float(x))
    np_stub.rad2deg = lambda x: math.degrees(float(x))
    np_stub.asarray = lambda x: MiniArray(x)
    np_stub.array = lambda x: MiniArray(x)
    np_stub.stack = np_stack

    class FakeRot:
        def __init__(self, ang: float):
            self.ang = ang

        @staticmethod
        def from_euler(_axis: str, angle: float) -> FakeRot:
            return FakeRot(float(angle))

        def as_matrix(self) -> MiniArray:
            c, s = math.cos(self.ang), math.sin(self.ang)
            return MiniArray([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])

    scipy_mod = types.ModuleType("scipy")
    scipy_spatial = types.ModuleType("scipy.spatial")
    scipy_transform = types.ModuleType("scipy.spatial.transform")
    scipy_transform.Rotation = FakeRot
    scipy_spatial.transform = scipy_transform
    scipy_mod.spatial = scipy_spatial

    saved = {}
    injected = {
        "numpy": np_stub,
        "scipy": scipy_mod,
        "scipy.spatial": scipy_spatial,
        "scipy.spatial.transform": scipy_transform,
    }
    for k, mod in injected.items():
        saved[k] = sys.modules.get(k)
        sys.modules[k] = mod

    try:
        from PathPlanning.DubinsPath import dubins_path_planner as repo_dubins

        test_cases = [
            # 1. Default main() benchmark
            (1.0, 1.0, math.radians(45.0), -3.0, -3.0, math.radians(-45.0), 1.0, None),
            # 2. Individual forced types
            (1.0, 1.0, math.radians(45.0), -3.0, -3.0, math.radians(-45.0), 1.0, ["LSL"]),
            (1.0, 1.0, math.radians(45.0), -3.0, -3.0, math.radians(-45.0), 1.0, ["RSR"]),
            (1.0, 1.0, math.radians(45.0), -3.0, -3.0, math.radians(-45.0), 1.0, ["LSR"]),
            (1.0, 1.0, math.radians(45.0), -3.0, -3.0, math.radians(-45.0), 1.0, ["RSL"]),
            # 3. Close-range CCC (RLR / LRL) winners!
            (0.0, 0.0, math.radians(60.0), 1.1, 0.0, math.radians(-60.0), 1.0, None),
            (0.0, 0.0, math.radians(-70.0), 1.0, 0.2, math.radians(70.0), 1.0, None),
            # 4. Different curvature scales
            (-2.0, 1.5, math.radians(-20.0), 4.2, -1.8, math.radians(110.0), 0.45, None),
        ]

        max_diff = 0.0
        for sx, sy, syaw, gx, gy, gyaw, curv, sel in test_cases:
            rx, ry, ryaw, rmode, rlen = repo_dubins.plan_dubins_path(
                sx, sy, syaw, gx, gy, gyaw, curv, step_size=0.1, selected_types=sel
            )
            pres = plan_dubins_path_pure(
                sx, sy, syaw, gx, gy, gyaw, curv, step_size=0.1, selected_types=sel
            )
            if list(rmode) != pres["modes"]:
                raise AssertionError(f"Mode mismatch: {rmode} vs {pres['modes']}")
            diff = max(
                max(abs(a - b) for a, b in zip(rx, pres["x"])),
                max(abs(a - b) for a, b in zip(ry, pres["y"])),
                max(abs(a - b) for a, b in zip(ryaw, pres["yaw"])),
                max(abs(a - b) for a, b in zip(rlen, pres["lengths"])),
            )
            max_diff = max(max_diff, diff)

        if max_diff > 1e-12:
            raise AssertionError(f"Dubins mismatch vs repo module: {max_diff}")

        print(f"[VERIFY] All 8 Dubins test cases (all 6 words) max_diff = {max_diff:.3e}")
    finally:
        for k, orig in saved.items():
            if orig is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = orig


# ---------- Chapter Payload Builders ----------


def pack_segmented_path(word_dict: dict) -> list[dict]:
    """Split global path into its 3 primitive segments (L / S / R) for color-coded drawing."""
    pts = [pt3(x, y) for x, y in zip(word_dict["x"], word_dict["y"])]
    brks = word_dict["seg_breaks"]
    segs = []
    for i in range(3):
        i0, i1 = brks[i], brks[i + 1]
        segs.append(
            {
                "mode": word_dict["mode"][i],
                "len": r3(word_dict["lengths"][i]),
                "pts": pts[i0 : i1 + 1],
            }
        )
    return segs


def build_chapter1_turning_circles() -> dict:
    # Repository default benchmark: (1, 1, 45°) -> (-3, -3, -45°), curvature = 1.0 (R = 1.0m)
    sx, sy, syaw = 1.0, 1.0, math.radians(45.0)
    gx, gy, gyaw = -3.0, -3.0, math.radians(-45.0)
    curv = 1.0
    radius = 1.0 / curv

    res = plan_dubins_path_pure(sx, sy, syaw, gx, gy, gyaw, curv, step_size=0.08)
    euclid = math.hypot(gx - sx, gy - sy)

    return {
        "start": [sx, sy, 45.0],
        "goal": [gx, gy, -45.0],
        "curvature": curv,
        "radius": radius,
        "start_circles": tangent_circles_for_pose(sx, sy, syaw, radius),
        "goal_circles": tangent_circles_for_pose(gx, gy, gyaw, radius),
        "euclid_dist": r3(euclid),
        "winner_word": res["word"],
        "winner_len": r3(res["total_len"]),
        "winner_segs": pack_segmented_path(res["all_words"][res["word"]]),
    }


def build_chapter2_frame_normalization() -> dict:
    sx, sy, syaw = 1.0, 1.0, math.radians(45.0)
    gx, gy, gyaw = -3.0, -3.0, math.radians(-45.0)
    curv = 0.8  # R = 1.25 m so unit scaling d = dist * curv is non-trivial!
    res = plan_dubins_path_pure(sx, sy, syaw, gx, gy, gyaw, curv, step_size=0.08)
    w = res["all_words"][res["word"]]
    lg = res["local_goal"]
    pol = res["polar"]

    return {
        "curvature": curv,
        "radius": r3(1.0 / curv),
        "global_start": [sx, sy, 45.0],
        "global_goal": [gx, gy, -45.0],
        "global_pts": [pt3(x, y) for x, y in zip(w["x"], w["y"])],
        "local_goal": [r3(lg[0]), r3(lg[1]), r3(math.degrees(lg[2]))],
        "local_pts": w["local_pts"],
        "unit_goal": [r3(lg[0] * curv), r3(lg[1] * curv), r3(math.degrees(lg[2]))],
        "unit_pts": [pt3(p[0] * curv, p[1] * curv) for p in w["local_pts"]],
        "polar": {
            "d": r3(pol["d"]),
            "theta_deg": r3(math.degrees(pol["theta"])),
            "alpha_deg": r3(math.degrees(pol["alpha"])),
            "beta_deg": r3(math.degrees(pol["beta"])),
        },
        "word": res["word"],
        "norm_lengths": [r3(v) for v in w["norm_lengths"]],
        "phys_lengths": [r3(v) for v in w["lengths"]],
    }


def build_chapter3_csc_tangents_and_overlap() -> dict:
    """Compare CSC outer tangents (LSL, RSR — always exist!) vs inner cross tangents
    (LSR, RSL — vanish with p_squared < 0 when opposite circles overlap < 2R!).
    """
    curv = 1.0
    radius = 1.0

    def build_csc_case(key: str, title: str, badge: str, gx: float, gy: float, gyaw_deg: float):
        sx, sy, syaw = 0.0, 0.0, math.radians(20.0)
        gyaw = math.radians(gyaw_deg)
        res = plan_dubins_path_pure(sx, sy, syaw, gx, gy, gyaw, curv, step_size=0.08)
        sc = tangent_circles_for_pose(sx, sy, syaw, radius)
        gc = tangent_circles_for_pose(gx, gy, gyaw, radius)

        # Center-to-center distance between Start-L and Goal-R (for LSR) & Start-R and Goal-L (for RSL)
        dist_lsr_centers = math.hypot(sc["L"][0] - gc["R"][0], sc["L"][1] - gc["R"][1])
        dist_rsl_centers = math.hypot(sc["R"][0] - gc["L"][0], sc["R"][1] - gc["L"][1])

        words_out = {}
        for wname in ("LSL", "RSR", "LSR", "RSL"):
            wd = res["all_words"][wname]
            if wd["feasible"]:
                words_out[wname] = {
                    "feasible": True,
                    "total_len": r3(wd["total_len"]),
                    "segs": pack_segmented_path(wd),
                }
            else:
                words_out[wname] = {"feasible": False}

        return {
            "key": key,
            "title": title,
            "badge": badge,
            "start": [0.0, 0.0, 20.0],
            "goal": [gx, gy, gyaw_deg],
            "start_circles": sc,
            "goal_circles": gc,
            "dist_lsr_centers": r3(dist_lsr_centers),
            "dist_rsl_centers": r3(dist_rsl_centers),
            "words": words_out,
        }

    return {
        "radius": radius,
        "cases": [
            build_csc_case(
                "far_all4",
                "① 远距宽敞 (x_g = 4.6m · 四种 CSC 全有解)",
                "圆心距 > 2R，内外公切线齐备",
                4.6,
                0.6,
                -25.0,
            ),
            build_csc_case(
                "close_overlap",
                "② 近距相交死区 (x_g = 0.8m · 内公切线 p² < 0 消失!)",
                "异侧圆重叠 < 2R，LSR/RSL 无实根!",
                0.8,
                -0.2,
                -25.0,
            ),
        ],
    }


def build_chapter4_ccc_three_circle_kiss() -> dict:
    """Close-range turnaround where CCC (RLR) beats every CSC word!
    Also compute the exact center of the kissing middle L-circle!
    """
    sx, sy, syaw = 0.0, 0.0, math.radians(-65.0)
    gx, gy, gyaw = 1.25, 0.0, math.radians(65.0)
    curv = 1.0
    radius = 1.0

    res = plan_dubins_path_pure(sx, sy, syaw, gx, gy, gyaw, curv, step_size=0.06)
    sc = tangent_circles_for_pose(sx, sy, syaw, radius)
    gc = tangent_circles_for_pose(gx, gy, gyaw, radius)

    # Winner is RLR: after segment 0 ('R' of arc d1), vehicle is at break index brk[1]
    rlr = res["all_words"]["RLR"]
    brk1 = rlr["seg_breaks"][1]
    t1_x, t1_y, t1_yaw = rlr["x"][brk1], rlr["y"][brk1], rlr["yaw"][brk1]
    mid_l_center = tangent_circles_for_pose(t1_x, t1_y, t1_yaw, radius)["L"]

    c1 = sc["R"]
    c3 = gc["R"]
    center_dist = math.hypot(c3[0] - c1[0], c3[1] - c1[1])
    mid_arc_deg = math.degrees(rlr["norm_lengths"][1])

    summary_words = []
    for wname in PATH_TYPES:
        wd = res["all_words"][wname]
        summary_words.append(
            {
                "word": wname,
                "feasible": wd["feasible"],
                "total_len": r3(wd["total_len"]) if wd["feasible"] else None,
                "segs": pack_segmented_path(wd) if wd["feasible"] else None,
            }
        )

    return {
        "start": [sx, sy, -65.0],
        "goal": [gx, gy, 65.0],
        "radius": radius,
        "c1_right": c1,
        "c3_right": c3,
        "c2_mid_left": mid_l_center,
        "center_dist": r3(center_dist),
        "mid_arc_deg": r3(mid_arc_deg),
        "winner": res["word"],
        "words": summary_words,
    }


def build_chapter5_six_word_hit_test() -> dict:
    """Repository benchmark (1, 1, 45°) -> (-3, -3, -45°), curvature = 1.0:
    Evaluate all 6 Dubins words so learner clicks directly on the canvas to pick the shortest!
    """
    sx, sy, syaw = 1.0, 1.0, math.radians(45.0)
    gx, gy, gyaw = -3.0, -3.0, math.radians(-45.0)
    curv = 1.0

    res = plan_dubins_path_pure(sx, sy, syaw, gx, gy, gyaw, curv, step_size=0.08)

    # Pick well-separated sample tip indices along each feasible curve for canvas hit-testing!
    tip_fracs = {"LSL": 0.46, "RSR": 0.44, "LSR": 0.80, "RSL": 0.58, "RLR": 0.5, "LRL": 0.5}
    candidates = []
    for wname in PATH_TYPES:
        wd = res["all_words"][wname]
        if not wd["feasible"]:
            candidates.append({"id": wname, "feasible": False, "mode": list(wname)})
            continue
        pts = [pt3(x, y) for x, y in zip(wd["x"], wd["y"])]
        t_idx = max(1, min(len(pts) - 2, int(round(len(pts) * tip_fracs[wname]))))
        candidates.append(
            {
                "id": wname,
                "feasible": True,
                "mode": wd["mode"],
                "lengths": [r3(v) for v in wd["lengths"]],
                "total_len": r3(wd["total_len"]),
                "segs": pack_segmented_path(wd),
                "trace": pts,
                "tip": pts[t_idx],
            }
        )

    return {
        "start": [sx, sy, 45.0],
        "goal": [gx, gy, -45.0],
        "curvature": curv,
        "radius": 1.0,
        "start_circles": tangent_circles_for_pose(sx, sy, syaw, 1.0),
        "goal_circles": tangent_circles_for_pose(gx, gy, gyaw, 1.0),
        "best_id": res["word"],
        "candidates": candidates,
    }


def build_chapter6_curvature_and_reverse_bridge() -> dict:
    """Controlled experiments:
    1-3: Vary max curvature kappa = 1.5 / 1.0 / 0.42 m^-1 on benchmark pose;
    4: 'Just 1.0 m straight behind!' (0, 0, 0°) -> (-1.0, 0, 0°) at R = 1.0 m:
       Forward-only Dubins must loop 7.89 m around in a giant pear curve instead of 1.0 m reverse!
    """
    sx, sy, syaw = 1.0, 1.0, math.radians(45.0)
    gx, gy, gyaw = -3.0, -3.0, math.radians(-45.0)

    cases = []
    for key, title, curv in [
        ("tight_r067", "① 灵巧小半径 (κ=1.5 · R=0.67m)", 1.5),
        ("default_r100", "② 仓库默认半径 (κ=1.0 · R=1.00m)", 1.0),
        ("wide_r238", "③ 大转弯半径轿车 (κ=0.42 · R=2.38m)", 0.42),
    ]:
        res = plan_dubins_path_pure(sx, sy, syaw, gx, gy, gyaw, curv, step_size=0.08)
        w = res["all_words"][res["word"]]
        cases.append(
            {
                "key": key,
                "scene": "benchmark",
                "title": title,
                "sub": f"最优词 {res['word']} · 总长 {res['total_len']:.2f}m",
                "curvature": curv,
                "radius": r3(1.0 / curv),
                "start": [sx, sy, 45.0],
                "goal": [gx, gy, -45.0],
                "word": res["word"],
                "lengths": [r3(v) for v in w["lengths"]],
                "total_len": r3(res["total_len"]),
                "segs": pack_segmented_path(w),
            }
        )

    # Case 4: Step 1.0m straight backward! (0, 0, 0°) -> (-1.0, 0.0, 0°) with R = 1.0m
    res_back = plan_dubins_path_pure(0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 1.0, step_size=0.06)
    wb = res_back["all_words"][res_back["word"]]
    cases.append(
        {
            "key": "no_reverse_penalty",
            "scene": "back_1m",
            "title": "④ 退后 1 米泊车盲区 (无倒挡代价!)",
            "sub": f"明明倒车仅 1.00m，纯前进 {res_back['word']} 被迫绕圈 {res_back['total_len']:.2f}m!",
            "curvature": 1.0,
            "radius": 1.0,
            "start": [0.0, 0.0, 0.0],
            "goal": [-1.0, 0.0, 0.0],
            "word": res_back["word"],
            "lengths": [r3(v) for v in wb["lengths"]],
            "total_len": r3(res_back["total_len"]),
            "segs": pack_segmented_path(wb),
        }
    )

    return {"cases": cases}


def main() -> None:
    verify_against_repository_module()

    ch1 = build_chapter1_turning_circles()
    ch2 = build_chapter2_frame_normalization()
    ch3 = build_chapter3_csc_tangents_and_overlap()
    ch4 = build_chapter4_ccc_three_circle_kiss()
    ch5 = build_chapter5_six_word_hit_test()
    ch6 = build_chapter6_curvature_and_reverse_bridge()

    payload = {
        "meta": {
            "algorithm_id": "path_planning.dubins_path",
            "course_id": "dubins_path_basics",
            "source_module": "PathPlanning/DubinsPath/dubins_path_planner.py",
            "default_curvature": 1.0,
            "default_radius": 1.0,
            "default_step_size": 0.1,
            "path_types": list(PATH_TYPES),
        },
        "chapter1_circles": ch1,
        "chapter2_frames": ch2,
        "chapter3_csc": ch3,
        "chapter4_ccc": ch4,
        "chapter5_hit_test": ch5,
        "chapter6_experiments": ch6,
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.DUBINS_PATH_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"Ch1 winner={ch1['winner_word']} ({ch1['winner_len']}m) | "
        f"Ch4 CCC={ch4['winner']} (mid={ch4['mid_arc_deg']}deg) | "
        f"Ch6 back_1m={ch6['cases'][3]['word']} ({ch6['cases'][3]['total_len']}m)"
    )


if __name__ == "__main__":
    main()

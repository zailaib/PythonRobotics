#!/usr/bin/env python3
"""Precompute deterministic teaching data for the Dynamic Window Approach wireframe.

All dynamic window intersections (`calc_dynamic_window`), forward trajectory
rollouts (`predict_trajectory`), three-term cost evaluations (`calc_to_goal_cost`,
`speed_cost`, `calc_obstacle_cost` for both `circle` and `rectangle` footprints),
and anti-stuck rules strictly mirror
PathPlanning/DynamicWindowApproach/dynamic_window_approach.py and are verified
(< 1e-12) against the repository module.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys
import types

DEFAULT_OBSTACLES = [
    [-1.0, -1.0],
    [0.0, 2.0],
    [4.0, 2.0],
    [5.0, 4.0],
    [5.0, 5.0],
    [5.0, 6.0],
    [5.0, 9.0],
    [8.0, 9.0],
    [7.0, 9.0],
    [8.0, 10.0],
    [9.0, 11.0],
    [12.0, 13.0],
    [12.0, 12.0],
    [15.0, 15.0],
    [13.0, 13.0],
]


@dataclass
class PureConfig:
    max_speed: float = 1.0
    min_speed: float = -0.5
    max_yaw_rate: float = 40.0 * math.pi / 180.0
    max_accel: float = 0.2
    max_delta_yaw_rate: float = 40.0 * math.pi / 180.0
    v_resolution: float = 0.01
    yaw_rate_resolution: float = 0.1 * math.pi / 180.0
    dt: float = 0.1
    predict_time: float = 3.0
    to_goal_cost_gain: float = 0.15
    speed_cost_gain: float = 1.0
    obstacle_cost_gain: float = 1.0
    robot_stuck_flag_cons: float = 0.001
    robot_type: str = "circle"  # "circle" | "rectangle"
    robot_radius: float = 1.0
    robot_width: float = 0.5
    robot_length: float = 1.2
    ob: list[list[float]] = field(
        default_factory=lambda: [list(p) for p in DEFAULT_OBSTACLES]
    )


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def np_arange_pure(start: float, stop: float, step: float) -> list[float]:
    """Exact mirror of numpy.arange(start, stop, step) for positive step."""
    if stop <= start:
        return []
    count = math.ceil((stop - start) / step - 1e-15)
    # Match numpy's ceil((stop - start)/step):
    n = int(math.ceil((stop - start) / step))
    # Guard floating-point boundary identical to CPython/NumPy arange:
    vals = [start + i * step for i in range(max(0, n))]
    while vals and vals[-1] >= stop - 0.0:
        if vals[-1] >= stop:
            vals.pop()
        else:
            break
    _ = count
    return vals


def motion_pure(x: list[float], u: list[float], dt: float) -> list[float]:
    """Exact mirror of motion(x, u, dt) in dynamic_window_approach.py."""
    nx = list(x)
    nx[2] += u[1] * dt
    nx[0] += u[0] * math.cos(nx[2]) * dt
    nx[1] += u[0] * math.sin(nx[2]) * dt
    nx[3] = u[0]
    nx[4] = u[1]
    return nx


def calc_dynamic_window_pure(x: list[float], cfg: PureConfig) -> list[float]:
    vs = [cfg.min_speed, cfg.max_speed, -cfg.max_yaw_rate, cfg.max_yaw_rate]
    vd = [
        x[3] - cfg.max_accel * cfg.dt,
        x[3] + cfg.max_accel * cfg.dt,
        x[4] - cfg.max_delta_yaw_rate * cfg.dt,
        x[4] + cfg.max_delta_yaw_rate * cfg.dt,
    ]
    return [
        max(vs[0], vd[0]),
        min(vs[1], vd[1]),
        max(vs[2], vd[2]),
        min(vs[3], vd[3]),
    ]


def predict_trajectory_pure(
    x_init: list[float], v: float, y_rate: float, cfg: PureConfig
) -> list[list[float]]:
    x = list(x_init)
    traj = [list(x)]
    t = 0.0
    while t <= cfg.predict_time:
        x = motion_pure(x, [v, y_rate], cfg.dt)
        traj.append(list(x))
        t += cfg.dt
    return traj


def calc_to_goal_cost_pure(traj: list[list[float]], goal: list[float]) -> float:
    dx = goal[0] - traj[-1][0]
    dy = goal[1] - traj[-1][1]
    err_ang = math.atan2(dy, dx)
    cost_ang = err_ang - traj[-1][2]
    return abs(math.atan2(math.sin(cost_ang), math.cos(cost_ang)))


def calc_obstacle_cost_pure(
    traj: list[list[float]], ob: list[list[float]], cfg: PureConfig
) -> float:
    min_r2 = float("inf")
    half_l = cfg.robot_length / 2.0
    half_w = cfg.robot_width / 2.0
    r_sq = cfg.robot_radius * cfg.robot_radius
    is_rect = cfg.robot_type == "rectangle"

    if is_rect:
        for sx, sy, syaw, _, _ in traj:
            cy = math.cos(syaw)
            sy_sin = math.sin(syaw)
            for ox, oy in ob:
                rel_x = ox - sx
                rel_y = oy - sy
                lx = rel_x * cy + rel_y * sy_sin
                if -half_l <= lx <= half_l:
                    ly = -rel_x * sy_sin + rel_y * cy
                    if -half_w <= ly <= half_w:
                        return float("inf")
                d2 = rel_x * rel_x + rel_y * rel_y
                if d2 < min_r2:
                    min_r2 = d2
    else:
        for sx, sy, _, _, _ in traj:
            for ox, oy in ob:
                dx_o = sx - ox
                dy_o = sy - oy
                d2 = dx_o * dx_o + dy_o * dy_o
                if d2 <= r_sq:
                    return float("inf")
                if d2 < min_r2:
                    min_r2 = d2

    return 1.0 / math.sqrt(min_r2)


def dwa_control_pure(
    x: list[float], cfg: PureConfig, goal: list[float], ob: list[list[float]]
) -> tuple[list[float], list[list[float]], list[float]]:
    dw = calc_dynamic_window_pure(x, cfg)
    x_init = list(x)
    min_cost = float("inf")
    best_u = [0.0, 0.0]
    best_traj = [list(x)]

    v_samples = np_arange_pure(dw[0], dw[1], cfg.v_resolution)
    y_samples = np_arange_pure(dw[2], dw[3], cfg.yaw_rate_resolution)

    for v in v_samples:
        for y in y_samples:
            traj = predict_trajectory_pure(x_init, v, y, cfg)
            to_goal = cfg.to_goal_cost_gain * calc_to_goal_cost_pure(traj, goal)
            speed_c = cfg.speed_cost_gain * (cfg.max_speed - traj[-1][3])
            ob_c = cfg.obstacle_cost_gain * calc_obstacle_cost_pure(traj, ob, cfg)
            final_c = to_goal + speed_c + ob_c

            if min_cost >= final_c:
                min_cost = final_c
                best_u = [v, y]
                best_traj = traj
                if (
                    abs(best_u[0]) < cfg.robot_stuck_flag_cons
                    and abs(x[3]) < cfg.robot_stuck_flag_cons
                ):
                    best_u[1] = -cfg.max_delta_yaw_rate

    return best_u, best_traj, dw


def run_dwa_episode(
    cfg: PureConfig,
    goal: list[float],
    x0: list[float] | None = None,
    max_steps: int = 350,
    record_frames: set[int] | None = None,
) -> dict:
    x = list(x0) if x0 is not None else [0.0, 0.0, math.pi / 8.0, 0.0, 0.0]
    history = [list(x)]
    snapshots: dict[int, dict] = {}
    reached = False

    for step in range(max_steps):
        u, pred_traj, dw = dwa_control_pure(x, cfg, goal, cfg.ob)
        if record_frames and step in record_frames:
            # Also sample 9 fan arcs across dw for visual display
            v_mid = 0.5 * (dw[0] + dw[1])
            fan_arcs = []
            for k in range(9):
                yk = dw[2] + (dw[3] - dw[2]) * k / 8.0
                tr_k = predict_trajectory_pure(x, v_mid, yk, cfg)
                ob_k = calc_obstacle_cost_pure(tr_k, cfg.ob, cfg)
                fan_arcs.append(
                    {
                        "omega_deg": r3(math.degrees(yk)),
                        "collides": math.isinf(ob_k),
                        "pts": [pt3(p[0], p[1]) for p in tr_k[::3]] + [pt3(tr_k[-1][0], tr_k[-1][1])],
                    }
                )
            snapshots[step] = {
                "step": step,
                "time_s": round(step * cfg.dt, 1),
                "state": [r4(v) for v in x],
                "u": [r4(u[0]), r4(u[1])],
                "u_deg": [r3(u[0]), r3(math.degrees(u[1]))],
                "dw": [r3(dw[0]), r3(dw[1]), r3(math.degrees(dw[2])), r3(math.degrees(dw[3]))],
                "best_arc": [pt3(p[0], p[1]) for p in pred_traj[::2]]
                + [pt3(pred_traj[-1][0], pred_traj[-1][1])],
                "fan_arcs": fan_arcs,
            }

        x = motion_pure(x, u, cfg.dt)
        history.append(list(x))
        if math.hypot(x[0] - goal[0], x[1] - goal[1]) <= cfg.robot_radius:
            reached = True
            break

    # Minimum obstacle clearance along actual executed path
    min_clearance = float("inf")
    path_len = 0.0
    for i, st in enumerate(history):
        if i > 0:
            path_len += math.hypot(st[0] - history[i - 1][0], st[1] - history[i - 1][1])
        for ox, oy in cfg.ob:
            d = math.hypot(st[0] - ox, st[1] - oy)
            if d < min_clearance:
                min_clearance = d

    return {
        "reached": reached,
        "steps": len(history) - 1,
        "sim_time": round((len(history) - 1) * cfg.dt, 1),
        "path_len": r3(path_len),
        "min_center_dist": r3(min_clearance),
        "history": history,
        "snapshots": snapshots,
    }


def verify_against_repository_module() -> None:
    """Directly import PathPlanning/DynamicWindowApproach/dynamic_window_approach.py
    using lightweight stdlib numpy stubs and verify `dwa_control` for BOTH
    `RobotType.circle` and `RobotType.rectangle` to < 1e-12!
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class NDArray:
        """Minimal N-D array supporting the exact 1D/2D/3D numpy ops in DWA."""

        def __init__(self, data):
            self.data = data

        @property
        def shape(self):
            d = self.data
            sh = []
            while isinstance(d, list):
                sh.append(len(d))
                d = d[0] if d else None
            return tuple(sh)

        def __len__(self):
            return len(self.data)

        def __iter__(self):
            for item in self.data:
                yield NDArray(item) if isinstance(item, list) else item

        def any(self) -> bool:
            def _any(x):
                if isinstance(x, list):
                    return any(_any(v) for v in x)
                return bool(x)

            return _any(self.data)

        def reshape(self, r: int, c: int) -> NDArray:
            flat = []

            def _flat(x):
                if isinstance(x, list):
                    for v in x:
                        _flat(v)
                else:
                    flat.append(x)

            _flat(self.data)
            if r == -1:
                r = len(flat) // c
            return NDArray([flat[i * c : (i + 1) * c] for i in range(r)])

        def __getitem__(self, idx):
            if isinstance(idx, int):
                val = self.data[idx]
                return NDArray(val) if isinstance(val, list) else val
            if isinstance(idx, slice):
                return NDArray([ list(r) if isinstance(r, list) else r for r in self.data[idx] ])
            r_sel, c_sel = idx
            rows = len(self.data)
            if isinstance(r_sel, slice) and c_sel is None:
                rs = range(*r_sel.indices(rows))
                return NDArray([[self.data[r]] for r in rs])
            if isinstance(r_sel, int) and isinstance(c_sel, int):
                return self.data[r_sel][c_sel]
            if isinstance(r_sel, slice) and isinstance(c_sel, int):
                rs = range(*r_sel.indices(rows))
                return NDArray([self.data[r][c_sel] for r in rs])
            if isinstance(r_sel, slice) and isinstance(c_sel, slice):
                rs = range(*r_sel.indices(rows))
                cols = len(self.data[0])
                cs = range(*c_sel.indices(cols))
                return NDArray([[self.data[r][c] for c in cs] for r in rs])
            raise KeyError(f"Unsupported index: {idx}")

        def __setitem__(self, idx, val):
            self.data[idx] = val

        def _binop(self, other, fn):
            other_d = other.data if isinstance(other, NDArray) else other
            sh_a = self.shape
            sh_b = other.shape if isinstance(other, NDArray) else ()
            if not sh_b:
                def _sc(x):
                    return [_sc(v) for v in x] if isinstance(x, list) else fn(x, other_d)
                return NDArray(_sc(self.data))
            if len(sh_a) == 1 and len(sh_b) == 2 and sh_b[1] == 1:
                # (T,) - (M, 1) -> (M, T)
                return NDArray([[fn(a, row[0]) for a in self.data] for row in other_d])
            if len(sh_a) == 3 and len(sh_b) == 2 and sh_a[0] == 1 or (
                len(sh_a) == 2 and len(sh_b) == 2 and sh_a == sh_b
            ):
                return NDArray(
                    [[fn(a, b) for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other_d)]
                )
            if len(sh_a) == 3 and sh_b == (sh_a[1], sh_a[2]) or (
                len(sh_a) == 3 and len(sh_b) == 2 and sh_a[2] == sh_b[1]
            ):
                # ob[:, None] (M, 1, 2) - trajectory[:, 0:2] (T, 2) -> (M, T, 2)
                m = sh_a[0]
                t_len = sh_b[0]
                return NDArray(
                    [
                        [
                            [fn(self.data[i][0][d], other_d[j][d]) for d in range(sh_b[1])]
                            for j in range(t_len)
                        ]
                        for i in range(m)
                    ]
                )
            raise ValueError(f"Unsupported broadcast {sh_a} vs {sh_b}")

        def __sub__(self, other):
            return self._binop(other, lambda a, b: a - b)

        def __le__(self, other):
            return self._binop(other, lambda a, b: a <= b)

        def __ge__(self, other):
            return self._binop(other, lambda a, b: a >= b)

        def __neg__(self):
            def _neg(x):
                return [_neg(v) for v in x] if isinstance(x, list) else -x
            return NDArray(_neg(self.data))

        def __matmul__(self, other: NDArray) -> NDArray:
            # (K, 2) @ (2, 2)
            a = self.data
            b = other.data
            rows = len(a)
            cols = len(b[0])
            inner = len(b)
            return NDArray(
                [
                    [sum(a[i][k] * b[k][j] for k in range(inner)) for j in range(cols)]
                    for i in range(rows)
                ]
            )

    def _to_plain(obj):
        if isinstance(obj, NDArray):
            return _to_plain(obj.data)
        if isinstance(obj, list):
            return [_to_plain(v) for v in obj]
        return obj

    np_stub = types.ModuleType("numpy")
    np_stub.array = lambda x: NDArray(_to_plain(x))
    np_stub.arange = np_arange_pure
    np_stub.vstack = lambda tup: NDArray(
        (tup[0].data if len(tup[0].shape) == 2 else [tup[0].data]) + [tup[1].data]
    )
    np_stub.hypot = lambda dx, dy: NDArray(
        [[math.hypot(a, b) for a, b in zip(ra, rb)] for ra, rb in zip(dx.data, dy.data)]
    )
    np_stub.min = lambda arr: min(min(row) for row in arr.data)
    np_stub.cos = lambda arr: NDArray([math.cos(v) for v in arr.data])
    np_stub.sin = lambda arr: NDArray([math.sin(v) for v in arr.data])
    np_stub.transpose = lambda arr, axes: NDArray(
        [
            [[arr.data[i][j][k] for j in range(len(arr.data[0]))] for i in range(len(arr.data))]
            for k in range(len(arr.data[0][0]))
        ]
    )
    np_stub.logical_and = lambda a, b: NDArray(
        [x and y for x, y in zip(a.data, b.data)]
    )

    mpl_mod = types.ModuleType("matplotlib")
    plt_mod = types.ModuleType("matplotlib.pyplot")
    mpl_mod.pyplot = plt_mod

    saved = {k: sys.modules.get(k) for k in ("numpy", "matplotlib", "matplotlib.pyplot")}
    try:
        sys.modules["numpy"] = np_stub
        sys.modules["matplotlib"] = mpl_mod
        sys.modules["matplotlib.pyplot"] = plt_mod

        sys.modules.pop("PathPlanning.DynamicWindowApproach.dynamic_window_approach", None)
        from PathPlanning.DynamicWindowApproach import dynamic_window_approach as repo_dwa

        repo_dwa.show_animation = False
        goal = [10.0, 10.0]

        for rtype_name, rtype_enum in [
            ("circle", repo_dwa.RobotType.circle),
            ("rectangle", repo_dwa.RobotType.rectangle),
        ]:
            repo_cfg = repo_dwa.Config()
            repo_cfg.robot_type = rtype_enum
            pure_cfg = PureConfig(robot_type=rtype_name)

            x_repo = [0.0, 0.0, math.pi / 8.0, 0.0, 0.0]
            x_pure = list(x_repo)
            max_diff = 0.0
            for _ in range(15):
                u_r, tr_r = repo_dwa.dwa_control(list(x_repo), repo_cfg, goal, repo_cfg.ob)
                u_p, tr_p, _ = dwa_control_pure(x_pure, pure_cfg, goal, pure_cfg.ob)
                max_diff = max(
                    max_diff,
                    abs(u_r[0] - u_p[0]),
                    abs(u_r[1] - u_p[1]),
                    abs(tr_r[-1][0] - tr_p[-1][0]),
                    abs(tr_r[-1][1] - tr_p[-1][1]),
                )
                x_repo = repo_dwa.motion(list(x_repo), u_r, repo_cfg.dt)
                x_pure = motion_pure(x_pure, u_p, pure_cfg.dt)

            assert max_diff < 1e-12, f"DWA {rtype_name} mismatch: {max_diff}"
            print(
                f"[OK] Verified against dynamic_window_approach.py ({rtype_name}, 15 steps): max_diff = {max_diff:.3e}"
            )
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


def build_chapter1_velocity_mapping(cfg: PureConfig) -> dict:
    """Chapter 1: Map 5 representative (v, omega) pairs to 3.0s circular trajectories."""
    x0 = [0.0, 0.0, math.radians(22.5), 0.5, 0.0]
    samples = [
        ("fast_straight", 0.95, 0.0, "高速直行 (v=0.95, ω=0°/s)"),
        ("fast_left", 0.85, 22.0, "高速左弯 (v=0.85, ω=+22°/s)"),
        ("med_right", 0.55, -28.0, "中速右弯 (v=0.55, ω=-28°/s)"),
        ("spin_in_place", 0.0, 38.0, "原地纯旋转 (v=0.0, ω=+38°/s)"),
        ("reverse_arc", -0.40, -20.0, "倒车右退弧 (v=-0.40, ω=-20°/s)"),
    ]
    out = []
    for key, v, w_deg, label in samples:
        w_rad = math.radians(w_deg)
        tr = predict_trajectory_pure(x0, v, w_rad, cfg)
        radius_m = None if abs(w_rad) < 1e-6 else r3(abs(v / w_rad))
        out.append(
            {
                "key": key,
                "v": v,
                "omega_deg": w_deg,
                "label": label,
                "turn_radius_m": radius_m,
                "end_pose": [r3(tr[-1][0]), r3(tr[-1][1]), r3(math.degrees(tr[-1][2]))],
                "arc_pts": [pt3(p[0], p[1]) for p in tr],
            }
        )
    return {
        "x0": [r3(x0[0]), r3(x0[1]), r3(math.degrees(x0[2]))],
        "vs_bounds": [-0.5, 1.0, -40.0, 40.0],
        "samples": out,
    }


def build_chapter2_dynamic_window(cfg: PureConfig) -> dict:
    """Chapter 2: Vs (hardware spec) vs Vd (1-tick motor reachability) -> dw = Vs ∩ Vd."""
    total_vs_grid = int(round((cfg.max_speed - cfg.min_speed) / cfg.v_resolution)) * int(
        round((2.0 * cfg.max_yaw_rate) / cfg.yaw_rate_resolution)
    )
    presets = []
    for key, title, v_cur, w_cur_deg in [
        ("start_rest", "① 起步静止 (v=0.00, ω=0°/s)", 0.0, 0.0),
        ("cruise_turn", "② 巡航左转 (v=0.55, ω=+18°/s)", 0.55, 18.0),
        ("near_limit", "③ 贴近极速边界 (v=0.99, ω=+38°/s)", 0.99, 38.0),
    ]:
        w_rad = math.radians(w_cur_deg)
        x = [0.0, 0.0, 0.0, v_cur, w_rad]
        vd = [
            v_cur - cfg.max_accel * cfg.dt,
            v_cur + cfg.max_accel * cfg.dt,
            w_cur_deg - math.degrees(cfg.max_delta_yaw_rate) * cfg.dt,
            w_cur_deg + math.degrees(cfg.max_delta_yaw_rate) * cfg.dt,
        ]
        dw = calc_dynamic_window_pure(x, cfg)
        n_v = len(np_arange_pure(dw[0], dw[1], cfg.v_resolution))
        n_w = len(np_arange_pure(dw[2], dw[3], cfg.yaw_rate_resolution))
        presets.append(
            {
                "key": key,
                "title": title,
                "v_cur": v_cur,
                "w_cur_deg": w_cur_deg,
                "vd": [r3(v) for v in vd],
                "dw": [
                    r3(dw[0]),
                    r3(dw[1]),
                    r3(math.degrees(dw[2])),
                    r3(math.degrees(dw[3])),
                ],
                "n_candidates": n_v * n_w,
            }
        )
    return {
        "vs": [-0.5, 1.0, -40.0, 40.0],
        "total_vs_grid": total_vs_grid,
        "presets": presets,
    }


def build_chapter3_arc_hit_test(cfg: PureConfig) -> dict:
    """Chapter 3: Direct canvas click hit-testing on 4 candidate 3.0s trajectories
    facing an obstacle cluster on the way to goal (10, 10)!
    """
    # Robot approaching obstacle (4.0, 2.0) and (5.0, 4.0) with goal at (10.0, 10.0)
    x_cur = [2.1, 1.8, math.radians(32.0), 0.75, 0.0]
    goal = [10.0, 10.0]
    ob_sub = [[0.0, 2.0], [4.0, 2.0], [5.0, 4.0], [5.0, 5.0], [5.0, 6.0]]

    cand_specs = [
        ("Arc_A", "候选弧 A（左偏安全快行 ★）", 0.77, 19.0),
        ("Arc_B", "候选弧 B（擦边近掠 · 斥力高）", 0.77, 9.5),
        ("Arc_C", "候选弧 C（撞入安全圈 · ∞ 否决）", 0.77, -6.0),
        ("Arc_D", "候选弧 D（急左偏航且降速）", 0.55, 38.0),
    ]
    candidates = []
    for cid, label, v, w_deg in cand_specs:
        tr = predict_trajectory_pure(x_cur, v, math.radians(w_deg), cfg)
        raw_goal = calc_to_goal_cost_pure(tr, goal)
        c_goal = cfg.to_goal_cost_gain * raw_goal
        c_speed = cfg.speed_cost_gain * (cfg.max_speed - tr[-1][3])
        raw_ob = calc_obstacle_cost_pure(tr, ob_sub, cfg)
        c_ob = cfg.obstacle_cost_gain * raw_ob
        total = c_goal + c_speed + c_ob

        # Minimum center distance for display
        min_d = min(
            math.hypot(p[0] - ox, p[1] - oy) for p in tr for ox, oy in ob_sub
        )
        candidates.append(
            {
                "id": cid,
                "label": label,
                "v": v,
                "omega_deg": w_deg,
                "to_goal_cost": r3(c_goal),
                "speed_cost": r3(c_speed),
                "ob_cost": None if math.isinf(c_ob) else r3(c_ob),
                "final_cost": None if math.isinf(total) else r3(total),
                "collides": math.isinf(c_ob),
                "min_dist_m": r3(min_d),
                "tip_xy": pt3(tr[-1][0], tr[-1][1]),
                "arc_pts": [pt3(p[0], p[1]) for p in tr],
            }
        )

    valid = [c for c in candidates if not c["collides"]]
    best = min(valid, key=lambda c: c["final_cost"])
    assert best["id"] == "Arc_A", f"Expected Arc_A to win, got {best['id']}: {candidates}"

    return {
        "robot_pose": [r3(x_cur[0]), r3(x_cur[1]), r3(math.degrees(x_cur[2]))],
        "robot_radius": cfg.robot_radius,
        "goal": goal,
        "obstacles": ob_sub,
        "best_id": best["id"],
        "candidates": candidates,
    }


def build_chapter4_footprint_comparison() -> dict:
    """Chapter 4: Compare `RobotType.circle` (r=1.0m, diameter 2.0m) vs
    `RobotType.rectangle` (length=1.2m, width=0.5m) through a 1.70m twin-pillar
    gate on the way to goal (10, 10) (obstacle_cost_gain=0.35 so repulsion doesn't
    mask the true geometric collision difference)!
    """
    goal = [10.0, 10.0]
    gate_obs = [
        [3.8, 5.2],
        [5.0, 4.0],
        [2.6, 6.2],
        [6.0, 3.0],
        [1.4, 7.2],
        [7.0, 2.0],
    ]
    res_circle = run_dwa_episode(
        PureConfig(robot_type="circle", obstacle_cost_gain=0.35, ob=gate_obs), goal
    )
    res_rect = run_dwa_episode(
        PureConfig(robot_type="rectangle", obstacle_cost_gain=0.35, ob=gate_obs), goal
    )

    return {
        "goal": goal,
        "obstacles": gate_obs,
        "gate_width_m": r3(math.hypot(5.0 - 3.8, 4.0 - 5.2)),
        "circle": {
            "steps": res_circle["steps"],
            "sim_time": res_circle["sim_time"],
            "path_len": res_circle["path_len"],
            "min_center_dist": res_circle["min_center_dist"],
            "trace": [pt3(p[0], p[1]) for p in res_circle["history"][::2]]
            + [pt3(res_circle["history"][-1][0], res_circle["history"][-1][1])],
            "sample_pose": [
                r3(res_circle["history"][55][0]),
                r3(res_circle["history"][55][1]),
                r3(math.degrees(res_circle["history"][55][2])),
            ],
        },
        "rectangle": {
            "steps": res_rect["steps"],
            "sim_time": res_rect["sim_time"],
            "path_len": res_rect["path_len"],
            "min_center_dist": res_rect["min_center_dist"],
            "trace": [pt3(p[0], p[1]) for p in res_rect["history"][::2]]
            + [pt3(res_rect["history"][-1][0], res_rect["history"][-1][1])],
            "sample_pose": [
                r3(res_rect["history"][48][0]),
                r3(res_rect["history"][48][1]),
                r3(math.degrees(res_rect["history"][48][2])),
            ],
        },
    }


def build_chapter6_experiments() -> dict:
    """Chapter 6: Gain/horizon tradeoffs + classic U-shaped local minimum trap!"""
    goal = [10.0, 10.0]

    # 1. Default balanced
    r_base = run_dwa_episode(PureConfig(robot_type="rectangle"), goal)

    # 2. Aggressive low obstacle cost gain (obstacle_cost_gain = 0.18)
    r_agg = run_dwa_episode(
        PureConfig(robot_type="rectangle", obstacle_cost_gain=0.18), goal
    )

    # 3. Short prediction horizon (predict_time = 1.0s instead of 3.0s)
    r_short = run_dwa_episode(
        PureConfig(robot_type="rectangle", predict_time=1.0), goal
    )

    # 4. Classic U-shaped cul-de-sac obstacle wall blocking straight line to (10, 10)!
    u_wall = [
        [6.2, 4.2],
        [6.6, 4.8],
        [6.9, 5.5],
        [6.9, 6.3],
        [6.5, 6.9],
        [5.8, 7.1],
        [5.0, 7.0],
        [4.3, 6.6],
        [5.5, 3.8],
        [4.7, 3.6],
    ]
    r_utrap = run_dwa_episode(
        PureConfig(robot_type="rectangle", ob=u_wall),
        goal,
        max_steps=160,
    )

    def pack_case(key: str, title: str, sub: str, res: dict, obs: list[list[float]]) -> dict:
        return {
            "key": key,
            "title": title,
            "sub": sub,
            "reached": res["reached"],
            "sim_time": res["sim_time"],
            "path_len": res["path_len"],
            "min_center_dist": res["min_center_dist"],
            "obstacles": obs,
            "trace": [pt3(p[0], p[1]) for p in res["history"][::2]]
            + [pt3(res["history"][-1][0], res["history"][-1][1])],
        }

    return {
        "goal": goal,
        "cases": [
            pack_case(
                "balanced",
                "① 默认均衡权重 (gain_ob=1.0)",
                f"{r_base['sim_time']}s 抵达 · 最近距 {r_base['min_center_dist']:.2f}m",
                r_base,
                DEFAULT_OBSTACLES,
            ),
            pack_case(
                "aggressive",
                "② 低避障权重 (gain_ob=0.18)",
                f"{r_agg['sim_time']}s 贴障穿行 · 最近距 {r_agg['min_center_dist']:.2f}m",
                r_agg,
                DEFAULT_OBSTACLES,
            ),
            pack_case(
                "short_horizon",
                "③ 短预测时域 (predict_time=1.0s)",
                f"{r_short['sim_time']}s 临阵急转 · 最近距 {r_short['min_center_dist']:.2f}m",
                r_short,
                DEFAULT_OBSTACLES,
            ),
            pack_case(
                "u_trap",
                "④ U 型死胡同陷阱 (局部规划盲区!)",
                "钻入凹兜盘旋受困 · 未能抵达!",
                r_utrap,
                u_wall,
            ),
        ],
    }


def main() -> None:
    verify_against_repository_module()

    goal = [10.0, 10.0]
    # Run baseline episode (rectangle matches `if __name__ == '__main__': main(robot_type=RobotType.rectangle)`)
    base_cfg = PureConfig(robot_type="rectangle")
    probe = run_dwa_episode(base_cfg, goal)
    total_steps = probe["steps"]
    snap_steps = {
        0,
        total_steps // 4,
        total_steps // 2,
        (3 * total_steps) // 4,
        total_steps - 1,
    }
    base_run = run_dwa_episode(base_cfg, goal, record_frames=snap_steps)

    ch1 = build_chapter1_velocity_mapping(PureConfig(robot_type="circle"))
    ch2 = build_chapter2_dynamic_window(PureConfig(robot_type="circle"))
    ch3 = build_chapter3_arc_hit_test(PureConfig(robot_type="circle"))
    ch4 = build_chapter4_footprint_comparison()
    ch6 = build_chapter6_experiments()

    vel_series = [
        [
            round(i * base_cfg.dt, 1),
            r3(st[3]),
            r3(math.degrees(st[4])),
        ]
        for i, st in enumerate(base_run["history"][::2])
    ]

    ordered_snaps = [base_run["snapshots"][k] for k in sorted(base_run["snapshots"])]

    payload = {
        "meta": {
            "algorithm_id": "path_planning.dwa",
            "course_id": "dwa_basics",
            "source_module": "PathPlanning/DynamicWindowApproach/dynamic_window_approach.py",
            "dt": base_cfg.dt,
            "predict_time": base_cfg.predict_time,
            "max_speed": base_cfg.max_speed,
            "min_speed": base_cfg.min_speed,
            "max_yaw_rate_deg": 40.0,
            "max_accel": base_cfg.max_accel,
            "max_delta_yaw_rate_deg": 40.0,
            "goal": goal,
            "obstacles": DEFAULT_OBSTACLES,
        },
        "chapter1_mapping": ch1,
        "chapter2_window": ch2,
        "chapter3_hit_test": ch3,
        "chapter4_footprints": ch4,
        "chapter5_closed_loop": {
            "steps": base_run["steps"],
            "sim_time": base_run["sim_time"],
            "path_len": base_run["path_len"],
            "full_trace": [pt3(p[0], p[1]) for p in base_run["history"]],
            "vel_series": vel_series,
            "snapshots": ordered_snaps,
        },
        "chapter6_experiments": ch6,
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.DWA_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"Circle={ch4['circle']['sim_time']}s ({ch4['circle']['path_len']}m) vs "
        f"Rect={ch4['rectangle']['sim_time']}s ({ch4['rectangle']['path_len']}m) | "
        f"U-trap reached={ch6['cases'][3]['reached']}"
    )


if __name__ == "__main__":
    main()

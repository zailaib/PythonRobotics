#!/usr/bin/env python3
"""Generate precomputed fixtures for the Stanley control lesson wireframe.

Uses only the Python standard library so it runs anywhere, while importing and
cross-checking step-for-step against PathTracking/stanley_control/stanley_control.py.

Run from anywhere:
    python3 specs/wireframes/stanley/generate_data.py
"""

import json
import math
from pathlib import Path
import sys
import types


# Exact default parameters from PathTracking/stanley_control/stanley_control.py
K_DEFAULT = 0.5
KP_SPEED = 1.0
DT = 0.1
L_WB = 2.9
MAX_STEER = math.radians(30.0)
REPO_DEFAULT_SPEED_KMH = 30.0

# Vehicle body drawing dimensions (consistent with Pure Pursuit 2.9 m wheelbase car)
BODY_LENGTH = L_WB + 1.0
BODY_WIDTH = 2.0
WHEEL_LEN = 0.6
WHEEL_WIDTH = 0.2

# Baseline initial pose: rear axle (0.0, -2.0), yaw = -15 deg, v = 0.0 m/s
INIT_X = 0.0
INIT_Y = -2.0
INIT_YAW_DEG = -15.0
INIT_YAW = math.radians(INIT_YAW_DEG)
INIT_V = 0.0
LESSON_SPEED_KMH = 12.0


def angle_mod(x):
    return (x + math.pi) % (2.0 * math.pi) - math.pi


def rad2deg(r):
    return r * 180.0 / math.pi


def deg2rad(d):
    return d * math.pi / 180.0


def round_pt(x, y, ndigits=4):
    return [round(x, ndigits), round(y, ndigits)]


def build_course(length=56.0, ds=0.2):
    """56 m C^1 smooth course: 20 m straight + raised-cosine left/right S-bend."""
    n = int(round(length / ds)) + 1
    cx, cy, cyaw = [], [], []
    for i in range(n):
        ix = i * ds
        if ix <= 20.0:
            iy = 0.0
            dy_dx = 0.0
        elif ix <= 36.0:
            iy = 2.4 * (1.0 - math.cos(math.pi * (ix - 20.0) / 16.0))
            dy_dx = 2.4 * (math.pi / 16.0) * math.sin(math.pi * (ix - 20.0) / 16.0)
        elif ix <= 52.0:
            iy = 1.4 + 3.4 * math.cos(math.pi * (ix - 36.0) / 16.0)
            dy_dx = -3.4 * (math.pi / 16.0) * math.sin(math.pi * (ix - 36.0) / 16.0)
        else:
            iy = -2.0
            dy_dx = 0.0
        cx.append(ix)
        cy.append(iy)
        cyaw.append(math.atan2(dy_dx, 1.0))
    return cx, cy, cyaw


class StanleyState:
    """Exact mirror of State in PathTracking/stanley_control/stanley_control.py."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0, v=0.0):
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        self.v = float(v)

    @property
    def fx(self):
        return self.x + L_WB * math.cos(self.yaw)

    @property
    def fy(self):
        return self.y + L_WB * math.sin(self.yaw)

    def clone(self):
        return StanleyState(self.x, self.y, self.yaw, self.v)

    def update(self, acceleration, delta):
        clipped = max(-MAX_STEER, min(MAX_STEER, delta))
        self.x += self.v * math.cos(self.yaw) * DT
        self.y += self.v * math.sin(self.yaw) * DT
        self.yaw = angle_mod(self.yaw + (self.v / L_WB) * math.tan(clipped) * DT)
        self.v += acceleration * DT
        return clipped

    def to_dict(self):
        return {
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "fx": round(self.fx, 4),
            "fy": round(self.fy, 4),
            "yaw": round(self.yaw, 5),
            "yaw_deg": round(rad2deg(self.yaw), 2),
            "v": round(self.v, 4),
        }


def calc_target_index(state, cx, cy):
    """Exact mirror of calc_target_index in stanley_control.py."""
    fx = state.fx
    fy = state.fy
    dx = [fx - icx for icx in cx]
    dy = [fy - icy for icy in cy]
    d = [math.hypot(a, b) for a, b in zip(dx, dy)]
    target_idx = min(range(len(d)), key=d.__getitem__)

    front_axle_vec_x = -math.cos(state.yaw + math.pi / 2.0)
    front_axle_vec_y = -math.sin(state.yaw + math.pi / 2.0)
    error_front_axle = dx[target_idx] * front_axle_vec_x + dy[target_idx] * front_axle_vec_y
    return target_idx, error_front_axle


def run_stanley(
    cx,
    cy,
    cyaw,
    k=K_DEFAULT,
    target_speed_kmh=LESSON_SPEED_KMH,
    mode="full",
    max_time=45.0,
):
    """Simulate Stanley closed-loop tracking.

    mode: "full" | "heading_only" | "crosstrack_only"
    """
    state = StanleyState(INIT_X, INIT_Y, INIT_YAW, INIT_V)
    target_speed = target_speed_kmh / 3.6
    target_idx, _ = calc_target_index(state, cx, cy)
    last_idx = len(cx) - 1
    time = 0.0
    steps = []

    while max_time >= time and last_idx > target_idx:
        before = state.clone()
        ai = KP_SPEED * (target_speed - state.v)

        cur_idx, err_fa = calc_target_index(state, cx, cy)
        if target_idx >= cur_idx:
            cur_idx = target_idx
        target_idx = cur_idx

        theta_e = angle_mod(cyaw[target_idx] - state.yaw)
        theta_d = math.atan2(k * err_fa, state.v)

        if mode == "heading_only":
            raw_delta = theta_e
        elif mode == "crosstrack_only":
            raw_delta = theta_d
        else:
            raw_delta = theta_e + theta_d

        clipped_delta = state.update(ai, raw_delta)

        steps.append(
            {
                "step": len(steps),
                "t": round(time, 2),
                "before": before.to_dict(),
                "after": state.to_dict(),
                "target_index": target_idx,
                "target_point": round_pt(cx[target_idx], cy[target_idx]),
                "cyaw": round(cyaw[target_idx], 5),
                "cyaw_deg": round(rad2deg(cyaw[target_idx]), 2),
                "e": round(err_fa, 4),
                "theta_e": round(theta_e, 5),
                "theta_e_deg": round(rad2deg(theta_e), 2),
                "theta_d": round(theta_d, 5),
                "theta_d_deg": round(rad2deg(theta_d), 2),
                "raw_delta_deg": round(rad2deg(raw_delta), 2),
                "delta": round(clipped_delta, 5),
                "delta_deg": round(rad2deg(clipped_delta), 2),
                "clipped": abs(raw_delta) > MAX_STEER + 1e-6,
                "a": round(ai, 4),
            }
        )
        time += DT

    front_trace = [[st["before"]["fx"], st["before"]["fy"]] for st in steps] + [
        [round(state.fx, 4), round(state.fy, 4)]
    ]
    e_profile = [[st["before"]["fx"], st["e"]] for st in steps]
    delta_deg_profile = [[st["before"]["fx"], st["delta_deg"]] for st in steps]

    near_18 = [abs(st["e"]) for st in steps if 17.5 <= st["before"]["fx"] <= 19.5]
    err_at_18m = near_18[0] if near_18 else abs(steps[-1]["e"])
    # Initial e > 0 (vehicle below road); overshooting above road produces e < 0 -> -e > 0
    straight_overshoot = max(0.0, max(-st["e"] for st in steps if st["before"]["fx"] <= 20.0))
    curve_steps = [abs(st["e"]) for st in steps if st["before"]["fx"] > 21.0]
    curve_max_abs_e = max(curve_steps) if curve_steps else abs(steps[-1]["e"])
    steer_tv = sum(abs(steps[i]["delta"] - steps[i - 1]["delta"]) for i in range(1, len(steps)))
    flips = sum(
        1
        for i in range(2, len(steps))
        if (steps[i]["delta"] - steps[i - 1]["delta"]) * (steps[i - 1]["delta"] - steps[i - 2]["delta"]) < -1e-4
    )

    return {
        "steps": steps,
        "steps_count": len(steps),
        "front_trace": front_trace,
        "e_profile": e_profile,
        "delta_deg_profile": delta_deg_profile,
        "err_at_18m": round(err_at_18m, 3),
        "straight_overshoot": round(straight_overshoot, 3),
        "curve_max_abs_e": round(curve_max_abs_e, 3),
        "steer_tv": round(steer_tv, 2),
        "flips": flips,
    }


def verify_against_repository_module(cx, cy, cyaw, baseline):
    """Import PathTracking/stanley_control/stanley_control.py and verify exact step-by-step match."""
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    try:
        import numpy  # noqa: F401
        import matplotlib.pyplot  # noqa: F401
        import utils.angle  # noqa: F401
        import PathPlanning.CubicSpline.cubic_spline_planner  # noqa: F401
    except ModuleNotFoundError:
        np_stub = types.ModuleType("numpy")
        np_stub.radians = math.radians
        np_stub.cos = math.cos
        np_stub.sin = math.sin
        np_stub.tan = math.tan
        np_stub.pi = math.pi
        np_stub.arctan2 = math.atan2
        np_stub.clip = lambda val, lo, hi: max(lo, min(hi, val))
        np_stub.hypot = lambda dx, dy: [math.hypot(a, b) for a, b in zip(dx, dy)]
        np_stub.argmin = lambda seq: min(range(len(seq)), key=seq.__getitem__)
        np_stub.dot = lambda a, b: a[0] * b[0] + a[1] * b[1]
        sys.modules["numpy"] = np_stub
        sys.modules["matplotlib"] = types.ModuleType("matplotlib")
        sys.modules["matplotlib.pyplot"] = types.ModuleType("matplotlib.pyplot")
        angle_stub = types.ModuleType("utils.angle")
        angle_stub.angle_mod = angle_mod
        sys.modules["utils.angle"] = angle_stub
        cs_pkg = types.ModuleType("PathPlanning.CubicSpline")
        cs_mod = types.ModuleType("PathPlanning.CubicSpline.cubic_spline_planner")
        cs_pkg.cubic_spline_planner = cs_mod
        sys.modules["PathPlanning.CubicSpline"] = cs_pkg
        sys.modules["PathPlanning.CubicSpline.cubic_spline_planner"] = cs_mod

    import PathTracking.stanley_control.stanley_control as repo_st

    repo_state = repo_st.State(x=INIT_X, y=INIT_Y, yaw=INIT_YAW, v=INIT_V)
    target_speed = LESSON_SPEED_KMH / 3.6
    target_idx, _ = repo_st.calc_target_index(repo_state, cx, cy)

    for idx, step in enumerate(baseline["steps"]):
        ai = repo_st.pid_control(target_speed, repo_state.v)
        di, target_idx = repo_st.stanley_control(repo_state, cx, cy, cyaw, target_idx)
        assert target_idx == step["target_index"], f"Step {idx} target_idx mismatch"
        clipped = max(-MAX_STEER, min(MAX_STEER, di))
        assert math.isclose(clipped, step["delta"], rel_tol=1e-4, abs_tol=1e-4)
        repo_state.update(ai, di)
        assert math.isclose(repo_state.x, step["after"]["x"], rel_tol=1e-3, abs_tol=1e-3)
        assert math.isclose(repo_state.y, step["after"]["y"], rel_tol=1e-3, abs_tol=1e-3)


def build_chapter1_poses(cx, cy, cyaw):
    """Compare front-axle vs rear-axle projections on straight and curved segments."""
    specs = [
        ("skew_straight", "直道斜切", 2.0, -1.6, 22.0, 4.0),
        ("curve_entry", "入弯交界处", 18.2, -0.4, 2.0, 4.0),
        ("mid_curve", "弯道跟踪中", 25.0, 1.3, 24.0, 4.0),
    ]
    poses = []
    for key, label, rx, ry, yaw_deg, v in specs:
        st = StanleyState(rx, ry, deg2rad(yaw_deg), v)
        f_idx, err_fa = calc_target_index(st, cx, cy)
        r_dists = [math.hypot(st.x - ix, st.y - iy) for ix, iy in zip(cx, cy)]
        r_idx = min(range(len(r_dists)), key=r_dists.__getitem__)

        theta_e = angle_mod(cyaw[f_idx] - st.yaw)
        theta_d = math.atan2(K_DEFAULT * err_fa, st.v)
        delta = max(-MAX_STEER, min(MAX_STEER, theta_e + theta_d))

        poses.append(
            {
                "key": key,
                "label": label,
                "state": st.to_dict(),
                "rear_proj": round_pt(cx[r_idx], cy[r_idx]),
                "rear_cyaw_deg": round(rad2deg(cyaw[r_idx]), 2),
                "front_proj": round_pt(cx[f_idx], cy[f_idx]),
                "front_cyaw_deg": round(rad2deg(cyaw[f_idx]), 2),
                "e": round(err_fa, 3),
                "delta": round(delta, 5),
                "delta_deg": round(rad2deg(delta), 2),
            }
        )
    return poses


def build_chapter2_poses(cx, cy, cyaw):
    """Four canonical poses on the straight segment (cyaw = 0) showing signs of theta_e and e."""
    v = 4.0
    # Construct from desired front-axle (fx, fy) and yaw_deg so numbers are crystal clear!
    specs = [
        ("offset_only", "姿态 A：偏右但平行", 4.0, -1.5, 0.0),
        ("heading_only", "姿态 B：压线但左歪", 4.0, 0.0, 18.0),
        ("same_sign", "姿态 C：偏右且朝外撇", 4.0, -1.5, -15.0),
        ("opp_sign", "姿态 D：偏右但斜切入路", 4.0, -1.5, 20.0),
    ]
    items = []
    for key, label, fx, fy, yaw_deg in specs:
        yaw = deg2rad(yaw_deg)
        rx = fx - L_WB * math.cos(yaw)
        ry = fy - L_WB * math.sin(yaw)
        st = StanleyState(rx, ry, yaw, v)
        idx, err_fa = calc_target_index(st, cx, cy)
        te = angle_mod(cyaw[idx] - yaw)
        td = math.atan2(K_DEFAULT * err_fa, v)
        raw_d = te + td
        clip_d = max(-MAX_STEER, min(MAX_STEER, raw_d))
        items.append(
            {
                "key": key,
                "label": label,
                "state": st.to_dict(),
                "proj": round_pt(cx[idx], cy[idx]),
                "cyaw_deg": round(rad2deg(cyaw[idx]), 2),
                "e": round(err_fa, 3),
                "theta_e_deg": round(rad2deg(te), 2),
                "theta_d_deg": round(rad2deg(td), 2),
                "raw_delta_deg": round(rad2deg(raw_d), 2),
                "delta": round(clip_d, 5),
                "delta_deg": round(rad2deg(clip_d), 2),
            }
        )
    return items


def build_chapter3_data(cx, cy, cyaw):
    """Static heading alignment example + 3 ablation trajectories."""
    # Static frame on rising curve x ~ 26m where cyaw ~ +25 deg, car yaw = +7 deg -> theta_e = +18 deg
    idx_curve = 130  # x = 26.0 m
    px, py = cx[idx_curve], cy[idx_curve]
    c_ang = cyaw[idx_curve]
    yaw = c_ang - deg2rad(18.0)
    # Place front axle 1.1 m to the right of curve tangent
    nx, ny = math.sin(c_ang), -math.cos(c_ang)
    fx, fy = px + 1.1 * nx, py + 1.1 * ny
    rx, ry = fx - L_WB * math.cos(yaw), fy - L_WB * math.sin(yaw)
    st = StanleyState(rx, ry, yaw, 4.0)
    t_idx, err_fa = calc_target_index(st, cx, cy)
    te = angle_mod(cyaw[t_idx] - st.yaw)

    run_h = run_stanley(cx, cy, cyaw, mode="heading_only", max_time=16.0)
    run_c = run_stanley(cx, cy, cyaw, mode="crosstrack_only", max_time=16.0)
    run_full = run_stanley(cx, cy, cyaw, mode="full", max_time=16.0)

    return {
        "static_pose": {
            "state": st.to_dict(),
            "proj": round_pt(cx[t_idx], cy[t_idx]),
            "cyaw": round(cyaw[t_idx], 5),
            "cyaw_deg": round(rad2deg(cyaw[t_idx]), 2),
            "theta_e": round(te, 5),
            "theta_e_deg": round(rad2deg(te), 2),
            "e": round(err_fa, 3),
        },
        "ablations": {
            "heading_only": run_h["front_trace"],
            "crosstrack_only": run_c["front_trace"],
            "full": run_full["front_trace"],
        },
    }


def build_chapter4_grid():
    """Precomputed theta_d = atan2(k * e, v) table for fixed e = +1.50 m, theta_e = 0."""
    e = 1.50
    fx, fy = 4.0, -1.50
    st = StanleyState(fx - L_WB, fy, 0.0, 2.0)

    speeds = [0.0, 2.0, 5.0, round(30.0 / 3.6, 4)]
    gains = [0.2, 0.5, 1.5]
    records = []
    for k_val in gains:
        for v_val in speeds:
            td = math.atan2(k_val * e, v_val)
            clip_d = max(-MAX_STEER, min(MAX_STEER, td))
            records.append(
                {
                    "k": k_val,
                    "v": v_val,
                    "v_kmh": round(v_val * 3.6, 1),
                    "ke": round(k_val * e, 3),
                    "theta_d": round(td, 5),
                    "theta_d_deg": round(rad2deg(td), 2),
                    "clipped_deg": round(rad2deg(clip_d), 2),
                    "clipped": abs(td) > MAX_STEER + 1e-6,
                }
            )
    return {
        "e": e,
        "base_state": st.to_dict(),
        "proj": [4.0, 0.0],
        "records": records,
    }


def main():
    cx, cy, cyaw = build_course()

    run_k_low = run_stanley(cx, cy, cyaw, k=0.15, target_speed_kmh=12.0)
    run_k_def = run_stanley(cx, cy, cyaw, k=0.50, target_speed_kmh=12.0)
    run_k_high = run_stanley(cx, cy, cyaw, k=10.0, target_speed_kmh=12.0)

    run_v_30 = run_stanley(cx, cy, cyaw, k=0.50, target_speed_kmh=30.0)
    run_v_45 = run_stanley(cx, cy, cyaw, k=0.50, target_speed_kmh=45.0)

    verify_against_repository_module(cx, cy, cyaw, run_k_def)

    # Locate three crisp bookmark steps in run_k_def for Chapter 5:
    # 1) Early saturated positive sum (step 2, t=0.2s)
    # 2) Mid-merge opposing signs (e > 0, theta_d > 0, theta_e < -3 deg)
    # 3) Curve tracking (fx > 25m, |e| < 0.2m, |cyaw_deg| > 15 deg)
    steps_def = run_k_def["steps"]
    bm_sat = next(st["step"] for st in steps_def if st["step"] >= 2 and st["clipped"] and st["theta_e_deg"] > 5)
    bm_damp = next(
        st["step"] for st in steps_def if st["e"] > 0.35 and st["theta_d_deg"] > 5 and st["theta_e_deg"] < -4
    )
    bm_curve = next(
        st["step"] for st in steps_def if st["before"]["fx"] > 25.0 and abs(st["cyaw_deg"]) > 18.0
    )

    # Chapter 6 assertions
    assert run_k_low["err_at_18m"] > 1.0
    assert run_k_def["curve_max_abs_e"] < 0.2
    assert run_k_high["steer_tv"] > run_k_def["steer_tv"] * 5.0
    assert run_k_high["flips"] > 80
    assert run_k_def["curve_max_abs_e"] < run_v_30["curve_max_abs_e"] < run_v_45["curve_max_abs_e"]

    def pack_exp(key, title, badge, is_default, k_val, speed_kmh, run):
        return {
            "key": key,
            "title": title,
            "badge": badge,
            "is_default": is_default,
            "k": k_val,
            "speed_kmh": speed_kmh,
            "steps_count": run["steps_count"],
            "err_at_18m": run["err_at_18m"],
            "straight_overshoot": run["straight_overshoot"],
            "curve_max_abs_e": run["curve_max_abs_e"],
            "steer_tv": run["steer_tv"],
            "flips": run["flips"],
            "front_trace": run["front_trace"],
            "e_profile": run["e_profile"],
            "delta_deg_profile": run["delta_deg_profile"],
        }

    data = {
        "meta": {
            "lesson_id": "stanley_basics",
            "lesson_version": 1,
            "algorithm_id": "path_tracking.stanley",
            "algorithm_version": 1,
            "scope": "precomputed wireframe fixture; not production backend data",
        },
        "params": {
            "k": K_DEFAULT,
            "Kp": KP_SPEED,
            "dt": DT,
            "L": L_WB,
            "LENGTH": BODY_LENGTH,
            "WIDTH": BODY_WIDTH,
            "WHEEL_LEN": WHEEL_LEN,
            "WHEEL_WIDTH": WHEEL_WIDTH,
            "MAX_STEER_RAD": round(MAX_STEER, 5),
            "MAX_STEER_DEG": 30.0,
            "repo_default_speed_kmh": REPO_DEFAULT_SPEED_KMH,
        },
        "reference_path": [[round(x, 3), round(y, 4), round(ya, 5)] for x, y, ya in zip(cx, cy, cyaw)],
        "chapter1_poses": build_chapter1_poses(cx, cy, cyaw),
        "chapter2_poses": build_chapter2_poses(cx, cy, cyaw),
        "chapter3_heading": build_chapter3_data(cx, cy, cyaw),
        "chapter4_crosstrack": build_chapter4_grid(),
        "chapter5_closed_loop": {
            "bookmarks": {
                "saturated": bm_sat,
                "damping": bm_damp,
                "curve": bm_curve,
            },
            "steps": steps_def,
        },
        "chapter6_experiments": {
            "by_k": [
                pack_exp("k_low", "k = 0.15", "增益过弱 · 纠偏迟缓", False, 0.15, 12.0, run_k_low),
                pack_exp("k_def", "k = 0.50", "仓库默认 · 平稳贴合", True, 0.50, 12.0, run_k_def),
                pack_exp("k_high", "k = 10.0", "增益过高 · 高频抖振", False, 10.0, 12.0, run_k_high),
            ],
            "by_speed": [
                pack_exp("v_12", "v = 12 km/h", "低速对照", False, 0.50, 12.0, run_k_def),
                pack_exp("v_30", "v = 30 km/h", "仓库默认车速", True, 0.50, 30.0, run_v_30),
                pack_exp("v_45", "v = 45 km/h", "高速对照", False, 0.50, 45.0, run_v_45),
            ],
        },
    }

    output = Path(__file__).with_name("data.js")
    output.write_text(
        "/* Generated by generate_data.py. Do not edit by hand. */\n"
        "window.STANLEY_WIREFRAME = "
        + json.dumps(data, ensure_ascii=False, indent=2)
        + ";\n",
        encoding="utf-8",
    )

    print("wrote", output)
    print("bookmarks:", data["chapter5_closed_loop"]["bookmarks"])
    for r in data["chapter6_experiments"]["by_k"]:
        print("by_k:", r["title"], "18m:", r["err_at_18m"], "over:", r["straight_overshoot"], "curve:", r["curve_max_abs_e"], "TV:", r["steer_tv"], "flips:", r["flips"])
    for r in data["chapter6_experiments"]["by_speed"]:
        print("by_v:", r["title"], "18m:", r["err_at_18m"], "curve:", r["curve_max_abs_e"], "TV:", r["steer_tv"])


if __name__ == "__main__":
    main()

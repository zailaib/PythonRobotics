#!/usr/bin/env python3
"""Generate precomputed fixtures for the Pure Pursuit lesson wireframe.

This helper uses only the Python standard library so it runs anywhere without
extra packages, while cross-checking every step of the baseline trajectory
against PathTracking/pure_pursuit/pure_pursuit.py.

Run from anywhere:
    python3 specs/wireframes/pure-pursuit/generate_data.py
"""

import json
import math
from pathlib import Path
import sys
import types


# Repository default parameters from PathTracking/pure_pursuit/pure_pursuit.py
K_GAIN = 0.1
LFC_DEFAULT = 2.0
KP_SPEED = 1.0
DT = 0.1
WB = 2.9
LENGTH = WB + 1.0
WIDTH = 2.0
WHEEL_LEN = 0.6
WHEEL_WIDTH = 0.2
MAX_STEER = math.pi / 4.0
TARGET_SPEED_KMH = 10.0
TARGET_SPEED_MPS = TARGET_SPEED_KMH / 3.6

# Baseline initial pose: rear axle at (0.0, -1.2), heading 0 rad, speed 0 m/s
INIT_REAR_X = 0.0
INIT_REAR_Y = -1.2
INIT_CENTER_X = INIT_REAR_X + (WB / 2.0)
INIT_CENTER_Y = INIT_REAR_Y
INIT_YAW = 0.0
INIT_V = 0.0


def angle_mod(x):
    return (x + math.pi) % (2.0 * math.pi) - math.pi


def rad2deg(r):
    return r * 180.0 / math.pi


def deg2rad(d):
    return d * math.pi / 180.0


def round_pt(x, y, ndigits=4):
    return [round(x, ndigits), round(y, ndigits)]


def build_reference_path():
    """40 m smooth C^1 path: 10 m straight lead-in + raised-cosine S-bend."""
    cx = [i * 0.5 for i in range(81)]
    cy = []
    for ix in cx:
        if ix <= 10.0:
            cy.append(0.0)
        elif ix <= 22.0:
            cy.append(2.0 * (1.0 - math.cos(math.pi * (ix - 10.0) / 12.0)))
        elif ix <= 36.0:
            cy.append(1.0 + 3.0 * math.cos(math.pi * (ix - 22.0) / 14.0))
        else:
            cy.append(-2.0)
    return cx, cy


class VehicleState:
    """Exact mirror of PathTracking/pure_pursuit/pure_pursuit.py State (forward mode)."""

    def __init__(self, x=0.0, y=0.0, yaw=0.0, v=0.0):
        self.x = float(x)
        self.y = float(y)
        self.yaw = float(yaw)
        self.v = float(v)
        self.rear_x = self.x - (WB / 2.0) * math.cos(self.yaw)
        self.rear_y = self.y - (WB / 2.0) * math.sin(self.yaw)

    def clone(self):
        return VehicleState(self.x, self.y, self.yaw, self.v)

    def update(self, a, delta):
        self.x += self.v * math.cos(self.yaw) * DT
        self.y += self.v * math.sin(self.yaw) * DT
        self.yaw += self.v / WB * math.tan(delta) * DT
        self.yaw = angle_mod(self.yaw)
        self.v += a * DT
        self.rear_x = self.x - (WB / 2.0) * math.cos(self.yaw)
        self.rear_y = self.y - (WB / 2.0) * math.sin(self.yaw)

    def calc_distance(self, px, py):
        return math.hypot(self.rear_x - px, self.rear_y - py)

    def to_dict(self):
        return {
            "x": round(self.x, 4),
            "y": round(self.y, 4),
            "rear_x": round(self.rear_x, 4),
            "rear_y": round(self.rear_y, 4),
            "yaw": round(self.yaw, 5),
            "yaw_deg": round(rad2deg(self.yaw), 2),
            "v": round(self.v, 4),
        }


def cross_track_error(rx, ry, cx, cy):
    """Signed perpendicular distance from rear axle (rx, ry) to reference polyline."""
    best_d = float("inf")
    best_sign = 1.0
    for i in range(len(cx) - 1):
        ax, ay = cx[i], cy[i]
        bx, by = cx[i + 1], cy[i + 1]
        vx, vy = bx - ax, by - ay
        seg2 = vx * vx + vy * vy
        t = max(0.0, min(1.0, ((rx - ax) * vx + (ry - ay) * vy) / seg2)) if seg2 > 0 else 0.0
        px, py = ax + t * vx, ay + t * vy
        d = math.hypot(rx - px, ry - py)
        if d < best_d:
            best_d = d
            cross = vx * (ry - py) - vy * (rx - px)
            best_sign = 1.0 if cross >= 0.0 else -1.0
    return best_sign * best_d


def compute_tangent_arc(rear_x, rear_y, yaw, tx, ty, num_points=36):
    """Exact circular arc passing through rear=(rear_x, rear_y) tangent to yaw and hitting (tx, ty)."""
    dx = tx - rear_x
    dy = ty - rear_y
    chord = math.hypot(dx, dy)
    alpha = angle_mod(math.atan2(dy, dx) - yaw)

    if chord < 1e-6 or abs(math.sin(alpha)) < 1e-5:
        pts = [
            round_pt(rear_x + dx * (i / (num_points - 1)), rear_y + dy * (i / (num_points - 1)))
            for i in range(num_points)
        ]
        return {
            "radius": None,
            "center": None,
            "chord": round(chord, 4),
            "points": pts,
        }

    # Signed radius (+ left turn, - right turn): chord = 2 * R * sin(alpha)
    r_signed = chord / (2.0 * math.sin(alpha))
    nx = -math.sin(yaw)
    ny = math.cos(yaw)
    cx_arc = rear_x + r_signed * nx
    cy_arc = rear_y + r_signed * ny

    # Verify exact circle membership
    r_abs = abs(r_signed)
    assert math.isclose(math.hypot(rear_x - cx_arc, rear_y - cy_arc), r_abs, rel_tol=1e-9, abs_tol=1e-9)
    assert math.isclose(math.hypot(tx - cx_arc, ty - cy_arc), r_abs, rel_tol=1e-9, abs_tol=1e-9)

    ang_start = math.atan2(rear_y - cy_arc, rear_x - cx_arc)
    # Central angle subtended from rear to target along tangent direction is 2 * alpha
    sweep = 2.0 * alpha
    pts = []
    for i in range(num_points):
        u = i / (num_points - 1)
        ang = ang_start + sweep * u
        pts.append(round_pt(cx_arc + r_abs * math.cos(ang), cy_arc + r_abs * math.sin(ang)))

    return {
        "radius": round(r_abs, 4),
        "signed_radius": round(r_signed, 4),
        "center": round_pt(cx_arc, cy_arc),
        "chord": round(chord, 4),
        "points": pts,
    }


def run_simulation(cx, cy, k=K_GAIN, Lfc=LFC_DEFAULT, target_speed_kmh=TARGET_SPEED_KMH, max_time=30.0):
    """Run Pure Pursuit closed-loop tracking mirroring pure_pursuit.py."""
    state = VehicleState(INIT_CENTER_X, INIT_CENTER_Y, INIT_YAW, INIT_V)
    target_speed = target_speed_kmh / 3.6
    old_nearest = None

    def search_target_index(st):
        nonlocal old_nearest
        if old_nearest is None:
            dists = [st.calc_distance(ix, iy) for ix, iy in zip(cx, cy)]
            ind = min(range(len(dists)), key=dists.__getitem__)
            old_nearest = ind
        else:
            ind = old_nearest
            d_this = st.calc_distance(cx[ind], cy[ind])
            while True:
                d_next = st.calc_distance(cx[ind + 1], cy[ind + 1])
                if d_this < d_next:
                    break
                ind = ind + 1 if (ind + 1) < len(cx) else ind
                d_this = d_next
                if (ind + 1) >= len(cx):
                    break
            old_nearest = ind

        nearest_ind = old_nearest
        Lf = k * st.v + Lfc
        while Lf > st.calc_distance(cx[ind], cy[ind]):
            if (ind + 1) >= len(cx):
                break
            ind += 1
        return nearest_ind, ind, Lf

    _, target_ind, _ = search_target_index(state)
    last_index = len(cx) - 1
    time = 0.0
    steps = []

    while max_time >= time and last_index > target_ind:
        before = state.clone()
        ai = KP_SPEED * (target_speed - state.v)
        nearest_ind, ind, Lf = search_target_index(state)
        if target_ind >= ind:
            ind = target_ind
        target_ind = ind

        tx, ty = cx[ind], cy[ind]
        alpha = angle_mod(math.atan2(ty - state.rear_y, tx - state.rear_x) - state.yaw)
        raw_delta = math.atan2(2.0 * WB * math.sin(alpha) / Lf, 1.0)
        delta = max(-MAX_STEER, min(MAX_STEER, raw_delta))
        cte = cross_track_error(state.rear_x, state.rear_y, cx, cy)

        state.update(ai, delta)
        steps.append(
            {
                "step": len(steps),
                "t": round(time, 2),
                "before": before.to_dict(),
                "after": state.to_dict(),
                "nearest_index": nearest_ind,
                "nearest_point": round_pt(cx[nearest_ind], cy[nearest_ind]),
                "target_index": target_ind,
                "target_point": round_pt(tx, ty),
                "Ld": round(Lf, 4),
                "alpha": round(alpha, 5),
                "alpha_deg": round(rad2deg(alpha), 2),
                "raw_delta_deg": round(rad2deg(raw_delta), 2),
                "delta": round(delta, 5),
                "delta_deg": round(rad2deg(delta), 2),
                "a": round(ai, 4),
                "cte": round(cte, 4),
            }
        )
        time += DT

    final_cte = cross_track_error(state.rear_x, state.rear_y, cx, cy)
    rear_trace = [[st["before"]["rear_x"], st["before"]["rear_y"]] for st in steps] + [
        [round(state.rear_x, 4), round(state.rear_y, 4)]
    ]
    center_trace = [[st["before"]["x"], st["before"]["y"]] for st in steps] + [
        [round(state.x, 4), round(state.y, 4)]
    ]
    cte_profile = [[st["before"]["rear_x"], st["cte"]] for st in steps] + [
        [round(state.rear_x, 4), round(final_cte, 4)]
    ]

    straight_overshoot = max(st["cte"] for st in steps if st["before"]["rear_x"] <= 10.5)
    curve_max_abs_cte = max(abs(st["cte"]) for st in steps if st["before"]["rear_x"] > 12.0)
    steer_tv = sum(abs(steps[i]["delta"] - steps[i - 1]["delta"]) for i in range(1, len(steps)))

    return {
        "steps": steps,
        "steps_count": len(steps),
        "duration": round(len(steps) * DT, 2),
        "rear_trace": rear_trace,
        "center_trace": center_trace,
        "cte_profile": cte_profile,
        "straight_overshoot": round(straight_overshoot, 3),
        "curve_max_abs_cte": round(curve_max_abs_cte, 3),
        "steer_tv": round(steer_tv, 2),
    }


def verify_against_repository_module(cx, cy, baseline):
    """Import PathTracking/pure_pursuit/pure_pursuit.py (with minimal stubs if numpy is absent) and verify exact match."""
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    try:
        import numpy  # noqa: F401
        import matplotlib.pyplot  # noqa: F401
        import utils.angle  # noqa: F401
    except ModuleNotFoundError:
        np_stub = types.ModuleType("numpy")
        np_stub.hypot = lambda dx, dy: [math.hypot(a, b) for a, b in zip(dx, dy)]
        np_stub.argmin = lambda seq: min(range(len(seq)), key=seq.__getitem__)
        np_stub.clip = lambda val, lo, hi: max(lo, min(hi, val))
        np_stub.pi = math.pi
        sys.modules["numpy"] = np_stub
        sys.modules["matplotlib"] = types.ModuleType("matplotlib")
        sys.modules["matplotlib.pyplot"] = types.ModuleType("matplotlib.pyplot")
        angle_stub = types.ModuleType("utils.angle")
        angle_stub.angle_mod = angle_mod
        sys.modules["utils.angle"] = angle_stub

    import PathTracking.pure_pursuit.pure_pursuit as repo_pp

    repo_state = repo_pp.State(x=INIT_CENTER_X, y=INIT_CENTER_Y, yaw=INIT_YAW, v=INIT_V, is_reverse=False)
    repo_course = repo_pp.TargetCourse(cx, cy)
    target_ind, _ = repo_course.search_target_index(repo_state)

    for idx, step in enumerate(baseline["steps"]):
        ai = repo_pp.proportional_control(TARGET_SPEED_MPS, repo_state.v)
        di, target_ind = repo_pp.pure_pursuit_steer_control(repo_state, repo_course, target_ind)
        assert target_ind == step["target_index"], f"Step {idx} target_ind mismatch"
        assert math.isclose(di, step["delta"], rel_tol=1e-4, abs_tol=1e-4), f"Step {idx} delta mismatch"
        repo_state.update(ai, di)
        assert math.isclose(repo_state.x, step["after"]["x"], rel_tol=1e-3, abs_tol=1e-3)
        assert math.isclose(repo_state.y, step["after"]["y"], rel_tol=1e-3, abs_tol=1e-3)


def build_open_loop_demos():
    """Chapter 1 open-loop trajectories to contrast with closed-loop Pure Pursuit."""
    traces = {}
    for key, steer_deg in [("zero", 0.0), ("fixed_left", 8.0)]:
        st = VehicleState(INIT_CENTER_X, INIT_CENTER_Y, INIT_YAW, TARGET_SPEED_MPS)
        delta = deg2rad(steer_deg)
        pts = [round_pt(st.rear_x, st.rear_y)]
        for _ in range(55):
            st.update(0.0, delta)
            pts.append(round_pt(st.rear_x, st.rear_y))
        traces[key] = pts
    return traces


def build_chapter2_kinematics():
    """Chapter 2 manual steering response for 1 step (0.1 s) and 5 steps (0.5 s)."""
    options = []
    for key, label, steer_deg in [
        ("left", "左打 δ = +20°", 20.0),
        ("straight", "回正 δ = 0°", 0.0),
        ("right", "右打 δ = -20°", -20.0),
    ]:
        st = VehicleState(INIT_CENTER_X, INIT_CENTER_Y, INIT_YAW, TARGET_SPEED_MPS)
        delta = deg2rad(steer_deg)
        frames = [
            {
                "step": 0,
                "t": 0.0,
                "state": st.to_dict(),
                "dy_center": 0.0,
            }
        ]
        for s in range(1, 6):
            st.update(0.0, delta)
            frames.append(
                {
                    "step": s,
                    "t": round(s * DT, 1),
                    "state": st.to_dict(),
                    "dy_center": round(st.y - INIT_CENTER_Y, 4),
                }
            )
        options.append(
            {
                "key": key,
                "label": label,
                "steer_deg": steer_deg,
                "steer_rad": round(delta, 5),
                "frames": frames,
            }
        )
    return options


def build_chapter3_4_geometry(cx, cy):
    """Static pose on straight section: rear=(2.0, -1.2), yaw=0, v=2.0 m/s."""
    rear_x, rear_y = 2.0, -1.2
    yaw = 0.0
    v = 2.0
    st = VehicleState(rear_x + WB / 2.0, rear_y, yaw, v)

    dists = [st.calc_distance(ix, iy) for ix, iy in zip(cx, cy)]
    nearest_ind = min(range(len(dists)), key=dists.__getitem__)
    assert (cx[nearest_ind], cy[nearest_ind]) == (2.0, 0.0)

    presets = []
    for key, lfc, is_default in [
        ("lfc_1_5", 1.5, False),
        ("lfc_2_0", 2.0, True),
        ("lfc_3_2", 3.2, False),
        ("lfc_4_5", 4.5, False),
    ]:
        ld = K_GAIN * v + lfc
        ind = nearest_ind
        while ld > st.calc_distance(cx[ind], cy[ind]) and (ind + 1) < len(cx):
            ind += 1
        tx, ty = cx[ind], cy[ind]
        alpha = angle_mod(math.atan2(ty - rear_y, tx - rear_x) - yaw)
        raw_delta = math.atan2(2.0 * WB * math.sin(alpha) / ld, 1.0)
        clipped_delta = max(-MAX_STEER, min(MAX_STEER, raw_delta))
        arc = compute_tangent_arc(rear_x, rear_y, yaw, tx, ty)
        presets.append(
            {
                "key": key,
                "Lfc": lfc,
                "is_default": is_default,
                "Ld": round(ld, 3),
                "target_index": ind,
                "target_point": round_pt(tx, ty),
                "alpha_rad": round(alpha, 5),
                "alpha_deg": round(rad2deg(alpha), 2),
                "raw_delta_deg": round(rad2deg(raw_delta), 2),
                "delta_rad": round(clipped_delta, 5),
                "delta_deg": round(rad2deg(clipped_delta), 2),
                "clipped": abs(raw_delta) > MAX_STEER + 1e-6,
                "arc": arc,
            }
        )

    # Speed increase demo for Chapter 3 question: v = 8.0 m/s with default Lfc = 2.0
    v_fast = 8.0
    ld_fast = K_GAIN * v_fast + 2.0
    ind_fast = nearest_ind
    while ld_fast > st.calc_distance(cx[ind_fast], cy[ind_fast]) and (ind_fast + 1) < len(cx):
        ind_fast += 1

    return {
        "pose": st.to_dict(),
        "nearest": {
            "index": nearest_ind,
            "point": round_pt(cx[nearest_ind], cy[nearest_ind]),
            "distance": round(dists[nearest_ind], 3),
            "alpha_deg": 90.0,
            "clipped_delta_deg": 45.0,
        },
        "presets": presets,
        "speed_question": {
            "v_slow": 2.0,
            "Ld_slow": 2.2,
            "target_slow": [4.0, 0.0],
            "v_fast": v_fast,
            "Ld_fast": round(ld_fast, 2),
            "target_fast": round_pt(cx[ind_fast], cy[ind_fast]),
        },
    }


def build_chapter5_microsteps(baseline):
    """Attach tangent arcs to baseline steps for interactive closed-loop stepping."""
    enriched = []
    # Include steps 0..157, with tangent arcs precomputed for smooth micro-stepping
    for st in baseline["steps"]:
        b = st["before"]
        tx, ty = st["target_point"]
        arc = compute_tangent_arc(b["rear_x"], b["rear_y"], b["yaw"], tx, ty, num_points=24)
        item = dict(st)
        item["arc"] = arc
        enriched.append(item)
    return {
        "initial_step_index": 12,
        "steps": enriched,
    }


def main():
    cx, cy = build_reference_path()

    run_short = run_simulation(cx, cy, Lfc=0.8, target_speed_kmh=10.0)
    run_default = run_simulation(cx, cy, Lfc=2.0, target_speed_kmh=10.0)
    run_long = run_simulation(cx, cy, Lfc=6.5, target_speed_kmh=10.0)

    run_v25 = run_simulation(cx, cy, Lfc=2.0, target_speed_kmh=25.0)
    run_v40 = run_simulation(cx, cy, Lfc=2.0, target_speed_kmh=40.0)

    verify_against_repository_module(cx, cy, run_default)

    ch2 = build_chapter2_kinematics()
    left_frames = ch2[0]["frames"]
    assert math.isclose(left_frames[1]["dy_center"], 0.0, abs_tol=1e-9)
    assert left_frames[1]["state"]["yaw_deg"] > 1.9
    assert left_frames[5]["dy_center"] > 0.08

    ch34 = build_chapter3_4_geometry(cx, cy)
    by_key = {p["key"]: p for p in ch34["presets"]}
    assert by_key["lfc_2_0"]["target_point"] == [4.0, 0.0]
    assert by_key["lfc_4_5"]["target_point"] == [7.0, 0.0]
    assert by_key["lfc_4_5"]["delta_deg"] < by_key["lfc_3_2"]["delta_deg"] < by_key["lfc_2_0"]["delta_deg"]
    assert by_key["lfc_4_5"]["arc"]["radius"] > by_key["lfc_3_2"]["arc"]["radius"] > by_key["lfc_2_0"]["arc"]["radius"]

    # Chapter 6 assertions: short oscillates strongly, default tracks best, long cuts corner
    assert run_short["straight_overshoot"] > 2.5
    assert run_short["curve_max_abs_cte"] > 4.0
    assert run_default["curve_max_abs_cte"] < 0.7
    assert run_long["curve_max_abs_cte"] > run_default["curve_max_abs_cte"] + 0.3
    assert run_short["steer_tv"] > run_default["steer_tv"] > run_long["steer_tv"]
    assert run_default["curve_max_abs_cte"] < run_v25["curve_max_abs_cte"] < run_v40["curve_max_abs_cte"]

    def pack_exp(key, title, badge, is_default, lfc, speed_kmh, run):
        v_mps = speed_kmh / 3.6
        return {
            "key": key,
            "title": title,
            "badge": badge,
            "is_default": is_default,
            "Lfc": lfc,
            "speed_kmh": speed_kmh,
            "steady_Ld": round(K_GAIN * v_mps + lfc, 2),
            "steps_count": run["steps_count"],
            "duration": run["duration"],
            "straight_overshoot": run["straight_overshoot"],
            "curve_max_abs_cte": run["curve_max_abs_cte"],
            "steer_tv": run["steer_tv"],
            "rear_trace": run["rear_trace"],
            "cte_profile": run["cte_profile"],
        }

    data = {
        "meta": {
            "lesson_id": "pure_pursuit_basics",
            "lesson_version": 1,
            "algorithm_id": "path_tracking.pure_pursuit",
            "algorithm_version": 1,
            "scope": "precomputed wireframe fixture; not production backend data",
        },
        "params": {
            "WB": WB,
            "LENGTH": LENGTH,
            "WIDTH": WIDTH,
            "WHEEL_LEN": WHEEL_LEN,
            "WHEEL_WIDTH": WHEEL_WIDTH,
            "MAX_STEER_RAD": round(MAX_STEER, 5),
            "MAX_STEER_DEG": 45.0,
            "k": K_GAIN,
            "Lfc": LFC_DEFAULT,
            "Kp": KP_SPEED,
            "dt": DT,
            "target_speed_kmh": TARGET_SPEED_KMH,
            "target_speed_mps": round(TARGET_SPEED_MPS, 4),
        },
        "reference_path": [[round(x, 3), round(y, 4)] for x, y in zip(cx, cy)],
        "chapter1": {
            "initial": run_default["steps"][0]["before"],
            "first_step": run_default["steps"][0],
            "open_loop": build_open_loop_demos(),
            "closed_loop_rear": run_default["rear_trace"],
        },
        "chapter2_kinematics": ch2,
        "chapter3_4_geometry": ch34,
        "chapter5_closed_loop": build_chapter5_microsteps(run_default),
        "chapter6_experiments": {
            "by_lfc": [
                pack_exp("lfc_short", "Lfc = 0.8 m", "过短前视 · 剧烈振荡", False, 0.8, 10.0, run_short),
                pack_exp("lfc_default", "Lfc = 2.0 m", "仓库默认 · 折中平稳", True, 2.0, 10.0, run_default),
                pack_exp("lfc_long", "Lfc = 6.5 m", "过长前视 · 弯道切角", False, 6.5, 10.0, run_long),
            ],
            "by_speed": [
                pack_exp("spd_10", "v = 10 km/h", "仓库默认车速", True, 2.0, 10.0, run_default),
                pack_exp("spd_25", "v = 25 km/h", "中速对照", False, 2.0, 25.0, run_v25),
                pack_exp("spd_40", "v = 40 km/h", "高速对照", False, 2.0, 40.0, run_v40),
            ],
        },
    }

    output = Path(__file__).with_name("data.js")
    output.write_text(
        "/* Generated by generate_data.py. Do not edit by hand. */\n"
        "window.PURE_PURSUIT_WIREFRAME = "
        + json.dumps(data, ensure_ascii=False, indent=2)
        + ";\n",
        encoding="utf-8",
    )

    print("wrote", output)
    print("ch3/4 presets:", [(p["Lfc"], p["target_point"], p["alpha_deg"], p["delta_deg"], p["arc"]["radius"]) for p in ch34["presets"]])
    print("exp Lfc=0.8:", run_short["steps_count"], "overshoot", run_short["straight_overshoot"], "curve_max", run_short["curve_max_abs_cte"])
    print("exp Lfc=2.0:", run_default["steps_count"], "overshoot", run_default["straight_overshoot"], "curve_max", run_default["curve_max_abs_cte"])
    print("exp Lfc=6.5:", run_long["steps_count"], "overshoot", run_long["straight_overshoot"], "curve_max", run_long["curve_max_abs_cte"])


if __name__ == "__main__":
    main()

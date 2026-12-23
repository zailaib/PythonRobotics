#!/usr/bin/env python3
"""Precompute deterministic teaching data for the RRT clickable wireframe.

All tree expansions, nearest-node lookups, discretized steer segments, collision
checks, and goal connection attempts strictly follow PathPlanning/RRT/rrt.py and
are cross-verified step-for-step against the repository's RRT class.
"""

from __future__ import annotations

from collections import deque
import heapq
import json
import math
from pathlib import Path
import random
import sys
import types

START = [1.5, 1.5]
GOAL = [13.0, 12.5]
RAND_AREA = [0.0, 15.0]

# Default parameters from PathPlanning/RRT/rrt.py (RRT.__init__)
EXPAND_DIS_DEFAULT = 3.0
PATH_RESOLUTION_DEFAULT = 0.5
GOAL_SAMPLE_RATE_DEFAULT = 5
MAX_ITER_DEFAULT = 500
ROBOT_RADIUS_DEFAULT = 0.0

BASELINE_SEED = 1188
ALT_SEEDS = [1188, 136, 42]

# 8 circular obstacles [x, y, radius] creating a central diagonal barrier,
# upper/lower corridors, and a small gatekeeper obstacle near the goal.
OBSTACLES = [
    [4.8, 6.2, 1.65],
    [6.7, 4.9, 1.65],
    [8.6, 3.6, 1.55],
    [3.6, 10.6, 1.55],
    [7.2, 11.4, 1.55],
    [9.6, 8.6, 1.65],
    [12.2, 6.8, 1.55],
    [11.3, 11.1, 0.95],
]


def r3(val: float) -> float:
    return round(float(val), 3)


def r2(val: float) -> float:
    return round(float(val), 2)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def steer_exact(
    fx: float,
    fy: float,
    tx: float,
    ty: float,
    extend_length: float = EXPAND_DIS_DEFAULT,
    path_resolution: float = PATH_RESOLUTION_DEFAULT,
) -> tuple[float, float, list[float], list[float], float, float]:
    """Exact mirror of RRT.steer in PathPlanning/RRT/rrt.py."""
    dx = tx - fx
    dy = ty - fy
    raw_d = math.hypot(dx, dy)
    theta = math.atan2(dy, dx)

    path_x = [fx]
    path_y = [fy]
    nx, ny = fx, fy

    eff_len = raw_d if extend_length > raw_d else extend_length
    n_expand = math.floor(eff_len / path_resolution)
    for _ in range(n_expand):
        nx += path_resolution * math.cos(theta)
        ny += path_resolution * math.sin(theta)
        path_x.append(nx)
        path_y.append(ny)

    rem_d = math.hypot(tx - nx, ty - ny)
    if rem_d <= path_resolution:
        path_x.append(tx)
        path_y.append(ty)
        nx, ny = tx, ty

    return nx, ny, path_x, path_y, raw_d, theta


def check_collision_detailed(
    path_x: list[float],
    path_y: list[float],
    obstacles: list[list[float]],
    robot_radius: float = ROBOT_RADIUS_DEFAULT,
) -> dict:
    """Exact mirror of RRT.check_collision, plus diagnostic teaching facts.

    Note: PathPlanning/RRT/rrt.py checks obstacle-by-obstacle over all path
    points (`if min(d_list) <= (size + robot_radius)**2: return False`). The
    boolean `safe` result is identical regardless of loop order; for visual
    diagnostics we also record the earliest point along the steered segment
    that enters an obstacle disk.
    """
    first_hit = None
    min_clearance = float("inf")

    for pt_idx, (px, py) in enumerate(zip(path_x, path_y)):
        for obs_idx, (ox, oy, size) in enumerate(obstacles):
            eff_r = size + robot_radius
            dist_sq = (ox - px) ** 2 + (oy - py) ** 2
            clearance = math.sqrt(dist_sq) - eff_r
            if clearance < min_clearance:
                min_clearance = clearance
            if dist_sq <= eff_r**2 and first_hit is None:
                first_hit = {
                    "point_index": pt_idx,
                    "point": pt3(px, py),
                    "obstacle_index": obs_idx,
                    "obstacle": [ox, oy, size],
                }

    return {
        "safe": first_hit is None,
        "min_clearance": r3(min_clearance),
        "collision": first_hit,
    }


def compute_polyline_length(pts: list[list[float]]) -> float:
    if len(pts) < 2:
        return 0.0
    return sum(
        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        for i in range(len(pts) - 1)
    )


def run_rrt_instrumented(
    seed: int,
    expand_dis: float = EXPAND_DIS_DEFAULT,
    path_resolution: float = PATH_RESOLUTION_DEFAULT,
    goal_sample_rate: int = GOAL_SAMPLE_RATE_DEFAULT,
    max_iter: int = MAX_ITER_DEFAULT,
    robot_radius: float = ROBOT_RADIUS_DEFAULT,
    record_steps: bool = True,
) -> dict:
    """Execute RRT with exact repository PRNG consumption and collision semantics."""
    random.seed(seed)
    nodes = [
        {
            "id": 0,
            "x": float(START[0]),
            "y": float(START[1]),
            "parent": None,
        }
    ]

    iterations = []
    rejected_branches = []
    blocked_goal_attempts = []
    goal_sample_count = 0
    found = False
    final_path_goal_to_start: list[list[float]] | None = None
    connected_iter: int | None = None
    goal_connect_segment: dict | None = None

    for it in range(max_iter):
        rand_roll = random.randint(0, 100)
        if rand_roll > goal_sample_rate:
            rx = random.uniform(RAND_AREA[0], RAND_AREA[1])
            ry = random.uniform(RAND_AREA[0], RAND_AREA[1])
            is_goal_sample = False
        else:
            rx, ry = float(GOAL[0]), float(GOAL[1])
            is_goal_sample = True
            goal_sample_count += 1

        dlist = [(n["x"] - rx) ** 2 + (n["y"] - ry) ** 2 for n in nodes]
        near_idx = dlist.index(min(dlist))
        near_node = nodes[near_idx]

        nx, ny, px, py, raw_d, theta = steer_exact(
            near_node["x"],
            near_node["y"],
            rx,
            ry,
            extend_length=expand_dis,
            path_resolution=path_resolution,
        )
        col_res = check_collision_detailed(px, py, OBSTACLES, robot_radius)

        added_node_id = None
        if col_res["safe"]:
            added_node_id = len(nodes)
            nodes.append(
                {
                    "id": added_node_id,
                    "x": nx,
                    "y": ny,
                    "parent": near_idx,
                }
            )
        else:
            rejected_branches.append(
                {
                    "iter": it,
                    "from_id": near_idx,
                    "from": pt3(near_node["x"], near_node["y"]),
                    "to": pt3(nx, ny),
                    "sample": pt3(rx, ry),
                    "is_goal_sample": is_goal_sample,
                    "collision_point": col_res["collision"]["point"],
                    "obstacle_index": col_res["collision"]["obstacle_index"],
                }
            )

        # Exact goal connection check on self.node_list[-1] from rrt.py
        last_node = nodes[-1]
        dist_to_goal = math.hypot(last_node["x"] - GOAL[0], last_node["y"] - GOAL[1])
        goal_check = None
        if dist_to_goal <= expand_dis:
            gx, gy, gpx, gpy, _, _ = steer_exact(
                last_node["x"],
                last_node["y"],
                GOAL[0],
                GOAL[1],
                extend_length=expand_dis,
                path_resolution=path_resolution,
            )
            g_col = check_collision_detailed(gpx, gpy, OBSTACLES, robot_radius)
            goal_check = {
                "from_id": last_node["id"],
                "from": pt3(last_node["x"], last_node["y"]),
                "dist_to_goal": r3(dist_to_goal),
                "safe": g_col["safe"],
                "check_points": [pt3(ax, ay) for ax, ay in zip(gpx, gpy)],
                "collision": g_col["collision"],
            }
            if g_col["safe"]:
                found = True
                connected_iter = it
                goal_connect_segment = goal_check
                # Exact mirror of generate_final_course(len(self.node_list) - 1)
                path = [[float(GOAL[0]), float(GOAL[1])]]
                walk_idx: int | None = len(nodes) - 1
                while walk_idx is not None:
                    nd = nodes[walk_idx]
                    path.append([nd["x"], nd["y"]])
                    walk_idx = nd["parent"]
                final_path_goal_to_start = path
            elif col_res["safe"]:
                blocked_goal_attempts.append(
                    {
                        "iter": it,
                        "node_id": last_node["id"],
                        "node": pt3(last_node["x"], last_node["y"]),
                        "dist_to_goal": r3(dist_to_goal),
                        "collision_point": g_col["collision"]["point"],
                        "obstacle_index": g_col["collision"]["obstacle_index"],
                        "check_points": [pt3(ax, ay) for ax, ay in zip(gpx, gpy)],
                    }
                )

        if record_steps:
            iterations.append(
                {
                    "iter": it,
                    "sample": pt3(rx, ry),
                    "is_goal_sample": is_goal_sample,
                    "nearest_id": near_idx,
                    "from": pt3(near_node["x"], near_node["y"]),
                    "candidate": pt3(nx, ny),
                    "raw_dist": r3(raw_d),
                    "step_len": r3(math.hypot(nx - near_node["x"], ny - near_node["y"])),
                    "theta_deg": r2(math.degrees(theta)),
                    "safe": col_res["safe"],
                    "added_node_id": added_node_id,
                    "collision": col_res["collision"],
                    "goal_check": goal_check,
                }
            )

        if found:
            break

    iters_used = (connected_iter + 1) if found and connected_iter is not None else max_iter
    path_start_to_goal = (
        [pt3(px, py) for px, py in reversed(final_path_goal_to_start)]
        if final_path_goal_to_start is not None
        else None
    )
    path_length = (
        r2(compute_polyline_length(final_path_goal_to_start))
        if final_path_goal_to_start is not None
        else None
    )

    tree_nodes_out = [
        {
            "id": n["id"],
            "x": r3(n["x"]),
            "y": r3(n["y"]),
            "parent": n["parent"],
        }
        for n in nodes
    ]

    return {
        "seed": seed,
        "params": {
            "expand_dis": expand_dis,
            "path_resolution": path_resolution,
            "goal_sample_rate": goal_sample_rate,
            "max_iter": max_iter,
            "robot_radius": robot_radius,
        },
        "found": found,
        "iters_used": iters_used,
        "node_count": len(nodes),
        "rejected_count": len(rejected_branches),
        "goal_sample_count": goal_sample_count,
        "path_length": path_length,
        "path_hops": (len(path_start_to_goal) - 1) if path_start_to_goal else None,
        "path": path_start_to_goal,
        "path_goal_to_start": (
            [pt3(px, py) for px, py in final_path_goal_to_start]
            if final_path_goal_to_start is not None
            else None
        ),
        "nodes": tree_nodes_out,
        "rejected_branches": rejected_branches,
        "blocked_goal_attempts": blocked_goal_attempts,
        "goal_connect_segment": goal_connect_segment,
        "iterations": iterations,
        "_raw_nodes": nodes,
        "_raw_path_goal_to_start": final_path_goal_to_start,
    }


def strip_raw(run_dict: dict, keep_iterations: bool = True) -> dict:
    out = {k: v for k, v in run_dict.items() if not k.startswith("_raw")}
    if not keep_iterations:
        out.pop("iterations", None)
    return out


def verify_against_repository_module(runs_to_verify: list[dict]) -> None:
    """Import PathPlanning/RRT/rrt.py directly and verify exact agreement."""
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    try:
        import matplotlib.pyplot  # noqa: F401
        import numpy  # noqa: F401
    except ModuleNotFoundError:
        mpl_stub = types.ModuleType("matplotlib")
        plt_stub = types.ModuleType("matplotlib.pyplot")
        mpl_stub.pyplot = plt_stub
        sys.modules["matplotlib"] = mpl_stub
        sys.modules["matplotlib.pyplot"] = plt_stub
        np_stub = types.ModuleType("numpy")
        np_stub.deg2rad = math.radians
        sys.modules["numpy"] = np_stub

    import PathPlanning.RRT.rrt as repo_rrt

    for run in runs_to_verify:
        p = run["params"]
        random.seed(run["seed"])
        planner = repo_rrt.RRT(
            start=START,
            goal=GOAL,
            obstacle_list=[tuple(o) for o in OBSTACLES],
            rand_area=RAND_AREA,
            expand_dis=p["expand_dis"],
            path_resolution=p["path_resolution"],
            goal_sample_rate=p["goal_sample_rate"],
            max_iter=p["max_iter"],
            robot_radius=p["robot_radius"],
        )
        repo_path = planner.planning(animation=False)

        assert (repo_path is not None) == run["found"], (
            f"Found mismatch on seed={run['seed']} params={p}"
        )
        assert len(planner.node_list) == run["node_count"], (
            f"Node count mismatch: {len(planner.node_list)} vs {run['node_count']}"
        )

        for idx, (r_node, our_node) in enumerate(zip(planner.node_list, run["_raw_nodes"])):
            assert math.isclose(r_node.x, our_node["x"], abs_tol=1e-9), f"Node {idx} x mismatch"
            assert math.isclose(r_node.y, our_node["y"], abs_tol=1e-9), f"Node {idx} y mismatch"
            if idx == 0:
                assert r_node.parent is None and our_node["parent"] is None
            else:
                parent_idx = planner.node_list.index(r_node.parent)
                assert parent_idx == our_node["parent"], f"Node {idx} parent mismatch"

        if repo_path is not None:
            our_path = run["_raw_path_goal_to_start"]
            assert our_path is not None and len(repo_path) == len(our_path)
            for (rx, ry), (ox, oy) in zip(repo_path, our_path):
                assert math.isclose(rx, ox, abs_tol=1e-9)
                assert math.isclose(ry, oy, abs_tol=1e-9)


def circle_intersects_rect(cx: float, cy: float, r: float, x0: float, y0: float, x1: float, y1: float) -> bool:
    nearest_x = max(x0, min(cx, x1))
    nearest_y = max(y0, min(cy, y1))
    return (cx - nearest_x) ** 2 + (cy - nearest_y) ** 2 <= r**2


def build_grid_overlay(res: float) -> dict:
    cols = int(round((RAND_AREA[1] - RAND_AREA[0]) / res))
    rows = int(round((RAND_AREA[1] - RAND_AREA[0]) / res))
    occupied = set()
    occupied_list = []

    for c in range(cols):
        x0 = RAND_AREA[0] + c * res
        x1 = x0 + res
        for r in range(rows):
            y0 = RAND_AREA[0] + r * res
            y1 = y0 + res
            if any(circle_intersects_rect(ox, oy, rad, x0, y0, x1, y1) for ox, oy, rad in OBSTACLES):
                occupied.add((c, r))
                occupied_list.append([c, r])

    sc = min(cols - 1, int((START[0] - RAND_AREA[0]) // res))
    sr = min(rows - 1, int((START[1] - RAND_AREA[0]) // res))
    gc = min(cols - 1, int((GOAL[0] - RAND_AREA[0]) // res))
    gr = min(rows - 1, int((GOAL[1] - RAND_AREA[0]) // res))

    # Check 8-connected reachability on free cells
    reachable = False
    if (sc, sr) not in occupied and (gc, gr) not in occupied:
        q = deque([(sc, sr)])
        seen = {(sc, sr)}
        moves = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
        while q:
            cc, cr = q.popleft()
            if (cc, cr) == (gc, gr):
                reachable = True
                break
            for dc, dr in moves:
                nc, nr = cc + dc, cr + dr
                if 0 <= nc < cols and 0 <= nr < rows and (nc, nr) not in occupied and (nc, nr) not in seen:
                    # Prevent diagonal corner-cutting across two blocked cells
                    if dc != 0 and dr != 0 and ((cc + dc, cr) in occupied and (cc, cr + dr) in occupied):
                        continue
                    seen.add((nc, nr))
                    q.append((nc, nr))

    return {
        "resolution": res,
        "cols": cols,
        "rows": rows,
        "total_cells": cols * rows,
        "occupied_count": len(occupied_list),
        "free_count": cols * rows - len(occupied_list),
        "reachable": reachable,
        "start_cell": [sc, sr],
        "goal_cell": [gc, gr],
        "occupied": occupied_list if cols <= 20 else [],
    }


def build_chapter2_cases(baseline: dict) -> dict:
    """Build detailed single-iteration facts for it=6 (accepted) and it=7 (collision)."""
    raw_nodes = baseline["_raw_nodes"]
    it6 = baseline["iterations"][6]
    it7 = baseline["iterations"][7]
    assert it6["safe"] and it6["added_node_id"] == 6
    assert not it7["safe"]

    def build_case(step_rec: dict, tree_count: int) -> dict:
        sx, sy = step_rec["sample"]
        sub_nodes = raw_nodes[:tree_count]
        node_facts = []
        for nd in sub_nodes:
            d_sample = math.hypot(nd["x"] - sx, nd["y"] - sy)
            d_goal = math.hypot(nd["x"] - GOAL[0], nd["y"] - GOAL[1])
            node_facts.append(
                {
                    "id": nd["id"],
                    "label": "S (N0)" if nd["id"] == 0 else f"N{nd['id']}",
                    "x": r3(nd["x"]),
                    "y": r3(nd["y"]),
                    "parent": nd["parent"],
                    "dist_to_sample": r2(d_sample),
                    "dist_to_goal": r2(d_goal),
                }
            )
        closest_goal_node = min(node_facts, key=lambda item: item["dist_to_goal"])
        near_node = sub_nodes[step_rec["nearest_id"]]
        nx, ny, px, py, raw_d, theta = steer_exact(
            near_node["x"], near_node["y"], sx, sy, EXPAND_DIS_DEFAULT, PATH_RESOLUTION_DEFAULT
        )
        col_res = check_collision_detailed(px, py, OBSTACLES, ROBOT_RADIUS_DEFAULT)
        return {
            "iter": step_rec["iter"],
            "sample": step_rec["sample"],
            "tree_nodes": node_facts,
            "nearest_id": step_rec["nearest_id"],
            "closest_to_goal_id": closest_goal_node["id"],
            "from": pt3(near_node["x"], near_node["y"]),
            "candidate": pt3(nx, ny),
            "raw_dist": r2(raw_d),
            "step_len": r2(math.hypot(nx - near_node["x"], ny - near_node["y"])),
            "theta_deg": r2(math.degrees(theta)),
            "check_points": [pt3(ax, ay) for ax, ay in zip(px, py)],
            "safe": col_res["safe"],
            "min_clearance": col_res["min_clearance"],
            "collision": col_res["collision"],
            "added_node_id": step_rec["added_node_id"],
        }

    return {
        "accepted": build_case(it6, 6),
        "rejected": build_case(it7, 7),
    }


def compute_shortest_reference_polyline() -> dict:
    """Compute a tight continuous collision-free reference path via visibility graph
    over dense boundary tangent waypoints so Chapter 5 has a true geometric benchmark.
    """
    pts = [tuple(START), tuple(GOAL)]
    margin = 0.08
    for ox, oy, rad in OBSTACLES:
        rr = rad + margin
        for k in range(16):
            ang = 2.0 * math.pi * k / 16.0
            px = ox + rr * math.cos(ang)
            py = oy + rr * math.sin(ang)
            if RAND_AREA[0] <= px <= RAND_AREA[1] and RAND_AREA[0] <= py <= RAND_AREA[1]:
                if all((px - bx) ** 2 + (py - by) ** 2 > brad**2 for bx, by, brad in OBSTACLES):
                    pts.append((px, py))

    def seg_free(a: tuple[float, float], b: tuple[float, float]) -> bool:
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(2, math.ceil(dist / 0.1))
        for s in range(steps + 1):
            t = s / steps
            x = a[0] + t * (b[0] - a[0])
            y = a[1] + t * (b[1] - a[1])
            for ox, oy, rad in OBSTACLES:
                if (x - ox) ** 2 + (y - oy) ** 2 <= rad**2:
                    return False
        return True

    n = len(pts)
    dist_arr = [float("inf")] * n
    parent = [-1] * n
    dist_arr[0] = 0.0
    pq = [(0.0, 0)]

    while pq:
        d_u, u = heapq.heappop(pq)
        if d_u > dist_arr[u]:
            continue
        if u == 1:
            break
        for v in range(n):
            if v == u:
                continue
            w = math.hypot(pts[v][0] - pts[u][0], pts[v][1] - pts[u][1])
            if d_u + w < dist_arr[v] and seg_free(pts[u], pts[v]):
                dist_arr[v] = d_u + w
                parent[v] = u
                heapq.heappush(pq, (dist_arr[v], v))

    idx = 1
    chain = []
    while idx != -1:
        chain.append(pt3(pts[idx][0], pts[idx][1]))
        idx = parent[idx]
    chain.reverse()
    return {
        "length": r2(dist_arr[1]),
        "points": chain,
    }


def build_dataset() -> dict:
    baseline = run_rrt_instrumented(BASELINE_SEED)
    seed_136 = run_rrt_instrumented(136)
    seed_42 = run_rrt_instrumented(42)

    # Controlled Experiment 1: expand_dis (fixing seed=1188, goal_sample_rate=5, max_iter=500)
    exp_step_small = run_rrt_instrumented(BASELINE_SEED, expand_dis=1.0, record_steps=False)
    exp_step_default = baseline
    exp_step_large = run_rrt_instrumented(BASELINE_SEED, expand_dis=7.0, record_steps=False)

    # Controlled Experiment 2: max_iter (fixing seed=1188, expand_dis=3.0, goal_sample_rate=5)
    exp_iter_low = run_rrt_instrumented(BASELINE_SEED, max_iter=25, record_steps=False)
    exp_iter_mid = run_rrt_instrumented(BASELINE_SEED, max_iter=60, record_steps=False)
    exp_iter_default = baseline

    # Controlled Experiment 3: goal_sample_rate (fixing seed=1188, expand_dis=3.0, max_iter=500)
    exp_bias_zero = run_rrt_instrumented(BASELINE_SEED, goal_sample_rate=0, record_steps=False)
    exp_bias_default = baseline
    exp_bias_high = run_rrt_instrumented(BASELINE_SEED, goal_sample_rate=80, record_steps=False)

    # Cross-verify every single run against repository PathPlanning/RRT/rrt.py
    verify_against_repository_module(
        [
            baseline,
            seed_136,
            seed_42,
            exp_step_small,
            exp_step_large,
            exp_iter_low,
            exp_iter_mid,
            exp_bias_zero,
            exp_bias_high,
        ]
    )

    coarse_grid = build_grid_overlay(2.5)
    fine_grid = build_grid_overlay(0.25)
    assert not coarse_grid["reachable"], "Coarse 2.5m grid should block narrow passages"
    assert fine_grid["reachable"], "Fine 0.25m grid should resolve narrow passages"

    ch2_cases = build_chapter2_cases(baseline)
    ref_shortest = compute_shortest_reference_polyline()

    # Build parent chain backtracking steps for Chapter 5
    path_g2s = baseline["path_goal_to_start"]
    assert path_g2s is not None
    # Node IDs from goal back to start
    node_chain_ids = []
    walk_id: int | None = baseline["node_count"] - 1
    while walk_id is not None:
        node_chain_ids.append(walk_id)
        walk_id = baseline["nodes"][walk_id]["parent"]

    backtrack_hops = []
    cum_len = 0.0
    for idx in range(len(path_g2s) - 1):
        p_from = path_g2s[idx]
        p_to = path_g2s[idx + 1]
        seg_len = math.hypot(p_to[0] - p_from[0], p_to[1] - p_from[1])
        cum_len += seg_len
        from_label = "G (终点)" if idx == 0 else f"N{node_chain_ids[idx - 1]}"
        to_id = node_chain_ids[idx]
        to_label = "S (N0)" if to_id == 0 else f"N{to_id}"
        backtrack_hops.append(
            {
                "hop": idx + 1,
                "from_label": from_label,
                "to_label": to_label,
                "to_node_id": to_id,
                "from": p_from,
                "to": p_to,
                "seg_length": r2(seg_len),
                "cum_length": r2(cum_len),
            }
        )

    assert len(baseline["blocked_goal_attempts"]) == 1
    blocked_moment = baseline["blocked_goal_attempts"][0]
    connected_moment = {
        "iter": baseline["iters_used"] - 1,
        "node_id": baseline["goal_connect_segment"]["from_id"],
        "node": baseline["goal_connect_segment"]["from"],
        "dist_to_goal": baseline["goal_connect_segment"]["dist_to_goal"],
        "check_points": baseline["goal_connect_segment"]["check_points"],
    }

    def pack_exp(key: str, label: str, sub: str, is_default: bool, run: dict) -> dict:
        data = strip_raw(run, keep_iterations=False)
        data["key"] = key
        data["label"] = label
        data["sub"] = sub
        data["is_default"] = is_default
        return data

    return {
        "meta": {
            "algorithm_id": "path_planning.rrt",
            "lesson_id": "rrt_basics",
            "source": "PathPlanning/RRT/rrt.py",
            "baseline_seed": BASELINE_SEED,
        },
        "params": {
            "expand_dis": EXPAND_DIS_DEFAULT,
            "path_resolution": PATH_RESOLUTION_DEFAULT,
            "goal_sample_rate": GOAL_SAMPLE_RATE_DEFAULT,
            "max_iter": MAX_ITER_DEFAULT,
            "robot_radius": ROBOT_RADIUS_DEFAULT,
        },
        "scene": {
            "bounds": RAND_AREA,
            "start": START,
            "goal": GOAL,
            "straight_line_dist": r2(math.hypot(GOAL[0] - START[0], GOAL[1] - START[1])),
            "obstacles": [
                {"id": idx, "x": ox, "y": oy, "r": rad}
                for idx, (ox, oy, rad) in enumerate(OBSTACLES)
            ],
        },
        "chapter1_motivation": {
            "coarse_grid": coarse_grid,
            "fine_grid": fine_grid,
            "dimension_scaling": [
                {"dim": 2, "label": "平面移动 (x, y)", "cells": "60² = 3,600"},
                {"dim": 3, "label": "平面 + 航向 (x, y, θ)", "cells": "60³ = 216,000"},
                {"dim": 6, "label": "六轴机械臂 (q1..q6)", "cells": "60⁶ ≈ 466.6 亿"},
            ],
        },
        "chapter2_single_step": ch2_cases,
        "chapter3_seeds": [
            {
                "key": "seed_1188",
                "seed": 1188,
                "label": "种子 1188（课程基线）",
                "sub": "42 次采样 · 右上绕行 23.17 m",
                "is_default": True,
                "run": strip_raw(baseline, keep_iterations=True),
            },
            {
                "key": "seed_136",
                "seed": 136,
                "label": "种子 136（对照）",
                "sub": "31 次采样 · 左上穿行 18.72 m",
                "is_default": False,
                "run": strip_raw(seed_136, keep_iterations=True),
            },
            {
                "key": "seed_42",
                "seed": 42,
                "label": "种子 42（对照）",
                "sub": "54 次采样 · 左上通道 18.86 m",
                "is_default": False,
                "run": strip_raw(seed_42, keep_iterations=True),
            },
        ],
        "chapter4_goal": {
            "blocked_moment": blocked_moment,
            "connected_moment": connected_moment,
            "nodes_at_blocked": baseline["nodes"][: blocked_moment["node_id"] + 1],
            "nodes_at_connected": baseline["nodes"],
            "bias_runs": [
                pack_exp("bias_0", "偏置 0", "几乎纯均匀采样", False, exp_bias_zero),
                pack_exp("bias_5", "偏置 5（默认）", "适度牵引 + 充分探索", True, exp_bias_default),
                pack_exp("bias_80", "偏置 80（过强）", "反复猛撞斜障 327 次", False, exp_bias_high),
            ],
        },
        "chapter5_path": {
            "node_chain_ids": node_chain_ids,
            "backtrack_hops": backtrack_hops,
            "shortest_reference": ref_shortest,
        },
        "chapter6_experiments": {
            "by_expand_dis": [
                pack_exp("step_1", "expand_dis = 1.0 m", "步小 + 连接圆仅 1.0m", False, exp_step_small),
                pack_exp("step_3", "expand_dis = 3.0 m", "仓库默认", True, exp_step_default),
                pack_exp("step_7", "expand_dis = 7.0 m", "跨度过大 · 频繁撞障", False, exp_step_large),
            ],
            "by_max_iter": [
                pack_exp("iter_25", "max_iter = 25", "预算不足 · 返回 None", False, exp_iter_low),
                pack_exp("iter_60", "max_iter = 60", "第 42 步成功即停", False, exp_iter_mid),
                pack_exp("iter_500", "max_iter = 500", "仓库默认 · 结果完全相同", True, exp_iter_default),
            ],
            "by_goal_rate": [
                pack_exp("rate_0", "goal_sample_rate = 0", "109 次迭代", False, exp_bias_zero),
                pack_exp("rate_5", "goal_sample_rate = 5", "仓库默认 · 42 次迭代", True, exp_bias_default),
                pack_exp("rate_80", "goal_sample_rate = 80", "360 次迭代 · 327 次碰撞", False, exp_bias_high),
            ],
        },
    }


def main() -> None:
    dataset = build_dataset()
    out_path = Path(__file__).resolve().parent / "data.js"
    payload = json.dumps(dataset, ensure_ascii=False, separators=(",", ":"))
    out_path.write_text(
        f"/* Auto-generated by generate_data.py from PathPlanning/RRT/rrt.py */\n"
        f"window.RRT_WIREFRAME = {payload};\n",
        encoding="utf-8",
    )
    print(f"Wrote {out_path} ({out_path.stat().st_size} bytes)")
    print("Ch1 coarse reachable:", dataset["chapter1_motivation"]["coarse_grid"]["reachable"])
    print("Ch1 fine cells:", dataset["chapter1_motivation"]["fine_grid"]["total_cells"])
    print("Ch2 accepted:", dataset["chapter2_single_step"]["accepted"]["iter"], "near=", dataset["chapter2_single_step"]["accepted"]["nearest_id"], "goal_near=", dataset["chapter2_single_step"]["accepted"]["closest_to_goal_id"])
    print("Ch4 blocked:", dataset["chapter4_goal"]["blocked_moment"]["dist_to_goal"], "connected:", dataset["chapter4_goal"]["connected_moment"]["dist_to_goal"])
    print("Ch5 shortest ref:", dataset["chapter5_path"]["shortest_reference"]["length"], "vs seed1188:", dataset["chapter3_seeds"][0]["run"]["path_length"], "vs seed136:", dataset["chapter3_seeds"][1]["run"]["path_length"])


if __name__ == "__main__":
    main()

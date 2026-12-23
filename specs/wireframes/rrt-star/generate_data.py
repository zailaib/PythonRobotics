#!/usr/bin/env python3
"""Precompute deterministic teaching data for the RRT* clickable wireframe.

All node insertions, dynamic neighborhood radii, candidate-parent cost checks,
in-place node rewires, subtree cost propagations, and best-goal extractions
strictly mirror PathPlanning/RRTStar/rrt_star.py and are verified node-for-node
against the repository's RRTStar class.
"""

from __future__ import annotations

import contextlib
import heapq
import io
import json
import math
from pathlib import Path
import random
import sys
import types

START = [1.5, 1.5]
GOAL = [13.0, 12.5]
RAND_AREA = [0.0, 15.0]

# Shared scene & step parameters with Lesson 5 (RRT) for direct continuity,
# paired with RRTStar.__init__ defaults (connect_circle_dist=50.0, max_iter=300).
EXPAND_DIS = 3.0
PATH_RESOLUTION = 0.5
GOAL_SAMPLE_RATE = 5
MAX_ITER_DEFAULT = 300
CONNECT_CIRCLE_DIST_DEFAULT = 50.0
ROBOT_RADIUS = 0.0

BASELINE_SEED = 1188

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
    extend_length: float = float("inf"),
    path_resolution: float = PATH_RESOLUTION,
) -> tuple[float, float, list[float], list[float]]:
    """Exact mirror of RRT.steer inherited by RRTStar."""
    dx = tx - fx
    dy = ty - fy
    d = math.hypot(dx, dy)
    theta = math.atan2(dy, dx)

    px = [fx]
    py = [fy]
    nx, ny = fx, fy

    eff = d if extend_length > d else extend_length
    n_expand = math.floor(eff / path_resolution)
    for _ in range(n_expand):
        nx += path_resolution * math.cos(theta)
        ny += path_resolution * math.sin(theta)
        px.append(nx)
        py.append(ny)

    if math.hypot(tx - nx, ty - ny) <= path_resolution:
        px.append(tx)
        py.append(ty)
        nx, ny = tx, ty

    return nx, ny, px, py


def check_collision_bool(
    px: list[float],
    py: list[float],
    obstacles: list[list[float]] = OBSTACLES,
    robot_radius: float = ROBOT_RADIUS,
) -> tuple[bool, dict | None]:
    for pt_idx, (x, y) in enumerate(zip(px, py)):
        for obs_idx, (ox, oy, size) in enumerate(obstacles):
            if (ox - x) ** 2 + (oy - y) ** 2 <= (size + robot_radius) ** 2:
                return False, {
                    "point_index": pt_idx,
                    "point": pt3(x, y),
                    "obstacle_index": obs_idx,
                }
    return True, None


def polyline_len(pts: list[list[float]] | None) -> float | None:
    if not pts or len(pts) < 2:
        return None
    return sum(
        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        for i in range(len(pts) - 1)
    )


def snapshot_nodes(nodes: list[dict]) -> list[dict]:
    return [
        {
            "id": n["id"],
            "x": r3(n["x"]),
            "y": r3(n["y"]),
            "parent": n["parent"],
            "cost": r2(n["cost"]),
        }
        for n in nodes
    ]


def extract_best_goal(
    nodes: list[dict],
    expand_dis: float = EXPAND_DIS,
    path_resolution: float = PATH_RESOLUTION,
) -> tuple[int | None, float | None, list[list[float]] | None, int]:
    """Exact mirror of RRTStar.search_best_goal_node + generate_final_course.

    Also returns how many collision checks were performed inside this call.
    """
    dist_to_goal_list = [math.hypot(n["x"] - GOAL[0], n["y"] - GOAL[1]) for n in nodes]
    goal_inds = [
        dist_to_goal_list.index(d) for d in dist_to_goal_list if d <= expand_dis
    ]

    safe_goal_inds = []
    checks = 0
    for g_ind in goal_inds:
        _, _, gpx, gpy = steer_exact(
            nodes[g_ind]["x"], nodes[g_ind]["y"], GOAL[0], GOAL[1], float("inf"), path_resolution
        )
        checks += 1
        ok, _ = check_collision_bool(gpx, gpy)
        if ok:
            safe_goal_inds.append(g_ind)

    if not safe_goal_inds:
        return None, None, None, checks

    safe_goal_costs = [
        nodes[i]["cost"] + math.hypot(nodes[i]["x"] - GOAL[0], nodes[i]["y"] - GOAL[1])
        for i in safe_goal_inds
    ]
    min_cost = min(safe_goal_costs)
    best_ind = None
    for i, cost in zip(safe_goal_inds, safe_goal_costs):
        if cost == min_cost:
            best_ind = i
            break

    if best_ind is None:
        return None, None, None, checks

    path_g2s = [[float(GOAL[0]), float(GOAL[1])]]
    walk: int | None = best_ind
    while walk is not None:
        path_g2s.append([nodes[walk]["x"], nodes[walk]["y"]])
        walk = nodes[walk]["parent"]
    return best_ind, min_cost, path_g2s, checks


def run_rrt_star_instrumented(
    seed: int = BASELINE_SEED,
    expand_dis: float = EXPAND_DIS,
    path_resolution: float = PATH_RESOLUTION,
    goal_sample_rate: int = GOAL_SAMPLE_RATE,
    max_iter: int = MAX_ITER_DEFAULT,
    connect_circle_dist: float = CONNECT_CIRCLE_DIST_DEFAULT,
    search_until_max_iter: bool = True,
    capture_milestones: set[int] | None = None,
) -> dict:
    """Exact mirror of RRTStar.planning in PathPlanning/RRTStar/rrt_star.py."""
    random.seed(seed)
    nodes = [
        {
            "id": 0,
            "x": float(START[0]),
            "y": float(START[1]),
            "parent": None,
            "cost": 0.0,
        }
    ]

    def propagate_cost_to_leaves(parent_id: int) -> list[int]:
        updated_desc = []
        for nd in nodes:
            if nd["parent"] == parent_id:
                nd["cost"] = nodes[parent_id]["cost"] + math.hypot(
                    nd["x"] - nodes[parent_id]["x"], nd["y"] - nodes[parent_id]["y"]
                )
                updated_desc.append(nd["id"])
                updated_desc.extend(propagate_cost_to_leaves(nd["id"]))
        return updated_desc

    collision_checks = 0
    candidate_edges_checked = 0
    parent_upgrades = 0
    rewire_count = 0
    cost_history = []
    radius_history = []
    choose_records = {}
    rewire_records = {}
    milestone_snapshots = {}
    stopped_iter = max_iter - 1

    for it in range(max_iter):
        if random.randint(0, 100) > goal_sample_rate:
            rx = random.uniform(RAND_AREA[0], RAND_AREA[1])
            ry = random.uniform(RAND_AREA[0], RAND_AREA[1])
        else:
            rx, ry = float(GOAL[0]), float(GOAL[1])

        dlist = [(n["x"] - rx) ** 2 + (n["y"] - ry) ** 2 for n in nodes]
        nearest_ind = dlist.index(min(dlist))
        near_node = nodes[nearest_ind]
        nx, ny, px, py = steer_exact(
            near_node["x"], near_node["y"], rx, ry, expand_dis, path_resolution
        )
        init_cost = near_node["cost"] + math.hypot(nx - near_node["x"], ny - near_node["y"])

        collision_checks += 1
        steer_ok, _ = check_collision_bool(px, py)
        iter_rewires = []

        if steer_ok:
            nnode = len(nodes) + 1
            r_raw = connect_circle_dist * math.sqrt(math.log(nnode) / nnode)
            r = min(r_raw, expand_dis)
            radius_history.append([nnode, r3(r), r3(r_raw)])

            dist_list = [(n["x"] - nx) ** 2 + (n["y"] - ny) ** 2 for n in nodes]
            near_inds = [dist_list.index(val) for val in dist_list if val <= r**2]

            # choose_parent
            cand_details = []
            costs = []
            for idx in near_inds:
                cand_node = nodes[idx]
                _, _, tpx, tpy = steer_exact(
                    cand_node["x"], cand_node["y"], nx, ny, float("inf"), path_resolution
                )
                collision_checks += 1
                candidate_edges_checked += 1
                c_ok, c_col = check_collision_bool(tpx, tpy)
                edge_d = math.hypot(nx - cand_node["x"], ny - cand_node["y"])
                tot_c = cand_node["cost"] + edge_d if c_ok else float("inf")
                costs.append(tot_c)
                cand_details.append(
                    {
                        "id": idx,
                        "label": "S (N0)" if idx == 0 else f"N{idx}",
                        "x": r3(cand_node["x"]),
                        "y": r3(cand_node["y"]),
                        "parent_cost": r2(cand_node["cost"]),
                        "edge_cost": r2(edge_d),
                        "total_cost": r2(tot_c) if c_ok else None,
                        "safe": c_ok,
                        "collision": c_col,
                        "is_nearest": idx == nearest_ind,
                    }
                )

            new_id = len(nodes)
            updated_parent_ok = False
            if near_inds and min(costs) < float("inf"):
                min_cost = min(costs)
                min_ind = near_inds[costs.index(min_cost)]
                nx, ny, _, _ = steer_exact(
                    nodes[min_ind]["x"], nodes[min_ind]["y"], nx, ny, float("inf"), path_resolution
                )
                chosen_parent = min_ind
                chosen_cost = min_cost
                updated_parent_ok = True
                if chosen_parent != nearest_ind:
                    parent_upgrades += 1
            else:
                chosen_parent = nearest_ind
                chosen_cost = init_cost

            # Capture rich choose_parent teaching facts on key iterations
            if it in (10, 21, 55) or (
                chosen_parent != nearest_ind and any(not c["safe"] for c in cand_details)
            ):
                for c in cand_details:
                    c["is_chosen"] = c["id"] == chosen_parent
                choose_records[it] = {
                    "iter": it,
                    "sample": pt3(rx, ry),
                    "new_node": {"id": new_id, "x": r3(nx), "y": r3(ny)},
                    "radius": r2(r),
                    "nearest_id": nearest_ind,
                    "chosen_parent_id": chosen_parent,
                    "chosen_cost": r2(chosen_cost),
                    "tree_before": snapshot_nodes(nodes),
                    "candidates": cand_details,
                }

            before_rewire_snapshot = snapshot_nodes(nodes) if it in (74, 81, 113) else None

            # Exact order in rrt_star.py: rewire uses node_with_updated_parent, then appends it
            new_node_entry = {
                "id": new_id,
                "x": nx,
                "y": ny,
                "parent": chosen_parent,
                "cost": chosen_cost,
            }
            nodes.append(new_node_entry)

            if updated_parent_ok:
                for i in near_inds:
                    # Note: rrt_star.py checks all i in near_inds inside rewire
                    near_nd = nodes[i]
                    ex, ey, epx, epy = steer_exact(
                        nx, ny, near_nd["x"], near_nd["y"], float("inf"), path_resolution
                    )
                    collision_checks += 1
                    candidate_edges_checked += 1
                    no_col, _ = check_collision_bool(epx, epy)
                    cand_new_cost = chosen_cost + math.hypot(near_nd["x"] - nx, near_nd["y"] - ny)
                    if no_col and near_nd["cost"] > cand_new_cost:
                        old_parent = near_nd["parent"]
                        old_cost = near_nd["cost"]
                        near_nd["x"] = ex
                        near_nd["y"] = ey
                        near_nd["parent"] = new_id
                        near_nd["cost"] = cand_new_cost
                        desc_ids = propagate_cost_to_leaves(i)
                        rewire_count += 1
                        iter_rewires.append(
                            {
                                "target_id": i,
                                "target": pt3(near_nd["x"], near_nd["y"]),
                                "old_parent_id": old_parent,
                                "new_parent_id": new_id,
                                "old_cost": r2(old_cost),
                                "new_cost": r2(cand_new_cost),
                                "delta_cost": r2(cand_new_cost - old_cost),
                                "subtree_ids": desc_ids,
                            }
                        )

            if before_rewire_snapshot is not None and iter_rewires:
                rewire_records[it] = {
                    "iter": it,
                    "new_node": {
                        "id": new_id,
                        "x": r3(nx),
                        "y": r3(ny),
                        "parent": chosen_parent,
                        "cost": r2(chosen_cost),
                    },
                    "radius": r2(r),
                    "rewires": iter_rewires,
                    "tree_before": before_rewire_snapshot,
                    "tree_after": snapshot_nodes(nodes),
                }

        # Evaluate best goal cost at this iteration for teaching curve
        best_g_idx, best_g_cost, best_g_path_g2s, g_checks = extract_best_goal(
            nodes, expand_dis, path_resolution
        )
        if not search_until_max_iter:
            collision_checks += g_checks

        cost_history.append(
            {
                "iter": it,
                "best_cost": r2(best_g_cost) if best_g_cost is not None else None,
                "node_count": len(nodes),
                "rewired_count": len(iter_rewires),
                "accepted": steer_ok,
            }
        )

        if capture_milestones and it in capture_milestones:
            milestone_snapshots[it] = {
                "iter": it,
                "best_cost": r2(best_g_cost) if best_g_cost is not None else None,
                "nodes": snapshot_nodes(nodes),
                "path": (
                    [pt3(ax, ay) for ax, ay in reversed(best_g_path_g2s)]
                    if best_g_path_g2s is not None
                    else None
                ),
                "rewired_here": iter_rewires,
            }

        if not search_until_max_iter and best_g_idx is not None:
            stopped_iter = it
            break

    final_idx, final_cost, final_path_g2s, end_checks = extract_best_goal(
        nodes, expand_dis, path_resolution
    )
    if search_until_max_iter:
        collision_checks += end_checks

    path_s2g = (
        [pt3(ax, ay) for ax, ay in reversed(final_path_g2s)]
        if final_path_g2s is not None
        else None
    )

    return {
        "seed": seed,
        "params": {
            "expand_dis": expand_dis,
            "path_resolution": path_resolution,
            "goal_sample_rate": goal_sample_rate,
            "max_iter": max_iter,
            "connect_circle_dist": connect_circle_dist,
            "search_until_max_iter": search_until_max_iter,
            "robot_radius": ROBOT_RADIUS,
        },
        "iters_used": stopped_iter + 1,
        "node_count": len(nodes),
        "collision_checks": collision_checks,
        "candidate_edges_checked": candidate_edges_checked,
        "parent_upgrades": parent_upgrades,
        "rewire_count": rewire_count,
        "final_cost": r2(final_cost) if final_cost is not None else None,
        "path": path_s2g,
        "nodes": snapshot_nodes(nodes),
        "cost_history": cost_history,
        "radius_history": radius_history,
        "_choose_records": choose_records,
        "_rewire_records": rewire_records,
        "_milestones": milestone_snapshots,
        "_raw_nodes": nodes,
        "_raw_path_g2s": final_path_g2s,
    }


def run_basic_rrt_reference(seed: int = BASELINE_SEED, max_iter: int = MAX_ITER_DEFAULT) -> dict:
    """Run basic RRT on the exact same seed & scene for Chapter 6 comparison."""
    random.seed(seed)
    nodes = [{"id": 0, "x": float(START[0]), "y": float(START[1]), "parent": None}]
    col_checks = 0
    path_g2s = None
    used = max_iter

    for it in range(max_iter):
        if random.randint(0, 100) > GOAL_SAMPLE_RATE:
            rx = random.uniform(RAND_AREA[0], RAND_AREA[1])
            ry = random.uniform(RAND_AREA[0], RAND_AREA[1])
        else:
            rx, ry = float(GOAL[0]), float(GOAL[1])
        dlist = [(n["x"] - rx) ** 2 + (n["y"] - ry) ** 2 for n in nodes]
        ni = dlist.index(min(dlist))
        nx, ny, px, py = steer_exact(nodes[ni]["x"], nodes[ni]["y"], rx, ry, EXPAND_DIS)
        col_checks += 1
        ok, _ = check_collision_bool(px, py)
        if ok:
            nodes.append({"id": len(nodes), "x": nx, "y": ny, "parent": ni})
        last = nodes[-1]
        if math.hypot(last["x"] - GOAL[0], last["y"] - GOAL[1]) <= EXPAND_DIS:
            _, _, gpx, gpy = steer_exact(last["x"], last["y"], GOAL[0], GOAL[1], EXPAND_DIS)
            col_checks += 1
            gok, _ = check_collision_bool(gpx, gpy)
            if gok:
                used = it + 1
                path_g2s = [[float(GOAL[0]), float(GOAL[1])]]
                w: int | None = len(nodes) - 1
                while w is not None:
                    path_g2s.append([nodes[w]["x"], nodes[w]["y"]])
                    w = nodes[w]["parent"]
                break

    plen = polyline_len(path_g2s)
    return {
        "seed": seed,
        "iters_used": used,
        "node_count": len(nodes),
        "collision_checks": col_checks,
        "final_cost": r2(plen) if plen is not None else None,
        "nodes": [
            {"id": n["id"], "x": r3(n["x"]), "y": r3(n["y"]), "parent": n["parent"]}
            for n in nodes
        ],
        "path": [pt3(x, y) for x, y in reversed(path_g2s)] if path_g2s else None,
    }


def verify_against_repository_module(runs: list[dict]) -> None:
    """Import PathPlanning/RRTStar/rrt_star.py and verify exact node & path match."""
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    try:
        import matplotlib.pyplot  # noqa: F401
        import numpy  # noqa: F401
    except ModuleNotFoundError:
        mpl = types.ModuleType("matplotlib")
        plt = types.ModuleType("matplotlib.pyplot")
        mpl.pyplot = plt
        sys.modules["matplotlib"] = mpl
        sys.modules["matplotlib.pyplot"] = plt
        np = types.ModuleType("numpy")
        np.deg2rad = math.radians
        sys.modules["numpy"] = np

    from PathPlanning.RRTStar.rrt_star import RRTStar

    for run in runs:
        p = run["params"]
        random.seed(run["seed"])
        with contextlib.redirect_stdout(io.StringIO()):
            planner = RRTStar(
                start=START,
                goal=GOAL,
                obstacle_list=[tuple(o) for o in OBSTACLES],
                rand_area=RAND_AREA,
                expand_dis=p["expand_dis"],
                path_resolution=p["path_resolution"],
                goal_sample_rate=p["goal_sample_rate"],
                max_iter=p["max_iter"],
                connect_circle_dist=p["connect_circle_dist"],
                search_until_max_iter=p["search_until_max_iter"],
                robot_radius=p["robot_radius"],
            )
            repo_path = planner.planning(animation=False)

        assert len(planner.node_list) == run["node_count"], (
            f"Node count mismatch: {len(planner.node_list)} vs {run['node_count']}"
        )
        for idx, (rn, on) in enumerate(zip(planner.node_list, run["_raw_nodes"])):
            assert math.isclose(rn.x, on["x"], abs_tol=1e-9), f"Node {idx} x mismatch"
            assert math.isclose(rn.y, on["y"], abs_tol=1e-9), f"Node {idx} y mismatch"
            assert math.isclose(rn.cost, on["cost"], abs_tol=1e-9), f"Node {idx} cost mismatch"
            if idx == 0:
                assert rn.parent is None and on["parent"] is None
            else:
                p_idx = planner.node_list.index(rn.parent)
                assert p_idx == on["parent"], f"Node {idx} parent mismatch"

        if repo_path is None:
            assert run["_raw_path_g2s"] is None
        else:
            our_p = run["_raw_path_g2s"]
            assert our_p is not None and len(repo_path) == len(our_p)
            for (rx, ry), (ox, oy) in zip(repo_path, our_p):
                assert math.isclose(rx, ox, abs_tol=1e-9)
                assert math.isclose(ry, oy, abs_tol=1e-9)


def compute_shortest_reference_polyline() -> dict:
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
    return {"length": r2(dist_arr[1]), "points": chain}


def strip_private(d: dict, drop_history: bool = False) -> dict:
    out = {k: v for k, v in d.items() if not k.startswith("_")}
    if drop_history:
        out.pop("cost_history", None)
        out.pop("radius_history", None)
    return out


def build_dataset() -> dict:
    milestones_to_capture = {25, 41, 60, 74, 81, 113, 191, 299}
    run_first = run_rrt_star_instrumented(
        seed=BASELINE_SEED, search_until_max_iter=False
    )
    run_cont = run_rrt_star_instrumented(
        seed=BASELINE_SEED,
        search_until_max_iter=True,
        capture_milestones=milestones_to_capture,
    )

    # Chapter 5 controlled radius experiments (connect_circle_dist = 4.0 / 10.0 / 50.0)
    run_ccd_small = run_rrt_star_instrumented(
        seed=BASELINE_SEED, connect_circle_dist=4.0, search_until_max_iter=True
    )
    run_ccd_mid = run_rrt_star_instrumented(
        seed=BASELINE_SEED, connect_circle_dist=10.0, search_until_max_iter=True
    )

    # Multi-seed comparison for Chapter 6 (seed 1188, seed 7, seed 88)
    seed7_rrt = run_basic_rrt_reference(seed=7)
    seed7_rrts = run_rrt_star_instrumented(seed=7, search_until_max_iter=True)
    seed88_rrt = run_basic_rrt_reference(seed=88)
    seed88_rrts = run_rrt_star_instrumented(seed=88, search_until_max_iter=True)
    seed1188_rrt = run_basic_rrt_reference(seed=BASELINE_SEED)

    verify_against_repository_module(
        [run_first, run_cont, run_ccd_small, run_ccd_mid, seed7_rrts, seed88_rrts]
    )

    # Pick Chapter 2 cases: primary = it=21 (4 clear candidates N0, N3, N4, N9),
    # secondary = a case where at least one candidate is blocked by collision or it=10
    ch2_primary = run_cont["_choose_records"][21]
    blocked_cand_iters = [
        k
        for k, v in sorted(run_cont["_choose_records"].items())
        if k not in (10, 21) and len(v["candidates"]) >= 2
    ]
    ch2_secondary = (
        run_cont["_choose_records"][blocked_cand_iters[0]]
        if blocked_cand_iters
        else run_cont["_choose_records"][10]
    )

    # Chapter 3 cases: compact SW subtree rewire (it=81) + goal-corridor shortcut rewire (it=74)
    ch3_compact = run_cont["_rewire_records"][81]
    ch3_corridor = run_cont["_rewire_records"][74]

    ref_shortest = compute_shortest_reference_polyline()

    milestone_meta = [
        (25, "探索期 (第 26 拍)", "尚未进终点圈 · 最优代价 ∞"),
        (41, "首次连通 (第 42 拍)", "首条可行路 23.17 m"),
        (60, "平台期 A (第 61 拍)", "连跑 28 拍仍为 23.17 m"),
        (74, "阶跃下降 1 (第 75 拍)", "N54 重连北弯 → 20.90 m"),
        (81, "平台期 B (第 82 拍)", "左下重连但未改主路 (20.90 m)"),
        (113, "阶跃下降 2 (第 114 拍)", "N84 斜穿捷径 → 18.52 m"),
        (299, "300 拍收束", "精细拉直收敛至 18.11 m"),
    ]
    ch4_milestones = []
    for m_it, title, sub in milestone_meta:
        snap = dict(run_cont["_milestones"][m_it])
        snap["title"] = title
        snap["sub"] = sub
        ch4_milestones.append(snap)

    def pack_ccd(key: str, label: str, sub: str, is_default: bool, run: dict) -> dict:
        d = strip_private(run, drop_history=False)
        d.pop("cost_history", None)
        d["key"] = key
        d["label"] = label
        d["sub"] = sub
        d["is_default"] = is_default
        return d

    return {
        "meta": {
            "algorithm_id": "path_planning.rrt_star",
            "lesson_id": "rrt_star_basics",
            "source": "PathPlanning/RRTStar/rrt_star.py",
            "baseline_seed": BASELINE_SEED,
        },
        "params": {
            "expand_dis": EXPAND_DIS,
            "path_resolution": PATH_RESOLUTION,
            "goal_sample_rate": GOAL_SAMPLE_RATE,
            "max_iter": MAX_ITER_DEFAULT,
            "connect_circle_dist": CONNECT_CIRCLE_DIST_DEFAULT,
            "robot_radius": ROBOT_RADIUS,
        },
        "scene": {
            "bounds": RAND_AREA,
            "start": START,
            "goal": GOAL,
            "obstacles": [
                {"id": idx, "x": ox, "y": oy, "r": rad}
                for idx, (ox, oy, rad) in enumerate(OBSTACLES)
            ],
            "shortest_reference": ref_shortest,
        },
        "chapter1_modes": {
            "first_stop": strip_private(run_first, drop_history=True),
            "mid_120": run_cont["_milestones"][113],
            "continue_300": strip_private(run_cont, drop_history=True),
        },
        "chapter2_choose_parent": {
            "primary": ch2_primary,
            "secondary": ch2_secondary,
        },
        "chapter3_rewire": {
            "compact": ch3_compact,
            "corridor": ch3_corridor,
        },
        "chapter4_anytime": {
            "cost_history": run_cont["cost_history"],
            "milestones": ch4_milestones,
        },
        "chapter5_radius": {
            "runs": [
                pack_ccd("ccd_4", "connect_circle_dist = 4.0", "邻域过窄 · 仅 6 次重连", False, run_ccd_small),
                pack_ccd("ccd_10", "connect_circle_dist = 10.0", "随 √(ln n/n) 动态收缩", False, run_ccd_mid),
                pack_ccd("ccd_50", "connect_circle_dist = 50.0", "仓库默认 · 158 次重连", True, run_cont),
            ],
        },
        "chapter6_comparison": {
            "seed_groups": [
                {
                    "key": "seed_1188",
                    "seed": 1188,
                    "label": "种子 1188（与第 5 课同源）",
                    "rrt": seed1188_rrt,
                    "rrts_first": strip_private(run_first, drop_history=True),
                    "rrts_cont": strip_private(run_cont, drop_history=True),
                },
                {
                    "key": "seed_7",
                    "seed": 7,
                    "label": "种子 7（对照）",
                    "rrt": seed7_rrt,
                    "rrts_cont": strip_private(seed7_rrts, drop_history=True),
                },
                {
                    "key": "seed_88",
                    "seed": 88,
                    "label": "种子 88（大绕弯修正对照）",
                    "rrt": seed88_rrt,
                    "rrts_cont": strip_private(seed88_rrts, drop_history=True),
                },
            ],
        },
    }


def main() -> None:
    dataset = build_dataset()
    out_path = Path(__file__).resolve().parent / "data.js"
    payload = json.dumps(dataset, ensure_ascii=False, separators=(",", ":"))
    out_path.write_text(
        f"/* Auto-generated by generate_data.py from PathPlanning/RRTStar/rrt_star.py */\n"
        f"window.RRT_STAR_WIREFRAME = {payload};\n",
        encoding="utf-8",
    )
    print(f"Wrote {out_path} ({out_path.stat().st_size} bytes)")
    print(
        "Ch1 first_stop:",
        dataset["chapter1_modes"]["first_stop"]["final_cost"],
        "-> continue_300:",
        dataset["chapter1_modes"]["continue_300"]["final_cost"],
    )
    print(
        "Ch2 primary it:",
        dataset["chapter2_choose_parent"]["primary"]["iter"],
        "cands:",
        [
            (c["label"], c["parent_cost"], c["edge_cost"], c["total_cost"])
            for c in dataset["chapter2_choose_parent"]["primary"]["candidates"]
        ],
    )
    print(
        "Ch2 secondary it:",
        dataset["chapter2_choose_parent"]["secondary"]["iter"],
        "cands:",
        [
            (c["label"], c["safe"], c["total_cost"])
            for c in dataset["chapter2_choose_parent"]["secondary"]["candidates"]
        ],
    )
    print("Ch3 compact rewires:", dataset["chapter3_rewire"]["compact"]["rewires"])
    print("Ch3 corridor rewires:", dataset["chapter3_rewire"]["corridor"]["rewires"])
    for r in dataset["chapter5_radius"]["runs"]:
        print(
            "Ch5",
            r["key"],
            "checks=",
            r["collision_checks"],
            "rewires=",
            r["rewire_count"],
            "cost=",
            r["final_cost"],
        )


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Generate precomputed fixtures for the A* lesson wireframe.

This file is a design-prototype helper, not production code. It mirrors the
8-connected motion order, Euclidean heuristic, open-set selection order, and
strict (`>`) relaxation rule of PathPlanning/AStar/a_star.py so the wireframe
shows concrete, checkable teaching facts before the real backend adapter and
lesson trace profile exist.

Run from anywhere:
    python3 specs/wireframes/a-star/generate_data.py
"""

from collections import OrderedDict
import json
import math
from pathlib import Path
import sys
import types


# Exact motion order of AStarPlanner.get_motion_model() in PathPlanning/AStar/a_star.py
MOTION = [
    (1, 0, 1.0),
    (0, 1, 1.0),
    (-1, 0, 1.0),
    (0, -1, 1.0),
    (-1, -1, math.sqrt(2)),
    (-1, 1, math.sqrt(2)),
    (1, -1, math.sqrt(2)),
    (1, 1, math.sqrt(2)),
]

COLS = 8
ROWS = 6
START = (1, 1)
GOAL = (6, 4)
OBSTACLES = [(3, 1), (3, 2), (3, 3), (3, 4)]


def node_dict(cell, info):
    return {
        "cell": [cell[0], cell[1]],
        "g": info["g"],
        "h": info["h"],
        "f": info["f"],
        "parent": None if info["parent"] is None else [info["parent"][0], info["parent"][1]],
    }


def segment_hits_obstacle(a, b, obstacles):
    """Check whether the center-to-center straight line intersects any obstacle square."""
    ax, ay = a[0] + 0.5, a[1] + 0.5
    bx, by = b[0] + 0.5, b[1] + 0.5
    steps = 120
    for obs in obstacles:
        ox, oy = obs
        for i in range(1, steps):
            t = i / steps
            px = ax + (bx - ax) * t
            py = ay + (by - ay) * t
            if ox < px < ox + 1 and oy < py < oy + 1:
                return True
    return False


def shortest_distances_to_goal(cols, rows, goal, obstacles):
    """Exact shortest remaining cost on the 8-grid from every cell to goal."""
    obs = set(map(tuple, obstacles))
    open_set = {goal: 0.0}
    closed = {}
    while open_set:
        cur = min(open_set, key=lambda c: open_set[c])
        dist = open_set.pop(cur)
        closed[cur] = dist
        for dx, dy, move_cost in MOTION:
            nb = (cur[0] + dx, cur[1] + dy)
            if not (0 <= nb[0] < cols and 0 <= nb[1] < rows) or nb in obs or nb in closed:
                continue
            cand = dist + move_cost
            if nb not in open_set or open_set[nb] > cand:
                open_set[nb] = cand
    return closed


def trace_parent_chain(cell, lookup):
    chain = []
    cur = cell
    while cur is not None:
        chain.append([cur[0], cur[1]])
        cur = lookup[cur]["parent"]
    chain.reverse()
    return chain


def run_a_star(cols, rows, start, goal, obstacles, weight=1.0):
    """Execute A* with exact a_star.py semantics and record step-by-step snapshots."""
    obs_set = set(map(tuple, obstacles))

    def calc_h(cell):
        return weight * math.hypot(goal[0] - cell[0], goal[1] - cell[1])

    open_set = OrderedDict()
    open_set[start] = {
        "g": 0.0,
        "h": calc_h(start),
        "f": calc_h(start),
        "parent": None,
    }
    closed_set = OrderedDict()
    steps = []
    goal_discovery = None
    goal_popped = None

    while open_set:
        current = min(open_set, key=lambda c: open_set[c]["g"] + calc_h(c))
        cur_info = dict(open_set[current])
        open_before = OrderedDict((k, dict(v)) for k, v in open_set.items())
        closed_before = OrderedDict((k, dict(v)) for k, v in closed_set.items())

        if current == goal:
            del open_set[current]
            closed_set[current] = cur_info
            goal_popped = {
                "selection_number": len(steps) + 1,
                "expanded_before_goal": len(closed_before),
                "goal": node_dict(current, cur_info),
                "settled_before": [node_dict(k, v) for k, v in closed_before.items()],
                "settled_with_goal": [node_dict(k, v) for k, v in closed_set.items()],
                "open_at_pop": [node_dict(k, v) for k, v in open_before.items()],
                "open_remaining": [node_dict(k, v) for k, v in open_set.items()],
            }
            steps.append(
                {
                    "selection_number": len(steps) + 1,
                    "current": current,
                    "current_info": cur_info,
                    "open_before": open_before,
                    "closed_before": closed_before,
                    "open_after": OrderedDict((k, dict(v)) for k, v in open_set.items()),
                    "closed_after": OrderedDict((k, dict(v)) for k, v in closed_set.items()),
                    "relaxations": [],
                    "is_goal": True,
                }
            )
            break

        del open_set[current]
        closed_set[current] = cur_info
        open_mid = OrderedDict((k, dict(v)) for k, v in open_set.items())

        relaxations = []
        for dx, dy, move_cost in MOTION:
            nb = (current[0] + dx, current[1] + dy)
            if not (0 <= nb[0] < cols and 0 <= nb[1] < rows):
                continue
            if nb in obs_set:
                continue
            if nb in closed_set:
                continue

            cand_g = cur_info["g"] + move_cost
            nb_h = calc_h(nb)
            cand_f = cand_g + nb_h

            if nb not in open_set:
                open_set[nb] = {
                    "g": cand_g,
                    "h": nb_h,
                    "f": cand_f,
                    "parent": current,
                }
                relaxations.append(
                    {
                        "cell": [nb[0], nb[1]],
                        "action": "add",
                        "move_cost": move_cost,
                        "candidate_g": cand_g,
                        "existing_g": None,
                        "h": nb_h,
                        "candidate_f": cand_f,
                        "existing_f": None,
                        "old_parent": None,
                        "new_parent": [current[0], current[1]],
                    }
                )
                if nb == goal and goal_discovery is None:
                    goal_discovery = {
                        "selection_after": len(steps) + 1,
                        "discovered_from": [current[0], current[1]],
                    }
            else:
                old_entry = dict(open_set[nb])
                # Mirrors PathPlanning/AStar/a_star.py line 125: `if open_set[n_id].cost > node.cost:`
                if old_entry["g"] > cand_g:
                    open_set[nb] = {
                        "g": cand_g,
                        "h": nb_h,
                        "f": cand_f,
                        "parent": current,
                    }
                    action = "update" if old_entry["g"] - cand_g > 1e-9 else "keep"
                    relaxations.append(
                        {
                            "cell": [nb[0], nb[1]],
                            "action": action,
                            "move_cost": move_cost,
                            "candidate_g": cand_g,
                            "existing_g": old_entry["g"],
                            "h": nb_h,
                            "candidate_f": cand_f,
                            "existing_f": old_entry["f"],
                            "old_parent": [old_entry["parent"][0], old_entry["parent"][1]],
                            "new_parent": [current[0], current[1]],
                        }
                    )
                else:
                    relaxations.append(
                        {
                            "cell": [nb[0], nb[1]],
                            "action": "keep",
                            "move_cost": move_cost,
                            "candidate_g": cand_g,
                            "existing_g": old_entry["g"],
                            "h": nb_h,
                            "candidate_f": cand_f,
                            "existing_f": old_entry["f"],
                            "old_parent": [old_entry["parent"][0], old_entry["parent"][1]],
                            "new_parent": [old_entry["parent"][0], old_entry["parent"][1]],
                        }
                    )

        if goal_discovery is not None and "settled" not in goal_discovery:
            goal_discovery["settled"] = [node_dict(k, v) for k, v in closed_set.items()]
            goal_discovery["open"] = [node_dict(k, v) for k, v in open_set.items()]
            goal_discovery["goal_entry"] = node_dict(goal, open_set[goal])

        steps.append(
            {
                "selection_number": len(steps) + 1,
                "current": current,
                "current_info": cur_info,
                "open_before": open_before,
                "open_mid": open_mid,
                "closed_before": closed_before,
                "open_after": OrderedDict((k, dict(v)) for k, v in open_set.items()),
                "closed_after": OrderedDict((k, dict(v)) for k, v in closed_set.items()),
                "relaxations": relaxations,
                "is_goal": False,
            }
        )

    if goal_popped is None:
        raise RuntimeError(f"Goal {goal} was not reached for weight={weight}")

    path = trace_parent_chain(goal, closed_set)
    return {
        "weight": weight,
        "selected_count": len(steps),
        "expanded_before_goal": len(steps) - 1,
        "selected": [[st["current"][0], st["current"][1]] for st in steps],
        "path": path,
        "path_cost": closed_set[goal]["g"],
        "steps": steps,
        "goal_discovery": goal_discovery,
        "goal_popped": goal_popped,
    }


def verify_against_repository_planner(expected_path, expected_cost):
    """Cross-check default run directly against PathPlanning/AStar/a_star.py."""
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    had_mpl = "matplotlib" in sys.modules
    if not had_mpl:
        try:
            import matplotlib  # noqa: F401
        except ModuleNotFoundError:
            sys.modules["matplotlib"] = types.ModuleType("matplotlib")
            sys.modules["matplotlib.pyplot"] = types.ModuleType("matplotlib.pyplot")

    import PathPlanning.AStar.a_star as repo_a_star

    repo_a_star.show_animation = False
    ox, oy = [], []
    for x in range(-1, COLS + 1):
        ox.extend([x, x])
        oy.extend([-1, ROWS])
    for y in range(-1, ROWS + 1):
        ox.extend([-1, COLS])
        oy.extend([y, y])
    for wx, wy in OBSTACLES:
        ox.append(wx)
        oy.append(wy)

    planner = repo_a_star.AStarPlanner(ox, oy, resolution=1.0, rr=0.5)
    rx, ry = planner.planning(float(START[0]), float(START[1]), float(GOAL[0]), float(GOAL[1]))
    repo_path = [[int(x), int(y)] for x, y in zip(reversed(rx), reversed(ry))]
    repo_cost = sum(
        math.hypot(repo_path[i + 1][0] - repo_path[i][0], repo_path[i + 1][1] - repo_path[i][1])
        for i in range(len(repo_path) - 1)
    )
    assert repo_path == expected_path, f"Mismatch vs a_star.py: {repo_path} != {expected_path}"
    assert math.isclose(repo_cost, expected_cost, rel_tol=1e-9, abs_tol=1e-9)


def build_chapter1_fixture():
    cols, rows = 5, 4
    start = (1, 1)
    goal = (4, 2)
    obstacles = [(2, 2)]
    obs_set = set(obstacles)

    neighbors = []
    for dx, dy, cost in MOTION:
        nb = (start[0] + dx, start[1] + dy)
        is_obs = nb in obs_set
        is_diag = dx != 0 and dy != 0
        neighbors.append(
            {
                "cell": [nb[0], nb[1]],
                "kind": "obstacle" if is_obs else ("diagonal" if is_diag else "orthogonal"),
                "passable": not is_obs,
                "cost": None if is_obs else cost,
            }
        )

    return {
        "cols": cols,
        "rows": rows,
        "start": list(start),
        "goal": list(goal),
        "obstacles": [list(ob) for ob in obstacles],
        "neighbors": neighbors,
        "route_a": {
            "points": [[1, 1], [2, 0], [3, 1], [4, 2]],
            "steps": 3,
            "cost": 3 * math.sqrt(2),
            "formula": "3 步对角：3 × √2 ≈ 4.243",
        },
        "route_b": {
            "points": [[1, 1], [2, 1], [3, 1], [3, 2], [4, 2]],
            "steps": 4,
            "cost": 4.0,
            "formula": "4 步直边：4 × 1.000 = 4.000",
        },
        "optimal_hint_route": {
            "points": [[1, 1], [2, 1], [3, 1], [4, 2]],
            "steps": 3,
            "cost": 2.0 + math.sqrt(2),
        },
    }


def main():
    true_rem = shortest_distances_to_goal(COLS, ROWS, GOAL, OBSTACLES)

    run_w0 = run_a_star(COLS, ROWS, START, GOAL, OBSTACLES, weight=0.0)
    run_w1 = run_a_star(COLS, ROWS, START, GOAL, OBSTACLES, weight=1.0)
    run_w25 = run_a_star(COLS, ROWS, START, GOAL, OBSTACLES, weight=2.5)

    verify_against_repository_planner(run_w1["path"], run_w1["path_cost"])

    # Chapter 2 assertions: after expanding start (1, 1)
    step1 = run_w1["steps"][0]
    assert step1["current"] == START
    open_after_start = []
    for cell, info in step1["open_after"].items():
        rem = true_rem[cell]
        assert info["h"] <= rem + 1e-9, f"Heuristic overestimated at {cell}"
        entry = node_dict(cell, info)
        entry["dx"] = abs(GOAL[0] - cell[0])
        entry["dy"] = abs(GOAL[1] - cell[1])
        entry["crosses_wall"] = segment_hits_obstacle(cell, GOAL, OBSTACLES)
        entry["true_remaining"] = rem
        open_after_start.append(entry)

    by_cell_after_start = {tuple(item["cell"]): item for item in open_after_start}
    assert math.isclose(by_cell_after_start[(2, 1)]["g"], 1.0)
    assert math.isclose(by_cell_after_start[(2, 1)]["h"], 5.0)
    assert math.isclose(by_cell_after_start[(2, 1)]["f"], 6.0)
    assert by_cell_after_start[(2, 1)]["crosses_wall"] is True
    assert by_cell_after_start[(2, 1)]["true_remaining"] > 5.0 + 1.0

    # Chapter 3 assertions: before selection #7, (1, 3) is unique min_f,
    # (2, 4) is unique min_h, and (1, 0)/(0, 1) are min_g.
    step7 = run_w1["steps"][6]
    assert step7["selection_number"] == 7
    assert step7["current"] == (1, 3)
    open_before_7 = [node_dict(k, v) for k, v in step7["open_before"].items()]
    settled_before_7 = [node_dict(k, v) for k, v in step7["closed_before"].items()]
    assert len(settled_before_7) == 6
    assert len(open_before_7) == 9

    min_f_7 = min(item["f"] for item in open_before_7)
    min_h_7 = min(item["h"] for item in open_before_7)
    min_g_7 = min(item["g"] for item in open_before_7)
    min_f_cells_7 = [item["cell"] for item in open_before_7 if abs(item["f"] - min_f_7) < 1e-9]
    min_h_cells_7 = [item["cell"] for item in open_before_7 if abs(item["h"] - min_h_7) < 1e-9]
    min_g_cells_7 = [item["cell"] for item in open_before_7 if abs(item["g"] - min_g_7) < 1e-9]
    assert min_f_cells_7 == [[1, 3]]
    assert min_h_cells_7 == [[2, 4]]
    assert min_g_cells_7 == [[0, 1], [1, 0]]

    # Exact f-tie example at selection #9: (3, 0) and (2, 4) both equal 6 + sqrt(2)
    step9 = run_w1["steps"][8]
    assert step9["selection_number"] == 9
    assert step9["current"] == (3, 0)
    open_before_9 = [node_dict(k, v) for k, v in step9["open_before"].items()]
    min_f_9 = min(item["f"] for item in open_before_9)
    tie_cells_9 = [item for item in open_before_9 if abs(item["f"] - min_f_9) < 1e-9]
    assert [item["cell"] for item in tie_cells_9] == [[3, 0], [2, 4]]
    assert math.isclose(min_f_9, 6.0 + math.sqrt(2))

    # Chapter 4 assertions: expanding (1, 3) at step #7 has add (0, 4), keep (0, 3), update (1, 4)
    relaxes_7 = {tuple(r["cell"]): r for r in step7["relaxations"]}
    assert relaxes_7[(0, 4)]["action"] == "add"
    assert math.isclose(relaxes_7[(0, 4)]["candidate_g"], 2.0 + math.sqrt(2))
    assert math.isclose(relaxes_7[(0, 4)]["h"], 6.0)
    assert relaxes_7[(0, 3)]["action"] == "keep"
    assert math.isclose(relaxes_7[(0, 3)]["candidate_g"], 3.0)
    assert math.isclose(relaxes_7[(0, 3)]["existing_g"], 1.0 + math.sqrt(2))
    assert relaxes_7[(1, 4)]["action"] == "update"
    assert math.isclose(relaxes_7[(1, 4)]["existing_g"], 1.0 + 2 * math.sqrt(2))
    assert math.isclose(relaxes_7[(1, 4)]["candidate_g"], 3.0)
    assert math.isclose(relaxes_7[(1, 4)]["h"], 5.0)
    assert math.isclose(relaxes_7[(1, 4)]["existing_f"], 6.0 + 2 * math.sqrt(2))
    assert math.isclose(relaxes_7[(1, 4)]["candidate_f"], 8.0)

    lookup_before_7 = OrderedDict(list(step7["closed_after"].items()) + list(step7["open_mid"].items()))
    lookup_after_7 = OrderedDict(list(step7["closed_after"].items()) + list(step7["open_after"].items()))
    old_route_1_4 = trace_parent_chain((1, 4), lookup_before_7)
    new_route_1_4 = trace_parent_chain((1, 4), lookup_after_7)
    assert old_route_1_4 == [[1, 1], [2, 2], [2, 3], [1, 4]]
    assert new_route_1_4 == [[1, 1], [1, 2], [1, 3], [1, 4]]

    # Chapter 5 assertions: goal discovered at selection #14, popped at selection #16
    assert run_w1["goal_discovery"]["selection_after"] == 14
    assert run_w1["goal_discovery"]["discovered_from"] == [5, 3]
    assert run_w1["goal_popped"]["selection_number"] == 16
    assert run_w1["path"] == [[1, 1], [2, 1], [3, 0], [4, 1], [5, 2], [5, 3], [6, 4]]
    assert math.isclose(run_w1["path_cost"], 2.0 + 4 * math.sqrt(2))
    min_remaining_at_pop = min(item["f"] for item in run_w1["goal_popped"]["open_remaining"])
    assert min_remaining_at_pop > run_w1["path_cost"] + 0.04

    # Chapter 6 assertions: controlled weight comparison w = 0.0 / 1.0 / 2.5
    assert run_w0["selected_count"] == 41
    assert run_w1["selected_count"] == 16
    assert run_w25["selected_count"] == 8
    assert math.isclose(run_w0["path_cost"], run_w1["path_cost"])
    assert math.isclose(run_w25["path_cost"], 4.0 + 3 * math.sqrt(2))
    assert run_w25["path_cost"] > run_w1["path_cost"] + 0.5
    assert run_w25["path"] == [[1, 1], [2, 2], [2, 3], [2, 4], [3, 5], [4, 4], [5, 4], [6, 4]]

    # Extract optimal-path entry node (2, 1) at the end of w = 2.5:
    # its inflated f = 1.000 + 2.5 * 5.000 = 13.500 > f(G) = 8.243, so it was never even expanded!
    w25_open_end = {tuple(item["cell"]): item for item in run_w25["goal_popped"]["open_remaining"]}
    assert (2, 1) in w25_open_end
    assert math.isclose(w25_open_end[(2, 1)]["f"], 1.0 + 2.5 * 5.0)

    data = {
        "meta": {
            "lesson_id": "a_star_basics",
            "lesson_version": 1,
            "algorithm_id": "path_planning.a_star",
            "algorithm_version": 1,
            "scope": "precomputed wireframe fixture; not production backend data",
        },
        "cost_model": {
            "orthogonal": 1.0,
            "diagonal": math.sqrt(2),
            "diagonal_label": "√2 ≈ 1.414",
        },
        "chapter1_grid": build_chapter1_fixture(),
        "base": {
            "cols": COLS,
            "rows": ROWS,
            "start": list(START),
            "goal": list(GOAL),
            "obstacles": [list(ob) for ob in OBSTACLES],
            "path": run_w1["path"],
            "path_cost": run_w1["path_cost"],
            "selected_count": run_w1["selected_count"],
            "selected": run_w1["selected"],
            "after_start": {
                "settled": [node_dict(k, v) for k, v in step1["closed_after"].items()],
                "open": open_after_start,
            },
            "before_step_7": {
                "selection_number": 7,
                "settled": settled_before_7,
                "open": open_before_7,
                "winner": [1, 3],
                "min_h_cells": min_h_cells_7,
                "min_g_cells": min_g_cells_7,
                "tie_example_step_9": {
                    "selection_number": 9,
                    "f": min_f_9,
                    "first_picked": [3, 0],
                    "candidates": tie_cells_9,
                },
            },
            "step_7_relax": {
                "current": node_dict((1, 3), step7["current_info"]),
                "settled": [node_dict(k, v) for k, v in step7["closed_after"].items()],
                "open_before_relax": [node_dict(k, v) for k, v in step7["open_mid"].items()],
                "open_after_relax": [node_dict(k, v) for k, v in step7["open_after"].items()],
                "neighbors": [
                    relaxes_7[(0, 4)],
                    relaxes_7[(0, 3)],
                    dict(
                        relaxes_7[(1, 4)],
                        old_route=old_route_1_4,
                        new_route=new_route_1_4,
                    ),
                ],
            },
            "goal_discovery": run_w1["goal_discovery"],
            "goal_popped": run_w1["goal_popped"],
        },
        "goal_mini_graph": {
            "nodes": {
                "S": {"label": "S", "h": 2.0, "true_rem": 3.0},
                "A": {"label": "A", "h": 1.0, "true_rem": 4.0},
                "B": {"label": "B", "h": 1.0, "true_rem": 1.0},
                "G": {"label": "G", "h": 0.0, "true_rem": 0.0},
            },
            "edges": [
                {"from": "S", "to": "A", "weight": 1.0},
                {"from": "S", "to": "B", "weight": 2.0},
                {"from": "A", "to": "G", "weight": 4.0},
                {"from": "B", "to": "G", "weight": 1.0},
            ],
            "at_discovery": {
                "settled": {
                    "S": {"g": 0.0, "h": 2.0, "f": 2.0, "parent": None},
                    "A": {"g": 1.0, "h": 1.0, "f": 2.0, "parent": "S"},
                },
                "open": {
                    "B": {"g": 2.0, "h": 1.0, "f": 3.0, "parent": "S"},
                    "G": {"g": 5.0, "h": 0.0, "f": 5.0, "parent": "A"},
                },
                "current": "A",
            },
            "at_pop": {
                "settled": {
                    "S": {"g": 0.0, "h": 2.0, "f": 2.0, "parent": None},
                    "A": {"g": 1.0, "h": 1.0, "f": 2.0, "parent": "S"},
                    "B": {"g": 2.0, "h": 1.0, "f": 3.0, "parent": "S"},
                    "G": {"g": 3.0, "h": 0.0, "f": 3.0, "parent": "B"},
                },
                "open": {},
                "current": "G",
                "old_g": 5.0,
                "new_g": 3.0,
                "path": ["S", "B", "G"],
            },
        },
        "weight_experiments": [
            {
                "key": "w0",
                "weight": 0.0,
                "title": "w = 0.0",
                "badge": "教学变体 · 退化为 Dijkstra",
                "is_default": False,
                "admissible": True,
                "selected_count": run_w0["selected_count"],
                "expanded_before_goal": run_w0["expanded_before_goal"],
                "selected": run_w0["selected"],
                "path": run_w0["path"],
                "path_cost": run_w0["path_cost"],
                "cost_delta": 0.0,
                "optimal": True,
            },
            {
                "key": "w1",
                "weight": 1.0,
                "title": "w = 1.0",
                "badge": "仓库默认 A* · 可采纳",
                "is_default": True,
                "admissible": True,
                "selected_count": run_w1["selected_count"],
                "expanded_before_goal": run_w1["expanded_before_goal"],
                "selected": run_w1["selected"],
                "path": run_w1["path"],
                "path_cost": run_w1["path_cost"],
                "cost_delta": 0.0,
                "optimal": True,
            },
            {
                "key": "w25",
                "weight": 2.5,
                "title": "w = 2.5",
                "badge": "教学变体 · 加权 A*（高估）",
                "is_default": False,
                "admissible": False,
                "selected_count": run_w25["selected_count"],
                "expanded_before_goal": run_w25["expanded_before_goal"],
                "selected": run_w25["selected"],
                "path": run_w25["path"],
                "path_cost": run_w25["path_cost"],
                "cost_delta": run_w25["path_cost"] - run_w1["path_cost"],
                "optimal": False,
                "blocked_optimal_entry": w25_open_end[(2, 1)],
            },
        ],
    }

    output = Path(__file__).with_name("data.js")
    output.write_text(
        "/* Generated by generate_data.py. Do not edit by hand. */\n"
        "window.ASTAR_WIREFRAME = "
        + json.dumps(data, ensure_ascii=False, indent=2)
        + ";\n",
        encoding="utf-8",
    )

    print("wrote", output)
    print(
        "w=0.0 -> selected:",
        run_w0["selected_count"],
        "cost:",
        round(run_w0["path_cost"], 3),
    )
    print(
        "w=1.0 -> selected:",
        run_w1["selected_count"],
        "cost:",
        round(run_w1["path_cost"], 3),
        "path:",
        run_w1["path"],
    )
    print(
        "w=2.5 -> selected:",
        run_w25["selected_count"],
        "cost:",
        round(run_w25["path_cost"], 3),
        "path:",
        run_w25["path"],
    )


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Generate precomputed fixtures for the Dijkstra lesson wireframe.

This file is a design-prototype helper, not production code. It mirrors the
movement order and tie handling of PathPlanning/Dijkstra/dijkstra.py so the
wireframe can show concrete, checkable teaching facts before the real backend
adapter and lesson trace profile exist.

Run from anywhere:
    python3 specs/wireframes/dijkstra/generate_data.py
"""

from collections import OrderedDict
import json
import math
from pathlib import Path


# Same order as DijkstraPlanner.get_motion_model(), so ties in the open set
# are processed the same way as the repository implementation.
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

COLS = 7
ROWS = 5
START = (1, 1)
GOAL = (5, 3)
OBSTACLES = [(2, 1), (2, 2), (2, 3)]
NEAR_GOAL = (2, 0)


def cell_dict(cell, cost=None, parent=None):
    item = {"cell": [cell[0], cell[1]]}
    if cost is not None:
        item["g"] = cost
    if parent is not None:
        item["parent"] = [parent[0], parent[1]]
    return item


def run_dijkstra(goal, capture_after=()):
    """Return snapshots and selected-node information for one goal."""

    open_set = OrderedDict()
    open_set[START] = (0.0, None)
    closed = {}
    parents = {}
    selected = []
    snapshots = {}
    goal_discovery = None
    goal_selection = None
    selected_after_capture = {}

    while open_set:
        current = min(open_set, key=lambda cell: open_set[cell][0])
        cost, parent = open_set[current]

        if current == goal:
            goal_selection = {
                "cell": [current[0], current[1]],
                "g": cost,
                "parent": None if parent is None else [parent[0], parent[1]],
                "selection_number": len(selected) + 1,
                "settled_before": list(closed.keys()),
                "open": [
                    cell_dict(cell, item[0], item[1])
                    for cell, item in open_set.items()
                ],
                "open_values_below_goal": [
                    {
                        "cell": [cell[0], cell[1]],
                        "g": item[0],
                    }
                    for cell, item in open_set.items()
                    if item[0] < cost - 1e-12
                ],
                "open_values_equal_goal": [
                    {
                        "cell": [cell[0], cell[1]],
                        "g": item[0],
                    }
                    for cell, item in open_set.items()
                    if abs(item[0] - cost) <= 1e-12
                ],
            }
            selected.append(current)
            break

        del open_set[current]
        closed[current] = (cost, parent)
        parents[current] = parent
        selected.append(current)

        for dx, dy, move_cost in MOTION:
            neighbor = (current[0] + dx, current[1] + dy)
            if not (0 <= neighbor[0] < COLS and 0 <= neighbor[1] < ROWS):
                continue
            if tuple(neighbor) in {tuple(ob) for ob in OBSTACLES}:
                continue
            if neighbor in closed:
                continue

            candidate = cost + move_cost
            if neighbor not in open_set:
                open_set[neighbor] = (candidate, current)
                parents[neighbor] = current
                if neighbor == goal and goal_discovery is None:
                    goal_discovery = {
                        "after_settling": current,
                        "settled_count": len(closed),
                        "open_at_first_entry": [
                            cell_dict(cell, item[0], item[1])
                            for cell, item in open_set.items()
                        ],
                    }
            elif open_set[neighbor][0] >= candidate:
                # Mirrors the repository's `>=` update.
                open_set[neighbor] = (candidate, current)
                parents[neighbor] = current

        for wanted in capture_after:
            if current == wanted:
                snapshots[str(wanted)] = {
                    "settled": [
                        cell_dict(cell, item[0], item[1])
                        for cell, item in closed.items()
                    ],
                    "open": [
                        cell_dict(cell, item[0], item[1])
                        for cell, item in open_set.items()
                    ],
                    "settled_count": len(closed),
                    "current": [current[0], current[1]],
                }
                selected_after_capture[str(wanted)] = len(selected)

    if goal_selection is None:
        raise RuntimeError(f"Goal {goal} was not reached")

    # Reconstruct the final parent chain, then orient it start -> goal.
    path = []
    node = goal
    while node is not None:
        path.append([node[0], node[1]])
        node = parents.get(node)
    path.reverse()

    return {
        "goal": [goal[0], goal[1]],
        "selected_count": len(selected),
        "selected": [[cell[0], cell[1]] for cell in selected],
        "selected_cost": goal_selection["g"],
        "path": path,
        "path_cost": goal_selection["g"],
        "snapshots": snapshots,
        "snapshots_selected_count": selected_after_capture,
        "goal_discovery": goal_discovery,
        "goal_selection": goal_selection,
    }


def main():
    base = run_dijkstra(GOAL, capture_after=[START, (1, 2), (4, 2)])
    near = run_dijkstra(NEAR_GOAL, capture_after=[START])

    after_start = base["snapshots"][str(START)]
    after_1_2 = base["snapshots"]["(1, 2)"]
    after_4_2 = base["snapshots"]["(4, 2)"]
    target_selection = base["goal_selection"]
    target_discovery = base["goal_discovery"]

    # Facts used by chapter 3, taken from the state after the start is settled.
    open_after_start = after_start["open"]
    min_after_start = min(item["g"] for item in open_after_start)
    min_cells = [
        item for item in open_after_start if abs(item["g"] - min_after_start) < 1e-12
    ]

    # The repository's OrderedDict/open-set insertion order picks (1, 2) next.
    first_open_after_start = open_after_start[0]["cell"]
    assert first_open_after_start == [1, 2]
    assert [item["cell"] for item in min_cells] == [[1, 2], [0, 1], [1, 0]]

    # Chapter 4a facts: after expanding (1, 2), (0, 2) is an existing open
    # node with a larger value and (1, 3) is a new open node.
    after_1_2_open = {tuple(item["cell"]): item for item in after_1_2["open"]}
    assert math.isclose(after_1_2_open[(0, 2)]["g"], math.sqrt(2))
    assert math.isclose(after_1_2_open[(1, 3)]["g"], 2.0)
    assert tuple(after_1_2_open[(1, 3)]["parent"]) == (1, 2)

    # Chapter 5 facts: the target is discovered while (4, 2) is processed,
    # is not the smallest open node, and is selected much later.
    assert target_discovery is not None
    assert base["snapshots_selected_count"]["(4, 2)"] == target_discovery["settled_count"]
    assert target_discovery["settled_count"] == 18
    assert target_selection["selection_number"] == 27
    assert [item["cell"] for item in target_selection["open_values_below_goal"]] == []
    assert math.isclose(target_selection["open_values_equal_goal"][0]["g"], 5.656854249492381)
    open_at_424 = {tuple(item["cell"]): item for item in after_4_2["open"]}
    assert (5, 3) in open_at_424
    assert any(item["g"] < open_at_424[(5, 3)]["g"] - 1e-12 for item in after_4_2["open"])

    # Chapter 6 facts: only the target changes, the map/start/obstacles do not.
    assert near["selected_count"] == 7
    assert near["selected_count"] < base["selected_count"]
    assert near["path"] == [[1, 1], [2, 0]]
    assert math.isclose(near["path_cost"], math.sqrt(2))
    assert base["path"] == [[1, 1], [2, 0], [3, 1], [4, 2], [5, 3]]
    assert math.isclose(base["path_cost"], 4 * math.sqrt(2))

    data = {
        "meta": {
            "lesson_id": "dijkstra_basics",
            "lesson_version": 1,
            "algorithm_id": "path_planning.dijkstra",
            "algorithm_version": 1,
            "scope": "precomputed wireframe fixture; not production backend data",
        },
        "cost_model": {
            "orthogonal": 1.0,
            "diagonal": math.sqrt(2),
            "diagonal_label": "√2 ≈ 1.414",
        },
        "base": {
            "cols": COLS,
            "rows": ROWS,
            "start": list(START),
            "goal": list(GOAL),
            "obstacles": [list(ob) for ob in OBSTACLES],
            "path": base["path"],
            "path_cost": base["path_cost"],
            "selected_count": base["selected_count"],
            "selected": base["selected"],
            "after_start": after_start,
            "after_1_2": after_1_2,
            "after_4_2": after_4_2,
            "relax_after_1_2": {
                "current": [1, 2],
                "neighbors": [
                    {
                        "cell": [0, 2],
                        "candidate": 2.0,
                        "existing": math.sqrt(2),
                        "action": "keep",
                    },
                    {
                        "cell": [1, 3],
                        "candidate": 2.0,
                        "existing": None,
                        "action": "add",
                    },
                ],
            },
            "target_discovery": target_discovery,
            "target_selection": target_selection,
            "min_cells_after_start": [item["cell"] for item in min_cells],
        },
        "near_goal": {
            "cols": COLS,
            "rows": ROWS,
            "start": list(START),
            "goal": list(NEAR_GOAL),
            "obstacles": [list(ob) for ob in OBSTACLES],
            "path": near["path"],
            "path_cost": near["path_cost"],
            "selected_count": near["selected_count"],
            "selected": near["selected"],
        },
        "route_example": {
            "cols": 4,
            "rows": 3,
            "start": [0, 0],
            "goal": [3, 1],
            "route_a": {
                "points": [[0, 0], [1, 1], [2, 2], [3, 1]],
                "steps": 3,
                "cost": 3 * math.sqrt(2),
            },
            "route_b": {
                "points": [[0, 0], [1, 0], [2, 0], [3, 0], [3, 1]],
                "steps": 4,
                "cost": 4.0,
            },
        },
        "mini_graph": {
            "nodes": {
                "S": {"label": "S", "state": "settled", "distance": 0.0},
                "A": {"label": "A", "state": "open", "distance": 1.0},
                "B": {"label": "B", "state": "open", "distance": 4.0},
            },
            "edges": [
                {"from": "S", "to": "A", "weight": 1.0},
                {"from": "S", "to": "B", "weight": 4.0},
                {"from": "A", "to": "B", "weight": 2.0},
            ],
            "after_a": {
                "A": {"label": "A", "state": "settled", "distance": 1.0},
                "B": {"label": "B", "state": "open", "distance": 3.0},
            },
            "old_b": 4.0,
            "new_b": 3.0,
        },
    }

    output = Path(__file__).with_name("data.js")
    output.write_text(
        "/* Generated by generate_data.py. Do not edit by hand. */\n"
        "window.DIJKSTRA_WIREFRAME = "
        + json.dumps(data, ensure_ascii=False, indent=2)
        + ";\n",
        encoding="utf-8",
    )

    print("wrote", output)
    print("base: selected", base["selected_count"], "cost", round(base["path_cost"], 3))
    print("base path:", base["path"])
    print("target discovered after settling", target_discovery["settled_count"], "nodes")
    print("target selected at", target_selection["selection_number"], "cost", round(base["path_cost"], 3))
    print("near goal", NEAR_GOAL, "selected", near["selected_count"], "cost", round(near["path_cost"], 3))
    print("near path:", near["path"])


if __name__ == "__main__":
    main()

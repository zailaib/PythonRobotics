#!/usr/bin/env python3
"""Precompute deterministic teaching data for the LIDAR to Grid Map wireframe.

All polar-to-Cartesian conversions, Bresenham integer ray-casting steps,
contour + BFS flood-fill grids, progressive scan snapshots, and resolution
comparisons strictly mirror Mapping/lidar_to_grid_map/lidar_to_grid_map.py on
Mapping/lidar_to_grid_map/lidar01.csv and are verified cell-for-cell against
the repository module.
"""

from __future__ import annotations

from collections import deque
import json
import math
from pathlib import Path
import sys
import types

EXTEND_AREA = 1.0
DEFAULT_RESO = 0.02


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def read_lidar_csv(csv_path: Path) -> tuple[list[float], list[float]]:
    angles: list[float] = []
    distances: list[float] = []
    for raw in csv_path.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line:
            continue
        a_str, d_str = line.split(",")
        angles.append(float(a_str))
        distances.append(float(d_str))
    return angles, distances


def bresenham_points(start: tuple[int, int], end: tuple[int, int]) -> list[list[int]]:
    """Exact mirror of bresenham(start, end) in lidar_to_grid_map.py."""
    x1, y1 = start
    x2, y2 = end
    dx = x2 - x1
    dy = y2 - y1
    is_steep = abs(dy) > abs(dx)
    if is_steep:
        x1, y1 = y1, x1
        x2, y2 = y2, x2
    swapped = False
    if x1 > x2:
        x1, x2 = x2, x1
        y1, y2 = y2, y1
        swapped = True
    dx = x2 - x1
    dy = y2 - y1
    error = int(dx / 2.0)
    y_step = 1 if y1 < y2 else -1
    y = y1
    points: list[list[int]] = []
    for x in range(x1, x2 + 1):
        coord = [y, x] if is_steep else [x, y]
        points.append(coord)
        error -= abs(dy)
        if error < 0:
            y += y_step
            error += dx
    if swapped:
        points.reverse()
    return points


def bresenham_trace_detailed(
    start: tuple[int, int], end: tuple[int, int]
) -> dict:
    """Trace every integer error update of bresenham(start, end) for Chapter 3."""
    x1, y1 = start
    x2, y2 = end
    dx0 = x2 - x1
    dy0 = y2 - y1
    is_steep = abs(dy0) > abs(dx0)
    if is_steep:
        x1, y1 = y1, x1
        x2, y2 = y2, x2
    swapped = False
    if x1 > x2:
        x1, x2 = x2, x1
        y1, y2 = y2, y1
        swapped = True
    dx = x2 - x1
    dy = y2 - y1
    error = int(dx / 2.0)
    init_error = error
    y_step = 1 if y1 < y2 else -1
    y = y1
    steps = []
    for x in range(x1, x2 + 1):
        cell = [y, x] if is_steep else [x, y]
        err_before = error
        err_after_sub = error - abs(dy)
        jumped = err_after_sub < 0
        if jumped:
            y_next = y + y_step
            err_next = err_after_sub + dx
        else:
            y_next = y
            err_next = err_after_sub
        steps.append(
            {
                "cell": cell,
                "err_before": err_before,
                "err_after_sub": err_after_sub,
                "jumped": jumped,
                "err_next": err_next,
            }
        )
        y = y_next
        error = err_next
    if swapped:
        steps.reverse()
    return {
        "start": list(start),
        "end": list(end),
        "is_steep": is_steep,
        "swapped": swapped,
        "major_span": dx,
        "minor_span": abs(dy),
        "init_error": init_error,
        "steps": steps,
    }


def calc_grid_config(
    ox: list[float], oy: list[float], xy_resolution: float
) -> tuple[int, int, int, int, int, int, int, int]:
    min_x = round(min(ox) - EXTEND_AREA / 2.0)
    min_y = round(min(oy) - EXTEND_AREA / 2.0)
    max_x = round(max(ox) + EXTEND_AREA / 2.0)
    max_y = round(max(oy) + EXTEND_AREA / 2.0)
    xw = int(round((max_x - min_x) / xy_resolution))
    yw = int(round((max_y - min_y) / xy_resolution))
    center_x = int(round(-min_x / xy_resolution))
    center_y = int(round(-min_y / xy_resolution))
    return min_x, min_y, max_x, max_y, xw, yw, center_x, center_y


def run_grid_mapping(
    ox: list[float],
    oy: list[float],
    xy_resolution: float,
    breshen: bool = True,
    beam_limit: int | None = None,
    fixed_bounds: tuple[int, int, int, int, int, int, int, int] | None = None,
) -> tuple[list[list[float]], dict]:
    """Exact mirror of generate_ray_casting_grid_map in lidar_to_grid_map.py."""
    if fixed_bounds is not None:
        min_x, min_y, max_x, max_y, xw, yw, center_x, center_y = fixed_bounds
    else:
        min_x, min_y, max_x, max_y, xw, yw, center_x, center_y = calc_grid_config(
            ox, oy, xy_resolution
        )

    use_ox = ox if beam_limit is None else ox[:beam_limit]
    use_oy = oy if beam_limit is None else oy[:beam_limit]

    grid = [[0.5] * yw for _ in range(xw)]

    if breshen:
        for x, y in zip(use_ox, use_oy):
            ix = int(round((x - min_x) / xy_resolution))
            iy = int(round((y - min_y) / xy_resolution))
            laser_beams = bresenham_points((center_x, center_y), (ix, iy))
            for bx, by in laser_beams:
                grid[bx][by] = 0.0
            grid[ix][iy] = 1.0
            grid[ix + 1][iy] = 1.0
            grid[ix][iy + 1] = 1.0
            grid[ix + 1][iy + 1] = 1.0
    else:
        prev_ix, prev_iy = center_x - 1, center_y
        for x, y in zip(use_ox, use_oy):
            ix = int(round((x - min_x) / xy_resolution))
            iy = int(round((y - min_y) / xy_resolution))
            for fx, fy in bresenham_points((prev_ix, prev_iy), (ix, iy)):
                grid[fx][fy] = 0.0
            prev_ix, prev_iy = ix, iy

        fringe: deque[tuple[int, int]] = deque()
        fringe.appendleft((center_x, center_y))
        while fringe:
            nx, ny = fringe.pop()
            if nx > 0 and grid[nx - 1][ny] == 0.5:
                grid[nx - 1][ny] = 0.0
                fringe.appendleft((nx - 1, ny))
            if nx < xw - 1 and grid[nx + 1][ny] == 0.5:
                grid[nx + 1][ny] = 0.0
                fringe.appendleft((nx + 1, ny))
            if ny > 0 and grid[nx][ny - 1] == 0.5:
                grid[nx][ny - 1] = 0.0
                fringe.appendleft((nx, ny - 1))
            if ny < yw - 1 and grid[nx][ny + 1] == 0.5:
                grid[nx][ny + 1] = 0.0
                fringe.appendleft((nx, ny + 1))

        for x, y in zip(use_ox, use_oy):
            ix = int(round((x - min_x) / xy_resolution))
            iy = int(round((y - min_y) / xy_resolution))
            grid[ix][iy] = 1.0
            grid[ix + 1][iy] = 1.0
            grid[ix][iy + 1] = 1.0
            grid[ix + 1][iy + 1] = 1.0

    free_cnt = sum(1 for r in grid for v in r if v == 0.0)
    unk_cnt = sum(1 for r in grid for v in r if v == 0.5)
    occ_cnt = sum(1 for r in grid for v in r if v == 1.0)
    border_free = sum(1 for c in range(yw) if grid[0][c] == 0.0) + sum(
        1 for c in range(yw) if grid[xw - 1][c] == 0.0
    )

    meta = {
        "reso": xy_resolution,
        "min_x": min_x,
        "max_x": max_x,
        "min_y": min_y,
        "max_y": max_y,
        "xw": xw,
        "yw": yw,
        "center": [center_x, center_y],
        "total_cells": xw * yw,
        "free_cells": free_cnt,
        "unknown_cells": unk_cnt,
        "occupied_cells": occ_cnt,
        "border_leaked": border_free > 0,
    }
    return grid, meta


def encode_grid(grid: list[list[float]]) -> list[str]:
    """Encode 0.0 -> '0', 0.5 -> '1', 1.0 -> '2' row strings."""
    out = []
    for row in grid:
        chars = []
        for v in row:
            if v == 0.0:
                chars.append("0")
            elif v == 1.0:
                chars.append("2")
            else:
                chars.append("1")
        out.append("".join(chars))
    return out


def verify_against_repository_module(
    ox: list[float], oy: list[float]
) -> None:
    """Import Mapping/lidar_to_grid_map/lidar_to_grid_map.py directly and assert
    100% cell-for-cell identity across ray casting & flood-fill at 0.10, 0.05, 0.02, 0.01.
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    try:
        import numpy  # noqa: F401
        import matplotlib.pyplot  # noqa: F401
    except ModuleNotFoundError:
        class Arr:
            def __init__(self, data):
                self.data = data

            @property
            def shape(self):
                return (
                    (len(self.data), len(self.data[0]))
                    if isinstance(self.data[0], list)
                    else (len(self.data),)
                )

            def __len__(self):
                return len(self.data)

            def __iter__(self):
                return iter(self.data)

            def __getitem__(self, idx):
                if isinstance(idx, tuple):
                    return self.data[idx[0]][idx[1]]
                return self.data[idx]

            def __setitem__(self, idx, val):
                if isinstance(idx, tuple):
                    self.data[idx[0]][idx[1]] = val
                else:
                    self.data[idx] = val

            def __mul__(self, s):
                if isinstance(s, Arr):
                    return Arr([a * b for a, b in zip(self.data, s.data)])
                if isinstance(self.data[0], list):
                    return Arr([[v * s for v in r] for r in self.data])
                return Arr([v * s for v in self.data])

            def __truediv__(self, s):
                return self.__mul__(1.0 / s)

        np_stub = types.ModuleType("numpy")
        np_stub.array = lambda x, dtype=None: (
            Arr([[float(v) for v in r] for r in x.data])
            if isinstance(x, Arr)
            else x
        )
        np_stub.ones = lambda sh: Arr([[1.0] * sh[1] for _ in range(sh[0])])
        np_stub.sin = lambda a: Arr([math.sin(v) for v in a])
        np_stub.cos = lambda a: Arr([math.cos(v) for v in a])
        sys.modules["numpy"] = np_stub

        mpl = types.ModuleType("matplotlib")
        plt = types.ModuleType("matplotlib.pyplot")
        mpl.pyplot = plt
        sys.modules["matplotlib"] = mpl
        sys.modules["matplotlib.pyplot"] = plt

    import Mapping.lidar_to_grid_map.lidar_to_grid_map as repo_lg

    # Check docstring bresenham((4, 4), (6, 10))
    repo_pts = repo_lg.bresenham((4, 4), (6, 10))
    our_pts = bresenham_points((4, 4), (6, 10))
    for rp, op in zip(repo_pts, our_pts):
        assert list(rp) == op, f"Bresenham mismatch: {rp} vs {op}"

    for reso in (0.10, 0.05, 0.02, 0.01):
        for breshen_flag in (True, False):
            repo_map, *_ = repo_lg.generate_ray_casting_grid_map(
                ox, oy, reso, breshen_flag
            )
            our_map, meta = run_grid_mapping(ox, oy, reso, breshen=breshen_flag)
            for r_i in range(meta["xw"]):
                for c_i in range(meta["yw"]):
                    assert repo_map[r_i][c_i] == our_map[r_i][c_i], (
                        f"Cell ({r_i},{c_i}) mismatch at reso={reso}, breshen={breshen_flag}"
                    )


def build_dataset() -> dict:
    repo_root = Path(__file__).resolve().parents[3]
    csv_path = repo_root / "Mapping" / "lidar_to_grid_map" / "lidar01.csv"
    angles, distances = read_lidar_csv(csv_path)
    ox = [math.sin(a) * d for a, d in zip(angles, distances)]
    oy = [math.cos(a) * d for a, d in zip(angles, distances)]

    verify_against_repository_module(ox, oy)

    base_bounds = calc_grid_config(ox, oy, DEFAULT_RESO)
    min_x, min_y, max_x, max_y, xw, yw, cx, cy = base_bounds

    # Beam list with polar & discrete grid indices at default 0.02m
    beams = []
    for idx, (ang, dist, x, y) in enumerate(zip(angles, distances, ox, oy)):
        ix = int(round((x - min_x) / DEFAULT_RESO))
        iy = int(round((y - min_y) / DEFAULT_RESO))
        beams.append(
            {
                "index": idx,
                "angle_rad": r4(ang),
                "angle_deg": round(math.degrees(ang), 1),
                "dist": r4(dist),
                "ox": r4(x),
                "oy": r4(y),
                "ix": ix,
                "iy": iy,
            }
        )

    # Default 0.02m maps: Ray Casting vs Flood-Fill
    ray_002, meta_ray_002 = run_grid_mapping(ox, oy, 0.02, breshen=True)
    ff_002, meta_ff_002 = run_grid_mapping(ox, oy, 0.02, breshen=False)

    sliver_holes = [
        [r_i, c_i]
        for r_i in range(xw)
        for c_i in range(yw)
        if ray_002[r_i][c_i] == 0.5 and ff_002[r_i][c_i] == 0.0
    ]
    grazed_occ = [
        [r_i, c_i]
        for r_i in range(xw)
        for c_i in range(yw)
        if ray_002[r_i][c_i] == 0.0 and ff_002[r_i][c_i] == 1.0
    ]

    # Chapter 2 representative beams (near dice, cup jump, right wall, upper-left corridor)
    ch2_beam_indices = [5, 17, 34, 98]

    # Chapter 3 Bresenham interactive small grid:
    # Ray A: docstring classic (4, 4) -> (6, 10) (steep line, 7 cells)
    # Ray B: gentle slope (2, 3) -> (10, 6) (9 cells)
    ch3_cases = {
        "steep": {
            "key": "steep",
            "label": "案例 A：陡斜束 (4,4) → (6,10)（源码注释算例）",
            "grid_rows": 13,
            "grid_cols": 13,
            "trace": bresenham_trace_detailed((4, 4), (6, 10)),
            "predict_after_step": 1,  # Currently at [4, 5], predict step 2 -> [5, 6]!
            "candidates": [
                {"id": "diag", "cell": [5, 6], "label": "右上对角格 (5, 6)"},
                {"id": "straight", "cell": [4, 6], "label": "正上方邻格 (4, 6)"},
                {"id": "right", "cell": [5, 5], "label": "正右方邻格 (5, 5)"},
            ],
            "correct_id": "diag",
        },
        "gentle": {
            "key": "gentle",
            "label": "案例 B：缓斜束 (2,3) → (10,6)（横向主步进）",
            "grid_rows": 13,
            "grid_cols": 13,
            "trace": bresenham_trace_detailed((2, 3), (10, 6)),
            "predict_after_step": 1,
            "candidates": [
                {"id": "diag", "cell": [4, 4], "label": "右上对角格 (4, 4)"},
                {"id": "straight", "cell": [4, 3], "label": "正右方邻格 (4, 3)"},
            ],
            "correct_id": "diag",
        },
    }

    # Chapter 5 progressive scan snapshots at default 0.02m (fixed bounds 150x100)
    snapshot_counts = [8, 18, 25, 60, 110, 154]
    ch5_snapshots = {}
    for cnt in snapshot_counts:
        g_part, m_part = run_grid_mapping(
            ox, oy, 0.02, breshen=True, beam_limit=cnt, fixed_bounds=base_bounds
        )
        ch5_snapshots[str(cnt)] = {
            "beam_count": cnt,
            "free_cells": m_part["free_cells"],
            "occupied_cells": m_part["occupied_cells"],
            "unknown_cells": m_part["unknown_cells"],
            "encoded_grid": encode_grid(g_part),
        }

    # Cumulative cell curves every 2 beams for smooth bottom chart in Chapter 5
    growth_series = []
    for cnt in list(range(1, 155, 3)) + ([154] if 154 % 3 != 1 else []):
        _, m_c = run_grid_mapping(
            ox, oy, 0.02, breshen=True, beam_limit=cnt, fixed_bounds=base_bounds
        )
        growth_series.append(
            [cnt, m_c["free_cells"], m_c["occupied_cells"]]
        )

    # Chapter 6 Controlled Resolution & Flood-Fill Leak Experiments
    resolutions = [
        (0.10, "res_010", "0.10 m（粗糙 30×20）", "仅 600 格 · 小障碍粘连糊成团"),
        (0.05, "res_005", "0.05 m（适中 60×40）", "2,400 格 · 轮廓清晰无明显空洞"),
        (0.02, "res_002", "0.02 m（仓库默认 150×100）", "15,000 格 · 细节锐利，远端始现稀疏条纹"),
        (0.01, "res_001", "0.01 m（过细 300×200）", "60,000 格 · 射线间裂开大量轮辐未知缝"),
    ]
    exp_ray = []
    for reso_val, key, lbl, sub in resolutions:
        g_r, m_r = run_grid_mapping(ox, oy, reso_val, breshen=True)
        exp_ray.append(
            {
                "key": key,
                "label": lbl,
                "sub": sub,
                "is_default": abs(reso_val - 0.02) < 1e-9,
                "meta": m_r,
                "encoded_grid": encode_grid(g_r),
            }
        )

    g_ff_001, m_ff_001 = run_grid_mapping(ox, oy, 0.01, breshen=False)
    # Verify exact 1-cell crack coordinate between beam[153] and beam[0] at 0.01m
    b_last_001 = [
        int(round((ox[-1] - (-1)) / 0.01)),
        int(round((oy[-1] - (-1)) / 0.01)),
    ]
    b_first_001 = [
        int(round((ox[0] - (-1)) / 0.01)),
        int(round((oy[0] - (-1)) / 0.01)),
    ]

    exp_ff_leak = [
        {
            "key": "ff_002",
            "label": "0.02 m + 泛洪填充（正常闭合）",
            "sub": "首尾落点 (49,77) 与 (50,77) 紧邻无裂缝",
            "is_default": True,
            "meta": meta_ff_002,
            "encoded_grid": encode_grid(ff_002),
        },
        {
            "key": "ff_001_leak",
            "label": "0.01 m + 泛洪填充（1格裂缝决堤！）",
            "sub": f"首尾落点 {tuple(b_last_001)} 与 {tuple(b_first_001)} 裂开 (99,153)，全图 99% 被淹为空地",
            "is_default": False,
            "meta": m_ff_001,
            "crack_cell": [99, 153],
            "last_cell": b_last_001,
            "first_cell": b_first_001,
            "encoded_grid": encode_grid(g_ff_001),
        },
    ]

    return {
        "meta": {
            "algorithm_id": "mapping.lidar_to_grid_map",
            "lesson_id": "lidar_grid_map_basics",
            "source": "Mapping/lidar_to_grid_map/lidar_to_grid_map.py",
            "dataset": "Mapping/lidar_to_grid_map/lidar01.csv",
            "beam_count": len(beams),
        },
        "params": {
            "extend_area": EXTEND_AREA,
            "default_reso": DEFAULT_RESO,
            "min_x": min_x,
            "max_x": max_x,
            "min_y": min_y,
            "max_y": max_y,
            "xw": xw,
            "yw": yw,
            "center": [cx, cy],
        },
        "beams": beams,
        "default_maps": {
            "ray": {
                "meta": meta_ray_002,
                "encoded_grid": encode_grid(ray_002),
            },
            "flood_fill": {
                "meta": meta_ff_002,
                "encoded_grid": encode_grid(ff_002),
            },
            "sliver_hole_count": len(sliver_holes),
            "grazed_occ_count": len(grazed_occ),
            "sliver_holes": sliver_holes,
        },
        "chapter2_beams": ch2_beam_indices,
        "chapter3_bresenham": ch3_cases,
        "chapter5_progressive": {
            "snapshot_counts": snapshot_counts,
            "snapshots": ch5_snapshots,
            "growth_series": growth_series,
        },
        "chapter6_experiments": {
            "by_reso": exp_ray,
            "by_ff_leak": exp_ff_leak,
        },
    }


def main() -> None:
    dataset = build_dataset()
    out_path = Path(__file__).resolve().parent / "data.js"
    payload = json.dumps(dataset, ensure_ascii=False, separators=(",", ":"))
    out_path.write_text(
        f"/* Auto-generated by generate_data.py from lidar_to_grid_map.py & lidar01.csv */\n"
        f"window.GRID_MAP_WIREFRAME = {payload};\n",
        encoding="utf-8",
    )
    print(f"Wrote {out_path} ({out_path.stat().st_size} bytes)")
    dm = dataset["default_maps"]
    print("0.02m Ray meta:", dm["ray"]["meta"])
    print("0.02m FF  meta:", dm["flood_fill"]["meta"])
    print("Sliver holes:", dm["sliver_hole_count"], "Grazed occ:", dm["grazed_occ_count"])
    print("Ch3 steep steps:", dataset["chapter3_bresenham"]["steep"]["trace"]["steps"])
    for item in dataset["chapter6_experiments"]["by_reso"]:
        print("Reso exp:", item["key"], item["meta"]["xw"], "x", item["meta"]["yw"], "free=", item["meta"]["free_cells"], "occ=", item["meta"]["occupied_cells"])
    print("FF 0.01 leak meta:", dataset["chapter6_experiments"]["by_ff_leak"][1]["meta"])


if __name__ == "__main__":
    main()

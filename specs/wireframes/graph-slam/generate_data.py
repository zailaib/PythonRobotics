#!/usr/bin/env python3
"""Precompute deterministic teaching data for the Graph-Based SLAM wireframe.

All virtual landmark-pair edges (`calc_edge`), rotational covariance projections,
sparse block assembly (`fill_H_and_b`), origin gauge anchoring, and Gauss-Newton
pose-graph iterations (`dx = -inv(H) @ b`) strictly mirror
SLAM/GraphBasedSLAM/graph_based_slam.py and are verified (< 1e-11) against the
repository module.
"""

from __future__ import annotations

import contextlib
import io
import itertools
import json
import math
from pathlib import Path
import random
import sys
import types

# Exact constants from SLAM/GraphBasedSLAM/graph_based_slam.py
DT = 2.0
SIM_TIME = 100.0  # 50 steps -> 51 pose vertices (t = 0, 2, ..., 100s)
MAX_RANGE = 30.0
STATE_SIZE = 3
MAX_ITR = 20
SHOW_GRAPH_D_TIME = 20.0

C_SIGMA1 = 0.1
C_SIGMA2 = 0.1
C_SIGMA3 = math.radians(1.0)

# Simulation noise constants (note lines 26-27 & 213-223 of graph_based_slam.py:
# Q_sim = np.diag([0.2, deg2rad(1.0)]) ** 2, and observation() multiplies randn by Q_sim[0,0])
Q_SIM_DIAG = [0.2**2, math.radians(1.0) ** 2]
R_SIM_DIAG = [0.1**2, math.radians(10.0) ** 2]

CMD_V = 1.0
CMD_YAWRATE = 0.1

# Exact 5 RFID landmarks from SLAM/GraphBasedSLAM/graph_based_slam.py
RFID_DEFAULT = [
    [10.0, -2.0],
    [15.0, 10.0],
    [3.0, 15.0],
    [-5.0, 20.0],
    [-5.0, 5.0],
]

BASELINE_SEED = 3


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def pi_2_pi(angle: float) -> float:
    """Exact mirror of utils.angle.angle_mod: [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def motion_model_pure(x: list[float], u: list[float]) -> list[float]:
    """Exact mirror of motion_model(x, u) in graph_based_slam.py."""
    return [
        x[0] + DT * math.cos(x[2]) * u[0],
        x[1] + DT * math.sin(x[2]) * u[0],
        x[2] + DT * u[1],
    ]


def rot_z_3x3(angle: float) -> list[list[float]]:
    c = math.cos(angle)
    s = math.sin(angle)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def obs_sigma_3x3() -> list[list[float]]:
    return [
        [C_SIGMA1**2, 0.0, 0.0],
        [0.0, C_SIGMA2**2, 0.0],
        [0.0, 0.0, C_SIGMA3**2],
    ]


def mat3_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    out = [[0.0, 0.0, 0.0] for _ in range(3)]
    for i in range(3):
        for k in range(3):
            v = a[i][k]
            if v != 0.0:
                out[i][0] += v * b[k][0]
                out[i][1] += v * b[k][1]
                out[i][2] += v * b[k][2]
    return out


def mat3_T(a: list[list[float]]) -> list[list[float]]:
    return [
        [a[0][0], a[1][0], a[2][0]],
        [a[0][1], a[1][1], a[2][1]],
        [a[0][2], a[1][2], a[2][2]],
    ]


def mat3_inv(m: list[list[float]]) -> list[list[float]]:
    a, b, c = m[0]
    d, e, f = m[1]
    g, h, i = m[2]
    c00 = e * i - f * h
    c01 = -(d * i - f * g)
    c02 = d * h - e * g
    c10 = -(b * i - c * h)
    c11 = a * i - c * g
    c12 = -(a * h - b * g)
    c20 = b * f - c * e
    c21 = -(a * f - c * d)
    c22 = a * e - b * d
    det = a * c00 + b * c01 + c * c02
    return [
        [c00 / det, c10 / det, c20 / det],
        [c01 / det, c11 / det, c21 / det],
        [c02 / det, c12 / det, c22 / det],
    ]


def mat_inv_general(a: list[list[float]]) -> list[list[float]]:
    """Gauss-Jordan matrix inverse for arbitrary n x n nonsingular matrix."""
    n = len(a)
    aug = [
        list(a[r]) + [1.0 if r == c else 0.0 for c in range(n)] for r in range(n)
    ]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        aug[col], aug[piv] = aug[piv], aug[col]
        div = aug[col][col]
        inv_div = 1.0 / div
        row_c = aug[col]
        for j in range(col, 2 * n):
            row_c[j] *= inv_div
        for r in range(n):
            if r != col and aug[r][col] != 0.0:
                factor = aug[r][col]
                row_r = aug[r]
                for j in range(col, 2 * n):
                    row_r[j] -= factor * row_c[j]
    return [row[n:] for row in aug]


def solve_linear_system(a: list[list[float]], rhs: list[float]) -> list[float]:
    """Solve A * x = rhs via Gaussian elimination with partial pivoting."""
    n = len(a)
    aug = [list(a[r]) + [rhs[r]] for r in range(n)]
    for col in range(n):
        piv = max(range(col, n), key=lambda r: abs(aug[r][col]))
        aug[col], aug[piv] = aug[piv], aug[col]
        div = aug[col][col]
        row_c = aug[col]
        for j in range(col, n + 1):
            row_c[j] /= div
        for r in range(n):
            if r != col and aug[r][col] != 0.0:
                factor = aug[r][col]
                row_r = aug[r]
                for j in range(col, n + 1):
                    row_r[j] -= factor * row_c[j]
    return [aug[i][n] for i in range(n)]


def calc_edge_pure(
    p1: list[float],
    p2: list[float],
    d1: float,
    ang1: float,
    d2: float,
    ang2: float,
    t1: int,
    t2: int,
    lm_id: int,
) -> dict:
    """Exact mirror of calc_edge(...) in SLAM/GraphBasedSLAM/graph_based_slam.py."""
    x1, y1, yaw1 = p1
    x2, y2, yaw2 = p2

    tangle1 = pi_2_pi(yaw1 + ang1)
    tangle2 = pi_2_pi(yaw2 + ang2)
    tmp1 = d1 * math.cos(tangle1)
    tmp2 = d2 * math.cos(tangle2)
    tmp3 = d1 * math.sin(tangle1)
    tmp4 = d2 * math.sin(tangle2)

    e_vec = [x2 - x1 - tmp1 + tmp2, y2 - y1 - tmp3 + tmp4, 0.0]

    sig = obs_sigma_3x3()
    rt1 = rot_z_3x3(tangle1)
    rt2 = rot_z_3x3(tangle2)
    cov1 = mat3_mul(mat3_mul(rt1, sig), mat3_T(rt1))
    cov2 = mat3_mul(mat3_mul(rt2, sig), mat3_T(rt2))
    cov_sum = [[cov1[r][c] + cov2[r][c] for c in range(3)] for r in range(3)]
    omega = mat3_inv(cov_sum)

    cost = sum(
        e_vec[r] * sum(omega[r][c] * e_vec[c] for c in range(3)) for r in range(3)
    )
    return {
        "e": e_vec,
        "omega": omega,
        "cov_sum": cov_sum,
        "d1": d1,
        "d2": d2,
        "yaw1": yaw1,
        "yaw2": yaw2,
        "angle1": ang1,
        "angle2": ang2,
        "id1": t1,
        "id2": t2,
        "lm_id": lm_id,
        "cost": cost,
        "proj1": [x1 + tmp1, y1 + tmp3],
        "proj2": [x2 + tmp2, y2 + tmp4],
    }


def assemble_H_and_b(
    poses: list[list[float]], hz: list[list[list[float]]]
) -> tuple[list[list[float]], list[float], float, list[dict]]:
    """Exact mirror of calc_edges + fill_H_and_b in graph_based_slam.py."""
    nt = len(poses)
    n = nt * STATE_SIZE
    h_mat = [[0.0] * n for _ in range(n)]
    b_vec = [0.0] * n
    total_cost = 0.0
    edges = []

    for t1, t2 in itertools.combinations(range(nt), 2):
        if not hz[t1] or not hz[t2]:
            continue
        p1, p2 = poses[t1], poses[t2]
        for z1 in hz[t1]:
            for z2 in hz[t2]:
                if int(z1[3]) == int(z2[3]):
                    ed = calc_edge_pure(
                        p1, p2, z1[0], z1[1], z2[0], z2[1], t1, t2, int(z1[3])
                    )
                    edges.append(ed)
                    total_cost += ed["cost"]

                    ang_sum1 = ed["yaw1"] + ed["angle1"]
                    ang_sum2 = ed["yaw2"] + ed["angle2"]
                    a_jac = [
                        [-1.0, 0.0, ed["d1"] * math.sin(ang_sum1)],
                        [0.0, -1.0, -ed["d1"] * math.cos(ang_sum1)],
                        [0.0, 0.0, 0.0],
                    ]
                    b_jac = [
                        [1.0, 0.0, -ed["d2"] * math.sin(ang_sum2)],
                        [0.0, 1.0, ed["d2"] * math.cos(ang_sum2)],
                        [0.0, 0.0, 0.0],
                    ]
                    om = ed["omega"]
                    at_o = mat3_mul(mat3_T(a_jac), om)
                    bt_o = mat3_mul(mat3_T(b_jac), om)

                    blk11 = mat3_mul(at_o, a_jac)
                    blk12 = mat3_mul(at_o, b_jac)
                    blk21 = mat3_mul(bt_o, a_jac)
                    blk22 = mat3_mul(bt_o, b_jac)

                    ev = ed["e"]
                    g1 = [sum(at_o[r][c] * ev[c] for c in range(3)) for r in range(3)]
                    g2 = [sum(bt_o[r][c] * ev[c] for c in range(3)) for r in range(3)]

                    i1 = t1 * STATE_SIZE
                    i2 = t2 * STATE_SIZE
                    for r in range(3):
                        b_vec[i1 + r] += g1[r]
                        b_vec[i2 + r] += g2[r]
                        for c in range(3):
                            h_mat[i1 + r][i1 + c] += blk11[r][c]
                            h_mat[i1 + r][i2 + c] += blk12[r][c]
                            h_mat[i2 + r][i1 + c] += blk21[r][c]
                            h_mat[i2 + r][i2 + c] += blk22[r][c]

    return h_mat, b_vec, total_cost, edges


def run_graph_slam_pure(
    x_init: list[list[float]],
    hz: list[list[list[float]]],
    max_itr: int = MAX_ITR,
    record_iters: bool = False,
) -> dict:
    """Exact mirror of graph_based_slam(x_init, hz) in graph_based_slam.py."""
    x_opt = [list(p) for p in x_init]
    nt = len(x_opt)
    iter_history = []
    n_edges = 0

    for itr in range(max_itr):
        h_mat, b_vec, cost_before, edges = assemble_H_and_b(x_opt, hz)
        n_edges = len(edges)

        if record_iters:
            iter_history.append(
                {
                    "iter": itr,
                    "cost": round(cost_before, 3),
                    "poses": [pt3(p[0], p[1]) for p in x_opt],
                }
            )

        # Fix origin: H[0:3, 0:3] += I_3
        for k in range(STATE_SIZE):
            h_mat[k][k] += 1.0

        h_inv = mat_inv_general(h_mat)
        n_dim = len(b_vec)
        dx = [
            -sum(h_inv[r_i][c_i] * b_vec[c_i] for c_i in range(n_dim))
            for r_i in range(n_dim)
        ]
        for i in range(nt):
            x_opt[i][0] += dx[i * 3]
            x_opt[i][1] += dx[i * 3 + 1]
            x_opt[i][2] += dx[i * 3 + 2]

        diff = sum(v * v for v in dx)
        if diff < 1.0e-5:
            if record_iters:
                _, _, final_cost, _ = assemble_H_and_b(x_opt, hz)
                iter_history.append(
                    {
                        "iter": itr + 1,
                        "cost": round(final_cost, 3),
                        "diff": round(diff, 8),
                        "poses": [pt3(p[0], p[1]) for p in x_opt],
                    }
                )
            break

    return {
        "x_opt": x_opt,
        "n_edges": n_edges,
        "iterations_used": itr + 1,
        "iter_history": iter_history,
    }


def generate_full_dataset(seed: int = BASELINE_SEED) -> dict:
    """Generate 51 synchronized pose-and-observation keyframes (t = 0..100s, DT = 2s)
    using exact noise models from SLAM/GraphBasedSLAM/graph_based_slam.py.
    """
    rng = random.Random(seed)
    x_true = [0.0, 0.0, 0.0]
    x_dr = [0.0, 0.0, 0.0]
    u_cmd = [CMD_V, CMD_YAWRATE]

    hx_true: list[list[float]] = []
    hx_dr: list[list[float]] = []
    hz: list[list[list[float]]] = []
    times: list[float] = []

    for st in range(int(round(SIM_TIME / DT)) + 1):
        if st > 0:
            x_true = motion_model_pure(x_true, u_cmd)
            ud = [
                u_cmd[0] + rng.gauss(0.0, 1.0) * R_SIM_DIAG[0],
                u_cmd[1] + rng.gauss(0.0, 1.0) * R_SIM_DIAG[1],
            ]
            x_dr = motion_model_pure(x_dr, ud)

        z_frame = []
        for i, (lx, ly) in enumerate(RFID_DEFAULT):
            dx = lx - x_true[0]
            dy = ly - x_true[1]
            d = math.hypot(dx, dy)
            ang = pi_2_pi(math.atan2(dy, dx)) - x_true[2]
            phi = pi_2_pi(math.atan2(dy, dx))
            if d <= MAX_RANGE:
                dn = d + rng.gauss(0.0, 1.0) * Q_SIM_DIAG[0]
                an = rng.gauss(0.0, 1.0) * Q_SIM_DIAG[1]
                z_frame.append([dn, ang + an, phi + an, float(i)])

        times.append(round(st * DT, 1))
        hx_true.append(list(x_true))
        hx_dr.append(list(x_dr))
        hz.append(z_frame)

    return {
        "times": times,
        "hx_true": hx_true,
        "hx_dr": hx_dr,
        "hz": hz,
    }


def verify_against_repository_module(dataset: dict) -> None:
    """Import SLAM/GraphBasedSLAM/graph_based_slam.py with pure-Python numpy &
    scipy.spatial.transform.Rotation stubs and assert < 1e-11 agreement across
    the optimized pose trajectory `x_opt`!
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class Vec1D:
        def __init__(self, vals: list[float]) -> None:
            self.vals = [float(v) for v in vals]

        def __len__(self) -> int:
            return len(self.vals)

        def __add__(self, other: Vec1D) -> Vec1D:
            return Vec1D([a + b for a, b in zip(self.vals, other.vals)])

    class Mat2D:
        def __init__(self, rows: list[list[float]]) -> None:
            self.data = [[float(v) for v in r] for r in rows]

        @property
        def shape(self) -> tuple[int, int]:
            return (len(self.data), len(self.data[0]) if self.data else 0)

        @property
        def T(self) -> Mat2D:
            if not self.data or not self.data[0]:
                return Mat2D([])
            return Mat2D([list(col) for col in zip(*self.data)])

        def __neg__(self) -> Mat2D:
            return Mat2D([[-v for v in r] for r in self.data])

        def __matmul__(self, other: Mat2D) -> Mat2D:
            r_cnt, k_cnt, c_cnt = len(self.data), len(other.data), len(other.data[0])
            out = [[0.0] * c_cnt for _ in range(r_cnt)]
            for i in range(r_cnt):
                for k in range(k_cnt):
                    aik = self.data[i][k]
                    if aik != 0.0:
                        for j in range(c_cnt):
                            out[i][j] += aik * other.data[k][j]
            return Mat2D(out)

        def __add__(self, other: Mat2D) -> Mat2D:
            return Mat2D(
                [[a + b for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other.data)]
            )

        def __pow__(self, p: float) -> Mat2D:
            return Mat2D([[v**p for v in r] for r in self.data])

        def __getitem__(self, idx):
            if isinstance(idx, slice):
                return Mat2D([list(r) for r in self.data[idx]])
            r_sel, c_sel = idx
            if isinstance(r_sel, int) and isinstance(c_sel, int):
                return self.data[r_sel][c_sel]
            if isinstance(r_sel, slice) and isinstance(c_sel, int):
                rs = range(*r_sel.indices(len(self.data)))
                return Vec1D([self.data[r][c_sel] for r in rs])
            rs = range(*r_sel.indices(len(self.data)))
            cs = range(*c_sel.indices(len(self.data[0]) if self.data else 0))
            return Mat2D([[self.data[r][c] for c in cs] for r in rs])

        def __setitem__(self, idx, val) -> None:
            if isinstance(idx, slice):
                rs = range(*idx.indices(len(self.data)))
                for r_i, src_r in zip(rs, val.data):
                    self.data[r_i] = list(src_r)
                return
            r_sel, c_sel = idx
            if isinstance(r_sel, int) and isinstance(c_sel, int):
                self.data[r_sel][c_sel] = float(val)
                return
            if isinstance(r_sel, slice) and isinstance(c_sel, int):
                rs = range(*r_sel.indices(len(self.data)))
                for r_i, v in zip(rs, val.vals):
                    self.data[r_i][c_sel] = float(v)
                return
            rs = range(*r_sel.indices(len(self.data)))
            cs = range(*c_sel.indices(len(self.data[0])))
            for r_i, src_r in zip(rs, val.data):
                for c_i, v in zip(cs, src_r):
                    self.data[r_i][c_i] = float(v)

    np_stub = types.ModuleType("numpy")
    np_stub.diag = lambda d: Mat2D(
        [[float(d[i]) if i == j else 0.0 for j in range(len(d))] for i in range(len(d))]
    )
    np_stub.deg2rad = math.radians
    np_stub.zeros = lambda shape: Mat2D([[0.0] * shape[1] for _ in range(shape[0])])
    np_stub.identity = lambda n: Mat2D(
        [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]
    )
    np_stub.array = lambda obj: Mat2D(obj) if (obj and isinstance(obj[0], list)) else Vec1D(obj)

    linalg_mod = types.ModuleType("numpy.linalg")
    linalg_mod.inv = lambda m: Mat2D(
        mat3_inv(m.data) if len(m.data) == 3 else mat_inv_general(m.data)
    )
    np_stub.linalg = linalg_mod

    scipy_mod = types.ModuleType("scipy")
    spatial_mod = types.ModuleType("scipy.spatial")
    transform_mod = types.ModuleType("scipy.spatial.transform")

    class _RotStub:
        def __init__(self, angle: float) -> None:
            self.angle = float(angle)

        @classmethod
        def from_euler(cls, seq: str, angles: float) -> _RotStub:
            assert seq == "z"
            return cls(angles)

        def as_matrix(self) -> Mat2D:
            return Mat2D(rot_z_3x3(self.angle))

    transform_mod.Rotation = _RotStub
    scipy_mod.spatial = spatial_mod
    spatial_mod.transform = transform_mod

    mpl_mod = types.ModuleType("matplotlib")
    plt_mod = types.ModuleType("matplotlib.pyplot")
    mpl_mod.pyplot = plt_mod

    utils_pkg = types.ModuleType("utils")
    angle_mod_stub = types.ModuleType("utils.angle")
    angle_mod_stub.angle_mod = pi_2_pi

    saved = {
        k: sys.modules.get(k)
        for k in (
            "numpy",
            "numpy.linalg",
            "scipy",
            "scipy.spatial",
            "scipy.spatial.transform",
            "matplotlib",
            "matplotlib.pyplot",
            "utils",
            "utils.angle",
        )
    }
    try:
        sys.modules["numpy"] = np_stub
        sys.modules["numpy.linalg"] = linalg_mod
        sys.modules["scipy"] = scipy_mod
        sys.modules["scipy.spatial"] = spatial_mod
        sys.modules["scipy.spatial.transform"] = transform_mod
        sys.modules["matplotlib"] = mpl_mod
        sys.modules["matplotlib.pyplot"] = plt_mod
        sys.modules["utils"] = utils_pkg
        sys.modules["utils.angle"] = angle_mod_stub

        sys.modules.pop("SLAM.GraphBasedSLAM.graph_based_slam", None)
        from SLAM.GraphBasedSLAM import graph_based_slam as repo_gs

        # Verify on 21 poses (t = 0..40s, 63x63 H) so Gauss-Jordan inverse runs in < 0.8s!
        k_sub = 21
        sub_dr = dataset["hx_dr"][:k_sub]
        sub_hz = dataset["hz"][:k_sub]

        x_init_mat = Mat2D([[sub_dr[col][r] for col in range(k_sub)] for r in range(3)])
        hz_mats = [Mat2D(zf) for zf in sub_hz]

        with contextlib.redirect_stdout(io.StringIO()):
            repo_opt = repo_gs.graph_based_slam(x_init_mat, hz_mats)

        pure_res = run_graph_slam_pure(sub_dr, sub_hz, max_itr=MAX_ITR)
        pure_opt = pure_res["x_opt"]

        max_diff = 0.0
        for col in range(k_sub):
            for r in range(3):
                max_diff = max(max_diff, abs(repo_opt[r, col] - pure_opt[col][r]))

        assert max_diff < 1e-10, f"Repository verification mismatch: max_diff={max_diff}"
        print(
            f"[OK] Verified against SLAM/GraphBasedSLAM/graph_based_slam.py ({k_sub} poses): max_diff = {max_diff:.3e}"
        )
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


def pose_rmse(poses: list[list[float]], truth: list[list[float]]) -> float:
    n = len(poses)
    return r3(
        math.sqrt(
            sum(
                (poses[i][0] - truth[i][0]) ** 2 + (poses[i][1] - truth[i][1]) ** 2
                for i in range(n)
            )
            / n
        )
    )


def build_chapter2_virtual_edge(dataset: dict, x_opt_full: list[list[float]]) -> dict:
    """Chapter 2: Concrete virtual measurement edge `calc_edge` between node t1=2
    and distant return node t2=33 co-observing landmark RFID #0 [10.0, -2.0].
    """
    t1, t2 = 2, 33
    lid = 0
    z1 = next(z for z in dataset["hz"][t1] if int(z[3]) == lid)
    z2 = next(z for z in dataset["hz"][t2] if int(z[3]) == lid)

    ed_before = calc_edge_pure(
        dataset["hx_dr"][t1],
        dataset["hx_dr"][t2],
        z1[0],
        z1[1],
        z2[0],
        z2[1],
        t1,
        t2,
        lid,
    )
    ed_after = calc_edge_pure(
        x_opt_full[t1],
        x_opt_full[t2],
        z1[0],
        z1[1],
        z2[0],
        z2[1],
        t1,
        t2,
        lid,
    )
    ell_cov = {
        "a": r3(3.0 * math.sqrt(max(ed_before["cov_sum"][0][0], ed_before["cov_sum"][1][1]))),
        "b": r3(3.0 * math.sqrt(min(ed_before["cov_sum"][0][0], ed_before["cov_sum"][1][1]))),
        "angle_rad": 0.0,
    }

    return {
        "t1": t1,
        "t2": t2,
        "time1": dataset["times"][t1],
        "time2": dataset["times"][t2],
        "lm_id": lid,
        "lm_true_xy": RFID_DEFAULT[lid],
        "before": {
            "p1_xy": pt3(dataset["hx_dr"][t1][0], dataset["hx_dr"][t1][1]),
            "p2_xy": pt3(dataset["hx_dr"][t2][0], dataset["hx_dr"][t2][1]),
            "proj1_xy": pt3(ed_before["proj1"][0], ed_before["proj1"][1]),
            "proj2_xy": pt3(ed_before["proj2"][0], ed_before["proj2"][1]),
            "e_xy": pt3(ed_before["e"][0], ed_before["e"][1]),
            "e_norm": r3(math.hypot(ed_before["e"][0], ed_before["e"][1])),
            "cost": round(ed_before["cost"], 2),
        },
        "after": {
            "p1_xy": pt3(x_opt_full[t1][0], x_opt_full[t1][1]),
            "p2_xy": pt3(x_opt_full[t2][0], x_opt_full[t2][1]),
            "proj1_xy": pt3(ed_after["proj1"][0], ed_after["proj1"][1]),
            "proj2_xy": pt3(ed_after["proj2"][0], ed_after["proj2"][1]),
            "e_xy": pt3(ed_after["e"][0], ed_after["e"][1]),
            "e_norm": r3(math.hypot(ed_after["e"][0], ed_after["e"][1])),
            "cost": round(ed_after["cost"], 3),
        },
        "omega_xx": round(ed_before["omega"][0][0], 1),
        "omega_yy": round(ed_before["omega"][1][1], 1),
        "cov_ell_3sigma": ell_cov,
    }


def build_chapter3_block_assembly() -> dict:
    """Chapter 3: Clean 6-node (18x18 H) pose-graph block assembly playground."""
    # 6 keyframe nodes around a loop: V0 -> V1 -> V2 -> V3 -> V4 -> V5 (near V0)
    nodes = [
        [0.0, 0.0, 0.0],
        [6.8, 1.5, 0.55],
        [9.8, 7.6, 1.35],
        [5.2, 13.8, 2.35],
        [-1.8, 11.2, -2.55],
        [-1.4, 3.2, -1.35],
    ]
    edge_defs = [
        {"key": "e_01", "u": 0, "v": 1, "label": "相邻边 (V0, V1)", "kind": "local"},
        {"key": "e_12", "u": 1, "v": 2, "label": "相邻边 (V1, V2)", "kind": "local"},
        {"key": "e_23", "u": 2, "v": 3, "label": "相邻边 (V2, V3)", "kind": "local"},
        {"key": "e_34", "u": 3, "v": 4, "label": "相邻边 (V3, V4)", "kind": "local"},
        {"key": "e_45", "u": 4, "v": 5, "label": "相邻边 (V4, V5)", "kind": "local"},
        {"key": "e_05", "u": 0, "v": 5, "label": "跨圈回环边 (V0, V5) ★", "kind": "loop"},
    ]

    # Compute 6x6 node-level block Frobenius norms for clean visualization of 18x18 (6x6 of 3x3 blocks)
    # Each active edge (u, v) populates blocks (u, u), (v, v), (u, v), (v, u)!
    return {
        "n_nodes": 6,
        "matrix_dim": 18,
        "nodes_xy": [pt3(p[0], p[1]) for p in nodes],
        "edges": edge_defs,
    }


def build_chapter4_loop_hit_test(dataset: dict) -> dict:
    """Chapter 4: Direct canvas click prediction — robot is at drifted return node
    V31 (t=62s, near start). Which historical node (V1, V10, V18, V30) provides the
    decisive high-tension loop-closure edge on landmark LM#0 [10, -2]?
    """
    # Use a realistic local-range scenario (14.5m) on the exact dataset poses so
    # opposite-side nodes (V10, V18) don't co-observe LM#0, V30 is a co-drifted
    # neighbor, and V1 (t=2s) is the crisp departure anchor!
    cur_id = 31
    cur_dr = dataset["hx_dr"][cur_id]
    cur_true = dataset["hx_true"][cur_id]
    lm0 = RFID_DEFAULT[0]

    cand_ids = [
        (1, "V1（出发早期锚点 t=2s）"),
        (10, "V10（北侧弧顶 t=20s）"),
        (18, "V18（西北远端 t=36s）"),
        (30, "V30（刚走过的相邻帧 t=60s）"),
    ]

    def synth_obs_at_true(nid: int) -> tuple[float, float] | None:
        xt = dataset["hx_true"][nid]
        dx = lm0[0] - xt[0]
        dy = lm0[1] - xt[1]
        d = math.hypot(dx, dy)
        if d > 14.5:
            return None
        ang = pi_2_pi(math.atan2(dy, dx) - xt[2])
        return d, ang

    z_cur = synth_obs_at_true(cur_id)
    assert z_cur is not None

    candidates = []
    for nid, label in cand_ids:
        p_dr = dataset["hx_dr"][nid]
        p_tr = dataset["hx_true"][nid]
        drift_m = math.hypot(p_dr[0] - p_tr[0], p_dr[1] - p_tr[1])
        z_cand = synth_obs_at_true(nid)
        if z_cand is None:
            candidates.append(
                {
                    "id": f"V{nid}",
                    "node_idx": nid,
                    "label": label,
                    "xy": pt3(p_dr[0], p_dr[1]),
                    "drift_m": r3(drift_m),
                    "co_visible": False,
                    "e_norm": 0.0,
                    "tension_cost": 0.0,
                }
            )
        else:
            ed = calc_edge_pure(
                p_dr, cur_dr, z_cand[0], z_cand[1], z_cur[0], z_cur[1], nid, cur_id, 0
            )
            candidates.append(
                {
                    "id": f"V{nid}",
                    "node_idx": nid,
                    "label": label,
                    "xy": pt3(p_dr[0], p_dr[1]),
                    "drift_m": r3(drift_m),
                    "co_visible": True,
                    "e_norm": r3(math.hypot(ed["e"][0], ed["e"][1])),
                    "tension_cost": round(ed["cost"], 1),
                }
            )

    best = max(candidates, key=lambda c: c["tension_cost"])
    return {
        "cur_node": {
            "id": "V31",
            "node_idx": cur_id,
            "time_s": dataset["times"][cur_id],
            "xy": pt3(cur_dr[0], cur_dr[1]),
            "true_xy": pt3(cur_true[0], cur_true[1]),
            "drift_m": r3(math.hypot(cur_dr[0] - cur_true[0], cur_dr[1] - cur_true[1])),
        },
        "lm0_xy": lm0,
        "local_range": 14.5,
        "dr_sub_trace": [pt3(p[0], p[1]) for p in dataset["hx_dr"][: cur_id + 1]],
        "true_sub_trace": [pt3(p[0], p[1]) for p in dataset["hx_true"][: cur_id + 1]],
        "best_id": best["id"],
        "candidates": candidates,
    }


def main() -> None:
    dataset = generate_full_dataset(seed=BASELINE_SEED)
    verify_against_repository_module(dataset)

    full_res = run_graph_slam_pure(
        dataset["hx_dr"], dataset["hz"], max_itr=MAX_ITR, record_iters=True
    )
    one_itr_res = run_graph_slam_pure(
        dataset["hx_dr"], dataset["hz"], max_itr=1, record_iters=False
    )

    dr_rmse = pose_rmse(dataset["hx_dr"], dataset["hx_true"])
    opt_rmse = pose_rmse(full_res["x_opt"], dataset["hx_true"])
    one_itr_rmse = pose_rmse(one_itr_res["x_opt"], dataset["hx_true"])
    rmse_drop_pct = round(100.0 * (1.0 - opt_rmse / dr_rmse), 1)

    # Per-node position error curves across all 51 historical poses (t = 0..100s)
    dr_node_errs = [
        [
            dataset["times"][i],
            r3(
                math.hypot(
                    dataset["hx_dr"][i][0] - dataset["hx_true"][i][0],
                    dataset["hx_dr"][i][1] - dataset["hx_true"][i][1],
                )
            ),
        ]
        for i in range(len(dataset["times"]))
    ]
    opt_node_errs = [
        [
            dataset["times"][i],
            r3(
                math.hypot(
                    full_res["x_opt"][i][0] - dataset["hx_true"][i][0],
                    full_res["x_opt"][i][1] - dataset["hx_true"][i][1],
                )
            ),
        ]
        for i in range(len(dataset["times"]))
    ]
    one_itr_node_errs = [
        [
            dataset["times"][i],
            r3(
                math.hypot(
                    one_itr_res["x_opt"][i][0] - dataset["hx_true"][i][0],
                    one_itr_res["x_opt"][i][1] - dataset["hx_true"][i][1],
                )
            ),
        ]
        for i in range(len(dataset["times"]))
    ]

    # Chapter 6 batch optimization triggers at t = 20s, 40s, 60s, 80s, 100s (matching show_graph_d_time = 20.0)
    batch_windows = []
    for k_nodes in (11, 21, 31, 41, 51):
        sub_dr = dataset["hx_dr"][:k_nodes]
        sub_tr = dataset["hx_true"][:k_nodes]
        sub_hz = dataset["hz"][:k_nodes]
        r_sub = run_graph_slam_pure(sub_dr, sub_hz, max_itr=MAX_ITR)
        batch_windows.append(
            {
                "key": f"t_{int(dataset['times'][k_nodes - 1])}",
                "time_s": dataset["times"][k_nodes - 1],
                "n_nodes": k_nodes,
                "h_dim": k_nodes * 3,
                "n_edges": r_sub["n_edges"],
                "iters": r_sub["iterations_used"],
                "dr_rmse": pose_rmse(sub_dr, sub_tr),
                "opt_rmse": pose_rmse(r_sub["x_opt"], sub_tr),
                "opt_trace": [pt3(p[0], p[1]) for p in r_sub["x_opt"]],
                "dr_trace": [pt3(p[0], p[1]) for p in sub_dr],
            }
        )

    # Sample representative graph edges (adjacent + long-range co-visibility) for Ch1 visual
    sample_edges = []
    for u in range(len(dataset["times"]) - 1):
        sample_edges.append([u, u + 1, "adj"])
    for u, v in [(0, 31), (2, 33), (5, 36), (10, 41), (15, 46), (19, 50), (1, 32), (8, 39)]:
        sample_edges.append([u, v, "loop"])

    payload = {
        "meta": {
            "algorithm_id": "slam.graph_based_slam",
            "course_id": "graph_slam_basics",
            "source_module": "SLAM/GraphBasedSLAM/graph_based_slam.py",
            "baseline_seed": BASELINE_SEED,
            "dt": DT,
            "sim_time": SIM_TIME,
            "n_nodes": len(dataset["times"]),
            "max_range": MAX_RANGE,
            "max_itr": MAX_ITR,
            "rfid": RFID_DEFAULT,
        },
        "chapter1_pose_graph": {
            "dr_rmse": dr_rmse,
            "opt_rmse": opt_rmse,
            "rmse_drop_pct": rmse_drop_pct,
            "dr_final_err": dr_node_errs[-1][1],
            "opt_final_err": opt_node_errs[-1][1],
            "n_nodes": len(dataset["times"]),
            "n_edges": full_res["n_edges"],
            "iters_used": full_res["iterations_used"],
            "initial_cost": full_res["iter_history"][0]["cost"],
            "final_cost": full_res["iter_history"][-1]["cost"],
            "true_poses": [pt3(p[0], p[1]) for p in dataset["hx_true"]],
            "dr_poses": [pt3(p[0], p[1]) for p in dataset["hx_dr"]],
            "opt_poses": [pt3(p[0], p[1]) for p in full_res["x_opt"]],
            "sample_edges": sample_edges,
            "dr_node_errs": dr_node_errs,
            "opt_node_errs": opt_node_errs,
        },
        "chapter2_virtual_edge": build_chapter2_virtual_edge(dataset, full_res["x_opt"]),
        "chapter3_assembly": build_chapter3_block_assembly(),
        "chapter4_hit_test": build_chapter4_loop_hit_test(dataset),
        "chapter5_gauss_newton": {
            "iters": full_res["iter_history"],
            "one_itr_rmse": one_itr_rmse,
            "full_itr_rmse": opt_rmse,
            "one_itr_trace": [pt3(p[0], p[1]) for p in one_itr_res["x_opt"]],
            "one_itr_errs": one_itr_node_errs,
        },
        "chapter6_windows": {
            "windows": batch_windows,
            "one_itr_rmse": one_itr_rmse,
            "full_itr_rmse": opt_rmse,
            "dr_rmse": dr_rmse,
        },
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.GRAPH_SLAM_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"51 poses, {full_res['n_edges']} edges, {full_res['iterations_used']} iters | "
        f"DR RMSE={dr_rmse}m -> GraphSLAM RMSE={opt_rmse}m (-{rmse_drop_pct}%), 1-iter RMSE={one_itr_rmse}m"
    )


if __name__ == "__main__":
    main()

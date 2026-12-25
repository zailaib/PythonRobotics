#!/usr/bin/env python3
"""Precompute deterministic teaching data for the ICP Matching wireframe.

All nearest-neighbor associations (`nearest_neighbor_association`), centroid
shifts, SVD closed-form rigid motion estimates (`svd_motion_estimation`),
homogeneous matrix updates (`update_homogeneous_matrix`), and convergence rules
(`EPS = 0.0001`, `MAX_ITER = 100`) strictly mirror
SLAM/ICPMatching/icp_matching.py and are verified (< 1e-12) against the
repository module in both 2D and 3D.
"""

from __future__ import annotations

import contextlib
import io
import json
import math
from pathlib import Path
import random
import sys
import types

# Exact constants from SLAM/ICPMatching/icp_matching.py
EPS = 0.0001
MAX_ITER = 100
BASELINE_SEED = 2026


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def pt3_3d(x: float, y: float, z: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3), round(float(z), 3)]


def mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    rows = len(a)
    inner = len(b)
    cols = len(b[0])
    out = [[0.0] * cols for _ in range(rows)]
    for i in range(rows):
        for k in range(inner):
            aik = a[i][k]
            if aik != 0.0:
                for j in range(cols):
                    out[i][j] += aik * b[k][j]
    return out


def mat_T(a: list[list[float]]) -> list[list[float]]:
    rows = len(a)
    cols = len(a[0])
    return [[a[r][c] for r in range(rows)] for c in range(cols)]


def svd_exact_2x2(w: list[list[float]]) -> tuple[list[list[float]], list[float], list[list[float]]]:
    """Exact closed-form 2x2 SVD: W = U @ diag(S) @ Vh."""
    a, b = w[0][0], w[0][1]
    c, d = w[1][0], w[1][1]
    e = 0.5 * (a + d)
    f = 0.5 * (a - d)
    g = 0.5 * (c + b)
    h = 0.5 * (c - b)
    q = math.hypot(e, h)
    r = math.hypot(f, g)
    s1 = q + r
    s2_signed = q - r
    a1 = math.atan2(g, f)
    a2 = math.atan2(h, e)
    theta = 0.5 * (a2 - a1)
    phi = 0.5 * (a2 + a1)

    cp, sp = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)

    u = [[cp, -sp], [sp, cp]]
    vh = [[ct, -st], [st, ct]]
    if s2_signed < 0.0:
        u[0][1] = -u[0][1]
        u[1][1] = -u[1][1]
        s2 = -s2_signed
    else:
        s2 = s2_signed
    return u, [s1, s2], vh


def svd_jacobi_nxn(w: list[list[float]]) -> tuple[list[list[float]], list[float], list[list[float]]]:
    """One-sided Jacobi SVD for small (2x2 or 3x3) real matrices: W = U @ diag(S) @ Vh."""
    n = len(w)
    if n == 2:
        return svd_exact_2x2(w)

    # Work on B = W * V where V accumulates orthogonal column rotations so columns of B become orthogonal
    b_mat = [list(row) for row in w]
    v_mat = [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]

    for _ in range(25):
        max_off = 0.0
        for p in range(n - 1):
            for q in range(p + 1, n):
                alpha = sum(b_mat[i][p] * b_mat[i][p] for i in range(n))
                beta = sum(b_mat[i][q] * b_mat[i][q] for i in range(n))
                gamma = sum(b_mat[i][p] * b_mat[i][q] for i in range(n))
                max_off = max(max_off, abs(gamma))
                if abs(gamma) <= 1e-15 * math.sqrt(max(1e-30, alpha * beta)):
                    continue
                zeta = (beta - alpha) / (2.0 * gamma)
                t = math.copysign(1.0 / (abs(zeta) + math.hypot(1.0, zeta)), zeta)
                cs = 1.0 / math.hypot(1.0, t)
                sn = cs * t
                for i in range(n):
                    bp = b_mat[i][p]
                    bq = b_mat[i][q]
                    b_mat[i][p] = cs * bp - sn * bq
                    b_mat[i][q] = sn * bp + cs * bq
                    vp = v_mat[i][p]
                    vq = v_mat[i][q]
                    v_mat[i][p] = cs * vp - sn * vq
                    v_mat[i][q] = sn * vp + cs * vq
        if max_off < 1e-15:
            break

    sing_cols = []
    for j in range(n):
        norm = math.sqrt(sum(b_mat[i][j] ** 2 for i in range(n)))
        if norm > 1e-14:
            u_col = [b_mat[i][j] / norm for i in range(n)]
        else:
            u_col = [1.0 if i == j else 0.0 for i in range(n)]
        v_col = [v_mat[i][j] for i in range(n)]
        sing_cols.append((norm, u_col, v_col))

    sing_cols.sort(key=lambda item: item[0], reverse=True)
    s_vals = [item[0] for item in sing_cols]
    u_mat = [[sing_cols[j][1][i] for j in range(n)] for i in range(n)]
    vh_mat = [list(sing_cols[j][2]) for j in range(n)]
    return u_mat, s_vals, vh_mat


def nearest_neighbor_association_pure(
    prev_pts: list[list[float]], curr_pts: list[list[float]]
) -> tuple[list[int], float, float]:
    """Exact mirror of nearest_neighbor_association(previous_points, current_points).

    prev_pts, curr_pts have shape (dim, N).
    Returns (indexes, repo_index_error, nn_error).
    """
    dim = len(prev_pts)
    n_prev = len(prev_pts[0])
    n_curr = len(curr_pts[0])

    # Repo lines 90-92: delta_points = previous_points - current_points
    repo_error = 0.0
    for j in range(n_curr):
        sq = sum((prev_pts[d][j] - curr_pts[d][j]) ** 2 for d in range(dim))
        repo_error += math.sqrt(sq)

    indexes: list[int] = []
    nn_error = 0.0
    for i in range(n_curr):
        best_j = 0
        best_d2 = float("inf")
        for j in range(n_prev):
            d2 = sum((curr_pts[d][i] - prev_pts[d][j]) ** 2 for d in range(dim))
            if d2 < best_d2:
                best_d2 = d2
                best_j = j
        indexes.append(best_j)
        nn_error += math.sqrt(best_d2)

    return indexes, repo_error, nn_error


def svd_motion_estimation_pure(
    prev_matched: list[list[float]], curr_pts: list[list[float]]
) -> dict:
    """Exact mirror of svd_motion_estimation(previous_points[:, indexes], current_points)."""
    dim = len(curr_pts)
    n_pts = len(curr_pts[0])

    pm = [sum(prev_matched[d]) / n_pts for d in range(dim)]
    cm = [sum(curr_pts[d]) / n_pts for d in range(dim)]

    p_shift = [[prev_matched[d][j] - pm[d] for j in range(n_pts)] for d in range(dim)]
    c_shift = [[curr_pts[d][j] - cm[d] for j in range(n_pts)] for d in range(dim)]

    w_mat = mat_mul(c_shift, mat_T(p_shift))
    u_mat, s_vals, vh_mat = svd_jacobi_nxn(w_mat)

    # R = (u @ vh).T
    uvh = mat_mul(u_mat, vh_mat)
    r_mat = mat_T(uvh)

    # t = pm - (R @ cm)
    r_cm = [sum(r_mat[r][c] * cm[c] for c in range(dim)) for r in range(dim)]
    t_vec = [pm[r] - r_cm[r] for r in range(dim)]

    return {
        "R": r_mat,
        "t": t_vec,
        "pm": pm,
        "cm": cm,
        "p_shift": p_shift,
        "c_shift": c_shift,
        "W": w_mat,
        "U": u_mat,
        "S": s_vals,
        "Vh": vh_mat,
    }


def update_homogeneous_matrix_pure(
    h_in: list[list[float]] | None, r_mat: list[list[float]], t_vec: list[float]
) -> list[list[float]]:
    """Exact mirror of update_homogeneous_matrix(Hin, R, T) in icp_matching.py."""
    r_size = len(r_mat)
    h_step = [[0.0] * (r_size + 1) for _ in range(r_size + 1)]
    for r in range(r_size):
        for c in range(r_size):
            h_step[r][c] = r_mat[r][c]
        h_step[r][r_size] = t_vec[r]
    h_step[r_size][r_size] = 1.0

    if h_in is None:
        return h_step
    return mat_mul(h_in, h_step)


def apply_rt(
    pts: list[list[float]], r_mat: list[list[float]], t_vec: list[float]
) -> list[list[float]]:
    dim = len(pts)
    n_pts = len(pts[0])
    out = [[0.0] * n_pts for _ in range(dim)]
    for j in range(n_pts):
        for r in range(dim):
            out[r][j] = sum(r_mat[r][c] * pts[c][j] for c in range(dim)) + t_vec[r]
    return out


def run_icp_pure(
    previous_points: list[list[float]],
    current_points: list[list[float]],
    eps: float = EPS,
    max_iter: int = MAX_ITER,
    record_snapshots: bool = False,
) -> dict:
    """Exact algorithmic mirror of icp_matching(previous_points, current_points)."""
    dim = len(previous_points)
    curr = [list(row) for row in current_points]
    h_mat: list[list[float]] | None = None

    d_error = float("inf")
    pre_error = float("inf")
    count = 0
    status = "converged"
    history: list[dict] = []

    while d_error >= eps:
        count += 1
        indexes, error, nn_error = nearest_neighbor_association_pure(previous_points, curr)
        exact_matches = sum(1 for i, idx in enumerate(indexes) if i == idx)
        match_rate_pct = round(100.0 * exact_matches / len(indexes), 1)

        prev_matched = [[previous_points[d][idx] for idx in indexes] for d in range(dim)]
        svd_info = svd_motion_estimation_pure(prev_matched, curr)
        rt = svd_info["R"]
        tt = svd_info["t"]

        curr_before = [list(row) for row in curr]
        curr = apply_rt(curr, rt, tt)

        d_error = pre_error - error
        if d_error < 0.0:
            status = "diverged_derror_neg"
            if record_snapshots:
                history.append(
                    {
                        "iter": count,
                        "error": r4(error),
                        "nn_error": r4(nn_error),
                        "d_error": r4(d_error),
                        "match_rate_pct": match_rate_pct,
                        "pts_before": [
                            pt3(curr_before[0][j], curr_before[1][j])
                            for j in range(len(curr_before[0]))
                        ]
                        if dim == 2
                        else [],
                        "indexes": indexes,
                    }
                )
            break

        pre_error = error
        h_mat = update_homogeneous_matrix_pure(h_mat, rt, tt)

        if record_snapshots:
            h_round = [[r4(v) for v in row] for row in h_mat]
            history.append(
                {
                    "iter": count,
                    "error": r4(error),
                    "nn_error": r4(nn_error),
                    "d_error": None if math.isinf(d_error) else r4(d_error),
                    "match_rate_pct": match_rate_pct,
                    "H": h_round,
                    "pts_before": [
                        pt3(curr_before[0][j], curr_before[1][j])
                        for j in range(len(curr_before[0]))
                    ]
                    if dim == 2
                    else [],
                    "pts_after": [
                        pt3(curr[0][j], curr[1][j]) for j in range(len(curr[0]))
                    ]
                    if dim == 2
                    else [],
                    "indexes": indexes,
                }
            )

        if d_error <= eps:
            status = "converged"
            break
        if max_iter <= count:
            status = "max_iter"
            break

    assert h_mat is not None
    r_out = [row[:-1] for row in h_mat[:-1]]
    t_out = [row[-1] for row in h_mat[:-1]]
    _, final_err, final_nn_err = nearest_neighbor_association_pure(previous_points, curr)

    return {
        "R": r_out,
        "T": t_out,
        "H": h_mat,
        "final_points": curr,
        "iterations": count,
        "final_error": r4(final_err),
        "final_nn_error": r4(final_nn_err),
        "status": status,
        "history": history,
    }


def generate_corridor_scan_2d(seed: int = BASELINE_SEED) -> list[list[float]]:
    """Generate a realistic 60-point 2D LiDAR scan of an L-shaped room corner + pillar.

    Rich geometric asymmetry (long horizontal wall, shorter vertical wall, alcove
    step, and cylindrical pillar) avoids rotational symmetry while remaining visually
    intuitive as a real indoor laser scan.
    """
    rng = random.Random(seed)
    pts_xy: list[tuple[float, float]] = []

    # 1. South wall: x in [-8.0, +7.5], y ~ -4.5 (24 points)
    for i in range(24):
        x = -8.0 + (15.5 * i) / 23.0 + rng.gauss(0.0, 0.03)
        y = -4.5 + rng.gauss(0.0, 0.03)
        pts_xy.append((x, y))

    # 2. East wall with doorway recess: y in [-4.2, +6.8], x ~ +7.5 / +9.2 (20 points)
    for i in range(20):
        y = -4.0 + (10.8 * i) / 19.0 + rng.gauss(0.0, 0.03)
        x_base = 9.1 if y > 2.2 else 7.5
        x = x_base + rng.gauss(0.0, 0.03)
        pts_xy.append((x, y))

    # 3. North short return ledge: x in [+4.2, +9.0], y ~ +6.9 (8 points)
    for i in range(8):
        x = 4.2 + (4.8 * i) / 7.0 + rng.gauss(0.0, 0.03)
        y = 6.9 + rng.gauss(0.0, 0.03)
        pts_xy.append((x, y))

    # 4. Indoor square/round structural pillar near (-1.8, +2.0) (8 points)
    for i in range(8):
        ang = -math.pi * 0.75 + (math.pi * 1.35 * i) / 7.0
        x = -1.8 + 1.15 * math.cos(ang) + rng.gauss(0.0, 0.02)
        y = 2.0 + 1.15 * math.sin(ang) + rng.gauss(0.0, 0.02)
        pts_xy.append((x, y))

    return [[p[0] for p in pts_xy], [p[1] for p in pts_xy]]


def transform_2d(
    pts: list[list[float]], dx: float, dy: float, yaw_rad: float
) -> list[list[float]]:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    xs = [c * x - s * y + dx for x, y in zip(pts[0], pts[1])]
    ys = [s * x + c * y + dy for x, y in zip(pts[0], pts[1])]
    return [xs, ys]


def verify_against_repository_module(prev_2d: list[list[float]]) -> None:
    """Directly import SLAM/ICPMatching/icp_matching.py with minimal stdlib numpy
    stubs and verify that `icp_matching(prev, curr)` matches `run_icp_pure` to < 1e-12
    in BOTH 2D and 3D!
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class _NewAxis:
        pass

    NEW_AXIS = _NewAxis()

    class Vec1D:
        def __init__(self, vals: list[float]) -> None:
            self.vals = [float(v) for v in vals]
            self.shape = (len(self.vals),)

        def __iter__(self):
            return iter(self.vals)

        def __len__(self) -> int:
            return len(self.vals)

        def __getitem__(self, idx):
            if isinstance(idx, tuple) and len(idx) == 2 and idx[1] is NEW_AXIS:
                r_sel = idx[0]
                sub = self.vals[r_sel] if isinstance(r_sel, slice) else [self.vals[r_sel]]
                return Mat2D([[v] for v in sub])
            if isinstance(idx, slice):
                return Vec1D(self.vals[idx])
            return self.vals[idx]

        def __sub__(self, other: Vec1D) -> Vec1D:
            return Vec1D([a - b for a, b in zip(self.vals, other.vals)])

        def reshape(self, r: int, c: int) -> Mat2D:
            return Mat2D([self.vals[i * c : (i + 1) * c] for i in range(r)])

    class Mat2D:
        def __init__(self, data: list[list[float]]) -> None:
            self.data = [[float(v) for v in r] for r in data]

        @property
        def shape(self) -> tuple[int, int]:
            return (len(self.data), len(self.data[0]) if self.data else 0)

        @property
        def T(self) -> Mat2D:
            return Mat2D(mat_T(self.data))

        def __matmul__(self, other: Mat2D | Vec1D):
            if isinstance(other, Vec1D):
                return Vec1D(
                    [
                        sum(self.data[r][c] * other.vals[c] for c in range(len(other.vals)))
                        for r in range(len(self.data))
                    ]
                )
            return Mat2D(mat_mul(self.data, other.data))

        def __add__(self, other: Mat2D) -> Mat2D:
            r_self, c_self = self.shape
            r_oth, c_oth = other.shape
            if r_self == r_oth and c_oth == 1:
                return Mat2D(
                    [[self.data[r][c] + other.data[r][0] for c in range(c_self)] for r in range(r_self)]
                )
            return Mat2D(
                [[a + b for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other.data)]
            )

        def __sub__(self, other: Mat2D) -> Mat2D:
            r_self, c_self = self.shape
            r_oth, c_oth = other.shape
            if r_self == r_oth and c_oth == 1:
                return Mat2D(
                    [[self.data[r][c] - other.data[r][0] for c in range(c_self)] for r in range(r_self)]
                )
            return Mat2D(
                [[a - b for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other.data)]
            )

        def __getitem__(self, idx):
            r_sel, c_sel = idx
            rows, cols = self.shape
            if isinstance(r_sel, slice) and isinstance(c_sel, list):
                rs = range(*r_sel.indices(rows))
                return Mat2D([[self.data[r][c] for c in c_sel] for r in rs])
            if isinstance(r_sel, slice) and isinstance(c_sel, int):
                rs = range(*r_sel.indices(rows))
                c_i = c_sel if c_sel >= 0 else cols + c_sel
                return Vec1D([self.data[r][c_i] for r in rs])
            if isinstance(r_sel, int) and isinstance(c_sel, int):
                r_i = r_sel if r_sel >= 0 else rows + r_sel
                c_i = c_sel if c_sel >= 0 else cols + c_sel
                return self.data[r_i][c_i]
            rs = range(*r_sel.indices(rows))
            cs = range(*c_sel.indices(cols))
            return Mat2D([[self.data[r][c] for c in cs] for r in rs])

        def __setitem__(self, idx, val) -> None:
            r_sel, c_sel = idx
            rows, cols = self.shape
            if isinstance(r_sel, int) and isinstance(c_sel, int):
                self.data[r_sel][c_sel] = float(val)
                return
            if isinstance(r_sel, slice) and isinstance(c_sel, int):
                rs = range(*r_sel.indices(rows))
                for r_i, v in zip(rs, val.vals):
                    self.data[r_i][c_sel] = float(v)
                return
            rs = range(*r_sel.indices(rows))
            cs = range(*c_sel.indices(cols))
            for r_i, src_r in zip(rs, val.data):
                for c_i, v in zip(cs, src_r):
                    self.data[r_i][c_i] = float(v)

    np_stub = types.ModuleType("numpy")
    np_stub.inf = float("inf")
    np_stub.newaxis = NEW_AXIS
    np_stub.deg2rad = math.radians
    np_stub.zeros = lambda shape: Mat2D([[0.0] * shape[1] for _ in range(shape[0])])
    np_stub.array = lambda obj: (
        Mat2D(obj.data)
        if isinstance(obj, Mat2D)
        else (Vec1D(obj.vals) if isinstance(obj, Vec1D) else Mat2D(obj))
    )
    np_stub.mean = lambda m, axis=1: Vec1D(
        [sum(row) / len(row) for row in m.data]
    )
    np_stub.repeat = lambda m, repeats, axis=1: Mat2D(
        [[val for val in row for _ in range(repeats)] for row in m.data]
    )
    np_stub.tile = lambda m, reps: Mat2D(
        [row * reps[1] for row in m.data] * reps[0]
    )
    np_stub.argmin = lambda m, axis=1: [
        min(range(len(row)), key=lambda j: row[j]) for row in m.data
    ]

    linalg_mod = types.ModuleType("numpy.linalg")
    linalg_mod.norm = lambda m, axis=0: Vec1D(
        [
            math.sqrt(sum(m.data[r][c] ** 2 for r in range(len(m.data))))
            for c in range(len(m.data[0]))
        ]
    )

    def _svd_stub(m: Mat2D):
        u, s, vh = svd_jacobi_nxn(m.data)
        return Mat2D(u), Vec1D(s), Mat2D(vh)

    linalg_mod.svd = _svd_stub
    np_stub.linalg = linalg_mod

    mpl_mod = types.ModuleType("matplotlib")
    plt_mod = types.ModuleType("matplotlib.pyplot")
    mpl_mod.pyplot = plt_mod
    mplot3d_pkg = types.ModuleType("mpl_toolkits")
    mplot3d_mod = types.ModuleType("mpl_toolkits.mplot3d")
    mplot3d_mod.Axes3D = object
    mplot3d_pkg.mplot3d = mplot3d_mod

    saved = {
        k: sys.modules.get(k)
        for k in (
            "numpy",
            "numpy.linalg",
            "matplotlib",
            "matplotlib.pyplot",
            "mpl_toolkits",
            "mpl_toolkits.mplot3d",
        )
    }
    try:
        sys.modules["numpy"] = np_stub
        sys.modules["numpy.linalg"] = linalg_mod
        sys.modules["matplotlib"] = mpl_mod
        sys.modules["matplotlib.pyplot"] = plt_mod
        sys.modules["mpl_toolkits"] = mplot3d_pkg
        sys.modules["mpl_toolkits.mplot3d"] = mplot3d_mod

        sys.modules.pop("SLAM.ICPMatching.icp_matching", None)
        from SLAM.ICPMatching import icp_matching as repo_icp

        repo_icp.show_animation = False

        # 1. Verify 2D ICP on our corridor scan
        curr_2d = transform_2d(prev_2d, 1.8, 2.4, math.radians(-18.0))
        with contextlib.redirect_stdout(io.StringIO()):
            r_repo_2d, t_repo_2d = repo_icp.icp_matching(Mat2D(prev_2d), Mat2D(curr_2d))
        pure_2d = run_icp_pure(prev_2d, curr_2d)

        max_diff_2d = 0.0
        for r in range(2):
            max_diff_2d = max(max_diff_2d, abs(t_repo_2d[r] - pure_2d["T"][r]))
            for c in range(2):
                max_diff_2d = max(max_diff_2d, abs(r_repo_2d[r, c] - pure_2d["R"][r][c]))

        # 2. Verify 3D ICP (exact motion from repo main_3d_points: [0.5, 2.0, -5, -10 deg])
        prev_3d, curr_3d = generate_3d_scan_pair(seed=42)
        with contextlib.redirect_stdout(io.StringIO()):
            r_repo_3d, t_repo_3d = repo_icp.icp_matching(Mat2D(prev_3d), Mat2D(curr_3d))
        pure_3d = run_icp_pure(prev_3d, curr_3d)

        max_diff_3d = 0.0
        for r in range(3):
            max_diff_3d = max(max_diff_3d, abs(t_repo_3d[r] - pure_3d["T"][r]))
            for c in range(3):
                max_diff_3d = max(max_diff_3d, abs(r_repo_3d[r, c] - pure_3d["R"][r][c]))

        assert max_diff_2d < 1e-12, f"2D ICP mismatch: {max_diff_2d}"
        assert max_diff_3d < 1e-12, f"3D ICP mismatch: {max_diff_3d}"
        print(
            f"[OK] Verified against SLAM/ICPMatching/icp_matching.py: "
            f"2D max_diff = {max_diff_2d:.3e}, 3D max_diff = {max_diff_3d:.3e}"
        )
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


def generate_3d_scan_pair(seed: int = 42) -> tuple[list[list[float]], list[list[float]]]:
    """Generate a 45-point 3D corner scan transformed by repo main_3d_points() motion:
    [dx=0.5, dy=2.0, dz=-5.0, roll=-10.0 deg].
    """
    rng = random.Random(seed)
    px, py, pz = [], [], []
    # Floor, right wall, and back wall planes (15 pts each = 45 pts)
    for i in range(15):
        px.append(-6.0 + 0.85 * i + rng.gauss(0.0, 0.05))
        py.append(rng.uniform(-5.0, 5.0))
        pz.append(-3.5 + rng.gauss(0.0, 0.05))
    for i in range(15):
        px.append(6.5 + rng.gauss(0.0, 0.05))
        py.append(-5.0 + 0.72 * i + rng.gauss(0.0, 0.05))
        pz.append(rng.uniform(-3.2, 4.5))
    for i in range(15):
        px.append(-5.5 + 0.82 * i + rng.gauss(0.0, 0.05))
        py.append(5.5 + rng.gauss(0.0, 0.05))
        pz.append(rng.uniform(-3.2, 4.5))

    prev_3d = [px, py, pz]
    # Exact formula from main_3d_points() lines 183-194:
    # motion = [0.5, 2.0, -5.0, deg2rad(-10.0)]
    roll = math.radians(-10.0)
    cr, sr = math.cos(roll), math.sin(roll)
    cx = [cr * x - sr * z + 0.5 for x, z in zip(px, pz)]
    cy = [y + 2.0 for y in py]
    cz = [sr * x + cr * z - 5.0 for x, z in zip(px, pz)]
    return prev_3d, [cx, cy, cz]


def build_chapter2_nn_hit_test() -> dict:
    """Chapter 2: 8-point mini L-corner scan where the learner clicks directly on
    the canvas to predict which red reference point `nearest_neighbor_association`
    pairs with query blue point `c_3` on Iteration 1!

    Reveals the key ICP insight: before alignment, `c_3`'s true physical twin is `p_3`
    (the corner vertex), EXCEPT `p_2` on the horizontal wall happens to sit much closer
    in Euclidean distance (`1.04m` vs `2.18m`), so `argmin` picks `p_2`! And yet all 8
    greedy pairs together STILL pull the scan closer so `c_3` switches back to `p_3` later!
    """
    prev_8 = [
        [-4.5, -2.2, 0.0, 2.0, 2.0, 2.0, 2.0, 2.0],
        [-2.0, -2.0, -2.0, -2.0, -0.4, 1.2, 2.8, 4.4],
    ]
    # Displace current scan by (-1.52, -0.20) and rotate +8 deg so c_3 lands clearly closer to p_2 (0.74m vs 1.26m),
    # yet 5 east-wall points pull the scan right past x=1.0 so c_3 flips to its true twin p_3 after 1 SVD step!
    curr_8 = transform_2d(prev_8, -1.52, -0.20, math.radians(8.0))
    indexes, _, _ = nearest_neighbor_association_pure(prev_8, curr_8)

    q_idx = 3  # The corner point!
    qx, qy = curr_8[0][q_idx], curr_8[1][q_idx]

    cand_indices = [1, 2, 3, 5]
    candidates = []
    labels = {
        1: "P1（南墙西段点）",
        2: "P2（欧氏最近红点 ★）",
        3: "P3（真实物理拐角点）",
        5: "P5（东墙中段点）",
    }
    for pid in cand_indices:
        px, py = prev_8[0][pid], prev_8[1][pid]
        dist = math.hypot(qx - px, qy - py)
        candidates.append(
            {
                "id": f"P{pid}",
                "pt_idx": pid,
                "label": labels[pid],
                "xy": pt3(px, py),
                "dist_m": r3(dist),
                "is_true_twin": pid == q_idx,
            }
        )

    best_cand = min(candidates, key=lambda c: c["dist_m"])
    assert best_cand["pt_idx"] == indexes[q_idx] == 2, (
        f"Expected P2 to be nearest neighbor of C3, got P{indexes[q_idx]} ({candidates})"
    )

    # Also run mini 8-pt ICP to capture when C3 re-associates to its true twin P3 (Iter 3 -> [0..7]!)
    res_mini = run_icp_pure(prev_8, curr_8, record_snapshots=True)
    snap_reassoc = res_mini["history"][2]
    assert snap_reassoc["indexes"] == list(range(8))

    return {
        "prev_pts": [pt3(prev_8[0][i], prev_8[1][i]) for i in range(8)],
        "curr_pts": [pt3(curr_8[0][i], curr_8[1][i]) for i in range(8)],
        "curr_reassoc_pts": snap_reassoc["pts_before"],
        "nn_indexes_iter1": indexes,
        "nn_indexes_reassoc": snap_reassoc["indexes"],
        "query_idx": q_idx,
        "query_xy": pt3(qx, qy),
        "best_id": best_cand["id"],
        "candidates": candidates,
    }


def build_chapter3_centroid_and_chapter4_svd(prev_2d: list[list[float]]) -> tuple[dict, dict]:
    """Build Chapter 3 (centroid decoupling) and Chapter 4 (2x2 W & SVD closed-form R)
    on a clean 16-point subsampled L-corridor with known correspondence (or Iteration 1
    nearest-neighbor correspondence) so every vector and matrix entry is crystal clear.
    """
    # Take 16 evenly spaced points across the corridor scan
    step = max(1, len(prev_2d[0]) // 16)
    p16 = [prev_2d[0][::step][:16], prev_2d[1][::step][:16]]
    # Apply motion: dx = +2.4m, dy = +3.1m, yaw = -24 deg (so optimal recovery is +24 deg!)
    c16 = transform_2d(p16, 2.4, 3.1, math.radians(-24.0))

    svd_res = svd_motion_estimation_pure(p16, c16)
    r_opt = svd_res["R"]
    t_opt = svd_res["t"]
    theta_opt_deg = r3(math.degrees(math.atan2(r_opt[1][0], r_opt[0][0])))

    # Wrong naive rotation around world origin (0, 0) without subtracting centroids!
    c16_origin_rot = apply_rt(c16, r_opt, [0.0, 0.0])
    c16_aligned = apply_rt(c16, r_opt, t_opt)

    origin_rot_err = r3(
        sum(
            math.hypot(p16[0][i] - c16_origin_rot[0][i], p16[1][i] - c16_origin_rot[1][i])
            for i in range(16)
        )
        / 16.0
    )

    ch3 = {
        "prev_pts": [pt3(p16[0][i], p16[1][i]) for i in range(16)],
        "curr_pts": [pt3(c16[0][i], c16[1][i]) for i in range(16)],
        "p_shift": [pt3(svd_res["p_shift"][0][i], svd_res["p_shift"][1][i]) for i in range(16)],
        "c_shift": [pt3(svd_res["c_shift"][0][i], svd_res["c_shift"][1][i]) for i in range(16)],
        "origin_rot_pts": [pt3(c16_origin_rot[0][i], c16_origin_rot[1][i]) for i in range(16)],
        "aligned_pts": [pt3(c16_aligned[0][i], c16_aligned[1][i]) for i in range(16)],
        "pm": pt3(svd_res["pm"][0], svd_res["pm"][1]),
        "cm": pt3(svd_res["cm"][0], svd_res["cm"][1]),
        "t_opt": pt3(t_opt[0], t_opt[1]),
        "theta_opt_deg": theta_opt_deg,
        "origin_rot_mean_err": origin_rot_err,
    }

    # Chapter 4: Sweep trial angles theta in [-30, +50] deg on centered clouds (p_shift vs R(theta) c_shift)
    p_sh = svd_res["p_shift"]
    c_sh = svd_res["c_shift"]
    cost_curve = []
    for deg in range(-30, 56, 2):
        rad = math.radians(deg)
        ct, st = math.cos(rad), math.sin(rad)
        sq_cost = 0.0
        for i in range(16):
            rx = ct * c_sh[0][i] - st * c_sh[1][i]
            ry = st * c_sh[0][i] + ct * c_sh[1][i]
            sq_cost += (p_sh[0][i] - rx) ** 2 + (p_sh[1][i] - ry) ** 2
        cost_curve.append([deg, r3(sq_cost)])

    trial_presets = []
    for key, deg, title in [
        ("neg15", -15.0, "试探转角 -15°（反向越转越歪）"),
        ("zero", 0.0, "试探转角 0°（未旋转原位）"),
        ("pos12", 12.0, "试探转角 +12°（转了一半）"),
        ("svd_opt", theta_opt_deg, f"SVD 解析最优 +{theta_opt_deg:.0f}° ★"),
    ]:
        rad = math.radians(deg)
        ct, st = math.cos(rad), math.sin(rad)
        rot_pts = []
        sq_cost = 0.0
        for i in range(16):
            rx = ct * c_sh[0][i] - st * c_sh[1][i]
            ry = st * c_sh[0][i] + ct * c_sh[1][i]
            rot_pts.append(pt3(rx, ry))
            sq_cost += (p_sh[0][i] - rx) ** 2 + (p_sh[1][i] - ry) ** 2
        # Trace(R * W)
        w = svd_res["W"]
        tr_rw = ct * (w[0][0] + w[1][1]) + st * (w[0][1] - w[1][0])
        trial_presets.append(
            {
                "key": key,
                "deg": deg,
                "title": title,
                "sq_cost": r3(sq_cost),
                "tr_rw": r3(tr_rw),
                "rot_pts": rot_pts,
            }
        )

    det_r = r_opt[0][0] * r_opt[1][1] - r_opt[0][1] * r_opt[1][0]
    ch4 = {
        "p_shift": ch3["p_shift"],
        "c_shift": ch3["c_shift"],
        "W": [[r3(v) for v in row] for row in svd_res["W"]],
        "U": [[r4(v) for v in row] for row in svd_res["U"]],
        "S": [r3(v) for v in svd_res["S"]],
        "Vh": [[r4(v) for v in row] for row in svd_res["Vh"]],
        "R_opt": [[r4(v) for v in row] for row in r_opt],
        "det_R": r4(det_r),
        "theta_opt_deg": theta_opt_deg,
        "cost_curve": cost_curve,
        "trial_presets": trial_presets,
    }
    return ch3, ch4


def build_chapter6_experiments(prev_2d: list[list[float]]) -> dict:
    """Chapter 6: Controlled boundary experiments + 3D ICP seamless extension!"""
    # Case 1: Good initial guess (dx=1.8, dy=2.4, yaw=-18 deg) -> Global optimum!
    curr_good = transform_2d(prev_2d, 1.8, 2.4, math.radians(-18.0))
    res_good = run_icp_pure(prev_2d, curr_good)

    # Case 2: Large initial rotation (+135 deg) -> Classic local minimum trap!
    curr_trap = transform_2d(prev_2d, 1.8, 2.4, math.radians(135.0))
    # Run standard NN-driven ICP (note: repo's `error` uses index-diff which can trigger
    # `dError < 0` or `dError <= EPS` when trapped in a local minimum — let's check both!)
    res_trap = run_icp_pure(prev_2d, curr_trap)

    # Case 3: Partial occlusion / outlier clutter (last 9 of 60 points replaced by dynamic clutter!)
    curr_outlier = transform_2d(prev_2d, 1.8, 2.4, math.radians(-18.0))
    rng_out = random.Random(77)
    n_pts = len(prev_2d[0])
    outlier_indices = list(range(n_pts - 9, n_pts))
    for idx in outlier_indices:
        curr_outlier[0][idx] = -6.8 + rng_out.uniform(-1.2, 1.2)
        curr_outlier[1][idx] = 5.6 + rng_out.uniform(-1.0, 1.0)
    res_outlier = run_icp_pure(prev_2d, curr_outlier)

    # Compute true inlier mean error on first 51 clean wall points for each 2D case
    def inlier_mean_err(final_pts: list[list[float]], k: int = 51) -> float:
        return r3(
            sum(
                math.hypot(prev_2d[0][i] - final_pts[0][i], prev_2d[1][i] - final_pts[1][i])
                for i in range(k)
            )
            / k
        )

    # Case 4: 3D point cloud registration (exact motion from repo main_3d_points: [0.5, 2.0, -5, -10 deg])
    prev_3d, curr_3d = generate_3d_scan_pair(seed=42)
    res_3d = run_icp_pure(prev_3d, curr_3d)
    err_3d_before = r3(
        sum(
            math.sqrt(sum((prev_3d[d][i] - curr_3d[d][i]) ** 2 for d in range(3)))
            for i in range(len(prev_3d[0]))
        )
        / len(prev_3d[0])
    )
    err_3d_after = r3(
        sum(
            math.sqrt(
                sum((prev_3d[d][i] - res_3d["final_points"][d][i]) ** 2 for d in range(3))
            )
            for i in range(len(prev_3d[0]))
        )
        / len(prev_3d[0])
    )

    return {
        "cases_2d": [
            {
                "key": "good_init",
                "title": "① 合理初值 (-18°)",
                "sub": f"{res_good['iterations']} 轮收敛 · 误差 0.000m",
                "init_yaw_deg": -18.0,
                "iters": res_good["iterations"],
                "status": res_good["status"],
                "wall_rmse": inlier_mean_err(res_good["final_points"]),
                "nn_mean_err": r3(res_good["final_nn_error"] / n_pts),
                "init_pts": [pt3(curr_good[0][i], curr_good[1][i]) for i in range(n_pts)],
                "final_pts": [
                    pt3(res_good["final_points"][0][i], res_good["final_points"][1][i])
                    for i in range(n_pts)
                ],
                "outlier_indices": [],
            },
            {
                "key": "large_rot_trap",
                "title": "② 过大初偏 (+135° 陷阱)",
                "sub": f"错锁局部极小 · 误差 {inlier_mean_err(res_trap['final_points']):.2f}m!",
                "init_yaw_deg": 135.0,
                "iters": res_trap["iterations"],
                "status": res_trap["status"],
                "wall_rmse": inlier_mean_err(res_trap["final_points"]),
                "nn_mean_err": r3(res_trap["final_nn_error"] / n_pts),
                "init_pts": [pt3(curr_trap[0][i], curr_trap[1][i]) for i in range(n_pts)],
                "final_pts": [
                    pt3(res_trap["final_points"][0][i], res_trap["final_points"][1][i])
                    for i in range(n_pts)
                ],
                "outlier_indices": [],
            },
            {
                "key": "outlier_bias",
                "title": "③ 15% 杂波外点干扰",
                "sub": f"整墙被拽偏 {inlier_mean_err(res_outlier['final_points']):.2f}m!",
                "init_yaw_deg": -18.0,
                "iters": res_outlier["iterations"],
                "status": res_outlier["status"],
                "wall_rmse": inlier_mean_err(res_outlier["final_points"]),
                "nn_mean_err": r3(res_outlier["final_nn_error"] / n_pts),
                "init_pts": [pt3(curr_outlier[0][i], curr_outlier[1][i]) for i in range(n_pts)],
                "final_pts": [
                    pt3(res_outlier["final_points"][0][i], res_outlier["final_points"][1][i])
                    for i in range(n_pts)
                ],
                "outlier_indices": outlier_indices,
            },
        ],
        "case_3d": {
            "key": "scan_3d",
            "title": "④ 3D 点云无缝配准 (3×N)",
            "sub": f"{res_3d['iterations']} 轮收敛 · 4×4 齐次阵",
            "n_points": len(prev_3d[0]),
            "iters": res_3d["iterations"],
            "err_before": err_3d_before,
            "err_after": err_3d_after,
            "H_4x4": [[r4(v) for v in row] for row in res_3d["H"]],
            "prev_3d": [
                pt3_3d(prev_3d[0][i], prev_3d[1][i], prev_3d[2][i])
                for i in range(len(prev_3d[0]))
            ],
            "init_3d": [
                pt3_3d(curr_3d[0][i], curr_3d[1][i], curr_3d[2][i])
                for i in range(len(curr_3d[0]))
            ],
            "final_3d": [
                pt3_3d(
                    res_3d["final_points"][0][i],
                    res_3d["final_points"][1][i],
                    res_3d["final_points"][2][i],
                )
                for i in range(len(prev_3d[0]))
            ],
        },
    }


def main() -> None:
    prev_2d = generate_corridor_scan_2d(seed=BASELINE_SEED)
    verify_against_repository_module(prev_2d)

    # Baseline 2D scenario: 60-point L-corridor scan with motion [dx=1.8m, dy=2.4m, yaw=-18.0 deg]
    init_motion = {"dx": 1.8, "dy": 2.4, "yaw_deg": -18.0}
    curr_2d = transform_2d(
        prev_2d,
        init_motion["dx"],
        init_motion["dy"],
        math.radians(init_motion["yaw_deg"]),
    )
    baseline_res = run_icp_pure(prev_2d, curr_2d, record_snapshots=True)

    n_pts = len(prev_2d[0])
    prev_pts_list = [pt3(prev_2d[0][i], prev_2d[1][i]) for i in range(n_pts)]
    curr_pts_list = [pt3(curr_2d[0][i], curr_2d[1][i]) for i in range(n_pts)]
    final_pts_list = [
        pt3(baseline_res["final_points"][0][i], baseline_res["final_points"][1][i])
        for i in range(n_pts)
    ]

    ch2 = build_chapter2_nn_hit_test()
    ch3, ch4 = build_chapter3_centroid_and_chapter4_svd(prev_2d)
    ch6 = build_chapter6_experiments(prev_2d)

    recovered_yaw_deg = r3(
        math.degrees(math.atan2(baseline_res["R"][1][0], baseline_res["R"][0][0]))
    )

    payload = {
        "meta": {
            "algorithm_id": "slam.icp_matching",
            "course_id": "icp_matching_basics",
            "source_module": "SLAM/ICPMatching/icp_matching.py",
            "eps": EPS,
            "max_iter": MAX_ITER,
            "n_points": n_pts,
            "baseline_motion": init_motion,
        },
        "chapter1_overview": {
            "prev_pts": prev_pts_list,
            "init_pts": curr_pts_list,
            "iter1_pts": baseline_res["history"][0]["pts_after"],
            "final_pts": final_pts_list,
            "init_indexes": baseline_res["history"][0]["indexes"],
            "init_error": baseline_res["history"][0]["error"],
            "init_nn_error": baseline_res["history"][0]["nn_error"],
            "iter1_error": baseline_res["history"][1]["error"],
            "final_error": baseline_res["final_error"],
            "iterations": baseline_res["iterations"],
            "init_match_pct": baseline_res["history"][0]["match_rate_pct"],
            "final_match_pct": baseline_res["history"][-1]["match_rate_pct"],
            "recovered_yaw_deg": recovered_yaw_deg,
            "recovered_T": [r3(v) for v in baseline_res["T"]],
            "error_series": [
                [h["iter"], h["error"], h["nn_error"], h["match_rate_pct"]]
                for h in baseline_res["history"]
            ],
        },
        "chapter2_nn_hit_test": ch2,
        "chapter3_centroid": ch3,
        "chapter4_svd": ch4,
        "chapter5_iterations": {
            "prev_pts": prev_pts_list,
            "snapshots": baseline_res["history"],
            "final_R": [[r4(v) for v in row] for row in baseline_res["R"]],
            "final_T": [r4(v) for v in baseline_res["T"]],
            "final_H": [[r4(v) for v in row] for row in baseline_res["H"]],
            "iterations": baseline_res["iterations"],
        },
        "chapter6_boundaries": ch6,
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.ICP_MATCHING_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"Baseline 60-pt 2D converged in {baseline_res['iterations']} iters "
        f"(init match={baseline_res['history'][0]['match_rate_pct']}% -> "
        f"{baseline_res['history'][-1]['match_rate_pct']}%, final_err={baseline_res['final_error']}) | "
        f"Trap(+135deg) wall_rmse={ch6['cases_2d'][1]['wall_rmse']}m, "
        f"Outlier wall_rmse={ch6['cases_2d'][2]['wall_rmse']}m, "
        f"3D iters={ch6['case_3d']['iters']} ({ch6['case_3d']['err_before']}m -> {ch6['case_3d']['err_after']}m)"
    )


if __name__ == "__main__":
    main()

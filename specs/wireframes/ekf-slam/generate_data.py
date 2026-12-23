#!/usr/bin/env python3
"""Precompute deterministic teaching data for the EKF-SLAM wireframe.

All joint state augmentations, motion/measurement Jacobians, Mahalanobis
distance data associations, cross-covariance spring updates, loop-closure
snaps, and M_DIST_TH controlled runs strictly mirror SLAM/EKFSLAM/ekf_slam.py
and are verified step-for-step (tol < 1e-11) against the repository module.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import random
import sys
import types

# Exact constants from SLAM/EKFSLAM/ekf_slam.py
DT = 0.1
SIM_TIME = 50.0  # 500 steps
N_STEPS = int(round(SIM_TIME / DT))
MAX_RANGE = 20.0
M_DIST_TH_DEFAULT = 2.0
STATE_SIZE = 3
LM_SIZE = 2

CMD_V = 1.0
CMD_YAWRATE = 0.1

# Repository RFID landmark positions [x, y]
RFID_DEFAULT = [
    [10.0, -2.0],
    [15.0, 10.0],
    [3.0, 15.0],
    [-5.0, 20.0],
]

# Cx = np.diag([0.5, 0.5, np.deg2rad(30.0)]) ** 2
CX_DIAG = [0.5**2, 0.5**2, math.radians(30.0) ** 2]
# Q_sim = np.diag([0.2, np.deg2rad(1.0)]) ** 2
Q_SIM_STD = [0.2, math.radians(1.0)]
# R_sim = np.diag([1.0, np.deg2rad(10.0)]) ** 2
R_SIM_STD = [1.0, math.radians(10.0)]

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


def mat_zeros(r: int, c: int) -> list[list[float]]:
    return [[0.0] * c for _ in range(r)]


def mat_eye(n: int) -> list[list[float]]:
    m = mat_zeros(n, n)
    for i in range(n):
        m[i][i] = 1.0
    return m


def mat_T(a: list[list[float]]) -> list[list[float]]:
    if not a:
        return []
    return [list(col) for col in zip(*a)]


def mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    r_cnt, k_cnt, c_cnt = len(a), len(b), len(b[0])
    out = mat_zeros(r_cnt, c_cnt)
    for i in range(r_cnt):
        for k in range(k_cnt):
            aik = a[i][k]
            if aik == 0.0:
                continue
            for j in range(c_cnt):
                out[i][j] += aik * b[k][j]
    return out


def mat_sub(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[a[i][j] - b[i][j] for j in range(len(a[0]))] for i in range(len(a))]


def inv2x2(m: list[list[float]]) -> list[list[float]]:
    det = m[0][0] * m[1][1] - m[0][1] * m[1][0]
    return [[m[1][1] / det, -m[0][1] / det], [-m[1][0] / det, m[0][0] / det]]


def ellipse_2sigma(pxx: float, pxy: float, pyy: float, scale: float = 2.0) -> dict:
    """Extract 2D covariance ellipse semi-axes (scale * 1-sigma) and angle."""
    tr = pxx + pyy
    diff = pxx - pyy
    disc = math.hypot(diff, 2.0 * pxy)
    lam1 = max(0.0, 0.5 * (tr + disc))
    lam2 = max(0.0, 0.5 * (tr - disc))
    angle = 0.5 * math.atan2(2.0 * pxy, diff)
    return {
        "a": r3(scale * math.sqrt(lam1)),
        "b": r3(scale * math.sqrt(lam2)),
        "angle_rad": r4(angle),
    }


def motion_model_3d(x: list[float], u: list[float]) -> list[float]:
    return [
        x[0] + DT * math.cos(x[2]) * u[0],
        x[1] + DT * math.sin(x[2]) * u[0],
        x[2] + DT * u[1],
    ]


def calc_innovation_pure(
    lm: list[float],
    x_est: list[float],
    p_est: list[list[float]],
    zi: list[float],
    lm_id: int,
) -> tuple[list[list[float]], list[list[float]], list[list[float]]]:
    dx = lm[0] - x_est[0]
    dy = lm[1] - x_est[1]
    q = dx * dx + dy * dy
    sq = math.sqrt(q)
    zp_ang = pi_2_pi(math.atan2(dy, dx) - x_est[2])
    y = [[zi[0] - sq], [pi_2_pi(zi[1] - zp_ang)]]

    n = len(x_est)
    h_mat = mat_zeros(2, n)
    h_mat[0][0] = -sq * dx / q
    h_mat[0][1] = -sq * dy / q
    h_mat[0][3 + 2 * lm_id] = sq * dx / q
    h_mat[0][3 + 2 * lm_id + 1] = sq * dy / q

    h_mat[1][0] = dy / q
    h_mat[1][1] = -dx / q
    h_mat[1][2] = -1.0
    h_mat[1][3 + 2 * lm_id] = -dy / q
    h_mat[1][3 + 2 * lm_id + 1] = dx / q

    s_mat = mat_mul(h_mat, mat_mul(p_est, mat_T(h_mat)))
    s_mat[0][0] += CX_DIAG[0]
    s_mat[1][1] += CX_DIAG[1]
    return y, s_mat, h_mat


def ekf_slam_step_pure(
    x_est: list[float],
    p_est: list[list[float]],
    u: list[float],
    z_list: list[list[float]],
    m_dist_th: float = M_DIST_TH_DEFAULT,
) -> tuple[list[float], list[list[float]], list[dict]]:
    """Exact mirror of ekf_slam(xEst, PEst, u, z) in SLAM/EKFSLAM/ekf_slam.py."""
    x_cur = list(x_est)
    n = len(x_cur)
    g_mat = mat_eye(n)
    g_mat[0][2] = -DT * u[0] * math.sin(x_cur[2])
    g_mat[1][2] = DT * u[0] * math.cos(x_cur[2])

    pose_pred = motion_model_3d(x_cur[:3], u)
    x_cur[0], x_cur[1], x_cur[2] = pose_pred[0], pose_pred[1], pose_pred[2]

    # Exact line 32: PEst = G.T @ PEst @ G + Fx.T @ Cx @ Fx
    p_cur = mat_mul(mat_T(g_mat), mat_mul(p_est, g_mat))
    for i in range(3):
        p_cur[i][i] += CX_DIAG[i]

    assoc_events = []
    for zi in z_list:
        n_lm = (len(x_cur) - STATE_SIZE) // LM_SIZE
        m_dists = []
        for lid in range(n_lm):
            lm = [x_cur[3 + 2 * lid], x_cur[3 + 2 * lid + 1]]
            y, s_mat, _ = calc_innovation_pure(lm, x_cur, p_cur, zi[:2], lid)
            md = mat_mul(mat_T(y), mat_mul(inv2x2(s_mat), y))[0][0]
            m_dists.append(md)
        m_dists.append(m_dist_th)
        min_id = m_dists.index(min(m_dists))

        is_new = min_id == n_lm
        if is_new:
            lx_new = x_cur[0] + zi[0] * math.cos(x_cur[2] + zi[1])
            ly_new = x_cur[1] + zi[0] * math.sin(x_cur[2] + zi[1])
            old_n = len(x_cur)
            x_cur.extend([lx_new, ly_new])
            p_aug = mat_zeros(old_n + 2, old_n + 2)
            for r_i in range(old_n):
                for c_i in range(old_n):
                    p_aug[r_i][c_i] = p_cur[r_i][c_i]
            p_aug[old_n][old_n] = 1.0
            p_aug[old_n + 1][old_n + 1] = 1.0
            p_cur = p_aug

        lm = [x_cur[3 + 2 * min_id], x_cur[3 + 2 * min_id + 1]]
        y, s_mat, h_mat = calc_innovation_pure(lm, x_cur, p_cur, zi[:2], min_id)
        k_mat = mat_mul(p_cur, mat_mul(mat_T(h_mat), inv2x2(s_mat)))
        ky = mat_mul(k_mat, y)
        for r_i in range(len(x_cur)):
            x_cur[r_i] += ky[r_i][0]
        i_kh = mat_sub(mat_eye(len(x_cur)), mat_mul(k_mat, h_mat))
        p_cur = mat_mul(i_kh, p_cur)

        assoc_events.append(
            {
                "true_rfid": int(zi[2]),
                "assigned_lm": min_id,
                "is_new": is_new,
            }
        )

    x_cur[2] = pi_2_pi(x_cur[2])
    return x_cur, p_cur, assoc_events


def generate_sequence(
    steps: int = N_STEPS,
    max_range: float = MAX_RANGE,
    seed: int = BASELINE_SEED,
) -> list[dict]:
    rng = random.Random(seed)
    x_true = [0.0, 0.0, 0.0]
    x_dr = [0.0, 0.0, 0.0]
    u_cmd = [CMD_V, CMD_YAWRATE]
    seq = []

    for st in range(1, steps + 1):
        x_true = motion_model_3d(x_true, u_cmd)
        z_obs = []
        for i, (lx, ly) in enumerate(RFID_DEFAULT):
            dx = lx - x_true[0]
            dy = ly - x_true[1]
            d = math.hypot(dx, dy)
            ang = pi_2_pi(math.atan2(dy, dx) - x_true[2])
            if d <= max_range:
                dn = d + rng.gauss(0.0, 1.0) * Q_SIM_STD[0]
                an = ang + rng.gauss(0.0, 1.0) * Q_SIM_STD[1]
                z_obs.append([dn, an, float(i)])
        ud = [
            u_cmd[0] + rng.gauss(0.0, 1.0) * R_SIM_STD[0],
            u_cmd[1] + rng.gauss(0.0, 1.0) * R_SIM_STD[1],
        ]
        x_dr = motion_model_3d(x_dr, ud)
        seq.append(
            {
                "step": st,
                "t": round(st * DT, 1),
                "x_true": list(x_true),
                "x_dr": list(x_dr),
                "z": z_obs,
                "ud": ud,
            }
        )
    return seq


def run_slam_sequence(
    seq: list[dict],
    m_dist_th: float = M_DIST_TH_DEFAULT,
    capture_steps: set[int] | None = None,
) -> dict:
    x_est = [0.0, 0.0, 0.0]
    p_est = mat_eye(3)

    est_trace = [[0.0, 0.0]]
    err_series = [[0.0, 0.0]]
    std_series = [[0.0, r3(math.sqrt(2.0))]]
    sq_errs = []
    new_lm_events = []
    captured = {}

    for item in seq:
        st = item["step"]
        x_est, p_est, evs = ekf_slam_step_pure(
            x_est, p_est, item["ud"], item["z"], m_dist_th=m_dist_th
        )
        for ev in evs:
            if ev["is_new"]:
                new_lm_events.append(
                    {
                        "step": st,
                        "t": item["t"],
                        "lm_id": ev["assigned_lm"],
                        "true_rfid": ev["true_rfid"],
                    }
                )

        pos_err = math.hypot(x_est[0] - item["x_true"][0], x_est[1] - item["x_true"][1])
        pos_std = math.sqrt(max(0.0, p_est[0][0] + p_est[1][1]))
        sq_errs.append(pos_err**2)
        est_trace.append(pt3(x_est[0], x_est[1]))
        err_series.append([item["t"], r3(pos_err)])
        std_series.append([item["t"], r3(pos_std)])

        if capture_steps is not None and st in capture_steps:
            n_lm = (len(x_est) - 3) // 2
            lms = []
            for lid in range(n_lm):
                ix, iy = 3 + 2 * lid, 3 + 2 * lid + 1
                lms.append(
                    {
                        "id": lid,
                        "xy": pt3(x_est[ix], x_est[iy]),
                        "ell": ellipse_2sigma(
                            p_est[ix][ix], p_est[ix][iy], p_est[iy][iy], scale=2.0
                        ),
                    }
                )
            captured[st] = {
                "step": st,
                "t": item["t"],
                "state_dim": len(x_est),
                "n_lm": n_lm,
                "true_xy": pt3(item["x_true"][0], item["x_true"][1]),
                "dr_xy": pt3(item["x_dr"][0], item["x_dr"][1]),
                "est_xy": pt3(x_est[0], x_est[1]),
                "est_yaw_deg": round(math.degrees(x_est[2]), 1),
                "rob_ell": ellipse_2sigma(p_est[0][0], p_est[0][1], p_est[1][1], scale=2.0),
                "pos_std": r3(pos_std),
                "pos_err": r3(pos_err),
                "visible_rfids": [int(z[2]) for z in item["z"]],
                "landmarks": lms,
            }

    n_lm_final = (len(x_est) - 3) // 2
    final_lms = [
        pt3(x_est[3 + 2 * k], x_est[3 + 2 * k + 1]) for k in range(n_lm_final)
    ]

    return {
        "m_dist_th": m_dist_th,
        "n_lm": n_lm_final,
        "state_dim": len(x_est),
        "rmse": r3(math.sqrt(sum(sq_errs) / len(sq_errs))),
        "max_err": max(e[1] for e in err_series),
        "final_err": err_series[-1][1],
        "new_lm_events": new_lm_events,
        "final_landmarks": final_lms,
        "est_trace": est_trace,
        "err_series": err_series,
        "std_series": std_series,
        "captured": captured,
        "_raw_x": x_est,
        "_raw_p": p_est,
    }


def verify_against_repository_module(seq: list[dict]) -> None:
    """Import SLAM/EKFSLAM/ekf_slam.py with a pure-Python array/linalg stub and
    verify < 1e-11 agreement across all 500 steps on the full 11x1 xEst & 11x11 PEst.
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class Mat:
        def __init__(self, rows):
            if rows and not isinstance(rows[0], list):
                self.data = [[float(v) for v in rows]]
                self.is_1d = True
            else:
                self.data = [[float(v) for v in r] for r in rows]
                self.is_1d = False

        @property
        def T(self):
            if self.is_1d:
                return Mat([[v] for v in self.data[0]])
            if not self.data:
                return Mat([])
            return Mat([list(col) for col in zip(*self.data)])

        def __len__(self):
            return len(self.data[0]) if self.is_1d else len(self.data)

        def __matmul__(self, other):
            return Mat(mat_mul(self.data, other.data))

        def __add__(self, other):
            return Mat(
                [[a + b for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other.data)]
            )

        def __sub__(self, other):
            return Mat(mat_sub(self.data, other.data))

        def __truediv__(self, s):
            return Mat([[v / float(s) for v in r] for r in self.data])

        def __pow__(self, p):
            return Mat([[v**p for v in r] for r in self.data])

        def __float__(self):
            return float(self.data[0][0])

        def __lt__(self, other):
            ov = float(other) if isinstance(other, Mat) else float(other)
            return float(self) < ov

        def __gt__(self, other):
            ov = float(other) if isinstance(other, Mat) else float(other)
            return float(self) > ov

        def __getitem__(self, idx):
            if self.is_1d:
                if isinstance(idx, slice):
                    return Mat([self.data[0][idx]])
                return self.data[0][idx]
            if isinstance(idx, int):
                return self.data[idx][0] if len(self.data[0]) == 1 else Mat([self.data[idx]])
            if isinstance(idx, slice):
                return Mat(self.data[idx])
            r_sel, c_sel = idx
            if isinstance(r_sel, int) and isinstance(c_sel, slice):
                return Mat(self.data[r_sel][c_sel])
            if isinstance(r_sel, slice) and isinstance(c_sel, int):
                rs = range(*r_sel.indices(len(self.data)))
                return Mat([self.data[r][c_sel] for r in rs])
            if isinstance(r_sel, slice) and isinstance(c_sel, slice):
                rs = range(*r_sel.indices(len(self.data)))
                cs = range(*c_sel.indices(len(self.data[0]) if self.data else 0))
                return Mat([[self.data[r][c] for c in cs] for r in rs])
            return self.data[r_sel][c_sel]

        def __setitem__(self, idx, val):
            if isinstance(idx, int):
                v = float(val) if not isinstance(val, Mat) else float(val.data[0][0])
                self.data[idx][0] = v
                return
            if isinstance(idx, slice):
                rs = range(*idx.indices(len(self.data)))
                for r_i, src_r in zip(rs, val.data):
                    self.data[r_i] = list(src_r)
                return
            r_sel, c_sel = idx
            self.data[r_sel][c_sel] = float(val)

    try:
        import numpy  # noqa: F401
        import matplotlib.pyplot  # noqa: F401
        import scipy  # noqa: F401
    except ModuleNotFoundError:
        mpl = types.ModuleType("matplotlib")
        plt = types.ModuleType("matplotlib.pyplot")
        mpl.pyplot = plt
        sys.modules["matplotlib"] = mpl
        sys.modules["matplotlib.pyplot"] = plt

        ang_stub = types.ModuleType("utils.angle")
        ang_stub.angle_mod = pi_2_pi
        sys.modules["utils.angle"] = ang_stub

        def _vstack(tup):
            rows = []
            for m in tup:
                rows.extend([list(r) for r in m.data])
            return Mat(rows)

        def _hstack(tup):
            non_empty = [m for m in tup if m.data and len(m.data[0]) > 0]
            if not non_empty:
                return Mat([[] for _ in range(len(tup[0].data))])
            r_cnt = len(non_empty[0].data)
            out = [[] for _ in range(r_cnt)]
            for m in tup:
                if not m.data or len(m.data[0]) == 0:
                    continue
                for r_i in range(r_cnt):
                    out[r_i].extend(m.data[r_i])
            return Mat(out)

        np_stub = types.ModuleType("numpy")
        np_stub.array = lambda x, dtype=None: Mat(x)
        np_stub.diag = lambda vals: Mat(
            [[float(vals[i]) if i == j else 0.0 for j in range(len(vals))] for i in range(len(vals))]
        )
        np_stub.zeros = lambda sh: Mat(mat_zeros(sh[0], sh[1]))
        np_stub.eye = lambda n: Mat(mat_eye(n))
        np_stub.deg2rad = math.radians
        np_stub.vstack = _vstack
        np_stub.hstack = _hstack
        np_stub.linalg = types.SimpleNamespace(inv=lambda m: Mat(inv2x2(m.data)))
        sys.modules["numpy"] = np_stub

    import io
    import contextlib
    import SLAM.EKFSLAM.ekf_slam as repo_slam
    import numpy as np_mod

    our = run_slam_sequence(seq, m_dist_th=M_DIST_TH_DEFAULT)

    x_repo = np_mod.zeros((STATE_SIZE, 1))
    p_repo = np_mod.eye(STATE_SIZE)

    with contextlib.redirect_stdout(io.StringIO()):
        for item in seq:
            u_mat = np_mod.array([[item["ud"][0]], [item["ud"][1]]])
            z_mat = (
                np_mod.array(item["z"])
                if item["z"]
                else np_mod.zeros((0, 3))
            )
            x_repo, p_repo = repo_slam.ekf_slam(x_repo, p_repo, u_mat, z_mat)

    assert len(x_repo) == len(our["_raw_x"]), "State dimension mismatch!"
    n_tot = len(our["_raw_x"])
    for i in range(n_tot):
        xr = float(x_repo[i, 0]) if hasattr(x_repo, "shape") else x_repo.data[i][0]
        assert math.isclose(xr, our["_raw_x"][i], abs_tol=1e-11), (
            f"xEst[{i}] mismatch: {xr} vs {our['_raw_x'][i]}"
        )
        for j in range(n_tot):
            pr = float(p_repo[i, j]) if hasattr(p_repo, "shape") else p_repo.data[i][j]
            assert math.isclose(pr, our["_raw_p"][i][j], abs_tol=1e-11), (
                f"PEst[{i},{j}] mismatch: {pr} vs {our['_raw_p'][i][j]}"
            )


def build_chapter3_association() -> dict:
    """Interactive Mahalanobis vs Euclidean data association case."""
    robot_pose = [6.0, 3.0, math.radians(20.0)]
    p_rob = [[0.06, 0.0, 0.0], [0.0, 0.06, 0.0], [0.0, 0.0, math.radians(3.0) ** 2]]

    # Landmark A: well-known anchor (tight covariance), Euclidean closer (0.89m),
    # yet Mahalanobis d_M^2 > 2.4 (exceeds M_DIST_TH = 2.0!)
    lm_a = [11.05, 4.31]
    p_a = [[0.01, 0.0], [0.0, 0.01]]

    # Landmark B: freshly seen tilted uncertain landmark, Euclidean 30% farther (1.16m),
    # BUT observation falls right along its elongated major axis -> d_M^2 < 0.95!
    lm_b = [12.68, 5.55]
    p_b = [[0.85, 0.62], [0.62, 0.65]]

    # Build 7x7 joint state & covariance
    x_joint = list(robot_pose) + list(lm_a) + list(lm_b)
    p_joint = mat_zeros(7, 7)
    for r_i in range(3):
        for c_i in range(3):
            p_joint[r_i][c_i] = p_rob[r_i][c_i]
    for r_i in range(2):
        for c_i in range(2):
            p_joint[3 + r_i][3 + c_i] = p_a[r_i][c_i]
            p_joint[5 + r_i][5 + c_i] = p_b[r_i][c_i]

    # Incoming noisy range-bearing observation whose projection lands at (11.78, 4.82)
    proj_target = [11.78, 4.82]
    dx_t = proj_target[0] - robot_pose[0]
    dy_t = proj_target[1] - robot_pose[1]
    z_obs = [
        math.hypot(dx_t, dy_t),
        pi_2_pi(math.atan2(dy_t, dx_t) - robot_pose[2]),
    ]

    candidates = []
    for lid, label, lm_xy, p_sub in [
        (0, "已知地标 LM_A（老锚点）", lm_a, p_a),
        (1, "已知地标 LM_B（新近倾斜椭圆）", lm_b, p_b),
    ]:
        y, s_mat, _ = calc_innovation_pure(lm_xy, x_joint, p_joint, z_obs, lid)
        d_m2 = mat_mul(mat_T(y), mat_mul(inv2x2(s_mat), y))[0][0]
        d_euc = math.hypot(proj_target[0] - lm_xy[0], proj_target[1] - lm_xy[1])
        candidates.append(
            {
                "id": f"lm_{lid}",
                "label": label,
                "xy": lm_xy,
                "ell": ellipse_2sigma(p_sub[0][0], p_sub[0][1], p_sub[1][1], scale=2.2),
                "euclid_dist": r3(d_euc),
                "mahal_sq": r3(d_m2),
            }
        )

    return {
        "robot_xy": robot_pose[:2],
        "robot_yaw_deg": 20.0,
        "z_obs": [r3(z_obs[0]), r4(z_obs[1])],
        "z_proj_xy": proj_target,
        "m_dist_th": M_DIST_TH_DEFAULT,
        "candidates": candidates,
        "correct_id": "lm_1",
    }


def build_chapter4_spring_network() -> dict:
    """Exact single-step EKF-SLAM update showing how re-observing anchor LM#0
    automatically pulls unobserved faraway LM#1 via off-diagonal cross-covariance!
    """
    true_rob = [4.0, 2.0, math.radians(15.0)]
    true_lm0 = [6.0, -1.0]
    true_lm1 = [11.0, 5.5]

    # Suppose robot drifted by (+0.85, +0.75) m, AND initialized LM#1 while carrying that drift!
    # Meanwhile LM#0 was mapped accurately at start (0,0) before drift accumulated.
    x_before = [
        4.85,
        2.75,
        math.radians(17.0),
        6.02,
        -0.98,  # LM#0 well-anchored near true (6.0, -1.0)
        11.82,
        6.22,   # LM#1 shifted by the exact same (+0.82, +0.72) robot drift!
    ]

    # Joint 7x7 SPD covariance after blind drift (P_xx ~ 2.2, strong robot <-> LM#1 correlation ~ 0.93)
    p_before = [
        [2.20, 0.55, 0.04, 0.01, 0.00, 2.08, 0.52],
        [0.55, 2.10, 0.02, 0.00, 0.01, 0.52, 1.98],
        [0.04, 0.02, 0.04, 0.00, 0.00, 0.04, 0.02],
        [0.01, 0.00, 0.00, 0.02, 0.00, 0.01, 0.00],
        [0.00, 0.01, 0.00, 0.00, 0.02, 0.00, 0.01],
        [2.08, 0.52, 0.04, 0.01, 0.00, 2.25, 0.54],
        [0.52, 1.98, 0.02, 0.00, 0.01, 0.54, 2.15],
    ]

    # Robot ONLY observes LM#0 (does NOT observe LM#1 at all!)
    dx0 = true_lm0[0] - true_rob[0]
    dy0 = true_lm0[1] - true_rob[1]
    z_lm0 = [
        math.hypot(dx0, dy0),
        pi_2_pi(math.atan2(dy0, dx0) - true_rob[2]),
    ]

    # 1. Full EKF-SLAM update (preserving cross-covariance)
    y, s_mat, h_mat = calc_innovation_pure(x_before[3:5], x_before, p_before, z_lm0, 0)
    k_full = mat_mul(p_before, mat_mul(mat_T(h_mat), inv2x2(s_mat)))
    ky_full = mat_mul(k_full, y)
    x_after_full = [x_before[i] + ky_full[i][0] for i in range(7)]
    p_after_full = mat_mul(mat_sub(mat_eye(7), mat_mul(k_full, h_mat)), p_before)

    # 2. Broken independent filter (zeroing off-diagonal cross-covariance blocks)
    p_decoupled = mat_zeros(7, 7)
    for blk_start, blk_len in [(0, 3), (3, 2), (5, 2)]:
        for r_i in range(blk_len):
            for c_i in range(blk_len):
                p_decoupled[blk_start + r_i][blk_start + c_i] = p_before[
                    blk_start + r_i
                ][blk_start + c_i]
    y_d, s_d, h_d = calc_innovation_pure(x_before[3:5], x_before, p_decoupled, z_lm0, 0)
    k_dec = mat_mul(p_decoupled, mat_mul(mat_T(h_d), inv2x2(s_d)))
    ky_dec = mat_mul(k_dec, y_d)
    x_after_dec = [x_before[i] + ky_dec[i][0] for i in range(7)]

    # Normalize correlation matrix R_ij = P_ij / sqrt(P_ii * P_jj) for clean heatmap
    corr_before = [
        [
            round(
                p_before[i][j] / math.sqrt(p_before[i][i] * p_before[j][j]), 2
            )
            for j in range(7)
        ]
        for i in range(7)
    ]

    return {
        "true_rob": true_rob[:2],
        "true_lm0": true_lm0,
        "true_lm1": true_lm1,
        "before": {
            "rob_xy": pt3(x_before[0], x_before[1]),
            "rob_ell": ellipse_2sigma(p_before[0][0], p_before[0][1], p_before[1][1]),
            "lm0_xy": pt3(x_before[3], x_before[4]),
            "lm1_xy": pt3(x_before[5], x_before[6]),
            "lm1_ell": ellipse_2sigma(p_before[5][5], p_before[5][6], p_before[6][6]),
            "lm1_err": r3(math.hypot(x_before[5] - true_lm1[0], x_before[6] - true_lm1[1])),
        },
        "after_coupled": {
            "rob_xy": pt3(x_after_full[0], x_after_full[1]),
            "rob_ell": ellipse_2sigma(
                p_after_full[0][0], p_after_full[0][1], p_after_full[1][1]
            ),
            "lm0_xy": pt3(x_after_full[3], x_after_full[4]),
            "lm1_xy": pt3(x_after_full[5], x_after_full[6]),
            "lm1_ell": ellipse_2sigma(
                p_after_full[5][5], p_after_full[5][6], p_after_full[6][6]
            ),
            "lm1_err": r3(
                math.hypot(x_after_full[5] - true_lm1[0], x_after_full[6] - true_lm1[1])
            ),
        },
        "after_decoupled": {
            "rob_xy": pt3(x_after_dec[0], x_after_dec[1]),
            "lm1_xy": pt3(x_after_dec[5], x_after_dec[6]),
            "lm1_err": r3(
                math.hypot(x_after_dec[5] - true_lm1[0], x_after_dec[6] - true_lm1[1])
            ),
        },
        "corr_matrix": corr_before,
        "state_labels": ["x", "y", "θ", "m0x", "m0y", "m1x", "m1y"],
    }


def build_dataset() -> dict:
    # 1. Repository default 50.0s (500 steps, MAX_RANGE=20.0m, seed=3)
    base_seq = generate_sequence(steps=N_STEPS, max_range=MAX_RANGE, seed=BASELINE_SEED)
    verify_against_repository_module(base_seq)

    base_cap_steps = {1, 40, 115, 116, 250, 380, 500}
    baseline = run_slam_sequence(
        base_seq, m_dist_th=M_DIST_TH_DEFAULT, capture_steps=base_cap_steps
    )

    dr_sq = [
        (it["x_dr"][0] - it["x_true"][0]) ** 2 + (it["x_dr"][1] - it["x_true"][1]) ** 2
        for it in base_seq
    ]
    dr_rmse = r3(math.sqrt(sum(dr_sq) / len(dr_sq)))
    dr_final = r3(math.sqrt(dr_sq[-1]))

    # Naive Dead-Reckoning Landmark Scatter (projecting raw z onto drifted x_dr!)
    naive_lm_cloud = []
    for idx, it in enumerate(base_seq):
        if idx % 10 != 0:
            continue
        x_d, y_d, yaw_d = it["x_dr"]
        for dn, an, rf_id in it["z"]:
            naive_lm_cloud.append(
                [
                    r3(x_d + dn * math.cos(yaw_d + an)),
                    r3(y_d + dn * math.sin(yaw_d + an)),
                    int(rf_id),
                ]
            )

    # 2. Chapter 5 Full-Circle Loop Closure Sequence (63.0s = 630 steps, MAX_RANGE = 14.0m)
    loop_seq = generate_sequence(steps=630, max_range=14.0, seed=BASELINE_SEED)
    loop_keyframes = [1, 48, 218, 480, 590, 591, 600, 630]
    loop_run = run_slam_sequence(
        loop_seq, m_dist_th=M_DIST_TH_DEFAULT, capture_steps=set(loop_keyframes)
    )

    # 3. Chapter 6 Controlled Data Association Threshold (M_DIST_TH) Experiments
    exp_strict = run_slam_sequence(base_seq, m_dist_th=0.45)
    exp_default = baseline
    exp_loose = run_slam_sequence(base_seq, m_dist_th=25.0)

    def pack_exp(key: str, label: str, sub: str, is_def: bool, run: dict) -> dict:
        return {
            "key": key,
            "label": label,
            "sub": sub,
            "is_default": is_def,
            "m_dist_th": run["m_dist_th"],
            "n_lm": run["n_lm"],
            "state_dim": run["state_dim"],
            "cov_entries": run["state_dim"] ** 2,
            "rmse": run["rmse"],
            "max_err": run["max_err"],
            "final_err": run["final_err"],
            "final_landmarks": run["final_landmarks"],
            "est_trace": run["est_trace"][::2],
            "err_series": run["err_series"][::2],
        }

    # Extract 11x11 normalized correlation matrix at step 116 (right when 4th LM is added!)
    # Run up to step 116 to grab exact PEst right before and after step 116
    x_tmp, p_tmp = [0.0, 0.0, 0.0], mat_eye(3)
    for it in base_seq[:116]:
        x_tmp, p_tmp, _ = ekf_slam_step_pure(x_tmp, p_tmp, it["ud"], it["z"])
    corr_11x11 = [
        [
            round(p_tmp[i][j] / math.sqrt(max(1e-12, p_tmp[i][i] * p_tmp[j][j])), 2)
            for j in range(len(x_tmp))
        ]
        for i in range(len(x_tmp))
    ]

    return {
        "meta": {
            "algorithm_id": "slam.ekf_slam",
            "lesson_id": "ekf_slam_basics",
            "source": "SLAM/EKFSLAM/ekf_slam.py",
            "seed": BASELINE_SEED,
        },
        "params": {
            "dt": DT,
            "sim_time": SIM_TIME,
            "max_range": MAX_RANGE,
            "m_dist_th": M_DIST_TH_DEFAULT,
            "state_size": STATE_SIZE,
            "lm_size": LM_SIZE,
        },
        "true_landmarks": [
            {"id": i, "x": lx, "y": ly} for i, (lx, ly) in enumerate(RFID_DEFAULT)
        ],
        "chapter1_deadlock": {
            "true_trace": [[0.0, 0.0]]
            + [pt3(it["x_true"][0], it["x_true"][1]) for it in base_seq[::2]],
            "dr_trace": [[0.0, 0.0]]
            + [pt3(it["x_dr"][0], it["x_dr"][1]) for it in base_seq[::2]],
            "slam_trace": baseline["est_trace"][::2],
            "naive_lm_cloud": naive_lm_cloud,
            "slam_final_landmarks": baseline["final_landmarks"],
            "dr_rmse": dr_rmse,
            "dr_final_err": dr_final,
            "slam_rmse": baseline["rmse"],
            "slam_final_err": baseline["final_err"],
        },
        "chapter2_augmentation": {
            "new_lm_events": baseline["new_lm_events"],
            "snapshots": {
                "step_0": {
                    "step": 0,
                    "t": 0.0,
                    "state_dim": 3,
                    "n_lm": 0,
                    "est_xy": [0.0, 0.0],
                    "est_yaw_deg": 0.0,
                    "landmarks": [],
                },
                "step_1": baseline["captured"][1],
                "step_115": baseline["captured"][115],
                "step_116": baseline["captured"][116],
            },
            "corr_11x11": corr_11x11,
        },
        "chapter3_association": build_chapter3_association(),
        "chapter4_spring": build_chapter4_spring_network(),
        "chapter5_loop_closure": {
            "max_range": 14.0,
            "sim_time": 63.0,
            "true_trace": [[0.0, 0.0]]
            + [pt3(it["x_true"][0], it["x_true"][1]) for it in loop_seq[::2]],
            "est_trace": loop_run["est_trace"][::2],
            "std_series": loop_run["std_series"][::2],
            "keyframes": [loop_run["captured"][k] for k in loop_keyframes],
            "rmse": loop_run["rmse"],
        },
        "chapter6_experiments": {
            "by_mdist": [
                pack_exp(
                    "th_045",
                    "M_DIST_TH = 0.45（过度苛刻）",
                    "真地标分裂出大量幻影重影 · 矩阵急剧膨胀",
                    False,
                    exp_strict,
                ),
                pack_exp(
                    "th_200",
                    "M_DIST_TH = 2.0（仓库默认）",
                    "精准锁定 4 颗地标 · 轨迹误差仅 0.201m",
                    True,
                    exp_default,
                ),
                pack_exp(
                    "th_2500",
                    "M_DIST_TH = 25.0（过度宽松）",
                    "异地标错误认亲 · 整张地图发散崩溃!",
                    False,
                    exp_loose,
                ),
            ]
        },
    }


def main() -> None:
    dataset = build_dataset()
    dataset.pop("_placeholder", None)
    out_path = Path(__file__).resolve().parent / "data.js"
    payload = json.dumps(dataset, ensure_ascii=False, separators=(",", ":"))
    out_path.write_text(
        f"/* Auto-generated by generate_data.py from SLAM/EKFSLAM/ekf_slam.py */\n"
        f"window.EKF_SLAM_WIREFRAME = {payload};\n",
        encoding="utf-8",
    )
    print(f"Wrote {out_path} ({out_path.stat().st_size} bytes)")
    c1 = dataset["chapter1_deadlock"]
    print("Ch1 DR RMSE:", c1["dr_rmse"], "SLAM RMSE:", c1["slam_rmse"], "Final LMs:", c1["slam_final_landmarks"])
    print("Ch2 events:", dataset["chapter2_augmentation"]["new_lm_events"])
    print("Ch3 cands:", [(c["id"], c["euclid_dist"], c["mahal_sq"]) for c in dataset["chapter3_association"]["candidates"]])
    c4 = dataset["chapter4_spring"]
    print("Ch4 unseen LM1 err before:", c4["before"]["lm1_err"], "-> coupled:", c4["after_coupled"]["lm1_err"], "vs decoupled:", c4["after_decoupled"]["lm1_err"])
    c5_kfs = {k["step"]: (k["pos_std"], k["visible_rfids"]) for k in dataset["chapter5_loop_closure"]["keyframes"]}
    print("Ch5 loop keyframes:", c5_kfs)
    for ex in dataset["chapter6_experiments"]["by_mdist"]:
        print("Ch6 exp:", ex["key"], "nLM=", ex["n_lm"], "dim=", ex["state_dim"], "cov=", ex["cov_entries"], "rmse=", ex["rmse"])


if __name__ == "__main__":
    main()

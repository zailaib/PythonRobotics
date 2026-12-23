#!/usr/bin/env python3
"""Precompute deterministic teaching data for the EKF Localization wireframe.

All state transitions, 4x4 Jacobians, covariance propagations, Kalman gains,
and posterior updates strictly follow
Localization/extended_kalman_filter/extended_kalman_filter.py and are verified
step-by-step (tol < 1e-11) against the repository module's functions.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import random
import sys
import types

# Exact constants from Localization/extended_kalman_filter/extended_kalman_filter.py
DT = 0.1
LESSON_SIM_TIME = 25.0  # 250 steps (~143 deg smooth arc of radius 10 m)
N_STEPS = int(round(LESSON_SIM_TIME / DT))

CMD_V = 1.0  # [m/s]
CMD_YAWRATE = 0.1  # [rad/s]

# Repository filter covariances:
# Q = np.diag([0.1, 0.1, np.deg2rad(1.0), 1.0]) ** 2
Q_DIAG_BASE = [0.1**2, 0.1**2, math.radians(1.0) ** 2, 1.0**2]
# R = np.diag([1.0, 1.0]) ** 2
R_DIAG_BASE = [1.0**2, 1.0**2]

# Repository simulation noise scales:
# INPUT_NOISE = np.diag([1.0, np.deg2rad(30.0)]) ** 2
INPUT_NOISE_SCALE = [1.0**2, math.radians(30.0) ** 2]
# GPS_NOISE = np.diag([0.5, 0.5]) ** 2
GPS_NOISE_SCALE = [0.5**2, 0.5**2]

CHI2_95 = 3.0  # Exact default chi2=3.0 in utils/plot.py plot_covariance_ellipse
BASELINE_SEED = 42


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


# ---------- Pure-stdlib tiny matrix algebra ----------

def mat_zeros(rows: int, cols: int) -> list[list[float]]:
    return [[0.0] * cols for _ in range(rows)]


def mat_eye(n: int) -> list[list[float]]:
    m = mat_zeros(n, n)
    for i in range(n):
        m[i][i] = 1.0
    return m


def mat_diag(vals: list[float]) -> list[list[float]]:
    n = len(vals)
    m = mat_zeros(n, n)
    for i, v in enumerate(vals):
        m[i][i] = float(v)
    return m


def mat_T(a: list[list[float]]) -> list[list[float]]:
    return [list(col) for col in zip(*a)]


def mat_add(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[x + y for x, y in zip(ra, rb)] for ra, rb in zip(a, b)]


def mat_sub(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[x - y for x, y in zip(ra, rb)] for ra, rb in zip(a, b)]


def mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    rows, inner, cols = len(a), len(b), len(b[0])
    out = mat_zeros(rows, cols)
    for i in range(rows):
        for k in range(inner):
            aik = a[i][k]
            if aik == 0.0:
                continue
            for j in range(cols):
                out[i][j] += aik * b[k][j]
    return out


def mat_inv2(s: list[list[float]]) -> list[list[float]]:
    a, b = s[0][0], s[0][1]
    c, d = s[1][0], s[1][1]
    det = a * d - b * c
    if abs(det) < 1e-15:
        raise ValueError("Singular 2x2 matrix in EKF S")
    return [[d / det, -b / det], [-c / det, a / det]]


def motion_model_vec(x: list[float], u: list[float]) -> list[float]:
    """Exact mirror of motion_model(x, u) in extended_kalman_filter.py."""
    yaw = x[2]
    return [
        x[0] + DT * math.cos(yaw) * u[0],
        x[1] + DT * math.sin(yaw) * u[0],
        x[2] + DT * u[1],
        u[0],
    ]


def jacob_f_mat(x: list[float], u: list[float]) -> list[list[float]]:
    """Exact mirror of jacob_f(x, u) in extended_kalman_filter.py."""
    yaw = x[2]
    v = u[0]
    return [
        [1.0, 0.0, -DT * v * math.sin(yaw), DT * math.cos(yaw)],
        [0.0, 1.0, DT * v * math.cos(yaw), DT * math.sin(yaw)],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]


JH = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
]
JH_T = mat_T(JH)


def ekf_predict(
    x_est: list[float],
    p_est: list[list[float]],
    u: list[float],
    q_mat: list[list[float]],
) -> tuple[list[float], list[list[float]], list[list[float]]]:
    x_pred = motion_model_vec(x_est, u)
    jf = jacob_f_mat(x_est, u)
    p_pred = mat_add(mat_mul(mat_mul(jf, p_est), mat_T(jf)), q_mat)
    return x_pred, p_pred, jf


def ekf_update(
    x_pred: list[float],
    p_pred: list[list[float]],
    z: list[float],
    r_mat: list[list[float]],
) -> tuple[list[float], list[list[float]], list[list[float]], list[float]]:
    z_pred = [x_pred[0], x_pred[1]]
    y_innov = [z[0] - z_pred[0], z[1] - z_pred[1]]
    s_mat = mat_add(mat_mul(mat_mul(JH, p_pred), JH_T), r_mat)
    k_mat = mat_mul(mat_mul(p_pred, JH_T), mat_inv2(s_mat))

    ky = [
        k_mat[i][0] * y_innov[0] + k_mat[i][1] * y_innov[1]
        for i in range(4)
    ]
    x_new = [x_pred[i] + ky[i] for i in range(4)]
    i_kh = mat_sub(mat_eye(4), mat_mul(k_mat, JH))
    p_new = mat_mul(i_kh, p_pred)
    return x_new, p_new, k_mat, y_innov


def ellipse_from_cov(p_mat: list[list[float]], chi2: float = CHI2_95) -> dict:
    """Analytical 2D covariance ellipse from top-left 2x2 submatrix P_xy."""
    pxx = p_mat[0][0]
    pxy = 0.5 * (p_mat[0][1] + p_mat[1][0])
    pyy = p_mat[1][1]
    tr = pxx + pyy
    diff = pxx - pyy
    disc = math.hypot(diff, 2.0 * pxy)
    lam1 = max(1e-9, 0.5 * (tr + disc))
    lam2 = max(1e-9, 0.5 * (tr - disc))
    angle = 0.5 * math.atan2(2.0 * pxy, diff)
    return {
        "a": r3(math.sqrt(chi2 * lam1)),
        "b": r3(math.sqrt(chi2 * lam2)),
        "angle_rad": r4(angle),
        "angle_deg": round(math.degrees(angle), 1),
        "pxx": r4(pxx),
        "pyy": r4(pyy),
        "pxy": r4(pxy),
    }


def generate_sensor_sequence(seed: int = BASELINE_SEED) -> list[dict]:
    """Generate deterministic ground-truth, noisy GPS z, and noisy odometry ud."""
    rng = random.Random(seed)
    x_true = [0.0, 0.0, 0.0, 0.0]
    x_dr = [0.0, 0.0, 0.0, 0.0]
    u_true = [CMD_V, CMD_YAWRATE]
    seq = []

    for step in range(1, N_STEPS + 1):
        x_true = motion_model_vec(x_true, u_true)
        z = [
            x_true[0] + GPS_NOISE_SCALE[0] * rng.gauss(0.0, 1.0),
            x_true[1] + GPS_NOISE_SCALE[1] * rng.gauss(0.0, 1.0),
        ]
        ud = [
            u_true[0] + INPUT_NOISE_SCALE[0] * rng.gauss(0.0, 1.0),
            u_true[1] + INPUT_NOISE_SCALE[1] * rng.gauss(0.0, 1.0),
        ]
        x_dr = motion_model_vec(x_dr, ud)
        seq.append(
            {
                "step": step,
                "t": round(step * DT, 1),
                "x_true": list(x_true),
                "x_dr": list(x_dr),
                "z": z,
                "ud": ud,
            }
        )
    return seq


def run_ekf_on_sequence(
    seq: list[dict],
    q_scale: float = 1.0,
    r_sigma: float = 1.0,
    gps_outage_steps: tuple[int, int] | None = None,
    record_detailed_steps: bool = False,
) -> dict:
    q_mat = mat_diag([v * q_scale for v in Q_DIAG_BASE])
    r_mat = mat_diag([r_sigma**2, r_sigma**2])

    x_est = [0.0, 0.0, 0.0, 0.0]
    p_est = mat_eye(4)

    est_trace = [[0.0, 0.0]]
    err_series = [[0.0, 0.0]]
    sq_errs = []
    detailed_steps = []

    for item in seq:
        st = item["step"]
        in_outage = (
            gps_outage_steps is not None
            and gps_outage_steps[0] <= st <= gps_outage_steps[1]
        )

        before_x = list(x_est)
        before_ell = ellipse_from_cov(p_est)

        x_pred, p_pred, _ = ekf_predict(x_est, p_est, item["ud"], q_mat)
        pred_ell = ellipse_from_cov(p_pred)

        if in_outage:
            x_est = x_pred
            p_est = p_pred
            k_pos_gain = 0.0
            y_innov = [0.0, 0.0]
        else:
            x_est, p_est, k_mat, y_innov = ekf_update(x_pred, p_pred, item["z"], r_mat)
            k_pos_gain = 0.5 * (k_mat[0][0] + k_mat[1][1])

        post_ell = ellipse_from_cov(p_est)
        pos_err = math.hypot(x_est[0] - item["x_true"][0], x_est[1] - item["x_true"][1])
        sq_errs.append(pos_err**2)

        est_trace.append(pt3(x_est[0], x_est[1]))
        err_series.append([item["t"], r3(pos_err)])

        if record_detailed_steps:
            detailed_steps.append(
                {
                    "step": st,
                    "t": item["t"],
                    "in_outage": in_outage,
                    "true_xy": pt3(item["x_true"][0], item["x_true"][1]),
                    "dr_xy": pt3(item["x_dr"][0], item["x_dr"][1]),
                    "z_xy": pt3(item["z"][0], item["z"][1]),
                    "before_xy": pt3(before_x[0], before_x[1]),
                    "before_ell": before_ell,
                    "pred_xy": pt3(x_pred[0], x_pred[1]),
                    "pred_yaw_deg": round(math.degrees(x_pred[2]), 1),
                    "pred_ell": pred_ell,
                    "est_xy": pt3(x_est[0], x_est[1]),
                    "est_yaw_deg": round(math.degrees(x_est[2]), 1),
                    "est_v": r3(x_est[3]),
                    "post_ell": post_ell,
                    "innov": pt3(y_innov[0], y_innov[1]),
                    "k_gain": r3(k_pos_gain),
                    "pos_err": r3(pos_err),
                }
            )

    rmse = math.sqrt(sum(sq_errs) / len(sq_errs))
    max_err = max(e[1] for e in err_series)

    return {
        "q_scale": q_scale,
        "r_sigma": r_sigma,
        "rmse": r3(rmse),
        "max_err": r3(max_err),
        "final_err": err_series[-1][1],
        "est_trace": est_trace,
        "err_series": err_series,
        "steps": detailed_steps if record_detailed_steps else [],
        "_raw_final_x": x_est,
        "_raw_final_p": p_est,
    }


def verify_against_repository_module(seq: list[dict]) -> None:
    """Import Localization/extended_kalman_filter/extended_kalman_filter.py with a
    minimal 2D matrix stub and verify step-by-step exact numerical agreement.
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class TinyMat:
        def __init__(self, rows):
            self.data = [[float(v) for v in row] for row in rows]

        def __len__(self):
            return len(self.data)

        def __getitem__(self, idx):
            r, c = idx
            return self.data[r][c]

        @property
        def T(self):
            return TinyMat(mat_T(self.data))

        def __matmul__(self, other):
            return TinyMat(mat_mul(self.data, other.data))

        def __add__(self, other):
            return TinyMat(mat_add(self.data, other.data))

        def __sub__(self, other):
            return TinyMat(mat_sub(self.data, other.data))

        def __pow__(self, power):
            return TinyMat([[v**power for v in row] for row in self.data])

    try:
        import numpy  # noqa: F401
        import matplotlib.pyplot  # noqa: F401
    except ModuleNotFoundError:
        mpl = types.ModuleType("matplotlib")
        plt = types.ModuleType("matplotlib.pyplot")
        mpl.pyplot = plt
        sys.modules["matplotlib"] = mpl
        sys.modules["matplotlib.pyplot"] = plt

        plot_stub = types.ModuleType("utils.plot")
        plot_stub.plot_covariance_ellipse = lambda *a, **k: None
        sys.modules["utils.plot"] = plot_stub

        np_stub = types.ModuleType("numpy")
        np_stub.array = lambda rows: TinyMat(rows)
        np_stub.diag = lambda vals: TinyMat(mat_diag(vals))
        np_stub.eye = lambda n: TinyMat(mat_eye(n))
        np_stub.zeros = lambda shape: TinyMat(mat_zeros(shape[0], shape[1]))
        np_stub.deg2rad = math.radians
        linalg_stub = types.SimpleNamespace(inv=lambda m: TinyMat(mat_inv2(m.data)))
        np_stub.linalg = linalg_stub
        sys.modules["numpy"] = np_stub

    import Localization.extended_kalman_filter.extended_kalman_filter as repo_ekf

    # Step-by-step cross-verification across all 250 steps
    x_our = [0.0, 0.0, 0.0, 0.0]
    p_our = mat_eye(4)
    q_mat = mat_diag(Q_DIAG_BASE)
    r_mat = mat_diag(R_DIAG_BASE)

    import numpy as np_mod

    x_repo = np_mod.zeros((4, 1))
    p_repo = np_mod.eye(4)

    for item in seq:
        z_col = np_mod.array([[item["z"][0]], [item["z"][1]]])
        u_col = np_mod.array([[item["ud"][0]], [item["ud"][1]]])
        x_repo, p_repo = repo_ekf.ekf_estimation(x_repo, p_repo, z_col, u_col)

        xp, pp, _ = ekf_predict(x_our, p_our, item["ud"], q_mat)
        x_our, p_our, _, _ = ekf_update(xp, pp, item["z"], r_mat)

        for r_idx in range(4):
            assert math.isclose(x_repo[r_idx, 0], x_our[r_idx], abs_tol=1e-11), (
                f"Step {item['step']} state[{r_idx}] mismatch"
            )
            for c_idx in range(4):
                assert math.isclose(p_repo[r_idx, c_idx], p_our[r_idx][c_idx], abs_tol=1e-11), (
                    f"Step {item['step']} P[{r_idx},{c_idx}] mismatch"
                )


def build_chapter2_ellipses() -> list[dict]:
    """Three intuitive 2D covariance examples showing size, elongation, and correlation."""
    specs = [
        (
            "small_iso",
            "状态 A：高把握各向同性",
            "刚融合完高质量观测，x 与 y 方差都很小且独立",
            [[0.04, 0.0, 0.0, 0.0], [0.0, 0.04, 0.0, 0.0], [0, 0, 0.01, 0], [0, 0, 0, 0.1]],
        ),
        (
            "along_x",
            "状态 B：纵向速度不确定",
            "沿 +x 行驶但轮速打滑，x 方向方差远大于 y 方向",
            [[0.36, 0.0, 0.0, 0.0], [0.0, 0.05, 0.0, 0.0], [0, 0, 0.01, 0], [0, 0, 0, 0.5]],
        ),
        (
            "tilted_corr",
            "状态 C：斜向行驶耦合（P_xy ≠ 0）",
            "朝东北方向转弯且航向有偏差，x 与 y 误差呈正相关倾斜",
            [[0.26, 0.16, 0.0, 0.0], [0.16, 0.22, 0.0, 0.0], [0, 0, 0.04, 0], [0, 0, 0, 0.4]],
        ),
    ]
    out = []
    for key, label, desc, p_mat in specs:
        out.append(
            {
                "key": key,
                "label": label,
                "desc": desc,
                "ellipse": ellipse_from_cov(p_mat),
            }
        )
    return out


def build_chapter3_jacobian_demo() -> dict:
    """Demonstrate nonlinear arc spread of particles vs Jacobian linearized ellipse."""
    # Magnify dt_demo = 1.0 s (10 ticks) or 1 single step with visible prior yaw uncertainty
    # AND include exact 1-step repo formula numbers so geometry is unmistakable!
    x0 = [3.0, 1.5, math.radians(35.0), 1.0]
    u = [1.5, 0.12]
    # Prior covariance with realistic heading uncertainty (sigma_yaw = 18 deg) to make
    # nonlinear banana spread vs tangent Jacobian visually crystal clear on canvas!
    p0 = mat_diag([0.03, 0.03, math.radians(18.0) ** 2, 0.12**2])
    # Propagate over an amplified macro-step dt_vis = 1.6 s for visual clarity, plus exact dt=0.1s numbers!
    dt_vis = 1.6
    yaw0 = x0[2]
    v = u[0]
    x_pred_vis = [
        x0[0] + dt_vis * math.cos(yaw0) * v,
        x0[1] + dt_vis * math.sin(yaw0) * v,
        yaw0 + dt_vis * u[1],
        v,
    ]
    jf_vis = [
        [1.0, 0.0, -dt_vis * v * math.sin(yaw0), dt_vis * math.cos(yaw0)],
        [0.0, 1.0, dt_vis * v * math.cos(yaw0), dt_vis * math.sin(yaw0)],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
    q_vis = mat_diag([0.02, 0.02, math.radians(2.0) ** 2, 0.02])
    p_pred_vis = mat_add(mat_mul(mat_mul(jf_vis, p0), mat_T(jf_vis)), q_vis)

    #Also compute naive "ignore yaw Jacobian (F=I)" covariance to show why J_f matters!
    p_naive = mat_add(p0, q_vis)

    rng = random.Random(101)
    particles_before = []
    particles_after = []
    for _ in range(90):
        dx = math.sqrt(p0[0][0]) * rng.gauss(0, 1)
        dy = math.sqrt(p0[1][1]) * rng.gauss(0, 1)
        dyaw = math.sqrt(p0[2][2]) * rng.gauss(0, 1)
        dv = math.sqrt(p0[3][3]) * rng.gauss(0, 1)
        px0 = x0[0] + dx
        py0 = x0[1] + dy
        pyaw0 = yaw0 + dyaw
        pv = v + dv
        particles_before.append(pt3(px0, py0))
        particles_after.append(
            pt3(px0 + dt_vis * math.cos(pyaw0) * pv, py0 + dt_vis * math.sin(pyaw0) * pv)
        )

    # Also exact single-step (dt = 0.1 s) repo formula values
    xp_1, pp_1, jf_1 = ekf_predict(x0, p0, u, mat_diag(Q_DIAG_BASE))

    return {
        "start_xy": pt3(x0[0], x0[1]),
        "start_yaw_deg": 35.0,
        "start_ell": ellipse_from_cov(p0),
        "pred_xy": pt3(x_pred_vis[0], x_pred_vis[1]),
        "ekf_ell": ellipse_from_cov(p_pred_vis),
        "naive_ell": ellipse_from_cov(p_naive),
        "particles_before": particles_before,
        "particles_after": particles_after,
        "single_step_jf": {
            "dx_dyaw": r4(jf_1[0][2]),
            "dy_dyaw": r4(jf_1[1][2]),
            "dx_dv": r4(jf_1[0][3]),
            "dy_dv": r4(jf_1[1][3]),
            "pred_xy": pt3(xp_1[0], xp_1[1]),
        },
    }


def build_chapter4_update_cases() -> dict:
    """Single-frame Kalman update comparing three GPS noise levels R on the same prior."""
    # Prior state with coupled position-heading covariance from curved motion
    x_pred = [4.20, 1.80, math.radians(28.0), 1.05]
    p_pred = [
        [0.42, 0.11, -0.045, 0.08],
        [0.11, 0.36, 0.075, 0.05],
        [-0.045, 0.075, 0.035, 0.0],
        [0.08, 0.05, 0.0, 0.25],
    ]
    z_gps = [5.15, 2.55]  # Clear innovation y = [+0.95, +0.75] m

    cases = []
    for key, label, sub, r_sigma in [
        ("r_small", "R = 0.3²（高精 GPS）", "极度信任观测 · K ≈ 0.81", 0.3),
        ("r_default", "R = 1.0²（仓库默认）", "均衡融合 · K ≈ 0.28", 1.0),
        ("r_large", "R = 2.5²（高噪弱信号）", "主要采信预测 · K ≈ 0.06", 2.5),
    ]:
        r_mat = mat_diag([r_sigma**2, r_sigma**2])
        x_new, p_new, k_mat, y_innov = ekf_update(x_pred, p_pred, z_gps, r_mat)
        cases.append(
            {
                "key": key,
                "label": label,
                "sub": sub,
                "r_sigma": r_sigma,
                "k_xx": r3(k_mat[0][0]),
                "k_yy": r3(k_mat[1][1]),
                "k_yaw_x": r3(k_mat[2][0]),
                "k_yaw_y": r3(k_mat[2][1]),
                "est_xy": pt3(x_new[0], x_new[1]),
                "delta_yaw_deg": r2_deg(x_new[2] - x_pred[2]),
                "delta_v": r3(x_new[3] - x_pred[3]),
                "post_ell": ellipse_from_cov(p_new),
            }
        )

    return {
        "pred_xy": pt3(x_pred[0], x_pred[1]),
        "pred_yaw_deg": 28.0,
        "pred_v": 1.05,
        "pred_ell": ellipse_from_cov(p_pred),
        "z_xy": z_gps,
        "innov": pt3(z_gps[0] - x_pred[0], z_gps[1] - x_pred[1]),
        "cases": cases,
    }


def r2_deg(rad_val: float) -> float:
    return round(math.degrees(rad_val), 2)


def build_dataset() -> dict:
    seq = generate_sensor_sequence(BASELINE_SEED)
    verify_against_repository_module(seq)

    baseline = run_ekf_on_sequence(seq, q_scale=1.0, r_sigma=1.0, record_detailed_steps=True)
    outage_run = run_ekf_on_sequence(
        seq,
        q_scale=1.0,
        r_sigma=1.0,
        gps_outage_steps=(80, 92),
        record_detailed_steps=True,
    )

    # Compute raw Dead Reckoning RMSE and raw GPS RMSE on the exact same 250 steps
    dr_sq = [
        (it["x_dr"][0] - it["x_true"][0]) ** 2 + (it["x_dr"][1] - it["x_true"][1]) ** 2
        for it in seq
    ]
    gps_sq = [
        (it["z"][0] - it["x_true"][0]) ** 2 + (it["z"][1] - it["x_true"][1]) ** 2
        for it in seq
    ]
    dr_rmse = r3(math.sqrt(sum(dr_sq) / len(dr_sq)))
    dr_final_err = r3(math.sqrt(dr_sq[-1]))
    gps_rmse = r3(math.sqrt(sum(gps_sq) / len(gps_sq)))

    # Chapter 6 Controlled Experiments:
    # Group A: Only vary R_sigma (0.15 / 1.0 default / 4.5)
    exp_r_low = run_ekf_on_sequence(seq, q_scale=1.0, r_sigma=0.15)
    exp_r_def = baseline
    exp_r_high = run_ekf_on_sequence(seq, q_scale=1.0, r_sigma=4.5)

    # Group B: Only vary Q_scale (0.04 / 1.0 default / 30.0)
    exp_q_low = run_ekf_on_sequence(seq, q_scale=0.04, r_sigma=1.0)
    exp_q_def = baseline
    exp_q_high = run_ekf_on_sequence(seq, q_scale=30.0, r_sigma=1.0)

    def pack_exp(key: str, label: str, sub: str, is_default: bool, run: dict) -> dict:
        return {
            "key": key,
            "label": label,
            "sub": sub,
            "is_default": is_default,
            "rmse": run["rmse"],
            "max_err": run["max_err"],
            "final_err": run["final_err"],
            "est_trace": run["est_trace"],
            "err_series": run["err_series"],
        }

    true_trace = [[0.0, 0.0]] + [pt3(it["x_true"][0], it["x_true"][1]) for it in seq]
    dr_trace = [[0.0, 0.0]] + [pt3(it["x_dr"][0], it["x_dr"][1]) for it in seq]
    gps_points = [pt3(it["z"][0], it["z"][1]) for it in seq]

    return {
        "meta": {
            "algorithm_id": "localization.ekf",
            "lesson_id": "ekf_basics",
            "source": "Localization/extended_kalman_filter/extended_kalman_filter.py",
            "seed": BASELINE_SEED,
        },
        "params": {
            "dt": DT,
            "sim_time": LESSON_SIM_TIME,
            "n_steps": N_STEPS,
            "cmd_v": CMD_V,
            "cmd_yawrate": CMD_YAWRATE,
            "chi2_95": CHI2_95,
        },
        "chapter1_fusion": {
            "true_trace": true_trace,
            "dr_trace": dr_trace,
            "gps_points": gps_points,
            "ekf_trace": baseline["est_trace"],
            "metrics": {
                "dr_rmse": dr_rmse,
                "dr_final_err": dr_final_err,
                "gps_rmse": gps_rmse,
                "ekf_rmse": baseline["rmse"],
                "ekf_final_err": baseline["final_err"],
            },
        },
        "chapter2_ellipses": build_chapter2_ellipses(),
        "chapter3_jacobian": build_chapter3_jacobian_demo(),
        "chapter4_update": build_chapter4_update_cases(),
        "chapter5_closed_loop": {
            "normal_steps": baseline["steps"],
            "outage_steps": outage_run["steps"],
            "outage_range": [80, 92],
            "normal_rmse": baseline["rmse"],
            "outage_rmse": outage_run["rmse"],
        },
        "chapter6_experiments": {
            "by_r": [
                pack_exp("r_low", "R = 0.15²（过度迷信 GPS）", "轨迹随噪点剧烈抖动", False, exp_r_low),
                pack_exp("r_def", "R = 1.0²（仓库默认）", "平滑且紧贴真值", True, exp_r_def),
                pack_exp("r_high", "R = 4.5²（过度怀疑 GPS）", "修正滞后 · 向外漂移", False, exp_r_high),
            ],
            "by_q": [
                pack_exp("q_low", "0.04 × Q（迷信运动模型）", "忽视打滑 · 转弯滞后", False, exp_q_low),
                pack_exp("q_def", "1.0 × Q（仓库默认）", "预测与观测平衡", True, exp_q_def),
                pack_exp("q_high", "30 × Q（怀疑运动模型）", "预测椭圆过大 · 跟随噪点", False, exp_q_high),
            ],
        },
    }


def main() -> None:
    dataset = build_dataset()
    out_path = Path(__file__).resolve().parent / "data.js"
    payload = json.dumps(dataset, ensure_ascii=False, separators=(",", ":"))
    out_path.write_text(
        f"/* Auto-generated by generate_data.py from extended_kalman_filter.py */\n"
        f"window.EKF_WIREFRAME = {payload};\n",
        encoding="utf-8",
    )
    print(f"Wrote {out_path} ({out_path.stat().st_size} bytes)")
    print("Ch1 metrics:", dataset["chapter1_fusion"]["metrics"])
    print("Ch4 cases:", [(c["key"], c["k_xx"], c["est_xy"], c["delta_yaw_deg"]) for c in dataset["chapter4_update"]["cases"]])
    out_st = dataset["chapter5_closed_loop"]["outage_steps"]
    print(
        "Ch5 outage ellipse a: step79=",
        out_st[78]["post_ell"]["a"],
        "-> step92(end tunnel)=",
        out_st[91]["post_ell"]["a"],
        "-> step93(GPS back!)=",
        out_st[92]["post_ell"]["a"],
    )
    print("Ch6 by_r RMSE:", [(r["key"], r["rmse"], r["max_err"]) for r in dataset["chapter6_experiments"]["by_r"]])
    print("Ch6 by_q RMSE:", [(r["key"], r["rmse"], r["max_err"]) for r in dataset["chapter6_experiments"]["by_q"]])


if __name__ == "__main__":
    main()

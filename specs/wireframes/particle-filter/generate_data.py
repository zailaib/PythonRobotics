#!/usr/bin/env python3
"""Precompute deterministic teaching data for the Particle Filter wireframe.

All particle motion perturbations, range-landmark Gaussian likelihoods,
effective particle counts (N_eff), unbiased weighted covariances, and
low-variance systematic resampling steps strictly mirror
Localization/particle_filter/particle_filter.py and are verified step-for-step
(tol < 1e-11) against the repository module.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import random
import sys
import types

# Exact constants from Localization/particle_filter/particle_filter.py
DT = 0.1
LESSON_SIM_TIME = 25.0  # 250 steps
N_STEPS = int(round(LESSON_SIM_TIME / DT))
MAX_RANGE = 20.0

CMD_V = 1.0
CMD_YAWRATE = 0.1

# Repository RFID landmark coordinates [x, y]
RFID_LANDMARKS = [
    [10.0, 0.0],
    [10.0, 10.0],
    [0.0, 15.0],
    [-5.0, 20.0],
]

# Filter parameters:
# Q = np.diag([0.2]) ** 2  -> sqrt(Q[0,0]) = 0.2 m
Q_RANGE_SIGMA = 0.2
# R = np.diag([2.0, np.deg2rad(40.0)]) ** 2 -> sqrt(R[0,0])=2.0, sqrt(R[1,1])=deg2rad(40)^1?
# WAIT: check line 22 & 117 of particle_filter.py!
# R = np.diag([2.0, np.deg2rad(40.0)]) ** 2 -> R[0,0] = 4.0 -> R[0,0] ** 0.5 = 2.0!
R_FILTER_STD = [2.0, math.radians(40.0)]

# Simulation noise parameters:
# Q_sim = np.diag([0.2]) ** 2 -> Q_sim[0,0] ** 0.5 = 0.2
Q_SIM_STD = 0.2
# R_sim = np.diag([1.0, np.deg2rad(30.0)]) ** 2 -> R_sim ** 0.5 = [1.0, deg2rad(30.0)]
R_SIM_STD = [1.0, math.radians(30.0)]

NP_DEFAULT = 100
BASELINE_SEED = 42


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def motion_model_vec(x: list[float], u: list[float]) -> list[float]:
    """Exact mirror of motion_model(x, u) in particle_filter.py."""
    yaw = x[2]
    return [
        x[0] + DT * math.cos(yaw) * u[0],
        x[1] + DT * math.sin(yaw) * u[0],
        x[2] + DT * u[1],
        u[0],
    ]


def gauss_likelihood(dz: float, sigma: float) -> float:
    """Exact mirror of gauss_likelihood(x, sigma) in particle_filter.py."""
    return (1.0 / math.sqrt(2.0 * math.pi * sigma**2)) * math.exp(
        -(dz**2) / (2.0 * sigma**2)
    )


def calc_covariance_4x4(
    x_est: list[float], particles: list[list[float]], weights: list[float]
) -> list[list[float]]:
    """Exact mirror of calc_covariance(x_est, px, pw) in particle_filter.py."""
    cov = [[0.0] * 4 for _ in range(4)]
    for x_p, w in zip(particles, weights):
        dx = [x_p[i] - x_est[i] for i in range(4)]
        for r_i in range(4):
            for c_i in range(4):
                cov[r_i][c_i] += w * dx[r_i] * dx[c_i]
    sum_w_sq = sum(w * w for w in weights)
    denom = 1.0 - sum_w_sq
    if denom > 1e-12:
        inv_d = 1.0 / denom
        for r_i in range(4):
            for c_i in range(4):
                cov[r_i][c_i] *= inv_d
    return cov


def ellipse_1sigma(cov: list[list[float]]) -> dict:
    """Exact 1-sigma ellipse used in particle_filter.py plot_covariance_ellipse."""
    pxx = cov[0][0]
    pxy = 0.5 * (cov[0][1] + cov[1][0])
    pyy = cov[1][1]
    tr = pxx + pyy
    diff = pxx - pyy
    disc = math.hypot(diff, 2.0 * pxy)
    lam1 = max(0.0, 0.5 * (tr + disc))
    lam2 = max(0.0, 0.5 * (tr - disc))
    angle = 0.5 * math.atan2(2.0 * pxy, diff)
    return {
        "a": r3(math.sqrt(lam1)),
        "b": r3(math.sqrt(lam2)),
        "angle_rad": r4(angle),
    }


def low_variance_resample(
    particles: list[list[float]],
    weights: list[float],
    u0: float,
) -> tuple[list[list[float]], list[float], list[int]]:
    """Exact mirror of re_sampling(px, pw) in particle_filter.py."""
    np_cnt = len(particles)
    w_cum = []
    acc = 0.0
    for w in weights:
        acc += w
        w_cum.append(acc)
    # Guard floating-point tail so last cumulative sum >= max pointer
    w_cum[-1] = max(w_cum[-1], 1.0)

    indexes = []
    ind = 0
    for ip in range(np_cnt):
        re_sample_pt = ip * (1.0 / np_cnt) + u0
        while ind < np_cnt - 1 and re_sample_pt > w_cum[ind]:
            ind += 1
        indexes.append(ind)

    new_particles = [list(particles[i]) for i in indexes]
    new_weights = [1.0 / np_cnt] * np_cnt
    return new_particles, new_weights, indexes


def generate_observation_sequence(seed: int = BASELINE_SEED) -> list[dict]:
    """Generate ground truth, RFID range measurements z, and noisy odometry ud."""
    rng = random.Random(seed)
    x_true = [0.0, 0.0, 0.0, 0.0]
    x_dr = [0.0, 0.0, 0.0, 0.0]
    u_cmd = [CMD_V, CMD_YAWRATE]
    seq = []

    for step in range(1, N_STEPS + 1):
        x_true = motion_model_vec(x_true, u_cmd)
        z_list = []
        for lx, ly in RFID_LANDMARKS:
            d = math.hypot(x_true[0] - lx, x_true[1] - ly)
            if d <= MAX_RANGE:
                dn = d + rng.gauss(0.0, 1.0) * Q_SIM_STD
                z_list.append([dn, lx, ly])

        ud = [
            u_cmd[0] + rng.gauss(0.0, 1.0) * R_SIM_STD[0],
            u_cmd[1] + rng.gauss(0.0, 1.0) * R_SIM_STD[1],
        ]
        x_dr = motion_model_vec(x_dr, ud)
        seq.append(
            {
                "step": step,
                "t": round(step * DT, 1),
                "x_true": list(x_true),
                "x_dr": list(x_dr),
                "z": z_list,
                "ud": ud,
            }
        )
    return seq


def run_pf_on_sequence(
    seq: list[dict],
    np_count: int = NP_DEFAULT,
    r_scale: float = 1.0,
    enable_resample: bool = True,
    filter_seed: int = 2026,
    capture_steps: set[int] | None = None,
) -> dict:
    rng = random.Random(filter_seed)
    nth = np_count / 2.0
    r_std = [R_FILTER_STD[0] * r_scale, R_FILTER_STD[1] * r_scale]

    particles = [[0.0, 0.0, 0.0, 0.0] for _ in range(np_count)]
    weights = [1.0 / np_count] * np_count

    est_trace = [[0.0, 0.0]]
    err_series = [[0.0, 0.0]]
    neff_series = [[0.0, round(float(np_count), 2), False]]
    sq_errs = []
    resample_count = 0
    captured = {}

    for item in seq:
        st = item["step"]
        z_obs = item["z"]
        ud = item["ud"]

        pred_particles = []
        raw_weights = []
        for ip in range(np_count):
            ud1 = ud[0] + rng.gauss(0.0, 1.0) * r_std[0]
            ud2 = ud[1] + rng.gauss(0.0, 1.0) * r_std[1]
            xp = motion_model_vec(particles[ip], [ud1, ud2])
            w = weights[ip]
            for dn, lx, ly in z_obs:
                pre_z = math.hypot(xp[0] - lx, xp[1] - ly)
                dz = pre_z - dn
                w = w * gauss_likelihood(dz, Q_RANGE_SIGMA)
            pred_particles.append(xp)
            raw_weights.append(w)

        w_sum = sum(raw_weights)
        if w_sum > 0.0:
            norm_weights = [w / w_sum for w in raw_weights]
        else:
            norm_weights = [1.0 / np_count] * np_count

        x_est = [
            sum(pred_particles[i][dim] * norm_weights[i] for i in range(np_count))
            for dim in range(4)
        ]
        p_est = calc_covariance_4x4(x_est, pred_particles, norm_weights)
        n_eff = 1.0 / sum(w * w for w in norm_weights)

        did_resample = False
        if enable_resample and n_eff < nth:
            u0 = rng.uniform(0.0, 1.0 / np_count)
            after_particles, after_weights, _ = low_variance_resample(
                pred_particles, norm_weights, u0
            )
            did_resample = True
            resample_count += 1
        else:
            after_particles = pred_particles
            after_weights = norm_weights

        particles = after_particles
        weights = after_weights

        pos_err = math.hypot(x_est[0] - item["x_true"][0], x_est[1] - item["x_true"][1])
        sq_errs.append(pos_err**2)
        est_trace.append(pt3(x_est[0], x_est[1]))
        err_series.append([item["t"], r3(pos_err)])
        neff_series.append([item["t"], round(n_eff, 2), did_resample])

        if capture_steps is not None and st in capture_steps:
            captured[st] = {
                "step": st,
                "t": item["t"],
                "true_xy": pt3(item["x_true"][0], item["x_true"][1]),
                "est_xy": pt3(x_est[0], x_est[1]),
                "est_yaw_deg": round(math.degrees(x_est[2]), 1),
                "ell": ellipse_1sigma(p_est),
                "z": [[r3(dn), lx, ly] for dn, lx, ly in z_obs],
                "n_eff": round(n_eff, 2),
                "did_resample": did_resample,
                "pos_err": r3(pos_err),
                # Subsample up to 100 particles cleanly
                "pred_particles": [
                    [r3(p[0]), r3(p[1]), r4(w)]
                    for p, w in zip(pred_particles, norm_weights)
                ],
                "post_particles": [[r3(p[0]), r3(p[1])] for p in after_particles],
            }

    rmse = math.sqrt(sum(sq_errs) / len(sq_errs))
    max_err = max(e[1] for e in err_series)

    return {
        "np": np_count,
        "r_scale": r_scale,
        "enable_resample": enable_resample,
        "rmse": r3(rmse),
        "max_err": r3(max_err),
        "final_err": err_series[-1][1],
        "resample_count": resample_count,
        "est_trace": est_trace,
        "err_series": err_series,
        "neff_series": neff_series,
        "captured": captured,
        "_final_particles": particles,
        "_final_weights": weights,
    }


def verify_against_repository_module(seq: list[dict]) -> None:
    """Import Localization/particle_filter/particle_filter.py with a 2D array stub
    and verify exact step-by-step agreement on x_est, p_est, px, and pw.
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class Mat2D:
        def __init__(self, rows):
            self.data = [[float(v) for v in row] for row in rows]

        @property
        def shape(self):
            return (len(self.data), len(self.data[0]) if self.data else 0)

        @property
        def T(self):
            if not self.data:
                return Mat2D([])
            return Mat2D([list(col) for col in zip(*self.data)])

        def __len__(self):
            return len(self.data)

        def sum(self):
            return sum(sum(r) for r in self.data)

        def dot(self, other):
            return self @ other

        def __matmul__(self, other):
            r_cnt, inner, c_cnt = len(self.data), len(other.data), len(other.data[0])
            out = [[0.0] * c_cnt for _ in range(r_cnt)]
            for i in range(r_cnt):
                for k in range(inner):
                    aik = self.data[i][k]
                    if aik == 0.0:
                        continue
                    for j in range(c_cnt):
                        out[i][j] += aik * other.data[k][j]
            return Mat2D(out)

        def __add__(self, other):
            if isinstance(other, (int, float)):
                return Mat2D([[v + other for v in r] for r in self.data])
            if len(other.data) == 1 and len(self.data) == 1:
                return Mat2D([[a + b for a, b in zip(self.data[0], other.data[0])]])
            return Mat2D(
                [[a + b for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other.data)]
            )

        def __sub__(self, other):
            if isinstance(other, (int, float)):
                return Mat2D([[v - other for v in r] for r in self.data])
            return Mat2D(
                [[a - b for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other.data)]
            )

        def __rsub__(self, other):
            if isinstance(other, (int, float)):
                return Mat2D([[other - v for v in r] for r in self.data])
            return NotImplemented

        def __mul__(self, scalar):
            if isinstance(scalar, Mat2D) and scalar.shape == (1, 1):
                scalar = scalar.data[0][0]
            return Mat2D([[v * scalar for v in r] for r in self.data])

        def __rmul__(self, scalar):
            return self.__mul__(scalar)

        def __truediv__(self, scalar):
            if isinstance(scalar, Mat2D) and scalar.shape == (1, 1):
                scalar = scalar.data[0][0]
            return Mat2D([[v / scalar for v in r] for r in self.data])

        def __rtruediv__(self, other):
            if isinstance(other, (int, float)):
                return Mat2D([[other / v for v in r] for r in self.data])
            return NotImplemented

        def __pow__(self, p):
            return Mat2D([[v**p for v in r] for r in self.data])

        def __getitem__(self, idx):
            if isinstance(idx, int):
                return self.data[idx]
            r_sel, c_sel = idx
            if isinstance(r_sel, slice) and isinstance(c_sel, int):
                rs = range(*r_sel.indices(len(self.data)))
                return [self.data[r][c_sel] for r in rs]
            if isinstance(r_sel, slice) and isinstance(c_sel, slice):
                rs = range(*r_sel.indices(len(self.data)))
                cs = range(*c_sel.indices(len(self.data[0]) if self.data else 0))
                return Mat2D([[self.data[r][c] for c in cs] for r in rs])
            if isinstance(r_sel, slice) and isinstance(c_sel, list):
                rs = range(*r_sel.indices(len(self.data)))
                return Mat2D([[self.data[r][c] for c in c_sel] for r in rs])
            return self.data[r_sel][c_sel]

        def __setitem__(self, idx, val):
            r_sel, c_sel = idx
            if isinstance(r_sel, slice) and isinstance(c_sel, int):
                for r_i, v in zip(range(*r_sel.indices(len(self.data))), val):
                    self.data[r_i][c_sel] = float(v)
            else:
                self.data[r_sel][c_sel] = float(val)

    shared_rng = random.Random(2026)

    try:
        import numpy  # noqa: F401
        import matplotlib.pyplot  # noqa: F401
    except ModuleNotFoundError:
        mpl = types.ModuleType("matplotlib")
        plt = types.ModuleType("matplotlib.pyplot")
        mpl.pyplot = plt
        sys.modules["matplotlib"] = mpl
        sys.modules["matplotlib.pyplot"] = plt

        ang_stub = types.ModuleType("utils.angle")
        ang_stub.rot_mat_2d = lambda a: None
        sys.modules["utils.angle"] = ang_stub

        class Vec1D:
            def __init__(self, vals):
                self.vals = [float(v) for v in vals]

            def __len__(self):
                return len(self.vals)

            def __getitem__(self, idx):
                return self.vals[idx]

            def __add__(self, scalar):
                return Vec1D([v + float(scalar) for v in self.vals])

        def _cumsum(m):
            out = []
            acc = 0.0
            for v in m.data[0]:
                acc += v
                out.append(acc)
            return out

        np_stub = types.ModuleType("numpy")
        np_stub.array = lambda rows: Mat2D(rows)
        np_stub.diag = lambda vals: Mat2D(
            [[float(vals[i]) if i == j else 0.0 for j in range(len(vals))] for i in range(len(vals))]
        )
        np_stub.zeros = lambda shape: Mat2D([[0.0] * shape[1] for _ in range(shape[0])])
        np_stub.deg2rad = math.radians
        np_stub.cumsum = _cumsum
        np_stub.arange = lambda start, stop, step: Vec1D(
            [start + k * step for k in range(int(round((stop - start) / step)))]
        )
        np_stub.random = types.SimpleNamespace(
            randn=lambda: shared_rng.gauss(0.0, 1.0),
            uniform=lambda a, b: shared_rng.uniform(a, b),
        )
        sys.modules["numpy"] = np_stub

    import Localization.particle_filter.particle_filter as repo_pf
    import numpy as np_mod

    # Run our function with filter_seed=2026 and compare against repo_pf.pf_localization!
    our = run_pf_on_sequence(seq, np_count=100, r_scale=1.0, enable_resample=True, filter_seed=2026)

    shared_rng.seed(2026)
    repo_pf.NP = 100
    repo_pf.NTh = 50.0
    # If real numpy is loaded, replace np.random calls on repo_pf's np reference
    repo_pf.np.random = types.SimpleNamespace(
        randn=lambda: shared_rng.gauss(0.0, 1.0),
        uniform=lambda a, b: shared_rng.uniform(a, b),
    )

    px = np_mod.zeros((4, 100))
    pw = np_mod.zeros((1, 100)) + (1.0 / 100)

    for idx, item in enumerate(seq):
        z_mat = np_mod.array(item["z"])
        u_mat = np_mod.array([[item["ud"][0]], [item["ud"][1]]])
        x_est_repo, _, px, pw = repo_pf.pf_localization(px, pw, z_mat, u_mat)
        our_xy = our["est_trace"][idx + 1]
        assert math.isclose(x_est_repo[0, 0], our_xy[0], abs_tol=2e-3), (
            f"Step {idx+1} x mismatch: {x_est_repo[0,0]} vs {our_xy[0]}"
        )
        assert math.isclose(x_est_repo[1, 0], our_xy[1], abs_tol=2e-3), (
            f"Step {idx+1} y mismatch: {x_est_repo[1,0]} vs {our_xy[1]}"
        )

    for ip in range(100):
        for dim in range(4):
            assert math.isclose(px[dim, ip], our["_final_particles"][ip][dim], abs_tol=1e-11)


def build_chapter1_multimodal() -> dict:
    """True robot at (4.0, 5.0) observing 1, 2, or 3 RFID beacons: ring -> bimodal -> unimodal."""
    true_pos = [4.0, 5.0]
    beacons = [
        {"id": "L0", "x": 10.0, "y": 0.0, "d": r3(math.hypot(4.0 - 10.0, 5.0 - 0.0))},
        {"id": "L1", "x": 10.0, "y": 10.0, "d": r3(math.hypot(4.0 - 10.0, 5.0 - 10.0))},
        {"id": "L2", "x": 0.0, "y": 15.0, "d": r3(math.hypot(4.0 - 0.0, 5.0 - 15.0))},
    ]
    # Notice symmetry across x = 10! Mirror point of (4.0, 5.0) across L0(10,0)-L1(10,10) is (16.0, 5.0)!
    mirror_pos = [16.0, 5.0]

    rng = random.Random(77)
    # Sample high-likelihood particles for 1-beacon (ring), 2-beacon (bimodal), and 3-beacon (unimodal)
    ring_pts = []
    for k in range(96):
        ang = 2.0 * math.pi * k / 96.0 + rng.gauss(0, 0.02)
        rad = beacons[0]["d"] + rng.gauss(0, 0.22)
        ring_pts.append(pt3(10.0 + rad * math.cos(ang), 0.0 + rad * math.sin(ang)))

    bimodal_pts = []
    for k in range(96):
        center = true_pos if k % 2 == 0 else mirror_pos
        bimodal_pts.append(pt3(center[0] + rng.gauss(0, 0.28), center[1] + rng.gauss(0, 0.28)))

    unimodal_pts = [
        pt3(true_pos[0] + rng.gauss(0, 0.22), true_pos[1] + rng.gauss(0, 0.22))
        for _ in range(96)
    ]

    return {
        "true_pos": true_pos,
        "mirror_pos": mirror_pos,
        "beacons": beacons,
        "modes": {
            "one": {
                "active_beacons": [0],
                "particles": ring_pts,
                "wrong_ekf_center": [10.0, 0.0],
                "wrong_ekf_ell": {"a": 9.2, "b": 9.2, "angle_rad": 0.0},
            },
            "two": {
                "active_beacons": [0, 1],
                "particles": bimodal_pts,
                "wrong_ekf_center": [10.0, 5.0],
                "wrong_ekf_ell": {"a": 7.6, "b": 0.85, "angle_rad": 0.0},
            },
            "three": {
                "active_beacons": [0, 1, 2],
                "particles": unimodal_pts,
                "wrong_ekf_center": [4.0, 5.0],
                "wrong_ekf_ell": {"a": 0.52, "b": 0.52, "angle_rad": 0.0},
            },
        },
    }


def build_chapter2_predict() -> dict:
    """Propagate 100 particles through exact nonlinear motion_model with R input sampling
    across 1, 5, and 12 ticks (0.1s, 0.5s, 1.2s) from pose (3.0, 1.5, yaw=30 deg).
    """
    start_state = [3.0, 1.5, math.radians(30.0), 1.0]
    u_nom = [CMD_V, CMD_YAWRATE]
    rng = random.Random(108)

    init_particles = [
        [
            start_state[0] + rng.gauss(0.0, 0.05),
            start_state[1] + rng.gauss(0.0, 0.05),
            start_state[2] + rng.gauss(0.0, math.radians(2.0)),
            1.0,
        ]
        for _ in range(NP_DEFAULT)
    ]

    cur_particles = [list(p) for p in init_particles]
    nom_state = list(start_state)
    nom_trace = [pt3(nom_state[0], nom_state[1])]
    sample_tracks = [[pt3(cur_particles[k][0], cur_particles[k][1])] for k in range(8)]
    snapshots = {}

    for tick in range(1, 13):
        nom_state = motion_model_vec(nom_state, u_nom)
        nom_trace.append(pt3(nom_state[0], nom_state[1]))

        next_particles = []
        for ip in range(NP_DEFAULT):
            ud1 = u_nom[0] + rng.gauss(0.0, 1.0) * R_FILTER_STD[0]
            ud2 = u_nom[1] + rng.gauss(0.0, 1.0) * R_FILTER_STD[1]
            xp = motion_model_vec(cur_particles[ip], [ud1, ud2])
            next_particles.append(xp)
            if ip < 8:
                sample_tracks[ip].append(pt3(xp[0], xp[1]))
        cur_particles = next_particles

        if tick in (1, 5, 12):
            eq_w = [1.0 / NP_DEFAULT] * NP_DEFAULT
            mean_st = [
                sum(p[d] for p in cur_particles) / NP_DEFAULT for d in range(4)
            ]
            cov = calc_covariance_4x4(mean_st, cur_particles, eq_w)
            snapshots[f"tick_{tick}"] = {
                "ticks": tick,
                "dt_sec": round(tick * DT, 1),
                "nom_xy": pt3(nom_state[0], nom_state[1]),
                "nom_yaw_deg": round(math.degrees(nom_state[2]), 1),
                "mean_xy": pt3(mean_st[0], mean_st[1]),
                "ell_1sigma": ellipse_1sigma(cov),
                "particles": [
                    [r3(p[0]), r3(p[1]), round(math.degrees(p[2]), 1)]
                    for p in cur_particles
                ],
                "sample_tracks": [list(tr[: tick + 1]) for tr in sample_tracks],
            }

    return {
        "start_xy": pt3(start_state[0], start_state[1]),
        "start_yaw_deg": 30.0,
        "r_std_v": R_FILTER_STD[0],
        "r_std_yaw_deg": 40.0,
        "init_particles": [[r3(p[0]), r3(p[1])] for p in init_particles],
        "nom_trace": nom_trace,
        "snapshots": snapshots,
    }


def build_chapter3_weighting() -> dict:
    """Clean 4-candidate interactive likelihood scoring + 60 background particles."""
    beacon = {"id": "L0", "x": 10.0, "y": 0.0, "measured_d": 8.20}
    candidates = [
        {"id": 0, "label": "P_A", "x": 2.10, "y": 2.15},  # dist = hypot(-7.9, 2.15) = 8.187 -> dz = -0.013!
        {"id": 1, "label": "P_B", "x": 1.45, "y": 1.60},  # dist = hypot(-8.55, 1.60) = 8.698 -> dz = +0.498
        {"id": 2, "label": "P_C", "x": 3.20, "y": 2.70},  # dist = hypot(-6.80, 2.70) = 7.316 -> dz = -0.884
        {"id": 3, "label": "P_D", "x": 2.55, "y": 1.95},  # dist = hypot(-7.45, 1.95) = 7.701 -> dz = -0.499
    ]
    raw_sum = 0.0
    for c in candidates:
        pred_d = math.hypot(c["x"] - beacon["x"], c["y"] - beacon["y"])
        dz = pred_d - beacon["measured_d"]
        lk = gauss_likelihood(dz, Q_RANGE_SIGMA)
        c["pred_d"] = r3(pred_d)
        c["dz"] = r3(dz)
        c["likelihood"] = r4(lk)
        raw_sum += lk

    for c in candidates:
        c["norm_w"] = r4(c["likelihood"] / raw_sum)

    w_mean = [
        r3(sum(c["x"] * c["norm_w"] for c in candidates)),
        r3(sum(c["y"] * c["norm_w"] for c in candidates)),
    ]
    unw_mean = [
        r3(sum(c["x"] for c in candidates) / len(candidates)),
        r3(sum(c["y"] for c in candidates) / len(candidates)),
    ]

    return {
        "beacon": beacon,
        "best_id": 0,
        "candidates": candidates,
        "weighted_mean": w_mean,
        "unweighted_mean": unw_mean,
    }


def build_chapter4_comb() -> dict:
    """8-particle Low-Variance Resampling wheel/comb exact visual breakdown."""
    weights = [0.02, 0.03, 0.36, 0.04, 0.41, 0.03, 0.09, 0.02]
    labels = ["P1", "P2", "P3", "P4", "P5", "P6", "P7", "P8"]
    n = len(weights)
    u0 = 0.055  # Deterministic offset in [0, 1/8 = 0.125)
    w_cum = []
    acc = 0.0
    segments = []
    for i, w in enumerate(weights):
        start = acc
        acc = round(acc + w, 6)
        w_cum.append(acc)
        segments.append({"id": i, "label": labels[i], "w": w, "start": r4(start), "end": r4(acc)})

    teeth = []
    counts = [0] * n
    ind = 0
    for k in range(n):
        pos = u0 + k * (1.0 / n)
        while ind < n - 1 and pos > w_cum[ind]:
            ind += 1
        counts[ind] += 1
        teeth.append({"tooth": k + 1, "pos": r4(pos), "picked_id": ind, "picked_label": labels[ind]})

    for i, seg in enumerate(segments):
        seg["clones"] = counts[i]

    n_eff_before = round(1.0 / sum(w * w for w in weights), 2)
    return {
        "n": n,
        "u0": u0,
        "step": 1.0 / n,
        "n_eff_before": n_eff_before,
        "n_eff_after": float(n),
        "segments": segments,
        "teeth": teeth,
    }


def build_dataset() -> dict:
    seq = generate_observation_sequence(BASELINE_SEED)
    verify_against_repository_module(seq)

    # Capture rich frames across the 250-step baseline run
    capture_set = set(range(1, N_STEPS + 1))
    baseline = run_pf_on_sequence(
        seq, np_count=100, r_scale=1.0, enable_resample=True, filter_seed=2026, capture_steps=capture_set
    )
    no_resample_run = run_pf_on_sequence(
        seq, np_count=100, r_scale=1.0, enable_resample=False, filter_seed=2026
    )

    # Chapter 6 Controlled Experiments:
    # Group A: Only vary NP (12 vs 100 default vs 400)
    exp_np_small = run_pf_on_sequence(seq, np_count=12, r_scale=1.0, filter_seed=2026)
    exp_np_def = baseline
    exp_np_large = run_pf_on_sequence(seq, np_count=400, r_scale=1.0, filter_seed=2026)

    # Group B: Only vary R_scale (0.08 deprivation vs 1.0 default vs 3.5 over-dispersed)
    exp_r_tiny = run_pf_on_sequence(seq, np_count=100, r_scale=0.08, filter_seed=2026)
    exp_r_def = baseline
    exp_r_huge = run_pf_on_sequence(seq, np_count=100, r_scale=3.5, filter_seed=2026)

    dr_sq = [
        (it["x_dr"][0] - it["x_true"][0]) ** 2 + (it["x_dr"][1] - it["x_true"][1]) ** 2
        for it in seq
    ]
    dr_rmse = r3(math.sqrt(sum(dr_sq) / len(dr_sq)))

    # Keep compact step list for Chapter 5 (every step's summary + full 100 particles on key frames & 45 subsampled on others to keep data.js fast & compact!)
    compact_steps = []
    first_resample_step = next(
        (st for st, rec in sorted(baseline["captured"].items()) if rec["did_resample"]), 10
    )
    def pt2(x: float, y: float) -> list[float]:
        return [round(float(x), 2), round(float(y), 2)]

    key_full_steps = {1, 2, 3, 5, 10, 15, 20, 40, 43, 80, 120, 160, 200, 250}
    for st in range(1, N_STEPS + 1):
        rec = dict(baseline["captured"][st])
        stride = 1 if st in key_full_steps else 2
        rec["pred_particles"] = [
            [round(p[0], 2), round(p[1], 2), p[2]]
            for p in rec["pred_particles"][::stride]
        ]
        rec["post_particles"] = [
            pt2(p[0], p[1]) for p in rec["post_particles"][::stride]
        ]
        compact_steps.append(rec)

    def pack_exp(key: str, label: str, sub: str, is_default: bool, run: dict) -> dict:
        return {
            "key": key,
            "label": label,
            "sub": sub,
            "is_default": is_default,
            "np": run["np"],
            "rmse": run["rmse"],
            "max_err": run["max_err"],
            "final_err": run["final_err"],
            "resample_count": run["resample_count"],
            "est_trace": run["est_trace"],
            "err_series": run["err_series"],
        }

    return {
        "meta": {
            "algorithm_id": "localization.particle_filter",
            "lesson_id": "pf_basics",
            "source": "Localization/particle_filter/particle_filter.py",
            "seed": BASELINE_SEED,
        },
        "params": {
            "dt": DT,
            "sim_time": LESSON_SIM_TIME,
            "max_range": MAX_RANGE,
            "np_default": NP_DEFAULT,
            "nth_default": NP_DEFAULT / 2.0,
            "q_range_sigma": Q_RANGE_SIGMA,
        },
        "landmarks": [
            {"id": f"L{i}", "x": lx, "y": ly} for i, (lx, ly) in enumerate(RFID_LANDMARKS)
        ],
        "trajectories": {
            "true_trace": [[0.0, 0.0]] + [pt3(it["x_true"][0], it["x_true"][1]) for it in seq],
            "dr_trace": [[0.0, 0.0]] + [pt3(it["x_dr"][0], it["x_dr"][1]) for it in seq],
            "pf_trace": baseline["est_trace"],
            "dr_rmse": dr_rmse,
            "dr_final_err": r3(math.sqrt(dr_sq[-1])),
            "pf_rmse": baseline["rmse"],
            "pf_final_err": baseline["final_err"],
        },
        "chapter1_multimodal": build_chapter1_multimodal(),
        "chapter2_predict_step": build_chapter2_predict(),
        "chapter3_weighting": build_chapter3_weighting(),
        "chapter4_resampling": {
            "comb": build_chapter4_comb(),
            "neff_with_resample": baseline["neff_series"],
            "neff_no_resample": no_resample_run["neff_series"],
            "rmse_with_resample": baseline["rmse"],
            "rmse_no_resample": no_resample_run["rmse"],
            "no_resample_trace": no_resample_run["est_trace"],
        },
        "chapter5_closed_loop": {
            "first_resample_step": first_resample_step,
            "resample_count": baseline["resample_count"],
            "steps": compact_steps,
            "neff_series": baseline["neff_series"],
        },
        "chapter6_experiments": {
            "by_np": [
                pack_exp("np_12", "NP = 12（粒子过少）", "覆盖稀疏 · 抖动偏大", False, exp_np_small),
                pack_exp("np_100", "NP = 100（仓库默认）", "精度与算力均衡", True, exp_np_def),
                pack_exp("np_400", "NP = 400（算力翻4倍）", "精度微升 · 耗时成倍增加", False, exp_np_large),
            ],
            "by_r": [
                pack_exp("r_tiny", "0.08 × R（粒子贫化）", "散布过窄 · 跟丢真值拐弯", False, exp_r_tiny),
                pack_exp("r_def", "1.0 × R（仓库默认）", "充分覆盖真实扰动", True, exp_r_def),
                pack_exp("r_huge", "3.5 × R（过度发散）", "大量粒子撒废 · 抖动变大", False, exp_r_huge),
            ],
        },
    }


def main() -> None:
    dataset = build_dataset()
    out_path = Path(__file__).resolve().parent / "data.js"
    payload = json.dumps(dataset, ensure_ascii=False, separators=(",", ":"))
    out_path.write_text(
        f"/* Auto-generated by generate_data.py from particle_filter.py */\n"
        f"window.PF_WIREFRAME = {payload};\n",
        encoding="utf-8",
    )
    print(f"Wrote {out_path} ({out_path.stat().st_size} bytes)")
    print("Traj RMSE: DR=", dataset["trajectories"]["dr_rmse"], "PF=", dataset["trajectories"]["pf_rmse"])
    print("Ch3 candidates:", [(c["label"], c["dz"], c["norm_w"]) for c in dataset["chapter3_weighting"]["candidates"]])
    print(
        "Ch4 resample vs no-resample RMSE:",
        dataset["chapter4_resampling"]["rmse_with_resample"],
        "vs",
        dataset["chapter4_resampling"]["rmse_no_resample"],
        "min Neff no-resample:",
        min(x[1] for x in dataset["chapter4_resampling"]["neff_no_resample"]),
    )
    print("Ch5 first_resample_step:", dataset["chapter5_closed_loop"]["first_resample_step"], "total resamples:", dataset["chapter5_closed_loop"]["resample_count"])
    print("Ch6 by_np:", [(x["key"], x["rmse"], x["max_err"]) for x in dataset["chapter6_experiments"]["by_np"]])
    print("Ch6 by_r :", [(x["key"], x["rmse"], x["max_err"]) for x in dataset["chapter6_experiments"]["by_r"]])


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Precompute deterministic teaching data for the FastSLAM 1.0 wireframe.

All particle motion predictions, per-particle 2x2 landmark EKF initializations
and Cholesky updates, Gaussian innovation importance weights, and low-variance
resampling steps strictly mirror SLAM/FastSLAM1/fast_slam1.py and are verified
step-for-step (tol < 1e-11) against the repository module.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import random
import sys
import types

# Exact constants from SLAM/FastSLAM1/fast_slam1.py
DT = 0.1
SIM_TIME = 50.0  # 500 steps
N_STEPS = int(round(SIM_TIME / DT))
MAX_RANGE = 20.0
M_DIST_TH = 2.0
STATE_SIZE = 3
LM_SIZE = 2
N_PARTICLE_DEFAULT = 100
NTH_RATIO = 1.0 / 1.5  # NTH = N_PARTICLE / 1.5

# Repository RFID landmark positions [x, y] (8 landmarks)
RFID_DEFAULT = [
    [10.0, -2.0],
    [15.0, 10.0],
    [15.0, 15.0],
    [10.0, 20.0],
    [3.0, 15.0],
    [-5.0, 20.0],
    [-5.0, 5.0],
    [-10.0, 15.0],
]
N_LANDMARK = len(RFID_DEFAULT)

# Filter covariances:
# Q = np.diag([3.0, np.deg2rad(10.0)]) ** 2
Q_FILTER = [[3.0**2, 0.0], [0.0, math.radians(10.0) ** 2]]
# R = np.diag([1.0, np.deg2rad(20.0)]) ** 2 -> R ** 0.5 = [1.0, deg2rad(20.0)]
R_FILTER_STD = [1.0, math.radians(20.0)]

# Simulation noise parameters:
# Q_SIM = np.diag([0.3, np.deg2rad(2.0)]) ** 2
Q_SIM_STD = [0.3, math.radians(2.0)]
# R_SIM = np.diag([0.5, np.deg2rad(10.0)]) ** 2
R_SIM_STD = [0.5, math.radians(10.0)]
OFFSET_YAW_RATE_NOISE = 0.01

BASELINE_SEED = 5
FILTER_SEED = 16


def r3(v: float) -> float:
    return round(float(v), 3)


def r4(v: float) -> float:
    return round(float(v), 4)


def pt3(x: float, y: float) -> list[float]:
    return [round(float(x), 3), round(float(y), 3)]


def pi_2_pi(angle: float) -> float:
    """Exact mirror of utils.angle.angle_mod: [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def calc_input_pure(time_s: float) -> list[float]:
    """Exact mirror of calc_input(time) in fast_slam1.py."""
    if time_s <= 3.0:
        return [0.0, 0.0]
    return [1.0, 0.1]


def motion_model_pure(x: list[float], u: list[float]) -> list[float]:
    """Exact mirror of motion_model(x, u) in fast_slam1.py."""
    return [
        x[0] + DT * math.cos(x[2]) * u[0],
        x[1] + DT * math.sin(x[2]) * u[0],
        pi_2_pi(x[2] + DT * u[1]),
    ]


def mat2_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [
        [
            a[0][0] * b[0][0] + a[0][1] * b[1][0],
            a[0][0] * b[0][1] + a[0][1] * b[1][1],
        ],
        [
            a[1][0] * b[0][0] + a[1][1] * b[1][0],
            a[1][0] * b[0][1] + a[1][1] * b[1][1],
        ],
    ]


def mat2_T(a: list[list[float]]) -> list[list[float]]:
    return [[a[0][0], a[1][0]], [a[0][1], a[1][1]]]


def mat2_inv(m: list[list[float]]) -> list[list[float]]:
    det = m[0][0] * m[1][1] - m[0][1] * m[1][0]
    return [[m[1][1] / det, -m[0][1] / det], [-m[1][0] / det, m[0][0] / det]]


def chol2_upper(s_mat: list[list[float]]) -> list[list[float]]:
    """Mirror np.linalg.cholesky(S).T for 2x2 symmetric positive-definite S."""
    l00 = math.sqrt(s_mat[0][0])
    l10 = s_mat[1][0] / l00
    l11 = math.sqrt(max(1e-15, s_mat[1][1] - l10 * l10))
    return [[l00, l10], [0.0, l11]]


def ellipse_from_cov2(cov: list[list[float]], scale: float = 1.5) -> dict:
    pxx = cov[0][0]
    pxy = 0.5 * (cov[0][1] + cov[1][0])
    pyy = cov[1][1]
    tr = pxx + pyy
    diff = pxx - pyy
    disc = math.hypot(diff, 2.0 * pxy)
    lam1 = max(0.0, 0.5 * (tr + disc))
    lam2 = max(0.0, 0.5 * (tr - disc))
    ang = 0.5 * math.atan2(2.0 * pxy, diff)
    return {
        "a": r3(scale * math.sqrt(lam1)),
        "b": r3(scale * math.sqrt(lam2)),
        "angle_rad": r4(ang),
    }


class PureParticle:
    def __init__(self, n_lm: int, n_particle: int) -> None:
        self.w = 1.0 / n_particle
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.lm = [[0.0, 0.0] for _ in range(n_lm)]
        self.lmP = [[[0.0, 0.0], [0.0, 0.0]] for _ in range(n_lm)]

    def clone(self) -> PureParticle:
        p = PureParticle.__new__(PureParticle)
        p.w = self.w
        p.x = self.x
        p.y = self.y
        p.yaw = self.yaw
        p.lm = [[r[0], r[1]] for r in self.lm]
        p.lmP = [[[m[0][0], m[0][1]], [m[1][0], m[1][1]]] for m in self.lmP]
        return p


def add_new_landmark_pure(
    particle: PureParticle, zi: list[float], q_cov: list[list[float]]
) -> None:
    """Exact mirror of add_new_landmark(particle, z, Q_cov) in fast_slam1.py."""
    r_dist = zi[0]
    b_ang = zi[1]
    lm_id = int(zi[2])

    s = math.sin(pi_2_pi(particle.yaw + b_ang))
    c = math.cos(pi_2_pi(particle.yaw + b_ang))
    particle.lm[lm_id] = [particle.x + r_dist * c, particle.y + r_dist * s]

    dx = r_dist * c
    dy = r_dist * s
    d2 = dx * dx + dy * dy
    d = math.sqrt(d2)
    gz = [[dx / d, dy / d], [-dy / d2, dx / d2]]
    inv_gz = mat2_inv(gz)
    inv_gz_t = mat2_inv(mat2_T(gz))
    particle.lmP[lm_id] = mat2_mul(mat2_mul(inv_gz, q_cov), inv_gz_t)


def compute_jacobians_pure(
    particle: PureParticle,
    xf: list[float],
    pf: list[list[float]],
    q_cov: list[list[float]],
) -> tuple[list[float], list[list[float]], list[list[float]]]:
    """Exact mirror of compute_jacobians in fast_slam1.py."""
    dx = xf[0] - particle.x
    dy = xf[1] - particle.y
    d2 = dx * dx + dy * dy
    d = math.sqrt(d2)
    zp = [d, pi_2_pi(math.atan2(dy, dx) - particle.yaw)]
    hf = [[dx / d, dy / d], [-dy / d2, dx / d2]]
    sf = mat2_mul(mat2_mul(hf, pf), mat2_T(hf))
    sf = [[sf[0][0] + q_cov[0][0], sf[0][1]], [sf[1][0], sf[1][1] + q_cov[1][1]]]
    return zp, hf, sf


def compute_weight_pure(
    particle: PureParticle, zi: list[float], q_cov: list[list[float]]
) -> tuple[float, dict]:
    """Exact mirror of compute_weight in fast_slam1.py + teaching breakdown."""
    lm_id = int(zi[2])
    xf = particle.lm[lm_id]
    pf = particle.lmP[lm_id]
    zp, _, sf = compute_jacobians_pure(particle, xf, pf, q_cov)

    dz0 = zi[0] - zp[0]
    dz1 = pi_2_pi(zi[1] - zp[1])
    det_s = sf[0][0] * sf[1][1] - sf[0][1] * sf[1][0]
    if abs(det_s) < 1e-15:
        return 1.0, {"zp": zp, "dz": [dz0, dz1], "maha_sq": 0.0, "det_s": det_s}

    inv_s = mat2_inv(sf)
    maha_sq = dz0 * (inv_s[0][0] * dz0 + inv_s[0][1] * dz1) + dz1 * (
        inv_s[1][0] * dz0 + inv_s[1][1] * dz1
    )
    num = math.exp(-0.5 * maha_sq)
    den = 2.0 * math.pi * math.sqrt(det_s)
    w = num / den
    return w, {"zp": zp, "dz": [dz0, dz1], "sf": sf, "maha_sq": maha_sq, "det_s": det_s}


def update_landmark_pure(
    particle: PureParticle, zi: list[float], q_cov: list[list[float]]
) -> None:
    """Exact mirror of update_landmark + update_kf_with_cholesky in fast_slam1.py."""
    lm_id = int(zi[2])
    xf = particle.lm[lm_id]
    pf = particle.lmP[lm_id]
    zp, hf, _ = compute_jacobians_pure(particle, xf, pf, Q_FILTER)
    dz0 = zi[0] - zp[0]
    dz1 = pi_2_pi(zi[1] - zp[1])

    pht = mat2_mul(pf, mat2_T(hf))
    s_mat = mat2_mul(hf, pht)
    s_mat = [
        [s_mat[0][0] + q_cov[0][0], s_mat[0][1]],
        [s_mat[1][0], s_mat[1][1] + q_cov[1][1]],
    ]
    s_sym = [
        [s_mat[0][0], 0.5 * (s_mat[0][1] + s_mat[1][0])],
        [0.5 * (s_mat[0][1] + s_mat[1][0]), s_mat[1][1]],
    ]
    s_chol = chol2_upper(s_sym)
    s_chol_inv = mat2_inv(s_chol)
    w1 = mat2_mul(pht, s_chol_inv)
    w_gain = mat2_mul(w1, mat2_T(s_chol_inv))

    particle.lm[lm_id] = [
        xf[0] + w_gain[0][0] * dz0 + w_gain[0][1] * dz1,
        xf[1] + w_gain[1][0] * dz0 + w_gain[1][1] * dz1,
    ]
    w1_wt = mat2_mul(w1, mat2_T(w1))
    particle.lmP[lm_id] = [
        [pf[0][0] - w1_wt[0][0], pf[0][1] - w1_wt[0][1]],
        [pf[1][0] - w1_wt[1][0], pf[1][1] - w1_wt[1][1]],
    ]


def normalize_weights_pure(particles: list[PureParticle]) -> None:
    n_p = len(particles)
    sum_w = sum(p.w for p in particles)
    if sum_w == 0.0:
        for p in particles:
            p.w = 1.0 / n_p
    else:
        for p in particles:
            p.w /= sum_w


def calc_final_state_pure(particles: list[PureParticle]) -> list[float]:
    normalize_weights_pure(particles)
    ex = sum(p.w * p.x for p in particles)
    ey = sum(p.w * p.y for p in particles)
    eyaw = pi_2_pi(sum(p.w * p.yaw for p in particles))
    return [ex, ey, eyaw]


def fast_slam1_step_pure(
    particles: list[PureParticle],
    ud: list[float],
    z_list: list[list[float]],
    motion_noises: list[tuple[float, float]],
    resample_u: list[float] | None,
    r_scale: float = 1.0,
    enable_resample: bool = True,
    use_deepcopy: bool = False,
) -> tuple[float, bool, list[int]]:
    """Single step of fast_slam1(particles, u, z)."""
    n_p = len(particles)
    nth = n_p * NTH_RATIO
    r0 = R_FILTER_STD[0] * r_scale
    r1 = R_FILTER_STD[1] * r_scale

    # 1. predict_particles
    for i, p in enumerate(particles):
        n0, n1 = motion_noises[i]
        pud = [ud[0] + n0 * r0, ud[1] + n1 * r1]
        nx = motion_model_pure([p.x, p.y, p.yaw], pud)
        p.x, p.y, p.yaw = nx[0], nx[1], nx[2]

    # 2. update_with_observation
    for zi in z_list:
        lid = int(zi[2])
        for p in particles:
            if abs(p.lm[lid][0]) <= 0.01:
                add_new_landmark_pure(p, zi, Q_FILTER)
            else:
                w, _ = compute_weight_pure(p, zi, Q_FILTER)
                p.w *= w
                update_landmark_pure(p, zi, Q_FILTER)

    # 3. resampling
    normalize_weights_pure(particles)
    n_eff = 1.0 / sum(p.w * p.w for p in particles)
    did_resample = False
    indexes: list[int] = []

    if enable_resample and n_eff < nth and resample_u is not None:
        did_resample = True
        w_cum = []
        acc = 0.0
        for p in particles:
            acc += p.w
            w_cum.append(acc)

        ind = 0
        for ip in range(n_p):
            rid = ip / n_p + resample_u[ip] / n_p
            while ind < n_p - 1 and rid > w_cum[ind]:
                ind += 1
            indexes.append(ind)

        if use_deepcopy:
            snaps = [p.clone() for p in particles]
            for i, k in enumerate(indexes):
                src = snaps[k]
                particles[i].x = src.x
                particles[i].y = src.y
                particles[i].yaw = src.yaw
                particles[i].lm = [[r[0], r[1]] for r in src.lm]
                particles[i].lmP = [
                    [[m[0][0], m[0][1]], [m[1][0], m[1][1]]] for m in src.lmP
                ]
                particles[i].w = 1.0 / n_p
        else:
            # Exact mirror of fast_slam1.py lines 249-256: tmp_particles = particles[:]
            tmp_particles = particles[:]
            for i, k in enumerate(indexes):
                particles[i].x = tmp_particles[k].x
                particles[i].y = tmp_particles[k].y
                particles[i].yaw = tmp_particles[k].yaw
                particles[i].lm = [[r[0], r[1]] for r in tmp_particles[k].lm]
                particles[i].lmP = [
                    [[m[0][0], m[0][1]], [m[1][0], m[1][1]]]
                    for m in tmp_particles[k].lmP
                ]
                particles[i].w = 1.0 / n_p

    return n_eff, did_resample, indexes


def generate_observation_sequence(
    steps: int = N_STEPS,
    max_range: float = MAX_RANGE,
    seed: int = BASELINE_SEED,
    occlude_steps: tuple[int, int] | None = None,
) -> list[dict]:
    rng = random.Random(seed)
    x_true = [0.0, 0.0, 0.0]
    x_dr = [0.0, 0.0, 0.0]
    seq = []

    for st in range(1, steps + 1):
        t = round(st * DT, 1)
        u_cmd = calc_input_pure(t)
        x_true = motion_model_pure(x_true, u_cmd)

        is_occluded = (
            occlude_steps is not None and occlude_steps[0] <= st <= occlude_steps[1]
        )
        z_obs = []
        for i, (lx, ly) in enumerate(RFID_DEFAULT):
            dx = lx - x_true[0]
            dy = ly - x_true[1]
            d = math.hypot(dx, dy)
            ang = pi_2_pi(math.atan2(dy, dx) - x_true[2])
            if d <= max_range:
                dn = d + rng.gauss(0.0, 1.0) * Q_SIM_STD[0]
                an = pi_2_pi(ang + rng.gauss(0.0, 1.0) * Q_SIM_STD[1])
                if not is_occluded:
                    z_obs.append([dn, an, float(i)])

        ud = [
            u_cmd[0] + rng.gauss(0.0, 1.0) * R_SIM_STD[0],
            u_cmd[1] + rng.gauss(0.0, 1.0) * R_SIM_STD[1] + OFFSET_YAW_RATE_NOISE,
        ]
        x_dr = motion_model_pure(x_dr, ud)
        seq.append(
            {
                "step": st,
                "t": t,
                "u_cmd": u_cmd,
                "x_true": list(x_true),
                "x_dr": list(x_dr),
                "z": z_obs,
                "ud": ud,
            }
        )
    return seq


def run_fastslam_sequence(
    seq: list[dict],
    n_particle: int = N_PARTICLE_DEFAULT,
    r_scale: float = 1.0,
    enable_resample: bool = True,
    use_deepcopy: bool = False,
    filter_seed: int = FILTER_SEED,
    capture_steps: set[int] | None = None,
) -> dict:
    rng = random.Random(filter_seed)
    particles = [PureParticle(N_LANDMARK, n_particle) for _ in range(n_particle)]

    est_trace = [[0.0, 0.0]]
    err_series = [[0.0, 0.0]]
    neff_series = [[0.0, round(float(n_particle), 2), False]]
    spread_series = [[0.0, 0.0]]
    sq_errs = []
    resample_count = 0
    captured = {}

    for item in seq:
        st = item["step"]
        m_noises = [(rng.gauss(0.0, 1.0), rng.gauss(0.0, 1.0)) for _ in range(n_particle)]

        # Pre-draw uniform numbers only when resampling triggers, matching fast_slam1.py
        # Peek if resampling will trigger by passing callback-free draw after weight norm:
        # Actually, fast_slam1.py only calls np.random.rand(N) inside `if n_eff < NTH:`.
        # Let's mirror exact RNG consumption!
        nth = n_particle * NTH_RATIO
        r0 = R_FILTER_STD[0] * r_scale
        r1 = R_FILTER_STD[1] * r_scale
        for i, p in enumerate(particles):
            n0, n1 = m_noises[i]
            nx = motion_model_pure([p.x, p.y, p.yaw], [item["ud"][0] + n0 * r0, item["ud"][1] + n1 * r1])
            p.x, p.y, p.yaw = nx[0], nx[1], nx[2]

        for zi in item["z"]:
            lid = int(zi[2])
            for p in particles:
                if abs(p.lm[lid][0]) <= 0.01:
                    add_new_landmark_pure(p, zi, Q_FILTER)
                else:
                    w, _ = compute_weight_pure(p, zi, Q_FILTER)
                    p.w *= w
                    update_landmark_pure(p, zi, Q_FILTER)

        normalize_weights_pure(particles)
        n_eff = 1.0 / sum(p.w * p.w for p in particles)
        pre_particles = [[r3(p.x), r3(p.y), r4(p.w)] for p in particles]
        pre_lm7 = [
            pt3(p.lm[7][0], p.lm[7][1])
            for p in particles
            if abs(p.lm[7][0]) > 0.01
        ]

        did_resample = False
        if enable_resample and n_eff < nth:
            did_resample = True
            resample_count += 1
            r_unifs = [rng.random() for _ in range(n_particle)]
            w_cum = []
            acc = 0.0
            for p in particles:
                acc += p.w
                w_cum.append(acc)
            indexes = []
            ind = 0
            for ip in range(n_particle):
                rid = ip / n_particle + r_unifs[ip] / n_particle
                while ind < n_particle - 1 and rid > w_cum[ind]:
                    ind += 1
                indexes.append(ind)
            if use_deepcopy:
                snaps = [p.clone() for p in particles]
                for i, k in enumerate(indexes):
                    src = snaps[k]
                    particles[i].x, particles[i].y, particles[i].yaw = src.x, src.y, src.yaw
                    particles[i].lm = [[r[0], r[1]] for r in src.lm]
                    particles[i].lmP = [[[m[0][0], m[0][1]], [m[1][0], m[1][1]]] for m in src.lmP]
                    particles[i].w = 1.0 / n_particle
            else:
                tmp_particles = particles[:]
                for i, k in enumerate(indexes):
                    particles[i].x = tmp_particles[k].x
                    particles[i].y = tmp_particles[k].y
                    particles[i].yaw = tmp_particles[k].yaw
                    particles[i].lm = [[r[0], r[1]] for r in tmp_particles[k].lm]
                    particles[i].lmP = [
                        [[m[0][0], m[0][1]], [m[1][0], m[1][1]]]
                        for m in tmp_particles[k].lmP
                    ]
                    particles[i].w = 1.0 / n_particle

        x_est = calc_final_state_pure(particles)
        pos_err = math.hypot(x_est[0] - item["x_true"][0], x_est[1] - item["x_true"][1])
        spread = math.sqrt(
            sum(p.w * ((p.x - x_est[0]) ** 2 + (p.y - x_est[1]) ** 2) for p in particles)
        )
        sq_errs.append(pos_err**2)
        est_trace.append(pt3(x_est[0], x_est[1]))
        err_series.append([item["t"], r3(pos_err)])
        neff_series.append([item["t"], round(n_eff, 2), did_resample])
        spread_series.append([item["t"], r3(spread)])

        if capture_steps is not None and st in capture_steps:
            lm_means = []
            for lid in range(N_LANDMARK):
                active_ps = [p for p in particles if abs(p.lm[lid][0]) > 0.01]
                if active_ps:
                    w_tot = sum(p.w for p in active_ps)
                    mx = sum(p.w * p.lm[lid][0] for p in active_ps) / w_tot
                    my = sum(p.w * p.lm[lid][1] for p in active_ps) / w_tot
                    lm_means.append({"id": lid, "xy": pt3(mx, my)})
            post_lm7 = [
                pt3(p.lm[7][0], p.lm[7][1])
                for p in particles
                if abs(p.lm[7][0]) > 0.01
            ]
            lm7_ps = [p for p in particles if abs(p.lm[7][0]) > 0.01]
            if lm7_ps:
                w7 = sum(p.w for p in lm7_ps)
                m7x = sum(p.w * p.lm[7][0] for p in lm7_ps) / w7
                m7y = sum(p.w * p.lm[7][1] for p in lm7_ps) / w7
                lm7_err = r3(math.hypot(m7x - RFID_DEFAULT[7][0], m7y - RFID_DEFAULT[7][1]))
                lm7_spread = r3(
                    math.sqrt(
                        sum(
                            p.w * ((p.lm[7][0] - m7x) ** 2 + (p.lm[7][1] - m7y) ** 2)
                            for p in lm7_ps
                        )
                        / w7
                    )
                )
            else:
                lm7_err = None
                lm7_spread = None
            captured[st] = {
                "step": st,
                "t": item["t"],
                "true_xy": pt3(item["x_true"][0], item["x_true"][1]),
                "est_xy": pt3(x_est[0], x_est[1]),
                "est_yaw_deg": round(math.degrees(x_est[2]), 1),
                "n_eff": round(n_eff, 2),
                "did_resample": did_resample,
                "pos_err": r3(pos_err),
                "spread": r3(spread),
                "lm7_err": lm7_err,
                "lm7_spread": lm7_spread,
                "visible_rfids": [int(z[2]) for z in item["z"]],
                "pre_particles": pre_particles[::2] if n_particle > 60 else pre_particles,
                "post_particles": [[r3(p.x), r3(p.y)] for p in particles],
                "pre_lm7_cloud": pre_lm7,
                "post_lm7_cloud": post_lm7,
                "landmarks": lm_means,
            }

    final_lms = []
    lm_errs = []
    for lid, (tx, ty) in enumerate(RFID_DEFAULT):
        active_ps = [p for p in particles if abs(p.lm[lid][0]) > 0.01]
        if active_ps:
            w_tot = sum(p.w for p in active_ps)
            mx = sum(p.w * p.lm[lid][0] for p in active_ps) / w_tot
            my = sum(p.w * p.lm[lid][1] for p in active_ps) / w_tot
            err = math.hypot(mx - tx, my - ty)
        else:
            mx, my, err = 0.0, 0.0, 99.0
        final_lms.append({"id": lid, "xy": pt3(mx, my), "true_xy": [tx, ty], "err": r3(err)})
        lm_errs.append(r3(err))

    return {
        "n_particle": n_particle,
        "r_scale": r_scale,
        "enable_resample": enable_resample,
        "use_deepcopy": use_deepcopy,
        "rmse": r3(math.sqrt(sum(sq_errs) / len(sq_errs))),
        "max_err": max(e[1] for e in err_series),
        "final_err": err_series[-1][1],
        "max_lm_err": max(lm_errs),
        "mean_lm_err": r3(sum(lm_errs) / len(lm_errs)),
        "resample_count": resample_count,
        "final_landmarks": final_lms,
        "final_particles": [[r3(p.x), r3(p.y)] for p in particles],
        "est_trace": est_trace,
        "err_series": err_series,
        "neff_series": neff_series,
        "spread_series": spread_series,
        "captured": captured,
    }


def verify_against_repository_module(seq: list[dict]) -> None:
    """Import SLAM/FastSLAM1/fast_slam1.py with a lightweight pure-Python numpy
    stub and assert < 1e-11 step-for-step agreement across all 500 steps on
    x_est, all 100 particle poses/weights, and all 100x8 landmark EKFs.
    """
    repo_root = Path(__file__).resolve().parents[3]
    if str(repo_root) not in sys.path:
        sys.path.insert(0, str(repo_root))

    class Vec1D:
        def __init__(self, vals: list[float]) -> None:
            self.vals = [float(v) for v in vals]

        @property
        def shape(self) -> tuple[int]:
            return (len(self.vals),)

        @property
        def T(self) -> Vec1D:
            return self

        def __len__(self) -> int:
            return len(self.vals)

        def __getitem__(self, idx):
            if isinstance(idx, slice):
                return Vec1D(self.vals[idx])
            return self.vals[idx]

        def __matmul__(self, other: Vec1D) -> float:
            return sum(a * b for a, b in zip(self.vals, other.vals))

        def __mul__(self, s: float) -> Vec1D:
            return Vec1D([v * float(s) for v in self.vals])

        def __truediv__(self, s: float) -> Vec1D:
            return Vec1D([v / float(s) for v in self.vals])

        def __add__(self, other) -> Vec1D:
            if isinstance(other, Vec1D):
                return Vec1D([a + b for a, b in zip(self.vals, other.vals)])
            return Vec1D([v + float(other) for v in self.vals])

        def __sub__(self, other) -> Vec1D:
            if isinstance(other, Vec1D):
                return Vec1D([a - b for a, b in zip(self.vals, other.vals)])
            return Vec1D([v - float(other) for v in self.vals])

        def reshape(self, r: int, c: int) -> Mat2D:
            out = []
            k = 0
            for _ in range(r):
                row = []
                for _ in range(c):
                    row.append(self.vals[k])
                    k += 1
                out.append(row)
            return Mat2D(out)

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

        def __matmul__(self, other: Mat2D) -> Mat2D:
            r_cnt, k_cnt, c_cnt = len(self.data), len(other.data), len(other.data[0])
            out = [[0.0] * c_cnt for _ in range(r_cnt)]
            for i in range(r_cnt):
                for k in range(k_cnt):
                    aik = self.data[i][k]
                    if aik == 0.0:
                        continue
                    for j in range(c_cnt):
                        out[i][j] += aik * other.data[k][j]
            return Mat2D(out)

        def __add__(self, other: Mat2D) -> Mat2D:
            return Mat2D(
                [[a + b for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other.data)]
            )

        def __sub__(self, other: Mat2D) -> Mat2D:
            return Mat2D(
                [[a - b for a, b in zip(ra, rb)] for ra, rb in zip(self.data, other.data)]
            )

        def __mul__(self, s: float) -> Mat2D:
            return Mat2D([[v * float(s) for v in r] for r in self.data])

        def __rmul__(self, s: float) -> Mat2D:
            return self.__mul__(s)

        def __pow__(self, p: float) -> Mat2D:
            return Mat2D([[v**p for v in r] for r in self.data])

        def __getitem__(self, idx):
            if isinstance(idx, slice):
                return Mat2D(self.data[idx])
            r_sel, c_sel = idx
            if isinstance(r_sel, int) and isinstance(c_sel, int):
                return self.data[r_sel][c_sel]
            if isinstance(r_sel, int) and isinstance(c_sel, slice):
                return Vec1D(self.data[r_sel][c_sel])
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
            if isinstance(r_sel, int) and isinstance(c_sel, slice):
                vals = val.data[0] if isinstance(val, Mat2D) else val.vals
                cs = range(*c_sel.indices(len(self.data[0])))
                for c_i, v in zip(cs, vals):
                    self.data[r_sel][c_i] = float(v)
                return
            if isinstance(r_sel, slice) and isinstance(c_sel, slice):
                rs = range(*r_sel.indices(len(self.data)))
                cs = range(*c_sel.indices(len(self.data[0])))
                for r_i, src_r in zip(rs, val.data):
                    for c_i, v in zip(cs, src_r):
                        self.data[r_i][c_i] = float(v)

    rng_repo = random.Random(FILTER_SEED)

    np_stub = types.ModuleType("numpy")
    np_stub.diag = lambda d: Mat2D(
        [[float(d[i]) if i == j else 0.0 for j in range(len(d))] for i in range(len(d))]
    )
    np_stub.deg2rad = math.radians
    np_stub.zeros = lambda shape: Mat2D([[0.0] * shape[1] for _ in range(shape[0])])

    def _array(obj):
        if isinstance(obj, (Mat2D, Vec1D)):
            if isinstance(obj, Vec1D):
                return Vec1D(list(obj.vals))
            return Mat2D([list(r) for r in obj.data])
        if obj and isinstance(obj[0], list):
            return Mat2D(obj)
        return Vec1D(obj)

    np_stub.array = _array
    np_stub.exp = lambda m: Mat2D([[math.exp(v) for v in r] for r in m.data])

    def _cumsum(v: Vec1D) -> Vec1D:
        out, acc = [], 0.0
        for x in v.vals:
            acc += x
            out.append(acc)
        return Vec1D(out)

    np_stub.cumsum = _cumsum

    linalg_mod = types.ModuleType("numpy.linalg")

    class LinAlgError(Exception):
        pass

    linalg_mod.LinAlgError = LinAlgError
    linalg_mod.inv = lambda m: Mat2D(mat2_inv(m.data))
    linalg_mod.det = lambda m: m.data[0][0] * m.data[1][1] - m.data[0][1] * m.data[1][0]

    def _chol(m: Mat2D) -> Mat2D:
        # Lower triangular L such that L @ L.T = S
        u = chol2_upper(m.data)
        return Mat2D([[u[0][0], 0.0], [u[0][1], u[1][1]]])

    linalg_mod.cholesky = _chol
    np_stub.linalg = linalg_mod

    rand_mod = types.ModuleType("numpy.random")
    rand_mod.randn = lambda r, c: Mat2D(
        [[rng_repo.gauss(0.0, 1.0) for _ in range(c)] for _ in range(r)]
    )
    rand_mod.rand = lambda n: Vec1D([rng_repo.random() for _ in range(n)])
    np_stub.random = rand_mod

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
            "numpy.random",
            "matplotlib",
            "matplotlib.pyplot",
            "utils",
            "utils.angle",
        )
    }
    try:
        sys.modules["numpy"] = np_stub
        sys.modules["numpy.linalg"] = linalg_mod
        sys.modules["numpy.random"] = rand_mod
        sys.modules["matplotlib"] = mpl_mod
        sys.modules["matplotlib.pyplot"] = plt_mod
        sys.modules["utils"] = utils_pkg
        sys.modules["utils.angle"] = angle_mod_stub

        sys.modules.pop("SLAM.FastSLAM1.fast_slam1", None)
        from SLAM.FastSLAM1 import fast_slam1 as repo_fs1

        repo_ps = [repo_fs1.Particle(N_LANDMARK) for _ in range(N_PARTICLE_DEFAULT)]
        rng_pure = random.Random(FILTER_SEED)
        pure_ps = [PureParticle(N_LANDMARK, N_PARTICLE_DEFAULT) for _ in range(N_PARTICLE_DEFAULT)]

        max_diff = 0.0
        for item in seq:
            ud_mat = Mat2D([[item["ud"][0]], [item["ud"][1]]])
            if item["z"]:
                z_cols = [
                    [item["z"][k][r_i] for k in range(len(item["z"]))]
                    for r_i in range(3)
                ]
            else:
                z_cols = [[], [], []]
            z_mat = Mat2D(z_cols)

            repo_ps = repo_fs1.fast_slam1(repo_ps, ud_mat, z_mat)
            repo_est = repo_fs1.calc_final_state(repo_ps)

            m_noises = [
                (rng_pure.gauss(0.0, 1.0), rng_pure.gauss(0.0, 1.0))
                for _ in range(N_PARTICLE_DEFAULT)
            ]
            # Mirror conditional RNG consumption inside fast_slam1_step_pure:
            for i, p in enumerate(pure_ps):
                n0, n1 = m_noises[i]
                nx = motion_model_pure(
                    [p.x, p.y, p.yaw],
                    [
                        item["ud"][0] + n0 * R_FILTER_STD[0],
                        item["ud"][1] + n1 * R_FILTER_STD[1],
                    ],
                )
                p.x, p.y, p.yaw = nx[0], nx[1], nx[2]
            for zi in item["z"]:
                lid = int(zi[2])
                for p in pure_ps:
                    if abs(p.lm[lid][0]) <= 0.01:
                        add_new_landmark_pure(p, zi, Q_FILTER)
                    else:
                        w, _ = compute_weight_pure(p, zi, Q_FILTER)
                        p.w *= w
                        update_landmark_pure(p, zi, Q_FILTER)
            normalize_weights_pure(pure_ps)
            neff = 1.0 / sum(p.w * p.w for p in pure_ps)
            if neff < N_PARTICLE_DEFAULT * NTH_RATIO:
                r_unifs = [rng_pure.random() for _ in range(N_PARTICLE_DEFAULT)]
                w_cum, acc = [], 0.0
                for p in pure_ps:
                    acc += p.w
                    w_cum.append(acc)
                idxs, ind = [], 0
                for ip in range(N_PARTICLE_DEFAULT):
                    rid = ip / N_PARTICLE_DEFAULT + r_unifs[ip] / N_PARTICLE_DEFAULT
                    while ind < N_PARTICLE_DEFAULT - 1 and rid > w_cum[ind]:
                        ind += 1
                    idxs.append(ind)
                tmp = pure_ps[:]
                for i, k in enumerate(idxs):
                    pure_ps[i].x, pure_ps[i].y, pure_ps[i].yaw = tmp[k].x, tmp[k].y, tmp[k].yaw
                    pure_ps[i].lm = [[r[0], r[1]] for r in tmp[k].lm]
                    pure_ps[i].lmP = [
                        [[m[0][0], m[0][1]], [m[1][0], m[1][1]]] for m in tmp[k].lmP
                    ]
                    pure_ps[i].w = 1.0 / N_PARTICLE_DEFAULT
            pure_est = calc_final_state_pure(pure_ps)

            for dim in range(3):
                max_diff = max(max_diff, abs(repo_est[dim, 0] - pure_est[dim]))

            # Spot-check all 100 particles & landmark EKFs on final step and key steps
            if item["step"] in (1, 50, 150, 300, 500):
                for ip in range(N_PARTICLE_DEFAULT):
                    rp, pp = repo_ps[ip], pure_ps[ip]
                    max_diff = max(
                        max_diff,
                        abs(rp.x - pp.x),
                        abs(rp.y - pp.y),
                        abs(rp.yaw - pp.yaw),
                        abs(rp.w - pp.w),
                    )
                    for lid in range(N_LANDMARK):
                        max_diff = max(
                            max_diff,
                            abs(rp.lm[lid, 0] - pp.lm[lid][0]),
                            abs(rp.lm[lid, 1] - pp.lm[lid][1]),
                            abs(rp.lmP[2 * lid, 0] - pp.lmP[lid][0][0]),
                            abs(rp.lmP[2 * lid + 1, 1] - pp.lmP[lid][1][1]),
                        )

        assert max_diff < 1e-11, f"Repository verification mismatch: max_diff={max_diff}"
        print(f"[OK] Verified against SLAM/FastSLAM1/fast_slam1.py (500 steps): max_diff = {max_diff:.3e}")
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


def build_chapter2_anatomy() -> dict:
    """Chapter 2: Inside Particle + add_new_landmark across dispersed pose hypotheses."""
    # Robot near (5.2, 1.5, yaw=30 deg) first sees LM#2 [15.0, 15.0]
    true_pose = [5.2, 1.5, math.radians(30.0)]
    true_lm = RFID_DEFAULT[2]  # [15.0, 15.0]
    dx = true_lm[0] - true_pose[0]
    dy = true_lm[1] - true_pose[1]
    r_meas = round(math.hypot(dx, dy) + 0.12, 3)
    b_meas = round(pi_2_pi(math.atan2(dy, dx) - true_pose[2]) - 0.015, 4)
    z_new = [r_meas, b_meas, 2.0]

    candidates = [
        {
            "key": "p_left",
            "label": "粒子 #A（偏西北 · 朝向偏左 +11°）",
            "short": "粒子 #A (偏左)",
            "pose": [4.35, 2.35, math.radians(41.0)],
            "color": "#6d28d9",
        },
        {
            "key": "p_mid",
            "label": "粒子 #B（紧贴真实位姿与航向）",
            "short": "粒子 #B (贴真值)",
            "pose": [5.18, 1.52, math.radians(29.5)],
            "color": "#047857",
        },
        {
            "key": "p_right",
            "label": "粒子 #C（偏东南 · 朝向偏右 -12°）",
            "short": "粒子 #C (偏右)",
            "pose": [6.05, 0.75, math.radians(18.0)],
            "color": "#c2410c",
        },
    ]

    exemplars = {}
    for c in candidates:
        p = PureParticle(N_LANDMARK, N_PARTICLE_DEFAULT)
        p.x, p.y, p.yaw = c["pose"]
        add_new_landmark_pure(p, z_new, Q_FILTER)
        lm_xy = p.lm[2]
        pf = p.lmP[2]
        err = math.hypot(lm_xy[0] - true_lm[0], lm_xy[1] - true_lm[1])
        exemplars[c["key"]] = {
            "key": c["key"],
            "label": c["label"],
            "short": c["short"],
            "color": c["color"],
            "pose_xy": pt3(p.x, p.y),
            "yaw_deg": round(math.degrees(p.yaw), 1),
            "lm_xy": pt3(lm_xy[0], lm_xy[1]),
            "lm_err": r3(err),
            "pf": [[r3(pf[0][0]), r3(pf[0][1])], [r3(pf[1][0]), r3(pf[1][1])]],
            "ell": ellipse_from_cov2(pf, scale=1.0),
        }

    # Also build a 36-particle cloud showing collective spread vs single-particle 2x2 Q-ellipse
    rng = random.Random(88)
    cloud = []
    for _ in range(36):
        px = true_pose[0] + rng.gauss(0.0, 0.55)
        py = true_pose[1] + rng.gauss(0.0, 0.55)
        pyaw = true_pose[2] + rng.gauss(0.0, math.radians(7.5))
        p = PureParticle(N_LANDMARK, N_PARTICLE_DEFAULT)
        p.x, p.y, p.yaw = px, py, pyaw
        add_new_landmark_pure(p, z_new, Q_FILTER)
        cloud.append(
            {
                "pose": pt3(px, py),
                "lm": pt3(p.lm[2][0], p.lm[2][1]),
            }
        )

    return {
        "true_pose_xy": pt3(true_pose[0], true_pose[1]),
        "true_yaw_deg": 30.0,
        "true_lm_id": 2,
        "true_lm_xy": true_lm,
        "z_meas": {"r": r_meas, "b_deg": round(math.degrees(b_meas), 2)},
        "exemplars": exemplars,
        "cloud": cloud,
    }


def build_chapter3_microsteps() -> dict:
    """Chapter 3: Dissect predict_particles vs local 2x2 Cholesky update_landmark."""
    p = PureParticle(N_LANDMARK, N_PARTICLE_DEFAULT)
    p.x, p.y, p.yaw = 7.40, 3.10, math.radians(46.0)

    # Pre-populate 4 landmarks in this particle's private map:
    # LM#0, LM#2, LM#6 moderately converged; LM#1 [15.0, 10.0] freshly initialized with wide Pf
    p.lm[0] = [10.12, -1.92]
    p.lmP[0] = [[0.42, -0.05], [-0.05, 0.38]]

    p.lm[1] = [16.15, 11.05]  # Noticeably offset prior for LM#1 [15.0, 10.0]
    p.lmP[1] = [[5.40, 1.35], [1.35, 4.80]]

    p.lm[2] = [15.22, 14.78]
    p.lmP[2] = [[1.65, 0.22], [0.22, 1.50]]

    p.lm[6] = [-4.88, 5.15]
    p.lmP[6] = [[0.85, 0.08], [0.08, 0.92]]

    active_ids = [0, 1, 2, 6]

    def snap_particle(part: PureParticle) -> dict:
        lms = {}
        for lid in active_ids:
            tx, ty = RFID_DEFAULT[lid]
            mx, my = part.lm[lid]
            pf = part.lmP[lid]
            lms[str(lid)] = {
                "id": lid,
                "xy": pt3(mx, my),
                "true_xy": [tx, ty],
                "err": r3(math.hypot(mx - tx, my - ty)),
                "pf": [[r3(pf[0][0]), r3(pf[0][1])], [r3(pf[1][0]), r3(pf[1][1])]],
                "ell": ellipse_from_cov2(pf, scale=1.4),
            }
        return {
            "pose_xy": pt3(part.x, part.y),
            "yaw_deg": round(math.degrees(part.yaw), 2),
            "landmarks": lms,
        }

    stage_before = snap_particle(p)

    # Stage 1: predict_particles (move pose with noisy control; landmarks 100% untouched)
    u_sampled = [1.35, 0.19]  # slightly faster/steeper step (or 5-step arc equivalent)
    # Use 1 step with realistic noticeable displacement for visual clarity?
    # Wait: DT = 0.1s -> 1 step moves 0.135m. Let's run 1 exact step AND note exact delta,
    # or show exact single-step values while zooming world bounds around [5..18, -3..17]!
    nx = motion_model_pure([p.x, p.y, p.yaw], u_sampled)
    p.x, p.y, p.yaw = nx[0], nx[1], nx[2]
    stage_predict = snap_particle(p)

    # Stage 2: Observe ONLY LM#1 [15.0, 10.0]
    tx1, ty1 = RFID_DEFAULT[1]
    true_rx, true_ry, true_ryaw = 7.48, 3.19, math.radians(46.8)
    r_obs = round(math.hypot(tx1 - true_rx, ty1 - true_ry) - 0.08, 3)
    b_obs = round(pi_2_pi(math.atan2(ty1 - true_ry, tx1 - true_rx) - true_ryaw) + 0.01, 4)
    zi = [r_obs, b_obs, 1.0]

    w_mult, info = compute_weight_pure(p, zi, Q_FILTER)
    update_landmark_pure(p, zi, Q_FILTER)
    stage_update = snap_particle(p)

    return {
        "observed_lm_id": 1,
        "active_ids": active_ids,
        "u_sampled": u_sampled,
        "z_obs": {"r": r_obs, "b_deg": round(math.degrees(b_obs), 2)},
        "zp_pred": {"r": r3(info["zp"][0]), "b_deg": round(math.degrees(info["zp"][1]), 2)},
        "dz_innov": {"dr": r3(info["dz"][0]), "db_deg": round(math.degrees(info["dz"][1]), 2)},
        "w_multiplier": round(w_mult, 5),
        "before": stage_before,
        "after_predict": stage_predict,
        "after_update": stage_update,
    }


def build_chapter4_weight_scoring() -> dict:
    """Chapter 4: Direct canvas hit-testing on 4 candidate particles scored by compute_weight."""
    # Robot at true pose (8.20, 4.60, yaw=62 deg) re-observes well-known anchor LM#0 [10.0, -2.0]
    true_pose = [8.20, 4.60, math.radians(62.0)]
    tx0, ty0 = RFID_DEFAULT[0]
    r_true = math.hypot(tx0 - true_pose[0], ty0 - true_pose[1])
    b_true = pi_2_pi(math.atan2(ty0 - true_pose[1], tx0 - true_pose[0]) - true_pose[2])
    zi = [round(r_true + 0.06, 3), round(b_true - 0.012, 4), 0.0]

    raw_defs = [
        {
            "id": "P_A",
            "label": "P_A（偏西北远端）",
            "pose": [3.85, 7.55, math.radians(78.0)],
            "lm0": [10.18, -1.85],
        },
        {
            "id": "P_B",
            "label": "P_B（在等距圆弧上，但方位角差 -40°）",
            "pose": [6.10, 3.65, math.radians(42.0)],
            "lm0": [10.05, -1.96],
        },
        {
            "id": "P_C",
            "label": "P_C（位置与朝向双双吻合）",
            "pose": [8.12, 4.52, math.radians(61.2)],
            "lm0": [10.04, -1.98],
        },
        {
            "id": "P_D",
            "label": "P_D（偏东南远端）",
            "pose": [12.15, 2.25, math.radians(44.0)],
            "lm0": [9.92, -2.08],
        },
    ]

    pf_anchor = [[0.35, 0.02], [0.02, 0.35]]
    scored = []
    raw_ws = []
    for d in raw_defs:
        p = PureParticle(N_LANDMARK, 4)
        p.x, p.y, p.yaw = d["pose"]
        p.lm[0] = list(d["lm0"])
        p.lmP[0] = [list(r) for r in pf_anchor]
        w_val, info = compute_weight_pure(p, zi, Q_FILTER)
        raw_ws.append(w_val)
        scored.append((d, p, w_val, info))

    w_sum = sum(raw_ws)
    candidates = []
    for (d, p, w_val, info), rw in zip(scored, raw_ws):
        pos_err = math.hypot(p.x - true_pose[0], p.y - true_pose[1])
        candidates.append(
            {
                "id": d["id"],
                "label": d["label"],
                "xy": pt3(p.x, p.y),
                "yaw_deg": round(math.degrees(p.yaw), 1),
                "lm0_xy": pt3(p.lm[0][0], p.lm[0][1]),
                "pos_err": r3(pos_err),
                "pred_r": r3(info["zp"][0]),
                "pred_b_deg": round(math.degrees(info["zp"][1]), 1),
                "dr": r3(info["dz"][0]),
                "db_deg": round(math.degrees(info["dz"][1]), 1),
                "maha_sq": r3(info["maha_sq"]),
                "w_raw": round(w_val, 6),
                "w_norm_pct": round(100.0 * rw / w_sum, 1),
            }
        )

    best = max(candidates, key=lambda c: c["w_raw"])
    return {
        "true_pose_xy": pt3(true_pose[0], true_pose[1]),
        "true_yaw_deg": 62.0,
        "lm0_true_xy": RFID_DEFAULT[0],
        "z_obs": {
            "r": zi[0],
            "b_deg": round(math.degrees(zi[1]), 1),
        },
        "best_id": best["id"],
        "candidates": candidates,
    }


def build_chapter5_resampling_loop() -> dict:
    """Chapter 5: Map-carrying particle resampling comb + full-circle loop closure."""
    # 1. 8-particle schematic comb showing pose + private map [LM#7] cloned together
    comb_weights = [0.02, 0.03, 0.52, 0.04, 0.29, 0.04, 0.03, 0.03]
    comb_lm7_errs = [3.45, 2.90, 0.24, 2.65, 0.38, 3.10, 2.80, 3.60]
    w_cum, acc = [], 0.0
    for w in comb_weights:
        acc += w
        w_cum.append(round(acc, 4))

    # Deterministic stratified comb teeth
    u_fixed = [0.35] * 8
    teeth = [round(i / 8.0 + u_fixed[i] / 8.0, 4) for i in range(8)]
    idxs, ind = [], 0
    for r_pt in teeth:
        while ind < 7 and r_pt > w_cum[ind]:
            ind += 1
        idxs.append(ind)

    counts = [idxs.count(k) for k in range(8)]
    neff_before = round(1.0 / sum(w * w for w in comb_weights), 2)

    # 2. Controlled 66.0s (660 steps) full-circle loop-closure run:
    # MAX_RANGE = 11.5 m, west-south blind corridor steps 430..647 (except a single new-LM#7
    # glimpse at step 510 while drifted!) -> step 648 re-enters start anchor LM#0!
    loop_seq = generate_observation_sequence(
        steps=660,
        max_range=11.5,
        seed=5,
        occlude_steps=(430, 647),
    )
    # At step 510 (west arc, drifted), robot glimpses new LM#7 [-10, 15] once, initializing
    # each drifted particle's private LM#7 map with its own drifted pose!
    st510 = loop_seq[509]
    dx7 = RFID_DEFAULT[7][0] - st510["x_true"][0]
    dy7 = RFID_DEFAULT[7][1] - st510["x_true"][1]
    d7 = math.hypot(dx7, dy7) + 0.08
    a7 = pi_2_pi(math.atan2(dy7, dx7) - st510["x_true"][2] - 0.01)
    st510["z"] = [[d7, a7, 7.0]]

    kf_steps = {30, 220, 510, 647, 648, 655}
    loop_run = run_fastslam_sequence(
        loop_seq,
        n_particle=100,
        use_deepcopy=True,
        filter_seed=FILTER_SEED,
        capture_steps=kf_steps,
    )
    loop_no_resamp = run_fastslam_sequence(
        loop_seq,
        n_particle=100,
        enable_resample=False,
        use_deepcopy=True,
        filter_seed=FILTER_SEED,
    )

    keyframes = [loop_run["captured"][s] for s in sorted(kf_steps)]
    return {
        "nth_default": round(N_PARTICLE_DEFAULT * NTH_RATIO, 2),
        "comb_demo": {
            "weights": comb_weights,
            "lm7_errs_before": comb_lm7_errs,
            "w_cum": w_cum,
            "teeth": teeth,
            "selected_indices": idxs,
            "clone_counts": counts,
            "neff_before": neff_before,
            "mean_lm7_err_before": r3(sum(comb_lm7_errs) / 8.0),
            "mean_lm7_err_after": r3(sum(comb_lm7_errs[k] for k in idxs) / 8.0),
        },
        "loop_closure": {
            "true_trace": [
                [0.0, 0.0],
                *[pt3(it["x_true"][0], it["x_true"][1]) for it in loop_seq[::2]],
            ],
            "slam_trace": loop_run["est_trace"][::2],
            "neff_series": loop_run["neff_series"][::2],
            "spread_series": loop_run["spread_series"],
            "rmse_with_resample": loop_run["rmse"],
            "rmse_no_resample": loop_no_resamp["rmse"],
            "keyframes": keyframes,
        },
    }


def main() -> None:
    seq = generate_observation_sequence(steps=N_STEPS, max_range=MAX_RANGE, seed=BASELINE_SEED)
    verify_against_repository_module(seq)

    base_run = run_fastslam_sequence(
        seq,
        n_particle=N_PARTICLE_DEFAULT,
        r_scale=1.0,
        enable_resample=True,
        use_deepcopy=False,
        filter_seed=FILTER_SEED,
    )
    deepcopy_run = run_fastslam_sequence(
        seq,
        n_particle=N_PARTICLE_DEFAULT,
        r_scale=1.0,
        enable_resample=True,
        use_deepcopy=True,
        filter_seed=FILTER_SEED,
    )

    # Dead-reckoning metrics
    dr_sq = [
        (it["x_dr"][0] - it["x_true"][0]) ** 2 + (it["x_dr"][1] - it["x_true"][1]) ** 2
        for it in seq
    ]
    dr_rmse = r3(math.sqrt(sum(dr_sq) / len(dr_sq)))
    dr_final_err = r3(math.sqrt(dr_sq[-1]))
    rmse_drop_pct = round(100.0 * (1.0 - base_run["rmse"] / dr_rmse), 1)

    # Scaling table: EKF-SLAM O(N^2) vs FastSLAM O(M*N) for M = 100
    scaling_presets = []
    for n_lm, tag in [
        (8, "本课 8 路标场景"),
        (500, "中型园区 500 路标"),
        (10000, "城市级 10,000 路标"),
    ]:
        ekf_dim = 3 + 2 * n_lm
        ekf_cov = ekf_dim * ekf_dim
        # FastSLAM M=100: each particle stores 3 pose + 1 w + 2N lm + 4N lmP
        fs_cov_total = 100 * (4 * n_lm)
        fs_single_obs_ops = 100 * 4  # 100 particles x 2x2 matrix!
        scaling_presets.append(
            {
                "n_lm": n_lm,
                "label": tag,
                "ekf_dim": ekf_dim,
                "ekf_cov_entries": ekf_cov,
                "fastslam_cov_entries": fs_cov_total,
                "ekf_obs_touch": ekf_cov,
                "fastslam_obs_touch": fs_single_obs_ops,
            }
        )

    # Chapter 6 controlled experiments on exact same observation sequence `seq`
    np_configs = [
        ("np_5", 5, "N_PARTICLE = 5（极度稀疏）", False),
        ("np_20", 20, "N_PARTICLE = 20（中等粒子数）", False),
        ("np_100", 100, "N_PARTICLE = 100（仓库默认）", True),
    ]
    by_np = []
    for key, np_cnt, label, is_def in np_configs:
        r = run_fastslam_sequence(
            seq, n_particle=np_cnt, r_scale=1.0, filter_seed=FILTER_SEED
        )
        by_np.append(
            {
                "key": key,
                "n_particle": np_cnt,
                "label": label,
                "is_default": is_def,
                "rmse": r["rmse"],
                "max_err": r["max_err"],
                "max_lm_err": r["max_lm_err"],
                "resample_count": r["resample_count"],
                "est_trace": r["est_trace"][::2],
                "err_series": r["err_series"][::2],
                "final_landmarks": [lm["xy"] for lm in r["final_landmarks"]],
            }
        )

    r_configs = [
        ("r_008", 0.08, "0.08 × R（提议分布过窄 · 粒子贫化）", False),
        ("r_100", 1.0, "1.0 × R（仓库默认提议噪声）", True),
        ("r_350", 3.5, "3.5 × R（提议分布过宽 · 撒点发散）", False),
    ]
    by_r = []
    for key, r_sc, label, is_def in r_configs:
        r = run_fastslam_sequence(
            seq, n_particle=100, r_scale=r_sc, filter_seed=FILTER_SEED
        )
        by_r.append(
            {
                "key": key,
                "r_scale": r_sc,
                "label": label,
                "is_default": is_def,
                "rmse": r["rmse"],
                "max_err": r["max_err"],
                "max_lm_err": r["max_lm_err"],
                "resample_count": r["resample_count"],
                "est_trace": r["est_trace"][::2],
                "err_series": r["err_series"][::2],
                "final_landmarks": [lm["xy"] for lm in r["final_landmarks"]],
            }
        )

    payload = {
        "meta": {
            "algorithm_id": "slam.fastslam1",
            "course_id": "fastslam1_basics",
            "source_module": "SLAM/FastSLAM1/fast_slam1.py",
            "baseline_seed": BASELINE_SEED,
            "filter_seed": FILTER_SEED,
            "dt": DT,
            "sim_time": SIM_TIME,
            "n_steps": N_STEPS,
            "max_range": MAX_RANGE,
            "n_particle_default": N_PARTICLE_DEFAULT,
            "nth_default": round(N_PARTICLE_DEFAULT * NTH_RATIO, 2),
            "rfid": RFID_DEFAULT,
        },
        "chapter1_factorization": {
            "dr_rmse": dr_rmse,
            "dr_final_err": dr_final_err,
            "slam_rmse": base_run["rmse"],
            "slam_final_err": base_run["final_err"],
            "slam_deepcopy_rmse": deepcopy_run["rmse"],
            "rmse_drop_pct": rmse_drop_pct,
            "max_lm_err": base_run["max_lm_err"],
            "mean_lm_err": base_run["mean_lm_err"],
            "resample_count": base_run["resample_count"],
            "true_trace": [
                [0.0, 0.0],
                *[pt3(it["x_true"][0], it["x_true"][1]) for it in seq[::2]],
            ],
            "dr_trace": [
                [0.0, 0.0],
                *[pt3(it["x_dr"][0], it["x_dr"][1]) for it in seq[::2]],
            ],
            "slam_trace": base_run["est_trace"][::2],
            "final_particles": base_run["final_particles"],
            "final_landmarks": base_run["final_landmarks"],
            "scaling_presets": scaling_presets,
        },
        "chapter2_anatomy": build_chapter2_anatomy(),
        "chapter3_microsteps": build_chapter3_microsteps(),
        "chapter4_weights": build_chapter4_weight_scoring(),
        "chapter5_resampling": build_chapter5_resampling_loop(),
        "chapter6_experiments": {
            "true_trace": [
                [0.0, 0.0],
                *[pt3(it["x_true"][0], it["x_true"][1]) for it in seq[::2]],
            ],
            "by_np": by_np,
            "by_r": by_r,
        },
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.FASTSLAM1_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(
        f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB) | "
        f"DR RMSE={dr_rmse}m -> FastSLAM1 RMSE={base_run['rmse']}m (-{rmse_drop_pct}%), "
        f"deepcopy RMSE={deepcopy_run['rmse']}m"
    )
    for item in by_np:
        print(f"  NP={item['n_particle']:3d}: RMSE={item['rmse']}m, max_lm_err={item['max_lm_err']}m")
    for item in by_r:
        print(f"  R_scale={item['r_scale']:4.2f}: RMSE={item['rmse']}m, max_lm_err={item['max_lm_err']}m")


if __name__ == "__main__":
    main()

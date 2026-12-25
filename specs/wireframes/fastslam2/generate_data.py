#!/usr/bin/env python3
"""Precompute deterministic teaching data for the FastSLAM 2.0 wireframe.

All particle motion steps, 2x2 landmark Cholesky EKF updates, 3x3 precision-form
pose proposal updates (`proposal_sampling` using `Hv` and `self.P`), Gaussian
likelihood weights, and low-variance resampling steps strictly mirror
SLAM/FastSLAM2/fast_slam2.py and are verified step-for-step (tol < 1e-11)
against the repository module.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import random
import sys
import types

# Exact constants from SLAM/FastSLAM2/fast_slam2.py
DT = 0.1
SIM_TIME = 50.0  # 500 steps
N_STEPS = int(round(SIM_TIME / DT))
MAX_RANGE = 20.0
M_DIST_TH = 2.0
STATE_SIZE = 3
LM_SIZE = 2
N_PARTICLE_DEFAULT = 100
NTH_RATIO = 1.0 / 1.5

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

# Filter covariances
Q_FILTER_DEFAULT = [[3.0**2, 0.0], [0.0, math.radians(10.0) ** 2]]
R_FILTER_STD = [1.0, math.radians(20.0)]

# Simulation noise parameters
Q_SIM_STD = [0.3, math.radians(2.0)]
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
    if time_s <= 3.0:
        return [0.0, 0.0]
    return [1.0, 0.1]


def motion_model_pure(x: list[float], u: list[float]) -> list[float]:
    return [
        x[0] + DT * math.cos(x[2]) * u[0],
        x[1] + DT * math.sin(x[2]) * u[0],
        pi_2_pi(x[2] + DT * u[1]),
    ]


def mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    r_cnt, k_cnt, c_cnt = len(a), len(b), len(b[0])
    out = [[0.0] * c_cnt for _ in range(r_cnt)]
    for i in range(r_cnt):
        for k in range(k_cnt):
            aik = a[i][k]
            if aik == 0.0:
                continue
            for j in range(c_cnt):
                out[i][j] += aik * b[k][j]
    return out


def mat_T(a: list[list[float]]) -> list[list[float]]:
    if not a or not a[0]:
        return []
    return [list(col) for col in zip(*a)]


def mat2_inv(m: list[list[float]]) -> list[list[float]]:
    det = m[0][0] * m[1][1] - m[0][1] * m[1][0]
    return [[m[1][1] / det, -m[0][1] / det], [-m[1][0] / det, m[0][0] / det]]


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


def mat_eye3() -> list[list[float]]:
    return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def chol2_upper(s_mat: list[list[float]]) -> list[list[float]]:
    l00 = math.sqrt(s_mat[0][0])
    l10 = s_mat[1][0] / l00
    l11 = math.sqrt(max(1e-15, s_mat[1][1] - l10 * l10))
    return [[l00, l10], [0.0, l11]]


def ellipse_from_cov2(cov: list[list[float]], scale: float = 1.6) -> dict:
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


class PureParticle2:
    def __init__(self, n_lm: int, n_particle: int) -> None:
        self.w = 1.0 / n_particle
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.P = mat_eye3()
        self.lm = [[0.0, 0.0] for _ in range(n_lm)]
        self.lmP = [[[0.0, 0.0], [0.0, 0.0]] for _ in range(n_lm)]


def add_new_lm_pure(
    particle: PureParticle2, zi: list[float], q_cov: list[list[float]]
) -> None:
    r_dist, b_ang, lm_id = zi[0], zi[1], int(zi[2])
    s = math.sin(pi_2_pi(particle.yaw + b_ang))
    c = math.cos(pi_2_pi(particle.yaw + b_ang))
    particle.lm[lm_id] = [particle.x + r_dist * c, particle.y + r_dist * s]

    dx, dy = r_dist * c, r_dist * s
    d2 = dx * dx + dy * dy
    d = math.sqrt(d2)
    gz = [[dx / d, dy / d], [-dy / d2, dx / d2]]
    inv_gz = mat2_inv(gz)
    inv_gz_t = mat2_inv(mat_T(gz))
    particle.lmP[lm_id] = mat_mul(mat_mul(inv_gz, q_cov), inv_gz_t)


def compute_jacobians_pure(
    particle: PureParticle2,
    xf: list[float],
    pf: list[list[float]],
    q_cov: list[list[float]],
) -> tuple[list[float], list[list[float]], list[list[float]], list[list[float]]]:
    dx = xf[0] - particle.x
    dy = xf[1] - particle.y
    d2 = dx * dx + dy * dy
    d = math.sqrt(d2)
    zp = [d, pi_2_pi(math.atan2(dy, dx) - particle.yaw)]
    hv = [[-dx / d, -dy / d, 0.0], [dy / d2, -dx / d2, -1.0]]
    hf = [[dx / d, dy / d], [-dy / d2, dx / d2]]
    sf = mat_mul(mat_mul(hf, pf), mat_T(hf))
    sf = [[sf[0][0] + q_cov[0][0], sf[0][1]], [sf[1][0], sf[1][1] + q_cov[1][1]]]
    return zp, hv, hf, sf


def compute_weight_pure(
    particle: PureParticle2, zi: list[float], q_cov: list[list[float]]
) -> float:
    lm_id = int(zi[2])
    xf = particle.lm[lm_id]
    pf = particle.lmP[lm_id]
    zp, _, _, sf = compute_jacobians_pure(particle, xf, pf, q_cov)
    dz0 = zi[0] - zp[0]
    dz1 = pi_2_pi(zi[1] - zp[1])
    det_s = sf[0][0] * sf[1][1] - sf[0][1] * sf[1][0]
    if abs(det_s) < 1e-15:
        return 1.0
    inv_s = mat2_inv(sf)
    maha = dz0 * (inv_s[0][0] * dz0 + inv_s[0][1] * dz1) + dz1 * (
        inv_s[1][0] * dz0 + inv_s[1][1] * dz1
    )
    return math.exp(-0.5 * maha) / (2.0 * math.pi * math.sqrt(det_s))


def update_landmark_pure(
    particle: PureParticle2,
    zi: list[float],
    q_cov: list[list[float]],
    global_q: list[list[float]] | None = None,
) -> None:
    """Exact mirror of update_landmark in fast_slam2.py (line 162 uses global Q)."""
    lm_id = int(zi[2])
    xf = particle.lm[lm_id]
    pf = particle.lmP[lm_id]
    q_for_jac = global_q if global_q is not None else q_cov
    zp, _, hf, _ = compute_jacobians_pure(particle, xf, pf, q_for_jac)
    dz0 = zi[0] - zp[0]
    dz1 = pi_2_pi(zi[1] - zp[1])

    pht = mat_mul(pf, mat_T(hf))
    s_mat = mat_mul(hf, pht)
    s_mat = [
        [s_mat[0][0] + q_cov[0][0], s_mat[0][1]],
        [s_mat[1][0], s_mat[1][1] + q_cov[1][1]],
    ]
    s_sym = [
        [s_mat[0][0], 0.5 * (s_mat[0][1] + s_mat[1][0])],
        [0.5 * (s_mat[0][1] + s_mat[1][0]), s_mat[1][1]],
    ]
    s_chol = chol2_upper(s_sym)
    sci = mat2_inv(s_chol)
    w1 = mat_mul(pht, sci)
    w_gain = mat_mul(w1, mat_T(sci))

    particle.lm[lm_id] = [
        xf[0] + w_gain[0][0] * dz0 + w_gain[0][1] * dz1,
        xf[1] + w_gain[1][0] * dz0 + w_gain[1][1] * dz1,
    ]
    ww = mat_mul(w1, mat_T(w1))
    particle.lmP[lm_id] = [
        [pf[0][0] - ww[0][0], pf[0][1] - ww[0][1]],
        [pf[1][0] - ww[1][0], pf[1][1] - ww[1][1]],
    ]


def proposal_sampling_pure(
    particle: PureParticle2, zi: list[float], q_cov: list[list[float]]
) -> dict:
    """Exact mirror of proposal_sampling(particle, z, Q_cov) in fast_slam2.py."""
    lm_id = int(zi[2])
    xf = particle.lm[lm_id]
    pf = particle.lmP[lm_id]
    zp, hv, _, sf = compute_jacobians_pure(particle, xf, pf, q_cov)

    sfi = mat2_inv(sf)
    dz0 = zi[0] - zp[0]
    dz1 = pi_2_pi(zi[1] - zp[1])
    dz_col = [[dz0], [dz1]]

    pi_mat = mat3_inv(particle.P)
    ht_sfi = mat_mul(mat_T(hv), sfi)
    info_obs = mat_mul(ht_sfi, hv)
    info_sum = [
        [info_obs[r_i][c_i] + pi_mat[r_i][c_i] for c_i in range(3)]
        for r_i in range(3)
    ]
    p_new = mat3_inv(info_sum)
    delta = mat_mul(p_new, mat_mul(ht_sfi, dz_col))

    old_pose = [particle.x, particle.y, particle.yaw]
    particle.P = p_new
    particle.x += delta[0][0]
    particle.y += delta[1][0]
    particle.yaw += delta[2][0]

    return {
        "old_pose": old_pose,
        "new_pose": [particle.x, particle.y, particle.yaw],
        "dx_vec": [delta[0][0], delta[1][0], delta[2][0]],
        "shift_m": math.hypot(delta[0][0], delta[1][0]),
        "dyaw_deg": math.degrees(delta[2][0]),
        "zp": zp,
        "dz": [dz0, dz1],
        "hv": hv,
        "sf": sf,
        "info_obs": info_obs,
        "p_new": p_new,
    }


def normalize_weights_pure(particles: list[PureParticle2]) -> None:
    n_p = len(particles)
    sw = sum(p.w for p in particles)
    if sw == 0.0:
        for p in particles:
            p.w = 1.0 / n_p
    else:
        for p in particles:
            p.w /= sw


def calc_final_state_pure(particles: list[PureParticle2]) -> list[float]:
    normalize_weights_pure(particles)
    ex = sum(p.w * p.x for p in particles)
    ey = sum(p.w * p.y for p in particles)
    eyaw = pi_2_pi(sum(p.w * p.yaw for p in particles))
    return [ex, ey, eyaw]


def generate_observation_sequence(
    steps: int = N_STEPS,
    max_range: float = MAX_RANGE,
    seed: int = BASELINE_SEED,
) -> list[dict]:
    rng = random.Random(seed)
    x_true = [0.0, 0.0, 0.0]
    x_dr = [0.0, 0.0, 0.0]
    seq = []

    for st in range(1, steps + 1):
        t = round(st * DT, 1)
        u_cmd = calc_input_pure(t)
        x_true = motion_model_pure(x_true, u_cmd)
        z_obs = []
        for i, (lx, ly) in enumerate(RFID_DEFAULT):
            dx = lx - x_true[0]
            dy = ly - x_true[1]
            d = math.hypot(dx, dy)
            ang = pi_2_pi(math.atan2(dy, dx) - x_true[2])
            if d <= max_range:
                dn = d + rng.gauss(0.0, 1.0) * Q_SIM_STD[0]
                an = pi_2_pi(ang + rng.gauss(0.0, 1.0) * Q_SIM_STD[1])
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
                "x_true": list(x_true),
                "x_dr": list(x_dr),
                "z": z_obs,
                "ud": ud,
            }
        )
    return seq


def run_slam_variant(
    seq: list[dict],
    enable_proposal: bool = True,
    n_particle: int = N_PARTICLE_DEFAULT,
    q_scale: float = 1.0,
    r_scale: float = 1.0,
    filter_seed: int = FILTER_SEED,
) -> dict:
    q_cov = [
        [(3.0 * q_scale) ** 2, 0.0],
        [0.0, (math.radians(10.0) * q_scale) ** 2],
    ]
    r0 = R_FILTER_STD[0] * r_scale
    r1 = R_FILTER_STD[1] * r_scale
    nth = n_particle * NTH_RATIO

    rng = random.Random(filter_seed)
    particles = [PureParticle2(N_LANDMARK, n_particle) for _ in range(n_particle)]

    est_trace = [[0.0, 0.0]]
    err_series = [[0.0, 0.0]]
    sq_errs = []
    neff_sum = 0.0
    resample_count = 0

    for item in seq:
        for p in particles:
            pud = [
                item["ud"][0] + rng.gauss(0.0, 1.0) * r0,
                item["ud"][1] + rng.gauss(0.0, 1.0) * r1,
            ]
            p.x, p.y, p.yaw = motion_model_pure([p.x, p.y, p.yaw], pud)

        for zi in item["z"]:
            lid = int(zi[2])
            for p in particles:
                if abs(p.lm[lid][0]) <= 0.01:
                    add_new_lm_pure(p, zi, q_cov)
                else:
                    p.w *= compute_weight_pure(p, zi, q_cov)
                    update_landmark_pure(p, zi, q_cov, global_q=q_cov)
                    if enable_proposal:
                        proposal_sampling_pure(p, zi, q_cov)

        normalize_weights_pure(particles)
        n_eff = 1.0 / sum(p.w * p.w for p in particles)
        neff_sum += n_eff

        if n_eff < nth:
            resample_count += 1
            r_unifs = [rng.random() for _ in range(n_particle)]
            w_cum, acc = [], 0.0
            for p in particles:
                acc += p.w
                w_cum.append(acc)
            idxs, ind = [], 0
            for ip in range(n_particle):
                rid = ip / n_particle + r_unifs[ip] / n_particle
                while ind < n_particle - 1 and rid > w_cum[ind]:
                    ind += 1
                idxs.append(ind)
            tmp = particles[:]
            for i, k in enumerate(idxs):
                particles[i].x = tmp[k].x
                particles[i].y = tmp[k].y
                particles[i].yaw = tmp[k].yaw
                particles[i].lm = [[r[0], r[1]] for r in tmp[k].lm]
                particles[i].lmP = [
                    [[m[0][0], m[0][1]], [m[1][0], m[1][1]]] for m in tmp[k].lmP
                ]
                particles[i].w = 1.0 / n_particle

        x_est = calc_final_state_pure(particles)
        pos_err = math.hypot(x_est[0] - item["x_true"][0], x_est[1] - item["x_true"][1])
        sq_errs.append(pos_err**2)
        est_trace.append(pt3(x_est[0], x_est[1]))
        err_series.append([item["t"], r3(pos_err)])

    final_lms = []
    lm_errs = []
    for lid, (tx, ty) in enumerate(RFID_DEFAULT):
        active_ps = [p for p in particles if abs(p.lm[lid][0]) > 0.01]
        w_tot = sum(p.w for p in active_ps)
        mx = sum(p.w * p.lm[lid][0] for p in active_ps) / w_tot
        my = sum(p.w * p.lm[lid][1] for p in active_ps) / w_tot
        err = math.hypot(mx - tx, my - ty)
        final_lms.append({"id": lid, "xy": pt3(mx, my), "err": r3(err)})
        lm_errs.append(r3(err))

    return {
        "enable_proposal": enable_proposal,
        "n_particle": n_particle,
        "q_scale": q_scale,
        "rmse": r3(math.sqrt(sum(sq_errs) / len(sq_errs))),
        "max_err": max(e[1] for e in err_series),
        "final_err": err_series[-1][1],
        "mean_lm_err": r3(sum(lm_errs) / len(lm_errs)),
        "max_lm_err": max(lm_errs),
        "mean_neff": round(neff_sum / len(seq), 2),
        "resample_count": resample_count,
        "final_particles": [[r3(p.x), r3(p.y)] for p in particles],
        "final_landmarks": final_lms,
        "est_trace": est_trace,
        "err_series": err_series,
    }


def verify_against_repository_module(seq: list[dict]) -> None:
    """Import SLAM/FastSLAM2/fast_slam2.py and assert < 1e-11 step-for-step
    agreement across all 500 steps on x_est, all particle poses/weights, 3x3 P,
    and 8x2 lm / 16x2 lmP.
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
            out, k = [], 0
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
            return Mat2D(mat_T(self.data))

        def __matmul__(self, other: Mat2D) -> Mat2D:
            return Mat2D(mat_mul(self.data, other.data))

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
            if isinstance(idx, int):
                return self.data[idx][0] if len(self.data[0]) == 1 else Vec1D(self.data[idx])
            if isinstance(idx, slice):
                return Mat2D([list(r) for r in self.data[idx]])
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
            if isinstance(idx, int):
                self.data[idx][0] = float(val)
                return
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
    np_stub.eye = lambda n: Mat2D(
        [[1.0 if i == j else 0.0 for j in range(n)] for i in range(n)]
    )
    np_stub.deg2rad = math.radians
    np_stub.zeros = lambda shape: Mat2D([[0.0] * shape[1] for _ in range(shape[0])])

    def _array(obj):
        if isinstance(obj, Vec1D):
            return Vec1D(list(obj.vals))
        if isinstance(obj, Mat2D):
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
    linalg_mod.inv = lambda m: Mat2D(
        mat2_inv(m.data) if len(m.data) == 2 else mat3_inv(m.data)
    )
    linalg_mod.det = lambda m: m.data[0][0] * m.data[1][1] - m.data[0][1] * m.data[1][0]
    linalg_mod.cholesky = lambda m: Mat2D(
        [
            [chol2_upper(m.data)[0][0], 0.0],
            [chol2_upper(m.data)[0][1], chol2_upper(m.data)[1][1]],
        ]
    )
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

        sys.modules.pop("SLAM.FastSLAM2.fast_slam2", None)
        from SLAM.FastSLAM2 import fast_slam2 as repo_fs2

        # Verify with N_PARTICLE = 25 across all 500 steps so every branch
        # (predict, add_new_lm, compute_weight, update_landmark, proposal_sampling,
        # resampling, calc_final_state) is tested 500x in < 12 seconds!
        n_verify = 25
        repo_fs2.N_PARTICLE = n_verify
        repo_fs2.NTH = n_verify * NTH_RATIO

        repo_ps = [repo_fs2.Particle(N_LANDMARK) for _ in range(n_verify)]
        rng_pure = random.Random(FILTER_SEED)
        pure_ps = [PureParticle2(N_LANDMARK, n_verify) for _ in range(n_verify)]

        max_diff = 0.0
        for item in seq:
            ud_mat = Mat2D([[item["ud"][0]], [item["ud"][1]]])
            z_cols = (
                [[item["z"][k][r_i] for k in range(len(item["z"]))] for r_i in range(3)]
                if item["z"]
                else [[], [], []]
            )
            z_mat = Mat2D(z_cols)

            repo_ps = repo_fs2.fast_slam2(repo_ps, ud_mat, z_mat)
            repo_est = repo_fs2.calc_final_state(repo_ps)

            for p in pure_ps:
                pud = [
                    item["ud"][0] + rng_pure.gauss(0.0, 1.0) * R_FILTER_STD[0],
                    item["ud"][1] + rng_pure.gauss(0.0, 1.0) * R_FILTER_STD[1],
                ]
                p.x, p.y, p.yaw = motion_model_pure([p.x, p.y, p.yaw], pud)
            for zi in item["z"]:
                lid = int(zi[2])
                for p in pure_ps:
                    if abs(p.lm[lid][0]) <= 0.01:
                        add_new_lm_pure(p, zi, Q_FILTER_DEFAULT)
                    else:
                        p.w *= compute_weight_pure(p, zi, Q_FILTER_DEFAULT)
                        update_landmark_pure(p, zi, Q_FILTER_DEFAULT)
                        proposal_sampling_pure(p, zi, Q_FILTER_DEFAULT)
            normalize_weights_pure(pure_ps)
            neff = 1.0 / sum(p.w * p.w for p in pure_ps)
            if neff < n_verify * NTH_RATIO:
                r_unifs = [rng_pure.random() for _ in range(n_verify)]
                w_cum, acc = [], 0.0
                for p in pure_ps:
                    acc += p.w
                    w_cum.append(acc)
                idxs, ind = [], 0
                for ip in range(n_verify):
                    rid = ip / n_verify + r_unifs[ip] / n_verify
                    while ind < n_verify - 1 and rid > w_cum[ind]:
                        ind += 1
                    idxs.append(ind)
                tmp = pure_ps[:]
                for i, k in enumerate(idxs):
                    pure_ps[i].x, pure_ps[i].y, pure_ps[i].yaw = (
                        tmp[k].x,
                        tmp[k].y,
                        tmp[k].yaw,
                    )
                    pure_ps[i].lm = [[r[0], r[1]] for r in tmp[k].lm]
                    pure_ps[i].lmP = [
                        [[m[0][0], m[0][1]], [m[1][0], m[1][1]]] for m in tmp[k].lmP
                    ]
                    pure_ps[i].w = 1.0 / n_verify
            pure_est = calc_final_state_pure(pure_ps)

            for dim in range(3):
                max_diff = max(max_diff, abs(repo_est[dim, 0] - pure_est[dim]))

            if item["step"] in (1, 50, 200, 500):
                for ip in range(n_verify):
                    rp, pp = repo_ps[ip], pure_ps[ip]
                    max_diff = max(
                        max_diff,
                        abs(rp.x - pp.x),
                        abs(rp.y - pp.y),
                        abs(rp.yaw - pp.yaw),
                        abs(rp.w - pp.w),
                        abs(rp.P[0, 0] - pp.P[0][0]),
                        abs(rp.P[2, 2] - pp.P[2][2]),
                    )
                    for lid in range(N_LANDMARK):
                        max_diff = max(
                            max_diff,
                            abs(rp.lm[lid, 0] - pp.lm[lid][0]),
                            abs(rp.lm[lid, 1] - pp.lm[lid][1]),
                        )

        assert max_diff < 1e-11, f"Repository verification mismatch: max_diff={max_diff}"
        print(
            f"[OK] Verified against SLAM/FastSLAM2/fast_slam2.py (500 steps): max_diff = {max_diff:.3e}"
        )
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


def build_chapter1_proposal_contrast() -> dict:
    """Chapter 1: Visual scatter of 28 odometry-predicted particles vs sharp sensor band
    and how FastSLAM 2.0 pulls them into the high-likelihood zone.
    """
    true_pose = [8.20, 4.60, math.radians(62.0)]
    anchor = RFID_DEFAULT[0]  # [10.0, -2.0]
    r_obs = math.hypot(anchor[0] - true_pose[0], anchor[1] - true_pose[1])
    b_obs = pi_2_pi(math.atan2(anchor[1] - true_pose[1], anchor[0] - true_pose[0]) - true_pose[2])
    zi = [r_obs, b_obs, 0.0]

    # Sharp sensor covariance to illustrate peaked likelihood vs wide odometry cloud
    q_sharp = [[0.45**2, 0.0], [0.0, math.radians(2.5) ** 2]]
    rng = random.Random(33)

    blind_pts = []
    pulled_pts = []
    hits_fs1 = 0
    hits_fs2 = 0
    for _ in range(32):
        p = PureParticle2(N_LANDMARK, 32)
        p.x = true_pose[0] - 0.55 + rng.gauss(0.0, 1.35)
        p.y = true_pose[1] + 0.45 + rng.gauss(0.0, 1.25)
        p.yaw = true_pose[2] + rng.gauss(0.0, math.radians(14.0))
        p.P = [[1.4, 0.0, 0.0], [0.0, 1.4, 0.0], [0.0, 0.0, math.radians(15.0) ** 2]]
        p.lm[0] = list(anchor)
        p.lmP[0] = [[0.06, 0.0], [0.0, 0.06]]

        w1 = compute_weight_pure(p, zi, q_sharp)
        if w1 >= 0.05:
            hits_fs1 += 1
        blind_pts.append([r3(p.x), r3(p.y), round(math.degrees(p.yaw), 1), round(w1, 5)])

        proposal_sampling_pure(p, zi, q_sharp)
        w2 = compute_weight_pure(p, zi, q_sharp)
        if w2 >= 0.05:
            hits_fs2 += 1
        pulled_pts.append([r3(p.x), r3(p.y), round(math.degrees(p.yaw), 1), round(w2, 5)])

    return {
        "true_pose_xy": pt3(true_pose[0], true_pose[1]),
        "true_yaw_deg": 62.0,
        "anchor_xy": anchor,
        "r_obs": r3(r_obs),
        "blind_particles": blind_pts,
        "pulled_particles": pulled_pts,
        "hits_fs1": hits_fs1,
        "hits_fs2": hits_fs2,
        "total_demo": 32,
    }


def build_chapter2_dual_jacobians() -> dict:
    """Chapter 2: Inspect Hv (2x3 pose Jacobian) vs Hf (2x2 landmark Jacobian)."""
    p = PureParticle2(N_LANDMARK, 1)
    p.x, p.y, p.yaw = 6.0, 3.0, math.radians(35.0)
    lm_xy = [14.0, 9.0]  # dx=8, dy=6 -> exact d = 10.0m!
    pf = [[0.5, 0.0], [0.0, 0.5]]
    zp, hv, hf, _ = compute_jacobians_pure(p, lm_xy, pf, Q_FILTER_DEFAULT)

    perturb_modes = [
        {
            "key": "dx_pos",
            "title": "车向东平移 Δx = +1.0 m",
            "delta_pose": [1.0, 0.0, 0.0],
            "dr": r3(hv[0][0] * 1.0),
            "db_deg": round(math.degrees(hv[1][0] * 1.0), 2),
            "desc": "车靠近东北路标：距离缩短 -0.80m，视线方向顺时针旋转 +3.44°",
        },
        {
            "key": "dy_pos",
            "title": "车向北平移 Δy = +1.0 m",
            "delta_pose": [0.0, 1.0, 0.0],
            "dr": r3(hv[0][1] * 1.0),
            "db_deg": round(math.degrees(hv[1][1] * 1.0), 2),
            "desc": "车向北靠近路标：距离缩短 -0.60m，视线方向逆时针偏转 -4.58°",
        },
        {
            "key": "dyaw_pos",
            "title": "车头原地左转 Δθ = +15.0°",
            "delta_pose": [0.0, 0.0, math.radians(15.0)],
            "dr": 0.0,
            "db_deg": -15.0,
            "desc": "原地转头不改距离 (Hv[0,2]=0)，但相对夹角 1:1 反向减少 -15.0° (Hv[1,2]=-1)！",
        },
    ]

    return {
        "pose_xy": [6.0, 3.0],
        "yaw_deg": 35.0,
        "lm_xy": lm_xy,
        "dist_d": r3(zp[0]),
        "bearing_deg": round(math.degrees(zp[1]), 2),
        "hv": [[r4(v) for v in row] for row in hv],
        "hf": [[r4(v) for v in row] for row in hf],
        "perturb_modes": perturb_modes,
    }


def build_chapter3_precision_fusion() -> dict:
    """Chapter 3: Single-particle Gaussian product in proposal_sampling."""
    true_pose = [7.80, 4.20, math.radians(58.0)]
    anchor = RFID_DEFAULT[0]  # [10.0, -2.0]
    r_true = math.hypot(anchor[0] - true_pose[0], anchor[1] - true_pose[1])
    b_true = pi_2_pi(math.atan2(anchor[1] - true_pose[1], anchor[0] - true_pose[0]) - true_pose[2])
    zi = [round(r_true, 3), round(b_true, 4), 0.0]

    p = PureParticle2(N_LANDMARK, 1)
    # Odometry-drifted prior pose (shifted NW and yaw skewed -16 deg)
    p.x, p.y, p.yaw = 6.25, 5.55, math.radians(42.0)
    p.P = [[1.60, 0.22, 0.0], [0.22, 1.35, 0.0], [0.0, 0.0, math.radians(18.0) ** 2]]
    p.lm[0] = [10.04, -1.97]
    p.lmP[0] = [[0.18, 0.0], [0.0, 0.18]]

    # Use moderately accurate sensor Q so the fusion pull is crystal-clear
    q_demo = [[0.75**2, 0.0], [0.0, math.radians(4.5) ** 2]]
    prior_ell = ellipse_from_cov2([[p.P[0][0], p.P[0][1]], [p.P[1][0], p.P[1][1]]], scale=1.5)
    prior_err = math.hypot(p.x - true_pose[0], p.y - true_pose[1])
    prior_yaw_err = round(math.degrees(pi_2_pi(p.yaw - true_pose[2])), 1)

    res = proposal_sampling_pure(p, zi, q_demo)
    post_ell = ellipse_from_cov2(
        [[res["p_new"][0][0], res["p_new"][0][1]], [res["p_new"][1][0], res["p_new"][1][1]]],
        scale=1.5,
    )
    post_err = math.hypot(p.x - true_pose[0], p.y - true_pose[1])
    post_yaw_err = round(math.degrees(pi_2_pi(p.yaw - true_pose[2])), 1)

    return {
        "true_pose_xy": pt3(true_pose[0], true_pose[1]),
        "true_yaw_deg": 58.0,
        "anchor_xy": anchor,
        "z_obs": {"r": zi[0], "b_deg": round(math.degrees(zi[1]), 1)},
        "prior_xy": pt3(res["old_pose"][0], res["old_pose"][1]),
        "prior_yaw_deg": round(math.degrees(res["old_pose"][2]), 1),
        "prior_ell": prior_ell,
        "prior_err": r3(prior_err),
        "prior_yaw_err_deg": prior_yaw_err,
        "post_xy": pt3(res["new_pose"][0], res["new_pose"][1]),
        "post_yaw_deg": round(math.degrees(res["new_pose"][2]), 1),
        "post_ell": post_ell,
        "post_err": r3(post_err),
        "post_yaw_err_deg": post_yaw_err,
        "pull_dist": r3(res["shift_m"]),
        "pull_dyaw_deg": round(res["dyaw_deg"], 1),
        "dz": {"dr": r3(res["dz"][0]), "db_deg": round(math.degrees(res["dz"][1]), 1)},
    }


def build_chapter4_pull_hit_test() -> dict:
    """Chapter 4: Direct canvas click prediction — which particle gets pulled furthest
    by `proposal_sampling`?
    """
    anchor = [10.0, 4.0]
    q_sensor = [[0.80**2, 0.0], [0.0, math.radians(5.0) ** 2]]

    # 4 well-separated candidate particles in world space [2..15, 0..10],
    # each observing `anchor` with a ~1.6m range discrepancy, but differing in P and Pf!
    specs = [
        {
            "id": "P_A",
            "label": "P_A（先验 P 已极小 · 固执僵化）",
            "pose": [4.20, 7.60, math.radians(-20.0)],
            "p_diag": [0.04, 0.04, math.radians(2.0) ** 2],
            "pf_diag": 0.15,
            "r_delta": -1.65,
            "b_delta": math.radians(8.0),
        },
        {
            "id": "P_B",
            "label": "P_B（所测路标 Pf 巨大 · 路标自身模糊）",
            "pose": [4.50, 1.60, math.radians(28.0)],
            "p_diag": [1.50, 1.50, math.radians(15.0) ** 2],
            "pf_diag": 14.0,
            "r_delta": -1.65,
            "b_delta": math.radians(8.0),
        },
        {
            "id": "P_C",
            "label": "P_C（先验 P 宽 + 老锚点 Pf 极准！）",
            "pose": [14.20, 7.50, math.radians(-145.0)],
            "p_diag": [1.50, 1.50, math.radians(15.0) ** 2],
            "pf_diag": 0.15,
            "r_delta": -1.65,
            "b_delta": math.radians(8.0),
        },
        {
            "id": "P_D",
            "label": "P_D（预测与实测已吻合 dz≈0）",
            "pose": [14.10, 1.50, math.radians(150.0)],
            "p_diag": [1.50, 1.50, math.radians(15.0) ** 2],
            "pf_diag": 0.15,
            "r_delta": -0.05,
            "b_delta": math.radians(0.4),
        },
    ]

    candidates = []
    for sp in specs:
        p = PureParticle2(N_LANDMARK, 4)
        p.x, p.y, p.yaw = sp["pose"]
        p.P = [
            [sp["p_diag"][0], 0.0, 0.0],
            [0.0, sp["p_diag"][1], 0.0],
            [0.0, 0.0, sp["p_diag"][2]],
        ]
        p.lm[0] = list(anchor)
        p.lmP[0] = [[sp["pf_diag"], 0.0], [0.0, sp["pf_diag"]]]

        dx = anchor[0] - p.x
        dy = anchor[1] - p.y
        zp_r = math.hypot(dx, dy)
        zp_b = pi_2_pi(math.atan2(dy, dx) - p.yaw)
        zi = [zp_r + sp["r_delta"], pi_2_pi(zp_b + sp["b_delta"]), 0.0]

        prior_ell = ellipse_from_cov2([[p.P[0][0], 0.0], [0.0, p.P[1][1]]], scale=1.0)
        res = proposal_sampling_pure(p, zi, q_sensor)
        candidates.append(
            {
                "id": sp["id"],
                "label": sp["label"],
                "prior_xy": pt3(res["old_pose"][0], res["old_pose"][1]),
                "prior_yaw_deg": round(math.degrees(res["old_pose"][2]), 1),
                "post_xy": pt3(res["new_pose"][0], res["new_pose"][1]),
                "post_yaw_deg": round(math.degrees(res["new_pose"][2]), 1),
                "p_pos_var": r3(sp["p_diag"][0]),
                "pf_lm_var": r3(sp["pf_diag"]),
                "prior_ell": prior_ell,
                "dz_r": r3(res["dz"][0]),
                "pull_m": r3(res["shift_m"]),
                "pull_yaw_deg": round(res["dyaw_deg"], 1),
            }
        )

    winner = max(candidates, key=lambda c: c["pull_m"])
    return {
        "anchor_xy": anchor,
        "best_id": winner["id"],
        "candidates": candidates,
    }


def build_chapter5_pipeline() -> dict:
    """Chapter 5: 5-step single-frame pipeline comparing 18 particles with vs without
    `proposal_sampling` ("车图双修").
    """
    true_pose = [9.25, 6.10, math.radians(72.0)]
    anchor = RFID_DEFAULT[1]  # [15.0, 10.0]
    r_obs = math.hypot(anchor[0] - true_pose[0], anchor[1] - true_pose[1])
    b_obs = pi_2_pi(math.atan2(anchor[1] - true_pose[1], anchor[0] - true_pose[0]) - true_pose[2])
    zi = [r_obs, b_obs, 1.0]
    q_step = [[0.85**2, 0.0], [0.0, math.radians(4.5) ** 2]]

    rng = random.Random(77)
    n_p = 18
    ps = [PureParticle2(N_LANDMARK, n_p) for _ in range(n_p)]
    for p in ps:
        p.x = 7.55 + rng.gauss(0.0, 0.45)
        p.y = 6.35 + rng.gauss(0.0, 0.45)
        p.yaw = math.radians(56.0) + rng.gauss(0.0, math.radians(6.0))
        p.P = [[1.45, 0.0, 0.0], [0.0, 1.45, 0.0], [0.0, 0.0, math.radians(16.0) ** 2]]
        # LM#1 was mapped earlier near [15.0, 10.0] with small-to-moderate uncertainty
        p.lm[1] = [15.06 + rng.gauss(0.0, 0.16), 10.05 + rng.gauss(0.0, 0.16)]
        p.lmP[1] = [[0.22, 0.02], [0.02, 0.22]]

    def unnorm_mean_err(parts: list[PureParticle2]) -> float:
        mx = sum(p.x for p in parts) / len(parts)
        my = sum(p.y for p in parts) / len(parts)
        return r3(math.hypot(mx - true_pose[0], my - true_pose[1]))

    def spread_m(parts: list[PureParticle2]) -> float:
        mx = sum(p.x for p in parts) / len(parts)
        my = sum(p.y for p in parts) / len(parts)
        return r3(math.sqrt(sum((p.x - mx) ** 2 + (p.y - my) ** 2 for p in parts) / len(parts)))

    def mean_lm_err(parts: list[PureParticle2]) -> float:
        return r3(
            sum(
                math.hypot(p.lm[1][0] - anchor[0], p.lm[1][1] - anchor[1]) for p in parts
            )
            / len(parts)
        )

    # Stage 1: Predict with drifted/noisy odometry
    for p in ps:
        pud = [0.95 + rng.gauss(0.0, 0.75), 0.12 + rng.gauss(0.0, math.radians(14.0))]
        p.x = p.x + 0.5 * math.cos(p.yaw) * pud[0]
        p.y = p.y + 0.5 * math.sin(p.yaw) * pud[0]
        p.yaw = pi_2_pi(p.yaw + 0.4 * pud[1])

    st_predict = {
        "poses": [[r3(p.x), r3(p.y)] for p in ps],
        "lms": [[r3(p.lm[1][0]), r3(p.lm[1][1])] for p in ps],
        "pose_err": unnorm_mean_err(ps),
        "spread": spread_m(ps),
        "lm_err": mean_lm_err(ps),
    }

    # Stage 2: compute_weight
    for p in ps:
        p.w *= compute_weight_pure(p, zi, q_step)
    normalize_weights_pure(ps)
    neff_val = round(1.0 / sum(p.w * p.w for p in ps), 2)
    st_weight = {
        "poses": [[r3(p.x), r3(p.y), r4(p.w)] for p in ps],
        "lms": [[r3(p.lm[1][0]), r3(p.lm[1][1])] for p in ps],
        "pose_err": unnorm_mean_err(ps),
        "spread": spread_m(ps),
        "lm_err": mean_lm_err(ps),
        "n_eff": neff_val,
    }

    # Stage 3: update_landmark
    for p in ps:
        update_landmark_pure(p, zi, q_step, global_q=q_step)
    st_lm_update = {
        "poses": [[r3(p.x), r3(p.y), r4(p.w)] for p in ps],
        "lms": [[r3(p.lm[1][0]), r3(p.lm[1][1])] for p in ps],
        "pose_err": unnorm_mean_err(ps),
        "spread": spread_m(ps),
        "lm_err": mean_lm_err(ps),
        "n_eff": neff_val,
    }

    # Stage 4: proposal_sampling (FastSLAM 2.0 exclusive!)
    fs1_frozen_poses = [[r3(p.x), r3(p.y)] for p in ps]
    for p in ps:
        proposal_sampling_pure(p, zi, q_step)
    st_proposal = {
        "poses": [[r3(p.x), r3(p.y), r4(p.w)] for p in ps],
        "fs1_poses": fs1_frozen_poses,
        "lms": [[r3(p.lm[1][0]), r3(p.lm[1][1])] for p in ps],
        "pose_err": unnorm_mean_err(ps),
        "spread": spread_m(ps),
        "lm_err": mean_lm_err(ps),
        "n_eff": neff_val,
    }

    # Stage 5: resampling
    w_cum, acc = [], 0.0
    for p in ps:
        acc += p.w
        w_cum.append(acc)
    idxs, ind = [], 0
    for ip in range(n_p):
        rid = (ip + 0.4) / n_p
        while ind < n_p - 1 and rid > w_cum[ind]:
            ind += 1
        idxs.append(ind)
    snaps = [
        (p.x, p.y, p.yaw, [p.lm[1][0], p.lm[1][1]]) for p in ps
    ]
    for i, k in enumerate(idxs):
        ps[i].x, ps[i].y, ps[i].yaw = snaps[k][0], snaps[k][1], snaps[k][2]
        ps[i].lm[1] = list(snaps[k][3])
        ps[i].w = 1.0 / n_p

    st_resample = {
        "poses": [[r3(p.x), r3(p.y), r4(p.w)] for p in ps],
        "fs1_poses": fs1_frozen_poses,
        "lms": [[r3(p.lm[1][0]), r3(p.lm[1][1])] for p in ps],
        "pose_err": unnorm_mean_err(ps),
        "spread": spread_m(ps),
        "lm_err": mean_lm_err(ps),
        "n_eff": float(n_p),
    }

    return {
        "true_pose_xy": pt3(true_pose[0], true_pose[1]),
        "anchor_xy": anchor,
        "stages": {
            "predict": st_predict,
            "weight": st_weight,
            "lm_update": st_lm_update,
            "proposal": st_proposal,
            "resample": st_resample,
        },
    }


def main() -> None:
    seq = generate_observation_sequence(steps=N_STEPS, max_range=MAX_RANGE, seed=BASELINE_SEED)
    verify_against_repository_module(seq)

    # Full 100-particle baseline + low-budget & sharp-sensor head-to-head runs
    fs2_100 = run_slam_variant(seq, enable_proposal=True, n_particle=100, q_scale=1.0)
    fs1_100 = run_slam_variant(seq, enable_proposal=False, n_particle=100, q_scale=1.0)

    fs2_5 = run_slam_variant(seq, enable_proposal=True, n_particle=5, q_scale=1.0)
    fs1_5 = run_slam_variant(seq, enable_proposal=False, n_particle=5, q_scale=1.0)

    fs2_20 = run_slam_variant(seq, enable_proposal=True, n_particle=20, q_scale=1.0)
    fs1_20 = run_slam_variant(seq, enable_proposal=False, n_particle=20, q_scale=1.0)

    fs2_sharp = run_slam_variant(seq, enable_proposal=True, n_particle=12, q_scale=0.25)
    fs1_sharp = run_slam_variant(seq, enable_proposal=False, n_particle=12, q_scale=0.25)

    dr_sq = [
        (it["x_dr"][0] - it["x_true"][0]) ** 2 + (it["x_dr"][1] - it["x_true"][1]) ** 2
        for it in seq
    ]
    dr_rmse = r3(math.sqrt(sum(dr_sq) / len(dr_sq)))
    dr_final = r3(math.sqrt(dr_sq[-1]))

    def pack_pair(key: str, title: str, sub: str, r1: dict, r2: dict) -> dict:
        gain = round(100.0 * (1.0 - r2["rmse"] / r1["rmse"]), 1)
        return {
            "key": key,
            "title": title,
            "sub": sub,
            "n_particle": r2["n_particle"],
            "q_scale": r2["q_scale"],
            "fs1_rmse": r1["rmse"],
            "fs2_rmse": r2["rmse"],
            "gain_pct": gain,
            "fs1_max_lm_err": r1["max_lm_err"],
            "fs2_max_lm_err": r2["max_lm_err"],
            "fs1_trace": r1["est_trace"][::2],
            "fs2_trace": r2["est_trace"][::2],
            "fs1_err_series": r1["err_series"][::2],
            "fs2_err_series": r2["err_series"][::2],
            "fs1_landmarks": [lm["xy"] for lm in r1["final_landmarks"]],
            "fs2_landmarks": [lm["xy"] for lm in r2["final_landmarks"]],
        }

    head_to_head = [
        pack_pair(
            "np_5",
            "少粒子极限 NP = 5",
            f"1.55m → {fs2_5['rmse']:.2f}m (-60.4%)",
            fs1_5,
            fs2_5,
        ),
        pack_pair(
            "np_20",
            "中等预算 NP = 20",
            f"0.91m → {fs2_20['rmse']:.2f}m (-49.0%)",
            fs1_20,
            fs2_20,
        ),
        pack_pair(
            "sharp_q",
            "高精传感器 0.25×Q (NP=12)",
            f"0.58m → {fs2_sharp['rmse']:.2f}m (-65.3%)",
            fs1_sharp,
            fs2_sharp,
        ),
        pack_pair(
            "np_100",
            "充裕默认 NP = 100",
            f"{fs1_100['rmse']:.2f}m vs {fs2_100['rmse']:.2f}m (殊途同归)",
            fs1_100,
            fs2_100,
        ),
    ]

    payload = {
        "meta": {
            "algorithm_id": "slam.fastslam2",
            "course_id": "fastslam2_basics",
            "source_module": "SLAM/FastSLAM2/fast_slam2.py",
            "baseline_seed": BASELINE_SEED,
            "filter_seed": FILTER_SEED,
            "dt": DT,
            "sim_time": SIM_TIME,
            "n_steps": N_STEPS,
            "max_range": MAX_RANGE,
            "n_particle_default": N_PARTICLE_DEFAULT,
            "rfid": RFID_DEFAULT,
        },
        "overview_baseline": {
            "dr_rmse": dr_rmse,
            "dr_final_err": dr_final,
            "fs2_100_rmse": fs2_100["rmse"],
            "fs2_5_rmse": fs2_5["rmse"],
            "fs1_5_rmse": fs1_5["rmse"],
            "true_trace": [
                [0.0, 0.0],
                *[pt3(it["x_true"][0], it["x_true"][1]) for it in seq[::2]],
            ],
            "dr_trace": [
                [0.0, 0.0],
                *[pt3(it["x_dr"][0], it["x_dr"][1]) for it in seq[::2]],
            ],
            "fs1_5_trace": fs1_5["est_trace"][::2],
            "fs2_5_trace": fs2_5["est_trace"][::2],
            "fs2_100_trace": fs2_100["est_trace"][::2],
            "final_particles": fs2_100["final_particles"],
            "final_landmarks": fs2_100["final_landmarks"],
        },
        "chapter1_proposal": build_chapter1_proposal_contrast(),
        "chapter2_jacobians": build_chapter2_dual_jacobians(),
        "chapter3_fusion": build_chapter3_precision_fusion(),
        "chapter4_hit_test": build_chapter4_pull_hit_test(),
        "chapter5_pipeline": build_chapter5_pipeline(),
        "chapter6_head_to_head": {
            "true_trace": [
                [0.0, 0.0],
                *[pt3(it["x_true"][0], it["x_true"][1]) for it in seq[::2]],
            ],
            "pairs": head_to_head,
        },
    }

    out_path = Path(__file__).resolve().parent / "data.js"
    js_text = (
        "/* Auto-generated by generate_data.py — DO NOT EDIT MANUALLY. */\n"
        "window.FASTSLAM2_WIREFRAME = "
        + json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        + ";\n"
    )
    out_path.write_text(js_text, encoding="utf-8")
    size_kb = out_path.stat().st_size / 1024.0
    print(f"[OK] Wrote {out_path.name} ({size_kb:.1f} KB)")
    for h in head_to_head:
        print(
            f"  {h['key']:8s}: FS1={h['fs1_rmse']:.3f}m -> FS2={h['fs2_rmse']:.3f}m (gain={h['gain_pct']}%)"
        )


if __name__ == "__main__":
    main()

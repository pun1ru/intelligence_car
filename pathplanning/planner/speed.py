"""速度规划（z = v²）。

约束都写在节点（采样点）上，段内取相邻节点平均：
  横向加速度   ay = z·|κ| ≤ ay_max
  轮速         √z·(1 + b|κ|/2) ≤ wheel_speed_max
  角速度       √z·|κ| ≤ omega_max
  纵向         -a_dec ≤ ½ dz/ds ≤ a_acc
  单轮加速度   |½ z_s (1∓bκ/2) ∓ ½ b z κ_s| ≤ wheel_acc_max
  角加速度     |½ z_s κ + z κ_s| ≤ alpha_max
  jerk         |√z · ½ z_ss| ≤ jerk_max（非线性，用 SLP 逐轮线性化）
先做 曲率限速 + 前向/反向扫描（逐点精确，给出不含 jerk 的最优解），
再对违反 jerk/轮加速度/角加速度的情形用 HiGHS 线性规划迭代修正。
终点速度为 0（制动尾段末端停车）；通行时间只统计到过线点。
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import linprog
from scipy.sparse import lil_matrix

from .config import Project

EPS_Z = 1e-6
TAIL_WEIGHT = 0.1
MIN_CRUISE_V_M_S = 0.01   # 除起点/终点外，速度低于它视为中途停滞


@dataclass
class SpeedResult:
    z: np.ndarray
    v: np.ndarray
    time_s: float               # 到过线点的通行时间
    status: str                 # ok / scan-only / slp-not-converged
    iterations: int = 0
    message: str = ""
    limits: dict = field(default_factory=dict)


def point_limit_z(project: Project, kappa: np.ndarray) -> np.ndarray:
    """逐点速度平方上限：车速、横向加速度、轮速、角速度。"""
    v = project.vehicle
    b = v.wheel_track_m
    ak = np.abs(kappa)
    eps = 1e-9
    z_vmax = np.full_like(ak, v.v_max_m_s ** 2)
    z_ay = v.ay_max_m_s2 / np.maximum(ak, eps)
    z_wheel = (v.wheel_speed_max_m_s / (1.0 + b * ak / 2.0)) ** 2
    z_omega = (v.omega_max_rad_s / np.maximum(ak, eps)) ** 2
    return np.minimum.reduce([z_vmax, z_ay, z_wheel, z_omega])


def scan(project: Project, s: np.ndarray, kappa: np.ndarray,
         v_start: float | None = None, v_end: float = 0.0) -> np.ndarray:
    """前向加速扫描 + 反向减速扫描（z 空间：z_{i+1} ≤ z_i + 2·a·Δs）。"""
    v = project.vehicle
    zmax = point_limit_z(project, kappa)
    z = zmax.copy()
    v0 = v.v_start_m_s if v_start is None else v_start
    z[0] = min(z[0], v0 ** 2)
    z[-1] = min(z[-1], v_end ** 2)
    ds = np.diff(s)
    for i in range(len(z) - 1):
        z[i + 1] = min(z[i + 1], z[i] + 2.0 * v.a_acc_m_s2 * ds[i])
    for i in range(len(z) - 2, -1, -1):
        z[i] = min(z[i], z[i + 1] + 2.0 * v.a_dec_m_s2 * ds[i])
    return z


def segment_times(s: np.ndarray, z: np.ndarray) -> np.ndarray:
    """z 在段内线性时 Δt = 2Δs/(v_i+v_{i+1})，起点 v=0 也不奇异。"""
    v = np.sqrt(np.maximum(z, 0.0))
    denom = np.maximum(v[:-1] + v[1:], 1e-9)
    return 2.0 * np.diff(s) / denom


def time_to_index(s: np.ndarray, z: np.ndarray, index: int) -> float:
    return float(np.sum(segment_times(s, z)[:index]))


def dynamics(project: Project, s: np.ndarray, z: np.ndarray, kappa: np.ndarray,
             kappa_s: np.ndarray) -> dict:
    """由 z(s) 算出各项物理量（节点上），供验证与绘图。"""
    b = project.vehicle.wheel_track_m
    v = np.sqrt(np.maximum(z, 0.0))
    z_s = np.gradient(z, s)
    z_ss = np.gradient(z_s, s)
    ax = 0.5 * z_s
    ay = z * kappa
    jerk = v * 0.5 * z_ss
    vl = v * (1.0 - b * kappa / 2.0)
    vr = v * (1.0 + b * kappa / 2.0)
    # 符号已用 vL,R(t) 的数值微分核对（tests: test_wheel_acceleration_...）：
    # 左轮 -½bzκ_s，右轮 +½bzκ_s，与 prompt.md 一致
    al = 0.5 * z_s * (1.0 - b * kappa / 2.0) - 0.5 * b * z * kappa_s
    ar = 0.5 * z_s * (1.0 + b * kappa / 2.0) + 0.5 * b * z * kappa_s
    omega = v * kappa
    alpha = 0.5 * z_s * kappa + z * kappa_s
    return {"v": v, "ax": ax, "ay": ay, "jerk": jerk, "vl": vl, "vr": vr,
            "al": al, "ar": ar, "omega": omega, "alpha": alpha}


def stall_free(v: np.ndarray) -> bool:
    """起点和终点之外不应出现速度为 0 的点（停住超过 10 s 比赛失败）。"""
    return bool(np.all(v[1:-1] > MIN_CRUISE_V_M_S))


def violations(project: Project, dyn: dict) -> dict:
    """各项约束的最大违反量（<=0 表示满足）。"""
    v = project.vehicle
    return {
        "v": float(np.max(dyn["v"]) - v.v_max_m_s),
        "ax_acc": float(np.max(dyn["ax"]) - v.a_acc_m_s2),
        "ax_dec": float(np.max(-dyn["ax"]) - v.a_dec_m_s2),
        "ay": float(np.max(np.abs(dyn["ay"])) - v.ay_max_m_s2),
        "jerk": float(np.max(np.abs(dyn["jerk"])) - v.jerk_max_m_s3),
        "wheel_v": float(max(np.max(np.abs(dyn["vl"])), np.max(np.abs(dyn["vr"])))
                         - v.wheel_speed_max_m_s),
        "wheel_a": float(max(np.max(np.abs(dyn["al"])), np.max(np.abs(dyn["ar"])))
                         - v.wheel_acc_max_m_s2),
        "omega": float(np.max(np.abs(dyn["omega"])) - v.omega_max_rad_s),
        "alpha": float(np.max(np.abs(dyn["alpha"])) - v.alpha_max_rad_s2),
    }


def _slp_step(project: Project, s: np.ndarray, kappa: np.ndarray, kappa_s: np.ndarray,
              z_ref: np.ndarray, trust: float, zmax: np.ndarray, finish_index: int,
              scale: float):
    """围绕 z_ref 线性化后解一次 LP，返回新的 z（失败返回 None）。
    scale<1 用来收紧 jerk/轮加速度/角加速度上限，抵消线性化误差。"""
    v = project.vehicle
    b = v.wheel_track_m
    n = len(s)
    ds = np.diff(s)
    v_ref = np.sqrt(np.maximum(z_ref, 0.0))
    # 目标：min Σ Δt，Δt_i = 2Δs/(√z_i+√z_{i+1})，在 z_ref 处线性化（对 z 凸，线性化是下界）
    root = np.maximum(v_ref, 0.05)
    c = np.zeros(n)
    for i in range(n - 1):
        denom = np.maximum(root[i] + root[i + 1], 1e-3)
        # 尾段不计入通行时间，但给小权重：否则 LP 会把尾段中间速度压到 0（车停住）
        weight = 1.0 if i < finish_index else TAIL_WEIGHT
        # d/dz_i [2Δs/(√z_i+√z_{i+1})] = -Δs/(√z_i·(sum)²)
        c[i] += -weight * ds[i] / (root[i] * denom ** 2)
        c[i + 1] += -weight * ds[i] / (root[i + 1] * denom ** 2)

    rows = []
    rhs = []

    def add(row_idx_val, bound):
        rows.append(row_idx_val)
        rhs.append(bound)

    km = 0.5 * (kappa[:-1] + kappa[1:])
    ksm = 0.5 * (kappa_s[:-1] + kappa_s[1:])
    zm_ref = 0.5 * (z_ref[:-1] + z_ref[1:])
    for i in range(n - 1):
        d = ds[i]
        # 纵向：-a_dec ≤ (z_{i+1}-z_i)/(2d) ≤ a_acc
        add({i + 1: 1.0 / (2 * d), i: -1.0 / (2 * d)}, v.a_acc_m_s2)
        add({i + 1: -1.0 / (2 * d), i: 1.0 / (2 * d)}, v.a_dec_m_s2)
        if i >= finish_index:
            add({i + 1: 1.0, i: -1.0}, 0.0)   # 制动尾段：速度只减不增
        zs = {i + 1: 1.0 / d, i: -1.0 / d}
        # 单轮加速度：a = ½ z_s(1∓bκ/2) ∓ ½ b z κ_s（z 取段中值，线性）
        for sign in (-1.0, 1.0):
            coeff = 0.5 * (1.0 + sign * b * km[i] / 2.0)
            zc = {}
            for k, w in zs.items():
                zc[k] = zc.get(k, 0.0) + coeff * w
            # κ_s 项：sign=-1（左轮）为 -½bκ_s·z_mid，sign=+1（右轮）为 +½bκ_s·z_mid，
            # z_mid = (z_i + z_{i+1})/2
            for k in (i, i + 1):
                zc[k] = zc.get(k, 0.0) + sign * 0.5 * b * ksm[i] * 0.5
            add(zc, v.wheel_acc_max_m_s2 * scale)
            neg = {k: -w for k, w in zc.items()}
            add(neg, v.wheel_acc_max_m_s2 * scale)
        # 角加速度：½ z_s κ + z κ_s
        zc = {}
        for k, w in zs.items():
            zc[k] = zc.get(k, 0.0) + 0.5 * km[i] * w
        for k in (i, i + 1):
            zc[k] = zc.get(k, 0.0) + ksm[i] * 0.5
        add(zc, v.alpha_max_rad_s2 * scale)
        add({k: -w for k, w in zc.items()}, v.alpha_max_rad_s2 * scale)
    # jerk：|√z_ref · ½ z_ss| ≤ J（z_ss 用三点差分）
    for i in range(1, n - 1):
        h1, h2 = ds[i - 1], ds[i]
        coef = np.array([2.0 / (h1 * (h1 + h2)), -2.0 / (h1 * h2), 2.0 / (h2 * (h1 + h2))])
        w = 0.5 * v_ref[i] * coef
        limit = v.jerk_max_m_s3 * scale
        add({i - 1: w[0], i: w[1], i + 1: w[2]}, limit)
        add({i - 1: -w[0], i: -w[1], i + 1: -w[2]}, limit)

    a = lil_matrix((len(rows), n))
    for r, row in enumerate(rows):
        for k, val in row.items():
            a[r, k] = val
    lo = np.maximum(z_ref - trust * (1.0 + z_ref), EPS_Z * 0)
    hi = np.minimum(zmax, z_ref + trust * (1.0 + z_ref))
    lo = np.minimum(lo, hi)
    lo[0] = hi[0] = min(z_ref[0], zmax[0])
    lo[-1] = hi[-1] = min(z_ref[-1], zmax[-1])
    res = linprog(c, A_ub=a.tocsr(), b_ub=np.array(rhs), bounds=list(zip(lo, hi)),
                  method="highs")
    if res.status != 0:
        return None
    return res.x


def plan_speed(project: Project, s: np.ndarray, kappa: np.ndarray, kappa_s: np.ndarray,
               finish_index: int, v_start: float | None = None) -> SpeedResult:
    """速度规划主入口。返回含 jerk/轮加速度/角加速度约束的速度序列。"""
    v = project.vehicle
    z = scan(project, s, kappa, v_start=v_start)
    zmax = point_limit_z(project, kappa)
    zmax[0] = z[0]
    zmax[-1] = z[-1]

    def check(zv):
        return violations(project, dynamics(project, s, zv, kappa, kappa_s))

    limits = {"scan": check(z)}
    tol = 1e-3
    soft = ("jerk", "wheel_a", "alpha")
    if all(limits["scan"][k] <= tol for k in soft):
        return SpeedResult(z=z, v=np.sqrt(z), time_s=time_to_index(s, z, finish_index),
                           status="ok", iterations=0,
                           message="扫描解已满足全部约束（jerk 等不起作用）", limits=limits)

    best = None
    best_time = float("inf")
    scale = 1.0
    z_cur = z.copy()
    trust = 0.3
    iters = 0
    stable = 0
    for iters in range(1, project.planner.slp_max_iters + 1):
        z_new = _slp_step(project, s, kappa, kappa_s, z_cur, trust, zmax, finish_index, scale)
        if z_new is None:
            trust *= 0.5
            scale *= 0.9
            if trust < 1e-4:
                break
            continue
        z_new = np.minimum(z_new, zmax)
        viol = check(z_new)
        worst = max(viol[k] for k in soft)
        if worst <= tol:
            t_new = time_to_index(s, z_new, finish_index)
            # 判据用"可行解的通行时间不再下降"：SLP 在可行域边界上可能在两个
            # 相邻解之间来回跳，z 的逐点变化量不会趋于 0，但时间已经稳定。
            if best is not None and abs(best_time - t_new) < 1e-4:
                stable += 1
            else:
                stable = 0
            if t_new <= best_time:
                best, best_time = z_new, t_new
            if stable >= 1:
                z_cur = best
                break
        else:
            # 线性化不够准：收紧上限、缩小信赖域
            scale *= 0.92
            trust *= 0.7
        z_cur = z_new
    final = check(z_cur)
    ok = all(final[k] <= tol for k in soft)
    if not ok and best is not None:
        z_cur, final, ok = best, check(best), True
    limits["final"] = final
    status = "ok" if ok else "slp-not-converged"
    msg = "" if ok else "jerk/轮加速度/角加速度未能同时满足，请放宽上限或检查路径曲率变化"
    return SpeedResult(z=z_cur, v=np.sqrt(np.maximum(z_cur, 0.0)),
                       time_s=time_to_index(s, z_cur, finish_index), status=status,
                       iterations=iters, message=msg, limits=limits)

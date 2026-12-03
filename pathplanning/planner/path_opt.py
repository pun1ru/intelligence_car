"""路径优化：SLSQP 优化 B 样条控制点。

固定：起点位置与航向（+X）、终点位置与航向（-X）。
变量：中间控制点 P2..P_{n-3}，以及两个端点切向长度 a1、a2（P1=起点+a1·e、P_{n-2}=终点+a2·(1,0)）。
约束：锥桶安全距离、通过侧、|κ|≤κmax。
目标：时间代理 + w_k·Jk + w_kp·Jkp（各项对初始值归一化，故权重无量纲）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import minimize
from scipy.spatial import cKDTree

from .bspline import BasisCache, Geometry, trapezoid
from .config import Project
from .geometry import TrackGeometry, auto_guide, clearance_m, initial_curve, hard_clearance_m

NEIGHBOUR_M = 0.60      # 只对初始路径上离锥桶这么近的采样点列距离约束
SIDE_WINDOW_M = 0.15    # 通过侧约束的窗口半宽（沿路径）
SIDE_MIN_M = 0.02
KAPPA_SAFETY = 0.98     # 优化时的曲率上限留 2%，抵消重采样/离散带来的偏差
WARM_TRUST_M = 0.25     # 热启动时控制点相对初值的最大移动量（防止 SLSQP 第一步跑飞）
GUIDE_FOLLOW_WEIGHT = 2.0  # 有用户 guide 时，路径偏离 guide 的平均距离惩罚（m）
GATE_FOLLOW_WEIGHT = 1.0  # 路径偏离相邻异侧锥桶门中点的平均距离惩罚（m）


@dataclass
class PathResult:
    ctrl: np.ndarray
    status: str                       # ok / maxiter-feasible / failed-fallback
    message: str = ""
    n_ctrl: int = 0
    objective: float = float("nan")
    details: dict = field(default_factory=dict)


def auto_n_ctrl(project: Project, length_m: float) -> int:
    if project.planner.n_ctrl is not None:
        return max(int(project.planner.n_ctrl), 8)
    return max(10, int(math.ceil(length_m / 0.30)) + 3)


class _Problem:
    def __init__(self, project: Project, tgeom: TrackGeometry, n: int, u: np.ndarray):
        self.project = project
        self.tgeom = tgeom
        self.n = n
        self.cache = BasisCache(n, u)
        self.start = tgeom.start
        self.finish = tgeom.finish
        self.nvar = 2 * (n - 4) + 2

    def to_p(self, x: np.ndarray) -> np.ndarray:
        n = self.n
        p = np.zeros((n, 2))
        p[0] = self.start
        p[n - 1] = self.finish
        p[2:n - 2] = x[:2 * (n - 4)].reshape(-1, 2)
        p[1] = self.start + np.array([x[-2], 0.0])
        p[n - 2] = self.finish + np.array([x[-1], 0.0])
        return p

    def to_x(self, p: np.ndarray, a1: float, a2: float) -> np.ndarray:
        return np.concatenate([p[2:self.n - 2].ravel(), [a1, a2]])

    def linear_columns(self):
        base = self.to_p(np.zeros(self.nvar))
        cols = []
        for i in range(self.nvar):
            e = np.zeros(self.nvar)
            e[i] = 1.0
            cols.append(self.to_p(e) - base)
        return base, cols


def fit_initial(problem: _Problem, curve: np.ndarray) -> np.ndarray:
    """把初始曲线最小二乘拟合成满足端点约束的控制点，返回变量向量 x。"""
    seg = np.hypot(*np.diff(curve, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    u = s / s[-1]
    cache = BasisCache(problem.n, u)
    base, cols = problem.linear_columns()
    mat = np.stack([(cache.b0 @ c).ravel() for c in cols], axis=1)
    rhs = (curve - cache.b0 @ base).ravel()
    x, *_ = np.linalg.lstsq(mat, rhs, rcond=None)
    x[-2] = float(np.clip(x[-2], 0.05, 3.0))
    x[-1] = float(np.clip(x[-1], 0.05, 3.0))
    return x


def _v_limit(project: Project, kappa: np.ndarray, vcap: np.ndarray | None) -> np.ndarray:
    veh = project.vehicle
    vmax = veh.v_max_m_s if vcap is None else np.minimum(vcap, veh.v_max_m_s)
    vmax = np.maximum(vmax, 0.05)
    k = np.sqrt(kappa ** 2 + 1e-4)
    inv2 = 1.0 / vmax ** 2 + k / veh.ay_max_m_s2
    return 1.0 / np.sqrt(inv2)


def _costs(project: Project, geom: Geometry, vcap: np.ndarray | None):
    u = geom.u
    s_u = geom.speed_u
    kappa = geom.kappa
    kappa_s = geom.kappa_s()
    vlim = _v_limit(project, kappa, vcap)
    t_proxy = trapezoid(s_u / vlim, u)
    jk = trapezoid(kappa ** 2 * s_u, u)
    jkp = trapezoid(kappa_s ** 2 * s_u, u)
    mean = max(float(np.mean(s_u)), 1e-6)
    uniform = trapezoid((s_u / mean - 1.0) ** 2, u)
    return t_proxy, jk, jkp, uniform


def optimize_path(project: Project, tgeom: TrackGeometry, x0_ctrl: np.ndarray | None = None,
                  vcap_u: np.ndarray | None = None, n_ctrl: int | None = None
                  ) -> PathResult:
    cfg = project.planner
    veh = project.vehicle
    curve = initial_curve(tgeom, 1200)
    guide_tree = cKDTree(curve)
    guide_penalty = False
    if project.track.guide:
        auto_points = np.asarray(auto_guide(project), dtype=float)
        manual_points = np.asarray(project.track.guide, dtype=float)
        guide_penalty = not (auto_points.shape == manual_points.shape and
                             np.allclose(auto_points, manual_points, atol=1e-3))
    gate_mid = np.array([
        0.5 * (np.array([project.track.cones[a].x, project.track.cones[a].y]) +
               np.array([project.track.cones[b].x, project.track.cones[b].y]))
        for a, b in tgeom.gates
    ]) if tgeom.gates else np.empty((0, 2), dtype=float)
    length0 = float(np.sum(np.hypot(*np.diff(curve, axis=0).T)))
    n = n_ctrl if n_ctrl is not None else auto_n_ctrl(project, length0)
    m = cfg.dense_samples
    u = np.linspace(0.0, 1.0, m)
    problem = _Problem(project, tgeom, n, u)
    cache = problem.cache

    if x0_ctrl is not None and len(x0_ctrl) == n:
        x0 = problem.to_x(x0_ctrl, float(x0_ctrl[1][0] - problem.start[0]),
                          float(x0_ctrl[n - 2][0] - problem.finish[0]))
        x0[-2] = max(x0[-2], 0.05)
        x0[-1] = max(x0[-1], 0.05)
    else:
        x0 = fit_initial(problem, curve)

    g0 = cache.evaluate(problem.to_p(x0))
    t0, jk0, jkp0, _ = _costs(project, g0, vcap_u)
    t0, jk0, jkp0 = max(t0, 1e-6), max(jk0, 1e-6), max(jkp0, 1e-6)

    def objective(x):
        g = cache.evaluate(problem.to_p(x))
        t, jk, jkp, uni = _costs(project, g, vcap_u)
        value = t / t0 + cfg.w_k * jk / jk0 + cfg.w_kp * jkp / jkp0 + 0.02 * uni
        if guide_penalty:
            value += GUIDE_FOLLOW_WEIGHT * float(np.mean(guide_tree.query(g.pos)[0]))
        if gate_mid.size:
            d = np.hypot(g.pos[:, None, 0] - gate_mid[None, :, 0],
                         g.pos[:, None, 1] - gate_mid[None, :, 1])
            value += GATE_FOLLOW_WEIGHT * float(np.mean(np.min(d, axis=0)))
        return value

    # ---- 约束的采样集合：每个锥桶只看初始路径附近的采样点 -------------------
    cones = project.track.cones
    pos0 = g0.pos
    near: list[np.ndarray] = []
    for c in cones:
        d = np.hypot(pos0[:, 0] - c.x, pos0[:, 1] - c.y)
        idx = np.where(d < NEIGHBOUR_M + c.radius_m)[0]
        if idx.size == 0:
            idx = np.array([int(np.argmin(d))])
        near.append(idx)
    step_m = max(length0 / m, 1e-3)
    win = max(int(SIDE_WINDOW_M / step_m), 2)
    side_idx: list[np.ndarray] = []
    for i, c in enumerate(cones):
        d = np.hypot(pos0[:, 0] - c.x, pos0[:, 1] - c.y)
        k0 = int(np.argmin(d))
        # 最后一个桶决定掉头方向；优化器容易在掉头后的长弧上把侧别翻过去，
        # 因此给它更长的侧别约束窗口，其余桶保持原窗口。
        last_win = max(int(0.60 / step_m), win) if i == len(cones) - 1 else win
        side_idx.append(np.arange(max(k0 - last_win, 0),
                                  min(k0 + last_win, m - 1) + 1))
    side_sign = np.array([1.0 if c.side == "L" else -1.0 for c in cones])
    clr = np.array([clearance_m(project, i) for i in range(len(cones))])

    def clearance_fun(x):
        pos = cache.b0 @ problem.to_p(x)
        out = []
        for i, c in enumerate(cones):
            sel = near[i]
            d = np.hypot(pos[sel, 0] - c.x, pos[sel, 1] - c.y)
            out.append(d - clr[i])
        return np.concatenate(out)

    base, cols = problem.linear_columns()
    # pos 对 x 的线性映射：pos = b0@base + Σ x_i (b0@cols_i)
    col_pos = np.stack([cache.b0 @ c for c in cols], axis=0)  # (nvar, m, 2)

    def clearance_jac(x):
        pos = cache.b0 @ problem.to_p(x)
        rows = []
        for i, c in enumerate(cones):
            sel = near[i]
            diff = pos[sel] - np.array([c.x, c.y])
            d = np.maximum(np.hypot(diff[:, 0], diff[:, 1]), 1e-9)
            unit = diff / d[:, None]
            # (nvar, len(sel))
            jac = np.einsum("vkc,kc->vk", col_pos[:, sel, :], unit)
            rows.append(jac.T)
        return np.vstack(rows)

    def side_fun(x):
        g = cache.evaluate(problem.to_p(x))
        out = []
        for i, c in enumerate(cones):
            sel = side_idx[i]
            rel = np.array([c.x, c.y]) - g.pos[sel]
            cr = g.d1[sel, 0] * rel[:, 1] - g.d1[sel, 1] * rel[:, 0]
            out.append(side_sign[i] * cr / np.maximum(g.speed_u[sel], 1e-9) - SIDE_MIN_M)
        return np.concatenate(out)

    def kappa_fun(x):
        g = cache.evaluate(problem.to_p(x))
        k_lim = KAPPA_SAFETY * veh.kappa_max_1_m
        return np.concatenate([k_lim - g.kappa, k_lim + g.kappa])

    def fd_jac(fun):
        def jac(x):
            f0 = fun(x)
            out = np.zeros((f0.size, x.size))
            for j in range(x.size):
                xp = x.copy()
                h = 1e-6
                xp[j] += h
                out[:, j] = (fun(xp) - f0) / h
            return out
        return jac

    constraints = [
        {"type": "ineq", "fun": clearance_fun, "jac": clearance_jac},
        {"type": "ineq", "fun": side_fun, "jac": fd_jac(side_fun)},
        {"type": "ineq", "fun": kappa_fun, "jac": fd_jac(kappa_fun)},
    ]
    if x0_ctrl is not None and len(x0_ctrl) == n:
        bounds = [(float(v) - WARM_TRUST_M, float(v) + WARM_TRUST_M) for v in x0[:-2]]
        bounds += [(0.03, min(3.0, float(x0[-2]) + WARM_TRUST_M)),
                   (0.03, min(3.0, float(x0[-1]) + WARM_TRUST_M))]
    else:
        bounds = [(None, None)] * (2 * (n - 4)) + [(0.03, 3.0), (0.03, 3.0)]

    result = minimize(objective, x0, method="SLSQP", bounds=bounds,
                      constraints=constraints,
                      options={"maxiter": cfg.slsqp_maxiter, "ftol": 1e-7})
    x = result.x
    ctrl = problem.to_p(x)

    def violation(xv):
        return float(max(0.0, -np.min(clearance_fun(xv)), -np.min(side_fun(xv)),
                         -np.min(kappa_fun(xv))))

    viol = violation(x)
    details = {"slsqp_iters": int(result.nit), "violation": viol, "n_ctrl": n}
    if viol <= 1e-3:
        status = "ok" if result.success else "maxiter-feasible"
        return PathResult(ctrl=ctrl, status=status, message=str(result.message), n_ctrl=n,
                          objective=float(result.fun), details=details)
    # 不可行：退回满足约束的最佳已知点（初始拟合若可行则用它），并明确标记失败
    fallback = problem.to_p(x0)
    details["fallback_violation"] = violation(x0)
    return PathResult(ctrl=fallback, status="failed-fallback",
                      message=f"SLSQP 未得到可行解：{result.message}", n_ctrl=n,
                      objective=float("nan"), details=details)

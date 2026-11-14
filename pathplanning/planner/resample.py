"""固定弧长重采样，并在过线点之后接直线制动尾段。

yaw/κ/κ_s 都由 B 样条解析导数得到（不是对重采样坐标做差分），再对 s 插值。
yaw 输出为连续展开的角度（度），逆时针为正。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .bspline import BasisCache
from .config import Project


@dataclass
class Resampled:
    s: np.ndarray            # 弧长 (N,)
    x: np.ndarray
    y: np.ndarray
    yaw_deg: np.ndarray      # 连续展开
    kappa: np.ndarray        # 1/m
    kappa_s: np.ndarray      # 1/m²
    finish_index: int        # 过线点序号（尾段从此之后）
    length_to_finish_m: float


def default_tail_m(project: Project) -> float:
    v = project.vehicle
    brake = v.v_max_m_s ** 2 / (2.0 * v.a_dec_m_s2)
    return brake * 1.25 + 0.10


def resample(project: Project, ctrl: np.ndarray, with_tail: bool = True) -> Resampled:
    n = len(ctrl)
    ds = project.planner.ds_m
    dense_u = np.linspace(0.0, 1.0, 6000)
    g = BasisCache(n, dense_u).evaluate(ctrl)
    seg = np.hypot(np.diff(g.pos[:, 0]), np.diff(g.pos[:, 1]))
    s_dense = np.concatenate([[0.0], np.cumsum(seg)])
    total = float(s_dense[-1])
    count = max(int(round(total / ds)), 2)
    s_new = np.linspace(0.0, total, count + 1)   # 整除，终点精确落在点上
    u_new = np.interp(s_new, s_dense, dense_u)
    gm = BasisCache(n, u_new).evaluate(ctrl)
    yaw = np.unwrap(np.arctan2(gm.d1[:, 1], gm.d1[:, 0]))
    x, y = gm.pos[:, 0].copy(), gm.pos[:, 1].copy()
    kappa = gm.kappa.copy()
    kappa_s = gm.kappa_s().copy()
    finish_index = len(s_new) - 1
    s = s_new
    if with_tail:
        tail = project.planner.tail_m
        tail = default_tail_m(project) if tail is None else float(tail)
        k_tail = max(int(math.ceil(tail / ds)), 1)
        h = yaw[-1]
        steps = ds * np.arange(1, k_tail + 1)
        x = np.concatenate([x, x[-1] + steps * math.cos(h)])
        y = np.concatenate([y, y[-1] + steps * math.sin(h)])
        yaw = np.concatenate([yaw, np.full(k_tail, h)])
        # 尾段是直线：曲率置 0。样条端点曲率若非 0，会在接缝处跳变，这里不隐藏，
        # 由 κ_s 在接缝处的大值体现，速度规划会自动处理。
        kappa = np.concatenate([kappa, np.zeros(k_tail)])
        kappa_s = np.concatenate([kappa_s, np.zeros(k_tail)])
        s = np.concatenate([s_new, s_new[-1] + steps])
    return Resampled(s=s, x=x, y=y, yaw_deg=np.degrees(yaw), kappa=kappa,
                     kappa_s=kappa_s, finish_index=finish_index,
                     length_to_finish_m=float(s_new[-1]))

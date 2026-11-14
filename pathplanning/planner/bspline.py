"""三次 B 样条路径：基矩阵、解析位置/导数/曲率。

控制点 P (n,2)，clamped 节点向量，参数 u∈[0,1]。位置与各阶导数对控制点是线性的：
pos = B0 @ P、d1 = B1 @ P、d2 = B2 @ P，所以优化时只需预先算好基矩阵。
"""
from __future__ import annotations

import numpy as np
from scipy.interpolate import BSpline

DEGREE = 3


def knot_vector(n_ctrl: int) -> np.ndarray:
    if n_ctrl < DEGREE + 1:
        raise ValueError("三次 B 样条至少需要 4 个控制点")
    inner = np.linspace(0.0, 1.0, n_ctrl - DEGREE + 1)[1:-1]
    return np.concatenate([np.zeros(DEGREE + 1), inner, np.ones(DEGREE + 1)])


def greville(n_ctrl: int) -> np.ndarray:
    t = knot_vector(n_ctrl)
    return np.array([t[j + 1:j + DEGREE + 1].mean() for j in range(n_ctrl)])


class BasisCache:
    """某个 (n_ctrl, 采样参数) 下的 0/1/2 阶基矩阵，形状 (m, n_ctrl)。"""

    def __init__(self, n_ctrl: int, u: np.ndarray):
        self.n_ctrl = n_ctrl
        self.u = np.asarray(u, dtype=float)
        spline = BSpline(knot_vector(n_ctrl), np.eye(n_ctrl), DEGREE, extrapolate=False)
        self.b0 = np.nan_to_num(spline(self.u))
        self.b1 = np.nan_to_num(spline(self.u, 1))
        self.b2 = np.nan_to_num(spline(self.u, 2))
        self.b3 = np.nan_to_num(spline(self.u, 3))

    def evaluate(self, ctrl: np.ndarray) -> "Geometry":
        return Geometry(self.u, self.b0 @ ctrl, self.b1 @ ctrl, self.b2 @ ctrl,
                        self.b3 @ ctrl)


class Geometry:
    """一组采样点上的几何量（对参数 u 的导数）。"""

    def __init__(self, u, pos, d1, d2, d3=None):
        self.u = u
        self.pos = pos
        self.d1 = d1
        self.d2 = d2
        self.d3 = d3
        self.speed_u = np.hypot(d1[:, 0], d1[:, 1])  # ds/du
        cross = d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]
        self.cross = cross
        # 零速度（退化参数化）时曲率取 0，避免 0/0
        safe = np.maximum(self.speed_u, 1e-9)
        self.kappa = cross / safe ** 3

    def kappa_u(self) -> np.ndarray:
        """dκ/du 的解析式：κ = c/s³，c = x'y''-y'x''。"""
        if self.d3 is None:
            return np.gradient(self.kappa, self.u)
        c = self.cross
        cu = self.d1[:, 0] * self.d3[:, 1] - self.d1[:, 1] * self.d3[:, 0]
        s = np.maximum(self.speed_u, 1e-9)
        s_u = (self.d1[:, 0] * self.d2[:, 0] + self.d1[:, 1] * self.d2[:, 1]) / s
        return cu / s ** 3 - 3.0 * c * s_u / s ** 4

    def kappa_s(self) -> np.ndarray:
        """dκ/ds（对弧长的变化率）。"""
        return self.kappa_u() / np.maximum(self.speed_u, 1e-9)


def trapezoid(values: np.ndarray, x: np.ndarray) -> float:
    return float(np.sum(0.5 * (values[1:] + values[:-1]) * np.diff(x)))

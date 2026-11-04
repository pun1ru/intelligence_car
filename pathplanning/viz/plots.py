"""Matplotlib 绘图（只读 Plan，不含任何规划逻辑）。

用 matplotlib.figure.Figure 而不是 pyplot，GUI 里可以直接嵌入，命令行里也能 savefig。
"""
from __future__ import annotations

import numpy as np
from matplotlib.figure import Figure
from matplotlib.patches import Circle, Rectangle

from planner.geometry import clearance_m, hard_clearance_m
from planner.pipeline import Plan
from planner.speed import dynamics

plt_font_done = False


def _setup_font() -> None:
    """尽量使用系统自带的中文字体，找不到就退回默认（只是标签显示成方框）。"""
    global plt_font_done
    if plt_font_done:
        return
    import matplotlib
    from matplotlib import font_manager
    names = {f.name for f in font_manager.fontManager.ttflist}
    for cand in ("Microsoft YaHei", "SimHei", "Noto Sans CJK SC", "PingFang SC"):
        if cand in names:
            matplotlib.rcParams["font.sans-serif"] = [cand]
            break
    matplotlib.rcParams["axes.unicode_minus"] = False
    plt_font_done = True


def draw_track(ax, plan: Plan | None, project=None) -> None:
    """锥桶 + 安全区 + 路径（plan 为空时只画赛道）。"""
    from planner.bspline import BasisCache
    proj = plan.project if plan is not None else project
    ax.clear()
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.set_xlabel("x / m（车头方向）")
    ax.set_ylabel("y / m（左）")
    for i, c in enumerate(proj.track.cones):
        ax.add_patch(Circle((c.x, c.y), clearance_m(proj, i), color="tab:orange",
                            alpha=0.18, lw=0))
        ax.add_patch(Circle((c.x, c.y), hard_clearance_m(proj, i), fill=False,
                            ec="tab:red", lw=0.8, ls="--"))
        ax.add_patch(Circle((c.x, c.y), c.radius_m, color="tab:red"))
        ax.annotate(f"{i + 1}{c.side}", (c.x, c.y), textcoords="offset points",
                    xytext=(5, 5), fontsize=8)
    for z in proj.track.zones:
        zn = z.normalized()
        color = "tab:green" if zn.surface == "grass" else "tab:gray"
        ax.add_patch(Rectangle((zn.x0, zn.y0), zn.x1 - zn.x0, zn.y1 - zn.y0,
                               color=color, alpha=0.18, lw=0, zorder=0))
    ax.plot([0], [0], "g^", ms=9, label="发车点")
    ax.axvline(proj.track.start_line_x_m, color="k", lw=2, alpha=0.6, label="起跑线")
    if plan is None:
        ax.set_title("赛道预览")
        return
    n = len(plan.path.ctrl)
    ax.plot(plan.initial_xy[:, 0], plan.initial_xy[:, 1], color="gray", ls=":",
            label="初始路径")
    if plan.baseline_xy is not None:
        ax.plot(plan.baseline_xy[:, 0], plan.baseline_xy[:, 1], color="tab:purple",
                ls="--", lw=1, label="基线（未优化）")
    rs = plan.resampled
    k = rs.finish_index
    sc = ax.scatter(rs.x[:k + 1], rs.y[:k + 1], c=plan.speed.v[:k + 1], s=6,
                    cmap="viridis", zorder=3)
    ax.plot(rs.x[k:], rs.y[k:], color="tab:red", lw=2, label="制动尾段")
    ax.plot(rs.x[k], rs.y[k], "r*", ms=11, label="过线点")
    ctrl = plan.path.ctrl
    ax.plot(ctrl[:, 0], ctrl[:, 1], ".", color="tab:blue", ms=3, alpha=0.5,
            label="控制点")
    cb = getattr(ax.figure, "_speed_cb", None)
    if cb is not None:
        try:
            cb.remove()
        except Exception:
            pass
    ax.figure._speed_cb = ax.figure.colorbar(sc, ax=ax, label="v / (m/s)", fraction=0.04)
    ax.set_title(f"优化路径  T={plan.speed.time_s:.2f}s")
    ax.legend(loc="best", fontsize=7)


def _t_axis(plan: Plan) -> np.ndarray:
    rs = plan.resampled
    z = plan.speed.z
    v = np.sqrt(np.maximum(z, 0))
    dt = 2.0 * np.diff(rs.s) / np.maximum(v[:-1] + v[1:], 1e-9)
    return np.concatenate([[0.0], np.cumsum(dt)])


def make_figure(plan: Plan, project=None) -> Figure:
    """完整分析图：轨迹 + 曲率 + 曲率变化率 + 速度/加速度/jerk + 轮速 + 时间对比。"""
    _setup_font()
    fig = Figure(figsize=(14, 9), constrained_layout=True)
    gs = fig.add_gridspec(3, 3)
    ax_track = fig.add_subplot(gs[:, 0])
    draw_track(ax_track, plan)
    rs = plan.resampled
    s = rs.s
    fin = rs.s[rs.finish_index]
    dyn = dynamics(plan.project, s, plan.speed.z, rs.kappa, rs.kappa_s)
    veh = plan.project.vehicle

    def mark(ax):
        ax.axvline(fin, color="r", ls=":", lw=1)
        ax.grid(True, alpha=0.3)
        ax.set_xlabel("弧长 s / m")

    ax = fig.add_subplot(gs[0, 1])
    ax.plot(s, rs.kappa)
    ax.axhline(veh.kappa_max_1_m, color="gray", ls="--", lw=0.8)
    ax.axhline(-veh.kappa_max_1_m, color="gray", ls="--", lw=0.8)
    ax.set_title("曲率 κ / (1/m)")
    mark(ax)

    ax = fig.add_subplot(gs[0, 2])
    ax.plot(s, rs.kappa_s)
    ax.set_title("曲率变化率 dκ/ds / (1/m²)")
    mark(ax)

    ax = fig.add_subplot(gs[1, 1])
    ax.plot(s, dyn["v"], label="v")
    ax.axhline(veh.v_max_m_s, color="gray", ls="--", lw=0.8)
    ax.set_title("速度 v / (m/s)")
    mark(ax)

    ax = fig.add_subplot(gs[1, 2])
    ax.plot(s, dyn["ax"], label="纵向 ax")
    ax.plot(s, dyn["ay"], label="横向 ay")
    for lim in (veh.a_acc_m_s2, -veh.a_dec_m_s2, veh.ay_max_m_s2, -veh.ay_max_m_s2):
        ax.axhline(lim, color="gray", ls="--", lw=0.6)
    ax.set_title("加速度 / (m/s²)")
    ax.legend(fontsize=7)
    mark(ax)

    ax = fig.add_subplot(gs[2, 1])
    ax.plot(s, dyn["jerk"], color="tab:red")
    ax.axhline(veh.jerk_max_m_s3, color="gray", ls="--", lw=0.8)
    ax.axhline(-veh.jerk_max_m_s3, color="gray", ls="--", lw=0.8)
    ax.set_title("纵向 Jerk / (m/s³)")
    mark(ax)

    ax = fig.add_subplot(gs[2, 2])
    ax.plot(s, dyn["vl"], label="左轮")
    ax.plot(s, dyn["vr"], label="右轮")
    ax.set_title("左右轮速度 / (m/s)")
    ax.legend(fontsize=7)
    mark(ax)
    return fig


def make_time_figure(plan: Plan) -> Figure:
    """优化前后通行时间对比（基线 vs 优化 vs 各轮交替）。"""
    _setup_font()
    fig = Figure(figsize=(5, 3.5), constrained_layout=True)
    ax = fig.add_subplot(111)
    labels, vals = [], []
    if plan.baseline_time_s is not None:
        labels.append("基线\n(未优化路径)")
        vals.append(plan.baseline_time_s)
    for h in plan.history:
        if h["time_s"] is not None:
            labels.append(f"第{h['iter']}轮\n{'接受' if h['accepted'] else '回退'}")
            vals.append(h["time_s"])
    bars = ax.bar(range(len(vals)), vals, color="tab:blue")
    for b, v in zip(bars, vals):
        ax.text(b.get_x() + b.get_width() / 2, v, f"{v:.2f}", ha="center", va="bottom",
                fontsize=8)
    ax.set_xticks(range(len(vals)))
    ax.set_xticklabels(labels, fontsize=8)
    ax.set_ylabel("到过线点用时 / s")
    ax.set_title("优化前后通行时间")
    return fig

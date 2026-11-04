"""完整规划流水线：初始路径 → SLSQP 路径优化 → 重采样 → 速度规划 → 交替迭代 → 验证。

交替迭代：用上一轮速度剖面给出每个参数点的速度上限（作为路径步的时间代理），重新优化路径
和速度，**用真实通行时间 T 比较**，不比旧解快就回退。基线对照是"不优化的初始路径 +
同样的速度规划"，用来证明时间最优不等于最短路径。
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .bspline import BasisCache
from .config import Project
from .geometry import TrackGeometry, build_geometry, check_topology, hard_clearance_m
from .path_opt import PathResult, fit_initial, optimize_path, _Problem, auto_n_ctrl
from .geometry import initial_curve
from .resample import Resampled, resample
from .speed import SpeedResult, dynamics, plan_speed, stall_free, violations


@dataclass
class Plan:
    project: Project
    tgeom: TrackGeometry
    path: PathResult
    resampled: Resampled
    speed: SpeedResult
    baseline_time_s: float | None
    baseline_xy: np.ndarray | None
    initial_xy: np.ndarray
    history: list = field(default_factory=list)
    report: dict = field(default_factory=dict)

    @property
    def time_s(self) -> float:
        return self.speed.time_s


def _vcap_on_u(project: Project, resampled: Resampled, speed: SpeedResult,
               u_dense: np.ndarray, ctrl: np.ndarray) -> np.ndarray:
    """把上一轮速度剖面映射回路径步的参数网格，作为时间代理里的速度上限。"""
    n = len(ctrl)
    g = BasisCache(n, u_dense).evaluate(ctrl)
    seg = np.hypot(np.diff(g.pos[:, 0]), np.diff(g.pos[:, 1]))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    s = s * (resampled.length_to_finish_m / max(s[-1], 1e-9))
    v = np.interp(s, resampled.s, speed.v)
    return np.maximum(v, 0.1)


def _evaluate(project: Project, ctrl: np.ndarray) -> tuple[Resampled, SpeedResult]:
    rs = resample(project, ctrl)
    sp = plan_speed(project, rs.s, rs.kappa, rs.kappa_s, rs.finish_index)
    return rs, sp


def _baseline(project: Project, tgeom: TrackGeometry, n_ctrl: int):
    """基线：初始插值曲线直接拟合成 B 样条（不做路径优化），同样的速度规划。"""
    curve = initial_curve(tgeom, 1200)
    prob = _Problem(project, tgeom, n_ctrl, np.linspace(0, 1, project.planner.dense_samples))
    x = fit_initial(prob, curve)
    ctrl = prob.to_p(x)
    try:
        rs, sp = _evaluate(project, ctrl)
    except Exception:  # 基线只用于对照，失败不影响主结果
        return None, None
    xy = BasisCache(n_ctrl, np.linspace(0, 1, 600)).evaluate(ctrl).pos
    return sp.time_s, xy


def plan(project: Project, progress=None) -> Plan:
    """主入口。progress(msg) 可选，用于 GUI 显示进度。"""
    project.validate()
    say = progress or (lambda msg: None)
    tgeom = build_geometry(project)
    initial_xy = initial_curve(tgeom, 600)

    say("路径优化（SLSQP）…")
    first = optimize_path(project, tgeom)
    n = first.n_ctrl
    base_time, base_xy = _baseline(project, tgeom, n)

    best_path = first
    rs, sp = _evaluate(project, first.ctrl)
    best_rs, best_sp = rs, sp
    history = [{"iter": 0, "time_s": sp.time_s, "path_status": first.status,
                "speed_status": sp.status, "accepted": True}]
    say(f"第 0 轮 T={sp.time_s:.3f}s")

    if first.status != "failed-fallback":
        u_dense = np.linspace(0.0, 1.0, project.planner.dense_samples)
        for it in range(1, project.planner.max_outer_iters + 1):
            say(f"交替优化第 {it} 轮…")
            vcap = _vcap_on_u(project, best_rs, best_sp, u_dense, best_path.ctrl)
            cand = optimize_path(project, tgeom, x0_ctrl=best_path.ctrl, vcap_u=vcap,
                                 n_ctrl=n)
            if cand.status == "failed-fallback":
                history.append({"iter": it, "time_s": None, "path_status": cand.status,
                                "speed_status": "-", "accepted": False})
                break
            crs, csp = _evaluate(project, cand.ctrl)
            better = csp.time_s < best_sp.time_s - 1e-3
            history.append({"iter": it, "time_s": csp.time_s, "path_status": cand.status,
                            "speed_status": csp.status, "accepted": bool(better)})
            say(f"第 {it} 轮 T={csp.time_s:.3f}s {'接受' if better else '回退，停止'}")
            if not better:
                break
            best_path, best_rs, best_sp = cand, crs, csp

    plan_obj = Plan(project=project, tgeom=tgeom, path=best_path, resampled=best_rs,
                    speed=best_sp, baseline_time_s=base_time, baseline_xy=base_xy,
                    initial_xy=initial_xy, history=history)
    plan_obj.report = validate(plan_obj)
    return plan_obj


def validate(p: Plan) -> dict:
    """碰撞 + 拓扑 + 动力学验证。pass 为真才表示可以导出给车用。"""
    project = p.project
    rs = p.resampled
    n = len(p.path.ctrl)
    dense = BasisCache(n, np.linspace(0.0, 1.0, 4000)).evaluate(p.path.ctrl).pos
    path_xy = np.vstack([dense, np.column_stack([rs.x, rs.y])[rs.finish_index:]])

    cones = project.track.cones
    clearance = []
    collisions = []
    for i, c in enumerate(cones):
        d = float(np.min(np.hypot(path_xy[:, 0] - c.x, path_xy[:, 1] - c.y)))
        hard = hard_clearance_m(project, i)
        clearance.append({"cone": i + 1, "min_dist_m": d, "hard_m": hard,
                          "margin_left_m": d - hard})
        if d < hard:
            collisions.append(i + 1)
    topo = check_topology(project, p.tgeom, dense)
    dyn = dynamics(project, rs.s, p.speed.z, rs.kappa, rs.kappa_s)
    viol = violations(project, dyn)
    tol = 1e-3
    dyn_ok = all(val <= tol for val in viol.values())
    start_ok = bool(abs(rs.x[0]) < 1e-6 and abs(rs.y[0]) < 1e-6 and abs(rs.yaw_deg[0]) < 1e-3)
    end_yaw = ((rs.yaw_deg[rs.finish_index] % 360.0) + 360.0) % 360.0
    end_ok = bool(abs(end_yaw - 180.0) < 1.0)
    ds_err = float(np.max(np.abs(np.diff(rs.s) - project.planner.ds_m)) / project.planner.ds_m)
    kappa_max = float(np.max(np.abs(rs.kappa)))
    kappa_ok = kappa_max <= project.vehicle.kappa_max_1_m * (1.0 + 1e-3)
    stall_ok = stall_free(p.speed.v)
    passed = (stall_ok and not collisions and topo["side_ok"] and topo["gates_ok"] and dyn_ok and kappa_ok
              and start_ok and end_ok and p.path.status != "failed-fallback")
    return {
        "pass": bool(passed), "collisions": collisions, "clearance": clearance,
        "topology": topo, "dynamics_violation": viol, "dynamics_ok": dyn_ok,
        "start_ok": start_ok, "end_heading_ok": end_ok, "ds_error_ratio": ds_err,
        "kappa_max": kappa_max, "kappa_ok": bool(kappa_ok), "stall_ok": stall_ok, "path_status": p.path.status,
        "speed_status": p.speed.status, "time_s": p.speed.time_s,
        "baseline_time_s": p.baseline_time_s,
        "path_length_m": rs.length_to_finish_m,
        "tail_m": float(rs.s[-1] - rs.length_to_finish_m),
    }

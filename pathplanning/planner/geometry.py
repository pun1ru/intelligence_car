"""赛道几何：安全半径、初始路径路点、过门与通过侧检查。

坐标系与车端一致：发车点为原点，车头方向为 +X（航向 0°），+Y 向左，航向逆时针为正。
锥桶 side：车辆通过该桶时，桶位于车的哪一侧（L=左，R=右）。相邻两桶侧别相反时，
两桶之间的线段构成一道"门"，车必须从门中穿过（对应规则：不得遗漏间隙、不得从外侧绕）。
最后一个锥桶之后，车朝桶所在一侧掉头（桶在内侧），沿回程直线返回起跑线。
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from .config import ConfigError, Project

EXTRA_WAYPOINT_OFFSET_M = 0.06   # 初始路径比安全半径再外推一点，给优化器留空间


def clearance_m(project: Project, cone_index: int) -> float:
    """车体中心到该锥桶中心的最小允许距离（含 safety_margin）。"""
    cone = project.track.cones[cone_index]
    return cone.radius_m + project.vehicle.radius_m + project.planner.safety_margin_m


def hard_clearance_m(project: Project, cone_index: int) -> float:
    """不含 safety_margin 的碰撞距离，验证时用它判定是否真的碰桶。"""
    cone = project.track.cones[cone_index]
    return cone.radius_m + project.vehicle.radius_m


@dataclass
class TrackGeometry:
    start: np.ndarray            # (2,)
    finish: np.ndarray           # (2,)  过线点，航向 180°
    waypoints: np.ndarray        # (k,2) 初始路径路点（含起点与终点）
    turn_sign: int               # +1 = 左转掉头，-1 = 右转掉头
    gates: list[tuple[int, int]] # 需穿越的门（锥桶序号对）


def _unit(v: np.ndarray) -> np.ndarray:
    n = float(np.hypot(v[0], v[1]))
    return v / n if n > 1e-12 else np.array([1.0, 0.0])


def _left_normal(t: np.ndarray) -> np.ndarray:
    return np.array([-t[1], t[0]])


def build_geometry(project: Project) -> TrackGeometry:
    if project.track.guide:
        return _geometry_from_guide(project)
    return _auto_geometry(project)


def _auto_geometry(project: Project) -> TrackGeometry:
    track = project.track
    cones = track.cones
    n = len(cones)
    pts = np.array([[c.x, c.y] for c in cones], dtype=float)
    start = np.array([0.0, 0.0])

    last = cones[-1]
    turn_sign = 1 if last.side == "L" else -1   # 桶在左 → 左转掉头

    way = [start]
    for i, c in enumerate(cones):
        before = pts[i - 1] if i > 0 else start
        after = pts[i + 1] if i + 1 < n else pts[i] + (pts[i] - before)
        t = _unit(after - before)
        # 桶在左 → 车在桶的右侧，反之亦然
        side_sign = -1.0 if c.side == "L" else 1.0
        offset = clearance_m(project, i) + EXTRA_WAYPOINT_OFFSET_M
        way.append(pts[i] + side_sign * offset * _left_normal(t))
        if i + 1 < n:
            way.append(0.5 * (pts[i] + pts[i + 1]))   # 门中点：把路径拉进门里
    approach = way[-1]

    # 回程线 y：自动 = 掉头宽度不小于 2.3/kmax（保证掉头半径可行），
    # 且越过所有锥桶的安全圈再留 return_gap
    if track.finish_y_m is not None:
        finish_y = float(track.finish_y_m)
    else:
        width = max(2.0 * (clearance_m(project, n - 1) + EXTRA_WAYPOINT_OFFSET_M)
                    + track.return_gap_m,
                    2.3 / project.vehicle.kappa_max_1_m)
        finish_y = approach[1] + turn_sign * width
        reach = max(turn_sign * c.y + clearance_m(project, i)
                    for i, c in enumerate(cones)) + track.return_gap_m / 2.0
        if turn_sign * finish_y < reach:
            finish_y = turn_sign * reach
    finish = np.array([track.start_line_x_m, finish_y])

    # 掉头：半椭圆，x 方向半径不小于最小转弯半径
    y_mid = 0.5 * (approach[1] + finish_y)
    half = abs(finish_y - approach[1]) / 2.0
    a = max(half, 1.0 / project.vehicle.kappa_max_1_m)
    for ang in (-60.0, -20.0, 20.0, 60.0):
        th = math.radians(ang)
        way.append(np.array([approach[0] + a * math.cos(th),
                             y_mid + turn_sign * half * math.sin(th)]))
    # 回程直线上的点，避免插值在掉头后摆动
    for x in np.linspace(approach[0] + 0.5 * a, finish[0], 4)[1:]:
        way.append(np.array([x, finish_y]))
    way[-1] = finish.copy()

    gates = [(i, i + 1) for i in range(n - 1) if cones[i].side != cones[i + 1].side]
    return TrackGeometry(start=start, finish=finish, waypoints=np.array(way),
                         turn_sign=turn_sign, gates=gates)


def initial_curve(geom: TrackGeometry, samples: int = 800):
    """路点的三次样条插值（弦长参数，起点航向 +X、终点航向 -X）。返回 (m,2) 点列。"""
    wp = geom.waypoints
    keep = [0]
    for i in range(1, len(wp)):
        if np.hypot(*(wp[i] - wp[keep[-1]])) > 1e-3:
            keep.append(i)
    wp = wp[keep]
    chord = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(wp, axis=0).T))])
    cs = CubicSpline(chord, wp, bc_type=((1, np.array([1.0, 0.0])),
                                         (1, np.array([-1.0, 0.0]))))
    t = np.linspace(0.0, chord[-1], samples)
    return cs(t)


def segments_cross(p1, p2, q1, q2) -> bool:
    """线段 p1p2 与 q1q2 是否相交（含端点接触）。"""
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    d1 = orient(q1, q2, p1)
    d2 = orient(q1, q2, p2)
    d3 = orient(p1, p2, q1)
    d4 = orient(p1, p2, q2)
    return (d1 * d2 <= 0.0) and (d3 * d4 <= 0.0)


def check_topology(project: Project, geom: TrackGeometry, path_xy: np.ndarray) -> dict:
    """检查：每个锥桶在车的指定侧；每道门被依次穿越。返回 {side_ok, gates_ok, details}。"""
    cones = project.track.cones
    details = []
    side_ok = True
    for i, c in enumerate(cones):
        d = np.hypot(path_xy[:, 0] - c.x, path_xy[:, 1] - c.y)
        k = int(np.argmin(d))
        lo, hi = max(k - 1, 0), min(k + 1, len(path_xy) - 1)
        tangent = path_xy[hi] - path_xy[lo]
        rel = np.array([c.x, c.y]) - path_xy[k]
        cross = tangent[0] * rel[1] - tangent[1] * rel[0]
        actual = "L" if cross > 0 else "R"
        if actual != c.side:
            side_ok = False
            details.append(f"锥桶 {i + 1} 应在车的{c.side}侧，实际在{actual}侧")
    gates_ok = True
    last_hit = -1
    for a, b in geom.gates:
        pa = np.array([cones[a].x, cones[a].y])
        pb = np.array([cones[b].x, cones[b].y])
        hit = -1
        for k in range(len(path_xy) - 1):
            if segments_cross(path_xy[k], path_xy[k + 1], pa, pb):
                hit = k
                break
        if hit < 0:
            gates_ok = False
            details.append(f"没有穿过锥桶 {a + 1}-{b + 1} 之间的间隙")
        elif hit < last_hit:
            gates_ok = False
            details.append(f"间隙 {a + 1}-{b + 1} 的穿越顺序不对")
        else:
            last_hit = hit
    return {"side_ok": side_ok, "gates_ok": gates_ok, "details": details}


def _geometry_from_guide(project: Project) -> TrackGeometry:
    """用户画了大致路线：路线本身就是路点。

    起点固定在原点（航向 +X）；终点取路线最后一点，航向固定为 -X（回起跑线方向）。
    最后一点在起跑线 x 之前时，会沿 -X 再延伸到起跑线，保证"过线"有定义。
    转弯方向取决于路线最后一个锥桶一侧，用于 turn_sign（仅供显示/参考）。"""
    track = project.track
    cones = track.cones
    pts = [np.array(p, dtype=float) for p in track.guide]
    way = [np.array([0.0, 0.0])]
    for p in pts:
        if np.hypot(*(p - way[-1])) > 1e-3:
            way.append(p)
    if len(way) < 2:
        raise ConfigError("路线至少需要 1 个不同于发车点的点")
    end = way[-1].copy()
    line_x = track.start_line_x_m
    if end[0] > line_x + 1e-3:
        way.append(np.array([line_x, end[1]]))
        end = way[-1].copy()
    turn_sign = 1 if cones[-1].side == "L" else -1
    gates = [(i, i + 1) for i in range(len(cones) - 1)
             if cones[i].side != cones[i + 1].side]
    return TrackGeometry(start=np.array([0.0, 0.0]), finish=end,
                         waypoints=np.array(way), turn_sign=turn_sign, gates=gates)


def auto_guide(project: Project) -> list[list[float]]:
    """把自动生成的路点转成可编辑的 guide（不含发车点），供 GUI"展开为可编辑路线"。"""
    geom = _auto_geometry(project)
    return [[round(float(x), 3), round(float(y), 3)] for x, y in geom.waypoints[1:]]


def infer_sides(project: Project) -> list[str]:
    """按用户路线推断每个锥桶应在车的哪一侧。没有路线时返回原侧别。"""
    if not project.track.guide:
        return [c.side for c in project.track.cones]
    geom = _geometry_from_guide(project)
    path = initial_curve(geom, 1500)
    out = []
    for c in project.track.cones:
        d = np.hypot(path[:, 0] - c.x, path[:, 1] - c.y)
        k = int(np.argmin(d))
        lo, hi = max(k - 1, 0), min(k + 1, len(path) - 1)
        t = path[hi] - path[lo]
        rel = np.array([c.x, c.y]) - path[k]
        out.append("L" if t[0] * rel[1] - t[1] * rel[0] > 0 else "R")
    return out


def check_guide(project: Project) -> list[str]:
    """路线与锥桶侧别是否一致。返回问题描述列表，空 = 一致。
    只查拓扑（桶在指定侧、依次穿过相邻异侧桶之间的间隙），不查余量，余量由优化器负责。"""
    if not project.track.guide:
        return []
    geom = _geometry_from_guide(project)
    path = initial_curve(geom, 1500)
    res = check_topology(project, geom, path)
    return list(res["details"])

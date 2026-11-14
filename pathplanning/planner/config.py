"""物理参数与规划参数的唯一来源。

所有数值都来自这里（或 JSON 工程文件），算法模块不写死任何车辆性能。
默认值里只有轮距、轮径、速度上限等来自仓库既有记录的量；其余带 [占位] 的值
没有实测依据，只是让第一版能跑起来，必须在 GUI/JSON 里按实车改掉。
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path

SURFACES = ("floor", "grass")
SIDES = ("L", "R")


class ConfigError(ValueError):
    """配置缺失或不合法。"""


@dataclass
class VehicleConfig:
    wheel_track_m: float = 0.200          # 轮距 b（docs/VEHICLE_CONVENTIONS.md）
    body_radius_m: float | None = None    # 车体碰撞半径(m)；None = 轮距/2，车身更宽时请填大
    v_max_m_s: float = 0.60               # 已在实车跑过的上限
    v_start_m_s: float = 0.0              # 起步速度
    ay_max_m_s2: float = 0.72             # 横向加速度；0.6 m/s@R=0.5 m 已跑过，未证明是上限
    a_acc_m_s2: float = 0.60              # 纵向加速度（NAV_TRACKING_ACCEL_M_S2）
    a_dec_m_s2: float = 0.36              # 可用减速度（后仰受底板限制，docs 记录 0.36）
    jerk_max_m_s3: float = 3.0            # [占位] 纵向 jerk
    wheel_speed_max_m_s: float = 1.0      # BALANCE_SPEED_TARGET_MAX_MPS
    wheel_acc_max_m_s2: float = 1.5       # [占位] 单轮加速度
    omega_max_rad_s: float = 3.0          # [占位] 最大角速度
    alpha_max_rad_s2: float = 15.0        # [占位] 最大角加速度
    kappa_max_1_m: float = 2.5            # 曲率上限（已验证 R=0.5 m 即 2.0）

    @property
    def radius_m(self) -> float:
        if self.body_radius_m is not None:
            return float(self.body_radius_m)
        return self.wheel_track_m / 2.0

    def validate(self) -> None:
        positive = ("wheel_track_m", "v_max_m_s", "ay_max_m_s2", "a_acc_m_s2",
                    "a_dec_m_s2", "jerk_max_m_s3", "wheel_speed_max_m_s",
                    "wheel_acc_max_m_s2", "omega_max_rad_s", "alpha_max_rad_s2",
                    "kappa_max_1_m")
        for name in positive:
            value = getattr(self, name)
            if not (isinstance(value, (int, float)) and math.isfinite(value) and value > 0):
                raise ConfigError(f"vehicle.{name} 必须是正数，当前为 {value!r}")
        if not (0.0 <= self.v_start_m_s <= self.v_max_m_s):
            raise ConfigError("vehicle.v_start_m_s 必须在 [0, v_max] 内")
        if self.kappa_max_1_m * self.wheel_track_m / 2.0 >= 1.0:
            raise ConfigError("kappa_max 必须小于 2/轮距，否则内侧轮速反向")
        if self.radius_m <= 0:
            raise ConfigError("vehicle.body_radius_m 必须为正")


@dataclass
class PlannerConfig:
    safety_margin_m: float = 0.05         # 车体半径+桶半径之外额外留的距离(m)，吸收跟踪误差
    ds_m: float = 0.05                    # 导出点距（固定弧长）
    tail_m: float | None = None           # 过线后制动尾段长度；None = 自动
    w_k: float = 0.02                     # 曲率平滑权重（对初始值归一化）
    w_kp: float = 0.002                   # 曲率变化率权重（对初始值归一化）
    n_ctrl: int | None = None             # 控制点个数；None = 按长度自动
    dense_samples: int = 400              # 路径优化内部的参数采样数
    max_outer_iters: int = 4              # 路径/速度交替次数
    slsqp_maxiter: int = 150              # 路径优化（SLSQP）的最大迭代次数；不收敛时先加大它
    slp_max_iters: int = 40               # 速度规划（线性化迭代）的最大轮数；jerk 等约束很紧时才会用满

    def validate(self) -> None:
        for name in ("safety_margin_m", "ds_m", "w_k", "w_kp"):
            value = getattr(self, name)
            if not (math.isfinite(value) and value >= 0):
                raise ConfigError(f"planner.{name} 必须是非负数")
        if self.ds_m <= 0.005:
            raise ConfigError("planner.ds_m 太小")
        if self.dense_samples < 100:
            raise ConfigError("planner.dense_samples 至少 100")


@dataclass
class Cone:
    x: float
    y: float
    radius_m: float = 0.04                # [占位] 锥桶半径，按实物改
    side: str = "L"                       # 车辆通过时锥桶在车的哪一侧：L=左，R=右


@dataclass
class SurfaceZone:
    """一块特殊地面（矩形，世界坐标，单位 m）。路径上落入矩形内的点会被标成该类型。
    目前只做标识：写进导出文件，规划算法不会因为草地而改变任何参数。"""
    x0: float
    y0: float
    x1: float
    y1: float
    surface: str = "grass"                # floor / grass

    def normalized(self) -> "SurfaceZone":
        """保证 x0<=x1、y0<=y1（用户可能从任意角拖出矩形）。"""
        return SurfaceZone(min(self.x0, self.x1), min(self.y0, self.y1),
                           max(self.x0, self.x1), max(self.y0, self.y1), self.surface)

    def contains(self, x: float, y: float) -> bool:
        z = self.normalized()
        return z.x0 <= x <= z.x1 and z.y0 <= y <= z.y1


@dataclass
class Track:
    cones: list[Cone] = field(default_factory=list)   # 锥桶，按车辆通过的先后顺序排列
    start_line_x_m: float = 0.30          # 起跑线在发车点前方的距离（规则：车头前 1 m 内发车）
    finish_y_m: float | None = None       # 回程直线的 y；None = 绕最后一桶后自动
    return_gap_m: float = 0.30            # 自动回程线与最外侧锥桶安全圈之间再留的距离
    # 用户画的大致路线（不含发车点，发车点固定在原点）。空 = 自动生成。
    # 路线只是优化的初值与拓扑意图，最终路径仍由优化器决定。
    guide: list[list[float]] = field(default_factory=list)   # [[x, y], ...] 用户画的路线点
    # 特殊地面分区（如草地）。没有分区的地方按 Project.surface（整场默认类型）处理。
    zones: list[SurfaceZone] = field(default_factory=list)   # 草地等特殊地面的矩形分区，可为空

    def validate(self) -> None:
        if len(self.cones) < 1:
            raise ConfigError("至少需要 1 个锥桶")
        for i, cone in enumerate(self.cones):
            if not (math.isfinite(cone.x) and math.isfinite(cone.y)):
                raise ConfigError(f"第 {i + 1} 个锥桶坐标不是有限值")
            if not (cone.radius_m > 0):
                raise ConfigError(f"第 {i + 1} 个锥桶半径必须为正")
            if cone.side not in SIDES:
                raise ConfigError(f"第 {i + 1} 个锥桶 side 必须是 L 或 R")
        if len(self.guide) > 500:
            raise ConfigError("guide 点数过多（上限 500）")
        for i, pt in enumerate(self.guide):
            if (len(pt) != 2 or not all(isinstance(v, (int, float)) and math.isfinite(v)
                                        for v in pt)):
                raise ConfigError(f"guide 第 {i + 1} 个点不是有限的 [x, y]")
        if len(self.zones) > 50:
            raise ConfigError("地面分区过多（上限 50）")
        for i, z in enumerate(self.zones):
            if not all(isinstance(v, (int, float)) and math.isfinite(v)
                       for v in (z.x0, z.y0, z.x1, z.y1)):
                raise ConfigError(f"第 {i + 1} 个地面分区坐标不是有限值")
            if z.surface not in SURFACES:
                raise ConfigError(f"第 {i + 1} 个地面分区类型必须是 {SURFACES}")
            if z.x0 == z.x1 or z.y0 == z.y1:
                raise ConfigError(f"第 {i + 1} 个地面分区面积为 0")
        if not (0.0 <= self.start_line_x_m <= 1.0):
            raise ConfigError("start_line_x_m 必须在 0~1 m（规则：线前 1 m 内发车）")


@dataclass
class Project:
    vehicle: VehicleConfig = field(default_factory=VehicleConfig)   # 车辆能力与尺寸
    planner: PlannerConfig = field(default_factory=PlannerConfig)   # 优化器与导出的参数
    track: Track = field(default_factory=Track)                     # 锥桶、路线、起跑线、地面分区
    surface: str = "floor"                # 整场默认地面 floor/grass；仅标识，规划暂无差异

    def validate(self) -> None:
        self.vehicle.validate()
        self.planner.validate()
        self.track.validate()
        if self.surface not in SURFACES:
            raise ConfigError(f"surface 必须是 {SURFACES}")

    def to_dict(self) -> dict:
        return asdict(self)

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict(), ensure_ascii=False, indent=2),
                              encoding="utf-8")

    @staticmethod
    def from_dict(data: dict) -> "Project":
        def build(cls, raw):
            raw = dict(raw or {})
            known = {f.name for f in fields(cls)}
            extra = set(raw) - known
            if extra:
                raise ConfigError(f"{cls.__name__} 有未知字段：{sorted(extra)}")
            return cls(**raw)

        top_extra = set(data) - {"vehicle", "planner", "track", "surface"}
        if top_extra:
            raise ConfigError(f"工程文件有未知字段：{sorted(top_extra)}")
        track_raw = dict(data.get("track") or {})
        cones = [build(Cone, c) for c in track_raw.pop("cones", [])]
        zones = [build(SurfaceZone, z) for z in track_raw.pop("zones", [])]
        track = build(Track, track_raw)
        track.cones = cones
        track.zones = zones
        project = Project(vehicle=build(VehicleConfig, data.get("vehicle")),
                          planner=build(PlannerConfig, data.get("planner")),
                          track=track, surface=data.get("surface", "floor"))
        project.validate()
        return project

    @staticmethod
    def load(path: str | Path) -> "Project":
        try:
            data = json.loads(Path(path).read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ConfigError(f"无法读取工程文件 {path}: {exc}") from exc
        return Project.from_dict(data)


def surface_at(project: "Project", x: float, y: float) -> str:
    """某点的地面类型：后画的分区优先；不在任何分区内就用整场默认类型。"""
    for zone in reversed(project.track.zones):
        if zone.contains(x, y):
            return zone.surface
    return project.surface

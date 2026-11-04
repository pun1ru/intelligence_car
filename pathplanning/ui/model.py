"""编辑器的数据模型：持有 Project，是界面唯一的数据来源。

信号区分两类变化，避免拖动时"改数据 → 重建图元 → 打断拖动"的死循环：
  structure_changed  结构变化（增删锥桶/路线点、载入工程）：视图需要重建图元
  geometry_changed   位置/参数变化：视图只刷新显示，不重建
撤销用整个工程字典的快照（工程很小），一次拖动只在开始时记一次。
"""
from __future__ import annotations

import copy

from PySide6.QtCore import QObject, Signal

from planner.config import Cone, Project, SurfaceZone, Track

UNDO_LIMIT = 100


class EditorModel(QObject):
    structure_changed = Signal()
    geometry_changed = Signal()
    result_stale = Signal()

    def __init__(self, project: Project):
        super().__init__()
        self.project = project
        self._undo: list[dict] = []
        self._redo: list[dict] = []

    # ---------- 撤销 ----------
    def snapshot(self) -> None:
        """在修改之前调用一次。"""
        self._undo.append(copy.deepcopy(self.project.to_dict()))
        if len(self._undo) > UNDO_LIMIT:
            self._undo.pop(0)
        self._redo.clear()

    def undo(self) -> bool:
        if not self._undo:
            return False
        self._redo.append(copy.deepcopy(self.project.to_dict()))
        self._restore(self._undo.pop())
        return True

    def redo(self) -> bool:
        if not self._redo:
            return False
        self._undo.append(copy.deepcopy(self.project.to_dict()))
        self._restore(self._redo.pop())
        return True

    def _restore(self, data: dict) -> None:
        # 撤销快照可能包含暂时不合法的中间状态（例如 0 个锥桶），所以不走 validate
        self.project = _project_from_dict_lenient(data)
        self.structure_changed.emit()
        self.result_stale.emit()

    def load(self, project: Project) -> None:
        self.project = project
        self._undo.clear()
        self._redo.clear()
        self.structure_changed.emit()
        self.result_stale.emit()

    # ---------- 锥桶 ----------
    @property
    def cones(self) -> list[Cone]:
        return self.project.track.cones

    def add_cone(self, x: float, y: float, side: str | None = None) -> int:
        self.snapshot()
        if side is None:
            side = "L" if not self.cones else ("R" if self.cones[-1].side == "L" else "L")
        radius = self.cones[-1].radius_m if self.cones else Cone(0, 0).radius_m
        self.cones.append(Cone(float(x), float(y), radius, side))
        self.structure_changed.emit()
        self.result_stale.emit()
        return len(self.cones) - 1

    def remove_cone(self, index: int) -> None:
        if 0 <= index < len(self.cones):
            self.snapshot()
            del self.cones[index]
            self.structure_changed.emit()
            self.result_stale.emit()

    def move_cone(self, index: int, x: float, y: float) -> None:
        """拖动中调用；不记快照（由视图在按下时记一次）。"""
        cone = self.cones[index]
        cone.x, cone.y = float(x), float(y)
        self.geometry_changed.emit()
        self.result_stale.emit()

    def set_cone_field(self, index: int, name: str, value) -> None:
        self.snapshot()
        setattr(self.cones[index], name, value)
        self.geometry_changed.emit()
        self.result_stale.emit()

    def toggle_side(self, index: int) -> None:
        cone = self.cones[index]
        self.set_cone_field(index, "side", "R" if cone.side == "L" else "L")

    def set_sides(self, sides: list[str]) -> None:
        self.snapshot()
        for cone, side in zip(self.cones, sides):
            cone.side = side
        self.geometry_changed.emit()
        self.result_stale.emit()

    def reorder(self, order: list[int]) -> None:
        self.snapshot()
        self.project.track.cones = [self.cones[i] for i in order]
        self.structure_changed.emit()
        self.result_stale.emit()

    def move_cone_order(self, index: int, delta: int) -> int:
        j = index + delta
        if not (0 <= index < len(self.cones) and 0 <= j < len(self.cones)):
            return index
        order = list(range(len(self.cones)))
        order[index], order[j] = order[j], order[index]
        self.reorder(order)
        return j

    # ---------- 路线（guide） ----------
    @property
    def guide(self) -> list[list[float]]:
        return self.project.track.guide

    def set_guide(self, points: list[list[float]]) -> None:
        self.snapshot()
        self.project.track.guide = [[float(x), float(y)] for x, y in points]
        self.structure_changed.emit()
        self.result_stale.emit()

    def move_guide_point(self, index: int, x: float, y: float) -> None:
        self.guide[index] = [float(x), float(y)]
        self.geometry_changed.emit()
        self.result_stale.emit()

    def insert_guide_point(self, index: int, x: float, y: float) -> None:
        self.snapshot()
        self.guide.insert(index, [float(x), float(y)])
        self.structure_changed.emit()
        self.result_stale.emit()

    def remove_guide_point(self, index: int) -> None:
        if 0 <= index < len(self.guide):
            self.snapshot()
            del self.guide[index]
            self.structure_changed.emit()
            self.result_stale.emit()

    def clear_guide(self) -> None:
        if self.guide:
            self.set_guide([])

    # ---------- 地面分区（草地等） ----------
    @property
    def zones(self) -> list[SurfaceZone]:
        return self.project.track.zones

    def add_zone(self, x0: float, y0: float, x1: float, y1: float,
                 surface: str = "grass") -> None:
        self.snapshot()
        self.zones.append(SurfaceZone(x0, y0, x1, y1, surface).normalized())
        self.structure_changed.emit()
        self.result_stale.emit()

    def remove_zone(self, index: int) -> None:
        if 0 <= index < len(self.zones):
            self.snapshot()
            del self.zones[index]
            self.structure_changed.emit()
            self.result_stale.emit()

    def toggle_zone_surface(self, index: int) -> None:
        """草地 <-> 平整地面。"""
        if 0 <= index < len(self.zones):
            self.snapshot()
            z = self.zones[index]
            z.surface = "floor" if z.surface == "grass" else "grass"
            self.structure_changed.emit()
            self.result_stale.emit()

    # ---------- 其它参数 ----------
    def mutate(self, fn) -> None:
        """通用修改：fn(project) 里改任意字段。"""
        self.snapshot()
        fn(self.project)
        self.geometry_changed.emit()
        self.result_stale.emit()


def _project_from_dict_lenient(data: dict) -> Project:
    """与 Project.from_dict 相同但不 validate，仅用于撤销/重做。"""
    from planner.config import PlannerConfig, VehicleConfig
    track_raw = dict(data.get("track") or {})
    cones = [Cone(**c) for c in track_raw.pop("cones", [])]
    zones = [SurfaceZone(**z) for z in track_raw.pop("zones", [])]
    track = Track(**track_raw)
    track.cones = cones
    track.zones = zones
    return Project(vehicle=VehicleConfig(**data.get("vehicle", {})),
                   planner=PlannerConfig(**data.get("planner", {})),
                   track=track, surface=data.get("surface", "floor"))

"""编辑场景与视图：拖动锥桶、画路线、显示规划结果。

模式：
  select    选择/拖动锥桶与路线点；双击路线线段插入点；右键菜单
  add_cone  左键放置锥桶（侧别默认与上一个相反）
  polyline  左键依次点出路线折线，右键/双击/Enter 结束
  freehand  按住左键徒手画路线，松开结束（自动抽稀）
  zone      按住左键拖出一个矩形，标成草地（地面分区）；右键点分区可改类型/删除
"""
from __future__ import annotations

import math

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QPainter, QPen
from PySide6.QtWidgets import (QGraphicsEllipseItem, QGraphicsLineItem, QGraphicsRectItem,
                               QGraphicsScene, QGraphicsView, QMenu)

from planner.geometry import clearance_m, hard_clearance_m
from ui.items import (Z_GRID, Z_GUIDE, Z_RESULT, ConeItem, GuideHandle, PolylineItem,
                      cosmetic)
from ui.model import EditorModel

MODES = ("select", "add_cone", "polyline", "freehand", "zone")
FREEHAND_MIN_STEP_M = 0.20       # 徒手画的抽稀间距
SNAP_STEP_M = 0.05
SCENE_LIMIT = 50.0               # 场景范围 ±50 m，防止缩放异常


class EditorScene(QGraphicsScene):
    cursor_moved = Signal(float, float)
    mode_changed = Signal(str)
    status_hint = Signal(str)

    def __init__(self, model: EditorModel):
        super().__init__()
        self.model = model
        self.setSceneRect(-SCENE_LIMIT, -SCENE_LIMIT, 2 * SCENE_LIMIT, 2 * SCENE_LIMIT)
        self.mode = "select"
        self.snap_enabled = False
        self.cone_items: list[ConeItem] = []
        self.guide_items: list[GuideHandle] = []
        self._rebuilding = False
        self._drag_started = False
        self._draft: list[list[float]] = []      # 正在画的路线（未提交）
        self._freehand_down = False

        self.guide_line = PolylineItem("#2ca02c", 2.5)
        self.guide_curve = PolylineItem("#2ca02c", 1.2, Qt.DotLine)
        self.draft_line = PolylineItem("#ff7f0e", 2.0, Qt.DashLine, Z_GUIDE + 2)
        self.result_items: list = []
        self.start_marker = QGraphicsEllipseItem(-0.02, -0.02, 0.04, 0.04)
        self.start_marker.setBrush(QBrush(QColor("#2ca02c")))
        self.start_marker.setPen(cosmetic("#145214", 1))
        self.start_marker.setZValue(Z_GUIDE)
        self.start_line = QGraphicsLineItem()
        self.start_line.setPen(cosmetic("#333333", 3))
        self.start_line.setZValue(Z_GRID + 1)
        self.heading_arrow = QGraphicsLineItem(0, 0, 0.25, 0)
        self.heading_arrow.setPen(cosmetic("#145214", 3))
        self.heading_arrow.setZValue(Z_GUIDE)
        for item in (self.guide_line, self.guide_curve, self.draft_line,
                     self.start_marker, self.start_line, self.heading_arrow):
            self.addItem(item)
        self.guide_issue = None
        self.zone_items: list[QGraphicsRectItem] = []
        self._zone_start = None                  # 正在拖的分区矩形起点
        self.zone_draft = QGraphicsRectItem()
        self.zone_draft.setPen(cosmetic("#2e7d32", 2, Qt.DashLine))
        self.zone_draft.setBrush(QBrush(QColor(46, 125, 50, 50)))
        self.zone_draft.setZValue(Z_GUIDE + 2)
        self.zone_draft.setAcceptedMouseButtons(Qt.NoButton)
        self.zone_draft.setVisible(False)
        self.addItem(self.zone_draft)

        model.structure_changed.connect(self.rebuild)
        model.geometry_changed.connect(self.refresh)
        self.rebuild()

    # ---------- 模式 ----------
    def set_mode(self, mode: str) -> None:
        if mode not in MODES:
            return
        self._cancel_draft()
        self.mode = mode
        movable = mode == "select"
        for item in self.cone_items + self.guide_items:
            item.setFlag(item.GraphicsItemFlag.ItemIsMovable, movable)
        hints = {"select": "选择：拖动锥桶/路线点；双击路线插入点；右键菜单",
                 "add_cone": "加锥桶：左键点击放置（侧别与上一个相反）",
                 "polyline": "画折线路线：左键依次点击，右键/双击/Enter 结束，Esc 取消",
                 "freehand": "徒手画路线：按住左键拖动，松开结束，Esc 取消",
                 "zone": "画草地：按住左键拖出矩形；右键点分区可改类型/删除；Esc 取消"}
        self.status_hint.emit(hints[mode])
        self.mode_changed.emit(mode)

    def _cancel_draft(self) -> None:
        self._zone_start = None
        self.zone_draft.setVisible(False)
        self._draft = []
        self._freehand_down = False
        self.draft_line.set_points([])

    # ---------- 吸附 ----------
    def snap(self, pos: QPointF) -> QPointF:
        x = min(max(pos.x(), -SCENE_LIMIT), SCENE_LIMIT)
        y = min(max(pos.y(), -SCENE_LIMIT), SCENE_LIMIT)
        if self.snap_enabled:
            x = round(x / SNAP_STEP_M) * SNAP_STEP_M
            y = round(y / SNAP_STEP_M) * SNAP_STEP_M
        return QPointF(x, y)

    # ---------- 同步：模型 -> 图元 ----------
    def rebuild(self) -> None:
        """结构变化：重建锥桶与路线点图元。"""
        self._rebuilding = True
        sel_cone = [i.index for i in self.cone_items if i.isSelected()]
        for item in self.cone_items:
            item.detach(self)
            self.removeItem(item)
        for item in self.guide_items:
            self.removeItem(item)
        self.cone_items = []
        self.guide_items = []
        for i, _ in enumerate(self.model.cones):
            item = ConeItem(i, self)
            self.addItem(item)
            item.attach(self)
            self.cone_items.append(item)
        for i, _ in enumerate(self.model.guide):
            item = GuideHandle(i, self)
            self.addItem(item)
            self.guide_items.append(item)
        self._rebuild_zones()
        self._rebuilding = False
        self.refresh()
        for i in sel_cone:
            if i < len(self.cone_items):
                self.cone_items[i].setSelected(True)
        self.set_mode(self.mode)

    def _rebuild_zones(self) -> None:
        """分区矩形：草地画绿色，平整地面画灰色；放在最底层，不抢鼠标。"""
        for item in self.zone_items:
            self.removeItem(item)
        self.zone_items = []
        for z in self.model.zones:
            zn = z.normalized()
            item = QGraphicsRectItem(zn.x0, zn.y0, zn.x1 - zn.x0, zn.y1 - zn.y0)
            grass = zn.surface == "grass"
            item.setPen(cosmetic("#2e7d32" if grass else "#777777", 1.5, Qt.DashLine))
            item.setBrush(QBrush(QColor(76, 175, 80, 70) if grass else QColor(150, 150, 150, 50)))
            item.setZValue(Z_GRID + 0.5)
            item.setAcceptedMouseButtons(Qt.NoButton)
            item.setToolTip("草地" if grass else "平整地面")
            self.addItem(item)
            self.zone_items.append(item)

    def refresh(self) -> None:
        """位置/参数变化：只更新显示，不重建。"""
        if self._rebuilding:
            return
        proj = self.model.project
        self._rebuilding = True
        try:
            for i, (item, cone) in enumerate(zip(self.cone_items, self.model.cones)):
                item.setPos(cone.x, cone.y)
                item.refresh(cone, clearance_m(proj, i), hard_clearance_m(proj, i), i)
            for item, pt in zip(self.guide_items, self.model.guide):
                item.setPos(pt[0], pt[1])
                item.coord.setText(f"({pt[0]:.3f}, {pt[1]:.3f})")
        finally:
            self._rebuilding = False
        line_x = proj.track.start_line_x_m
        self.start_line.setLine(line_x, -1.5, line_x, 1.5)
        pts = [(0.0, 0.0)] + [tuple(p) for p in self.model.guide]
        self.guide_line.set_points(pts if self.model.guide else [])
        self._refresh_curve()

    def _refresh_curve(self) -> None:
        """路线对应的初始样条预览（优化器的起点）。"""
        self.guide_issue = None
        self.guide_curve.set_points([])
        if not self.model.guide:
            return
        try:
            from planner.geometry import (_geometry_from_guide, check_guide,
                                          initial_curve)
            geom = _geometry_from_guide(self.model.project)
            self.guide_curve.set_points(initial_curve(geom, 300))
            if self.model.cones:
                issues = check_guide(self.model.project)
                self.guide_issue = "；".join(issues) if issues else None
        except Exception:
            pass
        color = "#d62728" if self.guide_issue else "#2ca02c"
        self.guide_line.setPen(cosmetic(color, 2.5))
        self.guide_curve.setPen(cosmetic(color, 1.2, Qt.DotLine))

    # ---------- 回调：图元 -> 模型 ----------
    def cone_dragging(self, item: ConeItem, pos: QPointF) -> None:
        if self._rebuilding or item.index >= len(self.model.cones):
            return
        if item._pressed and not item._dragged:
            self.model.snapshot()           # 一次拖动只记一次快照
            item._dragged = True
        if item._pressed:
            self.model.move_cone(item.index, pos.x(), pos.y())
            item.coord.setText(f"({pos.x():.3f}, {pos.y():.3f})")

    def cone_released(self, item: ConeItem, dragged: bool) -> None:
        self.refresh()

    def guide_dragging(self, item: GuideHandle, pos: QPointF) -> None:
        if self._rebuilding or item.index >= len(self.model.guide):
            return
        if item.isUnderMouse() or item.coord.isVisible():
            if not item._dragged:
                self.model.snapshot()
                item._dragged = True
            self.model.move_guide_point(item.index, pos.x(), pos.y())
            item.coord.setText(f"({pos.x():.3f}, {pos.y():.3f})")

    def guide_released(self, item: GuideHandle, dragged: bool) -> None:
        self.refresh()

    # ---------- 命中测试 ----------
    def _hit_handles(self, scene_pos: QPointF) -> list:
        """哪些手柄在该位置下面。

        不能用 QGraphicsScene.items(scene_pos)：锥桶/路线点手柄设了
        ItemIgnoresTransformations，场景按世界坐标算它们的包围盒会不准（实测任意位置
        都会命中所有锥桶）。这里让视图按真实屏幕像素命中。"""
        for view in self.views():
            vp = view.mapFromScene(scene_pos)
            return [i for i in view.items(vp) if isinstance(i, (ConeItem, GuideHandle))]
        return []

    # ---------- 鼠标 ----------
    def mouseMoveEvent(self, event):
        p = event.scenePos()
        self.cursor_moved.emit(p.x(), p.y())
        if self.mode == "zone" and self._zone_start is not None:
            sp = self.snap(p)
            self.zone_draft.setRect(QRectF(QPointF(*self._zone_start), sp).normalized())
        elif self.mode == "polyline" and self._draft:
            sp = self.snap(p)
            self.draft_line.set_points(self._draft_points() + [(sp.x(), sp.y())])
        elif self.mode == "freehand" and self._freehand_down:
            sp = self.snap(p)
            last = self._draft[-1]
            if math.hypot(sp.x() - last[0], sp.y() - last[1]) >= 0.02:
                self._draft.append([sp.x(), sp.y()])
                self.draft_line.set_points(self._draft_points())
        super().mouseMoveEvent(event)

    def _draft_points(self):
        return [(0.0, 0.0)] + [tuple(p) for p in self._draft]

    def mousePressEvent(self, event):
        on_item = bool(self._hit_handles(event.scenePos()))
        if event.button() == Qt.LeftButton and not on_item:
            p = self.snap(event.scenePos())
            if self.mode == "add_cone":
                self.model.add_cone(p.x(), p.y())
                event.accept()
                return
            if self.mode == "polyline":
                self._draft.append([p.x(), p.y()])
                self.draft_line.set_points(self._draft_points())
                event.accept()
                return
            if self.mode == "zone":
                self._zone_start = (p.x(), p.y())
                self.zone_draft.setRect(QRectF(p.x(), p.y(), 0, 0))
                self.zone_draft.setVisible(True)
                event.accept()
                return
            if self.mode == "freehand":
                self._freehand_down = True
                self._draft = [[p.x(), p.y()]]
                self.draft_line.set_points(self._draft_points())
                event.accept()
                return
        if event.button() == Qt.RightButton and self.mode == "polyline":
            self.finish_draft()
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event):
        if self.mode == "zone" and self._zone_start is not None:
            x0, y0 = self._zone_start
            sp = self.snap(event.scenePos())
            self._zone_start = None
            self.zone_draft.setVisible(False)
            if abs(sp.x() - x0) >= 0.05 and abs(sp.y() - y0) >= 0.05:    # 太小当作误点
                self.model.add_zone(x0, y0, sp.x(), sp.y(), "grass")
            event.accept()
            return
        if self.mode == "freehand" and self._freehand_down:
            self._freehand_down = False
            self.finish_draft()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def mouseDoubleClickEvent(self, event):
        if self.mode == "polyline":
            if self._draft:
                self._draft.pop()           # 双击的第二下会多放一个点
            self.finish_draft()
            event.accept()
            return
        if self.mode == "select" and event.button() == Qt.LeftButton:
            hit = bool(self._hit_handles(event.scenePos()))
            if not hit and self.model.guide:
                p = self.snap(event.scenePos())
                idx = nearest_segment(self.model.guide, (p.x(), p.y()))
                self.model.insert_guide_point(idx, p.x(), p.y())
                event.accept()
                return
        super().mouseDoubleClickEvent(event)

    def keyPressEvent(self, event):
        key = event.key()
        if key == Qt.Key_Escape:
            if self._draft:
                self._cancel_draft()
            else:
                self.set_mode("select")
            return
        if key in (Qt.Key_Return, Qt.Key_Enter) and self.mode == "polyline":
            self.finish_draft()
            return
        sel = [i for i in self.selectedItems() if isinstance(i, ConeItem)]
        gsel = [i for i in self.selectedItems() if isinstance(i, GuideHandle)]
        if key == Qt.Key_Delete:
            for item in sorted(sel, key=lambda i: -i.index):
                self.model.remove_cone(item.index)
            for item in sorted(gsel, key=lambda i: -i.index):
                self.model.remove_guide_point(item.index)
            return
        if key == Qt.Key_S and sel:
            for item in sel:
                self.model.toggle_side(item.index)
            return
        arrows = {Qt.Key_Left: (-1, 0), Qt.Key_Right: (1, 0),
                  Qt.Key_Up: (0, 1), Qt.Key_Down: (0, -1)}
        if key in arrows and (sel or gsel):
            step = 0.05 if event.modifiers() & Qt.ShiftModifier else 0.01
            dx, dy = arrows[key]
            self.model.snapshot()
            for item in sel:
                c = self.model.cones[item.index]
                self.model.move_cone(item.index, c.x + dx * step, c.y + dy * step)
            for item in gsel:
                g = self.model.guide[item.index]
                self.model.move_guide_point(item.index, g[0] + dx * step, g[1] + dy * step)
            return
        super().keyPressEvent(event)

    def contextMenuEvent(self, event):
        items = self._hit_handles(event.scenePos())
        if not items and self.mode in ("select", "zone"):
            pos = event.scenePos()
            for idx in range(len(self.model.zones) - 1, -1, -1):
                if self.model.zones[idx].contains(pos.x(), pos.y()):
                    self._zone_menu(idx, event)
                    return
        if not items or self.mode == "polyline":
            return
        item = items[0]
        menu = QMenu()
        if isinstance(item, ConeItem):
            c = self.model.cones[item.index]
            a_toggle = menu.addAction(f"切换侧别（当前 {c.side}）")
            a_del = menu.addAction("删除锥桶")
            chosen = menu.exec(event.screenPos())
            if chosen is a_toggle:
                self.model.toggle_side(item.index)
            elif chosen is a_del:
                self.model.remove_cone(item.index)
        else:
            a_del = menu.addAction("删除路线点")
            if menu.exec(event.screenPos()) is a_del:
                self.model.remove_guide_point(item.index)
        event.accept()

    def _zone_menu(self, idx: int, event) -> None:
        z = self.model.zones[idx]
        menu = QMenu()
        target = "平整地面" if z.surface == "grass" else "草地"
        a_toggle = menu.addAction(f"改成{target}")
        a_del = menu.addAction("删除这块分区")
        chosen = menu.exec(event.screenPos())
        if chosen is a_toggle:
            self.model.toggle_zone_surface(idx)
        elif chosen is a_del:
            self.model.remove_zone(idx)
        event.accept()

    # ---------- 路线提交 ----------
    def finish_draft(self) -> None:
        pts = self._draft
        self._draft = []
        self.draft_line.set_points([])
        if len(pts) < 1:
            return
        if self.mode == "freehand":
            pts = thin_polyline(pts, FREEHAND_MIN_STEP_M)
        if pts:
            self.model.set_guide(pts)
        self.set_mode("select")

    # ---------- 规划结果叠加 ----------
    def clear_result(self) -> None:
        for item in self.result_items:
            self.removeItem(item)
        self.result_items = []

    def show_result(self, plan, stale: bool = False) -> None:
        self.clear_result()
        if plan is None:
            return
        rs = plan.resampled
        v = plan.speed.v
        vmax = max(float(v.max()), 1e-6)
        k = rs.finish_index
        alpha = 90 if stale else 255
        for i in range(len(rs.x) - 1):
            frac = float(v[i] / vmax)
            col = _speed_color(frac, alpha)
            line = QGraphicsLineItem(rs.x[i], rs.y[i], rs.x[i + 1], rs.y[i + 1])
            tail = i >= k
            line.setPen(cosmetic(QColor(200, 0, 0, alpha) if tail else col, 3.5))
            line.setZValue(Z_RESULT)
            line.setAcceptedMouseButtons(Qt.NoButton)
            self.addItem(line)
            self.result_items.append(line)
        if plan.baseline_xy is not None:
            base = PolylineItem("#9467bd", 1.2, Qt.DashLine, Z_RESULT - 1)
            base.set_points(plan.baseline_xy)
            self.addItem(base)
            self.result_items.append(base)
        mark = QGraphicsEllipseItem(-0.03, -0.03, 0.06, 0.06)
        mark.setPos(rs.x[k], rs.y[k])
        mark.setBrush(QBrush(QColor("red")))
        mark.setPen(cosmetic("darkred", 1))
        mark.setZValue(Z_RESULT + 1)
        mark.setAcceptedMouseButtons(Qt.NoButton)
        self.addItem(mark)
        self.result_items.append(mark)

    # ---------- 背景网格 ----------
    def drawBackground(self, painter, rect):
        painter.fillRect(rect, QColor("#fafafa"))
        view_w = rect.width()
        step = 0.1 if view_w < 8 else (0.5 if view_w < 40 else 1.0)
        xs, ys = _grid(rect, step)
        painter.setPen(cosmetic("#e4e4e4", 1))
        for x in xs:
            painter.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
        for y in ys:
            painter.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
        major = 1.0 if step < 1.0 else 5.0
        xs, ys = _grid(rect, major)
        painter.setPen(cosmetic("#c4c4c4", 1))
        for x in xs:
            painter.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
        for y in ys:
            painter.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
        painter.setPen(cosmetic("#888888", 2))
        painter.drawLine(QPointF(rect.left(), 0), QPointF(rect.right(), 0))
        painter.drawLine(QPointF(0, rect.top()), QPointF(0, rect.bottom()))


def _grid(rect: QRectF, step: float):
    x0 = math.floor(rect.left() / step) * step
    y0 = math.floor(rect.top() / step) * step
    n_x = int(rect.width() / step) + 2
    n_y = int(rect.height() / step) + 2
    return ([x0 + i * step for i in range(min(n_x, 400))],
            [y0 + i * step for i in range(min(n_y, 400))])


def _speed_color(frac: float, alpha: int) -> QColor:
    frac = min(max(frac, 0.0), 1.0)
    # 慢=红橙，快=绿
    return QColor(int(230 * (1 - frac) + 30 * frac), int(90 * (1 - frac) + 170 * frac),
                  50, alpha)


def nearest_segment(guide, pt) -> int:
    """返回应把新点插入到 guide 的哪个下标（点在 [起点]+guide 的哪段上）。"""
    pts = [(0.0, 0.0)] + [tuple(p) for p in guide]
    best, best_d = 0, float("inf")
    for i in range(len(pts) - 1):
        ax, ay = pts[i]
        bx, by = pts[i + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((pt[0] - ax) * dx + (pt[1] - ay) * dy) / L2))
        d = math.hypot(pt[0] - (ax + t * dx), pt[1] - (ay + t * dy))
        if d < best_d:
            best, best_d = i, d
    return best      # 段 i 连接 pts[i]→pts[i+1]，即 guide[i-1]→guide[i]，插入下标 = i


def thin_polyline(points, min_step: float):
    """徒手画的点按最小间距抽稀，保留最后一点。"""
    if not points:
        return []
    out = [list(points[0])]
    for p in points[1:-1]:
        if math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) >= min_step:
            out.append(list(p))
    if len(points) > 1:
        last = list(points[-1])
        if math.hypot(last[0] - out[-1][0], last[1] - out[-1][1]) > 1e-6:
            out.append(last)
    return out


class EditorView(QGraphicsView):
    def __init__(self, scene: EditorScene):
        super().__init__(scene)
        self.setRenderHints(QPainter.Antialiasing | QPainter.TextAntialiasing)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.AnchorViewCenter)
        self.setViewportUpdateMode(QGraphicsView.FullViewportUpdate)
        self.setMouseTracking(True)
        self.setDragMode(QGraphicsView.NoDrag)
        self._panning = False
        self._pan_last = None
        self.scale(150, -150)           # 150 px/m，y 翻转
        self.centerOn(1.5, 0.3)

    def wheelEvent(self, event):
        factor = 1.15 if event.angleDelta().y() > 0 else 1 / 1.15
        current = abs(self.transform().m11())
        if 20 <= current * factor <= 2500:
            self.scale(factor, factor)

    def mousePressEvent(self, event):
        if event.button() == Qt.MiddleButton:
            self._panning = True
            self._pan_last = event.position()
            self.setCursor(Qt.ClosedHandCursor)
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):
        if self._panning:
            d = event.position() - self._pan_last
            self._pan_last = event.position()
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - int(d.x()))
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - int(d.y()))
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        if event.button() == Qt.MiddleButton and self._panning:
            self._panning = False
            self.unsetCursor()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def fit_content(self) -> None:
        rect = self.scene().itemsBoundingRect()
        cones = self.scene().model.cones
        xs = [0.0] + [c.x for c in cones] + [p[0] for p in self.scene().model.guide]
        ys = [0.0] + [c.y for c in cones] + [p[1] for p in self.scene().model.guide]
        r = QRectF(min(xs) - 0.5, min(ys) - 0.5, max(xs) - min(xs) + 1.0,
                   max(ys) - min(ys) + 1.0)
        self.fitInView(r, Qt.KeepAspectRatio)

"""编辑器图元。场景坐标 = 世界坐标（米），视图负缩放翻转 y，使 +Y 朝上、+X 朝右。

屏幕固定大小的图元用 ItemIgnoresTransformations（缩放时不变大变小，方便点击）；
物理尺寸的圆（锥桶半径、安全圈）是不可交互的世界尺度图元。
"""
from __future__ import annotations

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QBrush, QColor, QFont, QPainterPath, QPen
from PySide6.QtWidgets import (QGraphicsEllipseItem, QGraphicsItem, QGraphicsPathItem,
                               QGraphicsSimpleTextItem)

COLOR_L = QColor("#1f77b4")     # 桶在车左侧
COLOR_R = QColor("#d62728")     # 桶在车右侧
HANDLE_PX = 7.0                 # 拖动手柄半径（像素）
Z_GRID, Z_RESULT, Z_GUIDE, Z_CONE = 0, 5, 8, 10


def cosmetic(color, width=1.0, style=Qt.SolidLine) -> QPen:
    pen = QPen(QColor(color), width, style)
    pen.setCosmetic(True)          # 线宽按像素，不随缩放变化
    return pen


class PhysicalCircle(QGraphicsEllipseItem):
    """世界尺度的圆，不参与交互。"""

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setAcceptedMouseButtons(Qt.NoButton)

    def set_radius(self, r: float) -> None:
        self.setRect(-r, -r, 2 * r, 2 * r)


class ConeItem(QGraphicsEllipseItem):
    """可拖动的锥桶手柄（固定像素大小）。子图元画物理半径与安全圈。"""

    def __init__(self, index: int, scene_ref):
        super().__init__(-HANDLE_PX, -HANDLE_PX, 2 * HANDLE_PX, 2 * HANDLE_PX)
        self.index = index
        self.scene_ref = scene_ref
        self.setFlags(QGraphicsItem.ItemIsMovable | QGraphicsItem.ItemIsSelectable |
                      QGraphicsItem.ItemSendsGeometryChanges |
                      QGraphicsItem.ItemIgnoresTransformations)
        self.setZValue(Z_CONE)
        self.setCursor(Qt.OpenHandCursor)
        self._pressed = False
        self._dragged = False

        # 物理圆与安全圈挂在场景里（不是子图元：子图元会继承 IgnoresTransformations）
        self.body = PhysicalCircle()
        self.safe = PhysicalCircle()
        self.hard = PhysicalCircle()
        for item, pen, brush in (
                (self.safe, cosmetic("#ff7f0e", 1), QBrush(QColor(255, 127, 14, 40))),
                (self.hard, cosmetic("#d62728", 1, Qt.DashLine), QBrush(Qt.NoBrush)),
                (self.body, cosmetic("#7f0000", 1), QBrush(QColor("#d62728")))):
            item.setPen(pen)
            item.setBrush(brush)
            item.setZValue(Z_CONE - 1)

        self.label = QGraphicsSimpleTextItem(self)
        self.label.setFont(QFont("Microsoft YaHei", 9, QFont.Bold))
        self.label.setPos(HANDLE_PX + 2, -HANDLE_PX - 16)
        self.coord = QGraphicsSimpleTextItem(self)       # 拖动时显示坐标
        self.coord.setFont(QFont("Consolas", 9))
        self.coord.setBrush(QBrush(QColor("#222")))
        self.coord.setPos(HANDLE_PX + 2, HANDLE_PX - 2)
        self.coord.setVisible(False)

    def attach(self, scene) -> None:
        for item in (self.safe, self.hard, self.body):
            scene.addItem(item)

    def detach(self, scene) -> None:
        for item in (self.safe, self.hard, self.body):
            scene.removeItem(item)

    def refresh(self, cone, safe_r: float, hard_r: float, order: int) -> None:
        color = COLOR_L if cone.side == "L" else COLOR_R
        self.setPen(cosmetic(color, 2))
        self.setBrush(QBrush(QColor(color.red(), color.green(), color.blue(), 90)))
        self.label.setText(f"{order + 1}{cone.side}")
        self.label.setBrush(QBrush(color))
        pos = QPointF(cone.x, cone.y)
        for item, r in ((self.body, cone.radius_m), (self.safe, safe_r),
                        (self.hard, hard_r)):
            item.set_radius(r)
            item.setPos(pos)
        self.coord.setText(f"({cone.x:.3f}, {cone.y:.3f})")
        self.setToolTip(f"锥桶 {order + 1}  侧别 {cone.side}（桶在车{'左' if cone.side == 'L' else '右'}侧）\n"
                        f"x={cone.x:.3f}  y={cone.y:.3f}  半径 {cone.radius_m:.3f} m\n"
                        f"左键拖动，右键菜单，S 键切换侧别")

    def itemChange(self, change, value):
        if change == QGraphicsItem.ItemPositionChange and self.scene_ref is not None:
            value = self.scene_ref.snap(value)
            self.scene_ref.cone_dragging(self, value)
        return super().itemChange(change, value)

    def mousePressEvent(self, event):
        self._pressed = True
        self._dragged = False
        self.coord.setVisible(True)
        self.setCursor(Qt.ClosedHandCursor)
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event):
        super().mouseReleaseEvent(event)
        self.coord.setVisible(False)
        self.setCursor(Qt.OpenHandCursor)
        self._pressed = False
        self.scene_ref.cone_released(self, self._dragged)


class GuideHandle(QGraphicsEllipseItem):
    """路线上的可拖动点。"""

    def __init__(self, index: int, scene_ref):
        r = HANDLE_PX * 0.75
        super().__init__(-r, -r, 2 * r, 2 * r)
        self.index = index
        self.scene_ref = scene_ref
        self.setFlags(QGraphicsItem.ItemIsMovable | QGraphicsItem.ItemIsSelectable |
                      QGraphicsItem.ItemSendsGeometryChanges |
                      QGraphicsItem.ItemIgnoresTransformations)
        self.setPen(cosmetic("#2ca02c", 2))
        self.setBrush(QBrush(QColor(255, 255, 255)))
        self.setZValue(Z_GUIDE + 1)
        self.setCursor(Qt.OpenHandCursor)
        self._dragged = False
        self.coord = QGraphicsSimpleTextItem(self)
        self.coord.setFont(QFont("Consolas", 9))
        self.coord.setPos(r + 2, r)
        self.coord.setVisible(False)

    def itemChange(self, change, value):
        if change == QGraphicsItem.ItemPositionChange and self.scene_ref is not None:
            value = self.scene_ref.snap(value)
            self.scene_ref.guide_dragging(self, value)
        return super().itemChange(change, value)

    def mousePressEvent(self, event):
        self._dragged = False
        self.coord.setVisible(True)
        super().mousePressEvent(event)

    def mouseReleaseEvent(self, event):
        super().mouseReleaseEvent(event)
        self.coord.setVisible(False)
        self.scene_ref.guide_released(self, self._dragged)


class PolylineItem(QGraphicsPathItem):
    """世界尺度的折线（不交互）。"""

    def __init__(self, color, width=2.0, style=Qt.SolidLine, z=Z_GUIDE):
        super().__init__()
        self.setPen(cosmetic(color, width, style))
        self.setZValue(z)
        self.setAcceptedMouseButtons(Qt.NoButton)

    def set_points(self, pts) -> None:
        path = QPainterPath()
        if len(pts):
            path.moveTo(QPointF(pts[0][0], pts[0][1]))
            for x, y in pts[1:]:
                path.lineTo(QPointF(x, y))
        self.setPath(path)


def grid_lines(rect: QRectF, step: float):
    """给定可见矩形，返回需要画的 (竖线 x 列表, 横线 y 列表)。"""
    import math
    x0 = math.floor(rect.left() / step) * step
    y0 = math.floor(rect.top() / step) * step
    xs, ys = [], []
    x = x0
    while x <= rect.right():
        xs.append(x)
        x += step
    y = y0
    while y <= rect.bottom():
        ys.append(y)
        y += step
    return xs, ys

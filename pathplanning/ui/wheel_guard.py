"""滚轮保护：数值/下拉控件不响应滚轮，滚轮改为滚动所在的可滚动区域。"""
from __future__ import annotations

from PySide6.QtCore import QEvent, QObject, QPointF
from PySide6.QtGui import QWheelEvent
from PySide6.QtWidgets import (
    QAbstractScrollArea, QAbstractSpinBox, QApplication, QComboBox)


class WheelGuard(QObject):
    """应用级事件过滤器：滚轮经过 QAbstractSpinBox / QComboBox 时不改值，
    把滚轮转发给它所在的可滚动区域（参数面板、锥桶表等），
    这样滚轮仍能滚动页面/表格，画布上的缩放不受影响。"""

    def eventFilter(self, obj, event):
        if event.type() == QEvent.Wheel and isinstance(
                obj, (QAbstractSpinBox, QComboBox)):
            area = obj.parentWidget()
            while area is not None and not isinstance(area, QAbstractScrollArea):
                area = area.parentWidget()
            if area is not None:
                viewport = area.viewport()
                position = viewport.mapFromGlobal(
                    event.globalPosition().toPoint())
                forwarded = QWheelEvent(
                    QPointF(position), event.globalPosition(),
                    event.pixelDelta(), event.angleDelta(),
                    event.buttons(), event.modifiers(),
                    event.phase(), event.inverted())
                QApplication.sendEvent(viewport, forwarded)
            return True
        return super().eventFilter(obj, event)

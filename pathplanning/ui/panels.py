"""参数面板：车辆/规划参数表单 + 锥桶表。直接读写 EditorModel。"""
from __future__ import annotations

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QComboBox, QDoubleSpinBox,
                               QFormLayout, QGroupBox, QHBoxLayout, QHeaderView,
                               QLabel, QLineEdit, QPushButton, QSpinBox, QTableWidget,
                               QTableWidgetItem, QVBoxLayout, QWidget)

from planner.config import SIDES, SURFACES
from ui.model import EditorModel

# (字段名, 标签, 最小, 最大, 小数位, 步长, 单位后缀, 一行说明)
# 说明会同时显示为表单里的灰色小字和鼠标悬停提示。带 [占位] 的值没有实测依据，要按实车改。
VEHICLE_FIELDS = [
    ("wheel_track_m", "轮距 b", 0.05, 1.0, 3, 0.005, " m",
     "左右轮接地点中心距；决定左右轮速差，也是默认碰撞半径（轮距/2）的来源"),
    ("v_max_m_s", "最大车速", 0.05, 5.0, 2, 0.05, " m/s",
     "整车速度上限；0.6 m/s 已在实车跑过，更高未验证"),
    ("v_start_m_s", "起步速度", 0.0, 5.0, 2, 0.05, " m/s",
     "发车时的速度，一般为 0；越大起步越快，但要和实车起步方式一致"),
    ("ay_max_m_s2", "横向加速度上限", 0.05, 20.0, 2, 0.05, " m/s²",
     "过弯向心加速度 v²·κ 的上限，决定弯里能开多快；0.72 只是已跑过的点，不是极限"),
    ("a_acc_m_s2", "纵向加速度", 0.05, 20.0, 2, 0.05, " m/s²",
     "直线加速能力上限；0.6 取自固件的目标速度变化率限幅"),
    ("a_dec_m_s2", "可用减速度", 0.05, 20.0, 2, 0.05, " m/s²",
     "刹车能力上限；平衡车靠后仰刹车且底板挡倾角，实际远小于加速度（仓库记录 0.36）"),
    ("jerk_max_m_s3", "纵向 jerk 上限", 0.1, 100.0, 2, 0.1, " m/s³",
     "加速度变化率上限，越小越柔和、越不易激起车身前后晃；[占位]"),
    ("wheel_speed_max_m_s", "单轮速度上限", 0.05, 5.0, 2, 0.05, " m/s",
     "弯里外侧轮速 v(1+bκ/2) 不能超过它；固件速度目标上限 1.0"),
    ("wheel_acc_max_m_s2", "单轮加速度上限", 0.05, 50.0, 2, 0.1, " m/s²",
     "单个轮子的加速度上限，限制弯里内外轮加减速差；[占位]"),
    ("omega_max_rad_s", "最大角速度", 0.1, 50.0, 2, 0.1, " rad/s",
     "车身旋转角速度 v·κ 的上限，受转向环带宽限制；[占位]"),
    ("alpha_max_rad_s2", "最大角加速度", 0.1, 500.0, 1, 1.0, " rad/s²",
     "车身角速度变化率上限，限制进/出弯时转向突变；[占位]"),
    ("kappa_max_1_m", "曲率上限", 0.1, 9.9, 2, 0.1, " 1/m",
     "路径最大曲率（= 1/最小转弯半径）；2.0 对应已验证的 R=0.5 m；必须小于 2/轮距"),
]
PLANNER_FIELDS = [
    ("safety_margin_m", "额外安全余量", 0.0, 1.0, 3, 0.005, " m",
     "在车体半径+桶半径之外再留的距离，用来吸收跟踪误差和里程计漂移；实车内切约 5 cm"),
    ("ds_m", "导出点距", 0.01, 0.5, 3, 0.005, " m",
     "导出轨迹相邻点的弧长间距；固件前视 0.15~0.30 m，点距建议不超过 0.10"),
    ("w_k", "曲率权重 w_k", 0.0, 10.0, 4, 0.005, "",
     "路径优化里曲率平方积分的权重（已对初值归一化）；越大路径越直、越不抢内圈"),
    ("w_kp", "曲率变化率权重 w_kp", 0.0, 10.0, 4, 0.001, "",
     "曲率变化率平方积分的权重（已对初值归一化）；越大进出弯越平缓"),
]
HINT_STYLE = "color:#777; font-size:11px;"


def _hint(text: str) -> QLabel:
    label = QLabel(text)
    label.setWordWrap(True)
    label.setStyleSheet(HINT_STYLE)
    return label


class ParamPanel(QWidget):
    """车辆、规划、赛道参数。None 值的字段（碰撞半径、尾段）用"自动"复选框表示。"""

    def __init__(self, model: EditorModel):
        super().__init__()
        self.model = model
        self._loading = False
        self.spins: dict[tuple[str, str], QDoubleSpinBox] = {}
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)

        layout.addWidget(self._group("车辆", "vehicle", VEHICLE_FIELDS, with_radius=True))
        layout.addWidget(self._group("规划", "planner", PLANNER_FIELDS, with_tail=True))
        layout.addWidget(self._track_group())
        layout.addStretch(1)
        model.structure_changed.connect(self.load)
        self.load()

    def _spin(self, group, name, lo, hi, dec, step, suffix, tip="") -> QDoubleSpinBox:
        sp = QDoubleSpinBox()
        sp.setToolTip(tip)
        sp.setRange(lo, hi)
        sp.setDecimals(dec)
        sp.setSingleStep(step)
        sp.setSuffix(suffix)
        sp.setKeyboardTracking(False)
        sp.valueChanged.connect(lambda v, g=group, n=name: self._edit(g, n, v))
        self.spins[(group, name)] = sp
        return sp

    def _group(self, title, group, fields, with_radius=False, with_tail=False):
        box = QGroupBox(title)
        form = QFormLayout(box)
        for name, label, lo, hi, dec, step, suffix, tip in fields:
            form.addRow(label, self._spin(group, name, lo, hi, dec, step, suffix, tip))
            form.addRow(_hint(tip))
        if with_radius:
            row = QHBoxLayout()
            self.radius_auto = QCheckBox("自动（轮距/2）")
            self.radius_spin = self._auto_spin(0.01, 1.0, 3, " m", self.radius_auto,
                                               "vehicle", "body_radius_m")
            row.addWidget(self.radius_spin)
            row.addWidget(self.radius_auto)
            form.addRow("碰撞半径", row)
            form.addRow(_hint("车体中心到锥桶的最小距离里的车体部分；勾选自动 = 轮距/2（按"
                              "\"车体就按轮距算\"）。实际车身更宽时请取消勾选并填大一点"))
        if with_tail:
            row = QHBoxLayout()
            self.tail_auto = QCheckBox("自动")
            self.tail_spin = self._auto_spin(0.1, 5.0, 2, " m", self.tail_auto,
                                             "planner", "tail_m")
            row.addWidget(self.tail_spin)
            row.addWidget(self.tail_auto)
            form.addRow("制动尾段", row)
            form.addRow(_hint("过线后留给车减速停下的直线长度（不计入通行时间）；自动 = "
                              "按最大车速和减速度估算。必须落在比赛区域内"))
        return box

    def _auto_spin(self, lo, hi, dec, suffix, check, group, name):
        sp = QDoubleSpinBox()
        sp.setRange(lo, hi)
        sp.setDecimals(dec)
        sp.setSuffix(suffix)
        sp.setKeyboardTracking(False)

        def apply():
            if self._loading:
                return
            value = None if check.isChecked() else sp.value()
            sp.setEnabled(not check.isChecked())
            self.model.mutate(lambda p: setattr(getattr(p, group), name, value))
        sp.valueChanged.connect(lambda _v: apply())
        check.toggled.connect(lambda _c: apply())
        return sp

    def _track_group(self):
        box = QGroupBox("赛道")
        form = QFormLayout(box)
        self.surface = QComboBox()
        self.surface.addItems(SURFACES)
        self.surface.currentTextChanged.connect(
            lambda t: None if self._loading else self.model.mutate(
                lambda p: setattr(p, "surface", t)))
        self.surface.setToolTip("整场默认地面；草地分区之外的地方按它算。目前只做标识")
        form.addRow("整场默认地面", self.surface)
        form.addRow(_hint("floor = 平整地面，grass = 草地；只写进导出文件，规划算法"
                          "暂时不因地面而改变任何参数。局部草地请用工具栏\"画草地\""))
        self.line_x = QDoubleSpinBox()
        self.line_x.setRange(0.0, 1.0)
        self.line_x.setDecimals(3)
        self.line_x.setSingleStep(0.05)
        self.line_x.setSuffix(" m")
        self.line_x.setKeyboardTracking(False)
        self.line_x.valueChanged.connect(
            lambda v: None if self._loading else self.model.mutate(
                lambda p: setattr(p.track, "start_line_x_m", v)))
        self.line_x.setToolTip("发车点（原点）到起跑线的距离，车头朝 +X 与起跑线垂直")
        form.addRow("起跑线距发车点", self.line_x)
        form.addRow(_hint("车从原点朝 +X 出发，起跑线是 x=该值 的竖线（与车头垂直）；"
                          "规则要求起步时车体投影在线前，0.30 m 是占位，请按车长确认"))
        return box

    def _edit(self, group, name, value) -> None:
        if self._loading:
            return
        self.model.mutate(lambda p: setattr(getattr(p, group), name, float(value)))

    def load(self) -> None:
        self._loading = True
        try:
            p = self.model.project
            for (group, name), sp in self.spins.items():
                sp.setValue(float(getattr(getattr(p, group), name)))
            r = p.vehicle.body_radius_m
            self.radius_auto.setChecked(r is None)
            self.radius_spin.setValue(p.vehicle.radius_m)
            self.radius_spin.setEnabled(r is not None)
            t = p.planner.tail_m
            self.tail_auto.setChecked(t is None)
            self.tail_spin.setValue(1.0 if t is None else t)
            self.tail_spin.setEnabled(t is not None)
            self.surface.setCurrentText(p.surface)
            self.line_x.setValue(p.track.start_line_x_m)
        finally:
            self._loading = False

    def commit_pending(self) -> None:
        """Commit text currently being edited in any parameter field.

        QDoubleSpinBox with keyboard tracking disabled emits valueChanged only
        on Enter or focus loss. Ctrl+S while the caret is still in a field
        would otherwise save the previous model value.
        """
        fields = list(self.spins.values()) + [
            self.radius_spin,
            self.tail_spin,
            self.line_x,
        ]
        for spin in fields:
            spin.interpretText()


class ConeTable(QWidget):
    """锥桶表：与场景双向同步。选中行 ↔ 选中图元。"""
    selection_changed = Signal(list)

    COLS = ("#", "x (m)", "y (m)", "半径 (m)", "侧别")

    def __init__(self, model: EditorModel):
        super().__init__()
        self.model = model
        self._loading = False
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        self.table = QTableWidget(0, len(self.COLS))
        self.table.setHorizontalHeaderLabels(self.COLS)
        for col, tip in enumerate(("通过顺序（上移/下移可改）", "锥桶中心 x，+X 为车头方向",
                                   "锥桶中心 y，+Y 为左侧", "锥桶半径，用于碰撞距离",
                                   "通过时桶在车的哪一侧：L=左，R=右")):
            self.table.horizontalHeaderItem(col).setToolTip(tip)
        self.table.verticalHeader().setVisible(False)
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setMinimumHeight(150)
        self.table.itemChanged.connect(self._item_changed)
        self.table.itemSelectionChanged.connect(
            lambda: None if self._loading else self.selection_changed.emit(self.selected_rows()))
        layout.addWidget(self.table)
        row = QHBoxLayout()
        for text, fn in (("上移", lambda: self._move(-1)), ("下移", lambda: self._move(1)),
                         ("按 x 排序", self._sort_x), ("侧别交替", self._alternate),
                         ("删除", self._delete)):
            btn = QPushButton(text)
            btn.clicked.connect(fn)
            row.addWidget(btn)
        layout.addLayout(row)
        model.structure_changed.connect(self.load)
        model.geometry_changed.connect(self.sync_values)
        self.load()

    def selected_rows(self) -> list[int]:
        return sorted({i.row() for i in self.table.selectedIndexes()})

    def select_rows(self, rows: list[int]) -> None:
        self._loading = True
        try:
            self.table.clearSelection()
            for r in rows:
                if r < self.table.rowCount():
                    self.table.selectRow(r)
        finally:
            self._loading = False

    def load(self) -> None:
        """按模型刷新整张表。已有行的下拉框就地复用，只增删多出/不足的行，
        不会每次重建都新建一批 QComboBox（旧版每次重建残留一份，会越积越多）。"""
        self._loading = True
        try:
            want = len(self.model.cones)
            have = self.table.rowCount()
            if have > want:
                for r in range(want, have):
                    w = self.table.cellWidget(r, 4)
                    if w is not None:
                        self.table.removeCellWidget(r, 4)
                        w.deleteLater()
                self.table.setRowCount(want)
            elif have < want:
                self.table.setRowCount(want)
            for r, c in enumerate(self.model.cones):
                self._fill_row(r, c)
        finally:
            self._loading = False

    def sync_values(self) -> None:
        """拖动时只更新数值，不重建行。"""
        if self._loading or self.table.rowCount() != len(self.model.cones):
            return
        self._loading = True
        try:
            for r, c in enumerate(self.model.cones):
                self.table.item(r, 1).setText(f"{c.x:.3f}")
                self.table.item(r, 2).setText(f"{c.y:.3f}")
                self.table.item(r, 3).setText(f"{c.radius_m:.3f}")
                combo = self.table.cellWidget(r, 4)
                if combo is not None and combo.currentText() != c.side:
                    combo.setCurrentText(c.side)
        finally:
            self._loading = False

    def _fill_row(self, r, c) -> None:
        idx = QTableWidgetItem(str(r + 1))
        idx.setFlags(idx.flags() & ~Qt.ItemIsEditable)
        self.table.setItem(r, 0, idx)
        for col, val in ((1, c.x), (2, c.y), (3, c.radius_m)):
            self.table.setItem(r, col, QTableWidgetItem(f"{val:.3f}"))
        combo = self.table.cellWidget(r, 4)
        if combo is None:                       # 新行才创建；已有的直接复用
            combo = QComboBox()
            combo.addItems(SIDES)
            combo.currentTextChanged.connect(lambda t, w=combo: self._side_changed(
                self._row_of(w), t))
            self.table.setCellWidget(r, 4, combo)
        combo.setCurrentText(c.side)

    def _row_of(self, widget) -> int:
        """下拉框当前在第几行（行数会增减，不能把行号在创建时固定下来）。"""
        for r in range(self.table.rowCount()):
            if self.table.cellWidget(r, 4) is widget:
                return r
        return -1

    def _side_changed(self, row, text) -> None:
        if not self._loading and row < len(self.model.cones) and \
                self.model.cones[row].side != text:
            self.model.set_cone_field(row, "side", text)

    def _item_changed(self, item) -> None:
        if self._loading or item.column() not in (1, 2, 3):
            return
        r = item.row()
        name = {1: "x", 2: "y", 3: "radius_m"}[item.column()]
        try:
            value = float(item.text())
            if not (value == value and abs(value) < 1e6):
                raise ValueError
            if name == "radius_m" and value <= 0:
                raise ValueError
        except ValueError:
            self.sync_values()          # 输入非法：恢复原值
            return
        self.model.set_cone_field(r, name, value)

    def _move(self, delta) -> None:
        rows = self.selected_rows()
        if len(rows) == 1:
            new = self.model.move_cone_order(rows[0], delta)
            self.select_rows([new])

    def _sort_x(self) -> None:
        order = sorted(range(len(self.model.cones)), key=lambda i: self.model.cones[i].x)
        self.model.reorder(order)

    def _alternate(self) -> None:
        cones = self.model.cones
        if cones:
            side = cones[0].side
            sides = [side]
            for _ in cones[1:]:
                side = "R" if side == "L" else "L"
                sides.append(side)
            self.model.set_sides(sides)

    def _delete(self) -> None:
        for r in sorted(self.selected_rows(), reverse=True):
            self.model.remove_cone(r)

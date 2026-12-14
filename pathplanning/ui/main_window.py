"""主窗口：工具栏 + 编辑视图 + 参数面板 + 结果页。"""
from __future__ import annotations

import os
from pathlib import Path

os.environ.setdefault("QT_API", "pyside6")

from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg, NavigationToolbar2QT
from PySide6.QtCore import QSettings, QTimer, Qt
from PySide6.QtGui import QAction, QActionGroup, QKeySequence
from PySide6.QtWidgets import (QApplication, QCheckBox, QDockWidget, QFileDialog,
                               QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPlainTextEdit,
                               QScrollArea, QTabWidget, QToolBar, QVBoxLayout, QWidget)

from planner.config import ConfigError, Project
from planner.export import (export_c, export_csv, export_json, export_nav_snippet,
                            fingerprint)
from planner.geometry import auto_guide, check_guide, infer_sides
from runner import PlanJob
from ui.model import EditorModel
from ui.panels import ConeTable, ParamPanel
from ui.scene import EditorScene, EditorView
from viz.plots import make_figure, make_time_figure


def default_project() -> Project:
    from cli import demo_project
    return demo_project()


class MainWindow(QMainWindow):
    def __init__(self, project: Project | None = None,
                 path: Path | None = None,
                 settings: QSettings | None = None):
        super().__init__()
        self.setWindowTitle("轨迹规划工具 v2 (PySide6)")
        self.resize(1500, 900)
        self.model = EditorModel(project or default_project())
        self.scene = EditorScene(self.model)
        self.view = EditorView(self.scene)
        self.plan = None
        self.stale = False
        self.job: PlanJob | None = None
        self.path = path
        self.settings = settings or QSettings("smart-car", "pathplanning")

        self.tabs = QTabWidget()
        self.tabs.addTab(self.view, "编辑")
        self.analysis_host = QWidget()
        QVBoxLayout(self.analysis_host).setContentsMargins(0, 0, 0, 0)
        self.tabs.addTab(self.analysis_host, "分析图")
        self.time_host = QWidget()
        QVBoxLayout(self.time_host).setContentsMargins(0, 0, 0, 0)
        self.tabs.addTab(self.time_host, "通行时间对比")
        self.setCentralWidget(self.tabs)

        self._build_docks()
        self._build_actions()
        self._build_status()

        self.scene.cursor_moved.connect(self._on_cursor)
        self.scene.status_hint.connect(lambda t: self.hint.setText(t))
        self.scene.mode_changed.connect(self._sync_mode_actions)
        self.scene.selectionChanged.connect(self._scene_selection_to_table)
        self.cone_table.selection_changed.connect(self._table_selection_to_scene)
        self.model.result_stale.connect(self._mark_stale)
        self.model.geometry_changed.connect(self._update_issue)
        self.model.structure_changed.connect(self._update_issue)
        self.scene.set_mode("select")
        self.view.fit_content()
        self._update_issue()
        if self.path is not None:
            self.setWindowTitle(f"{self.windowTitle()} - {self.path.name}")

        self.timer = QTimer(self)
        self.timer.timeout.connect(self._poll)
        self.timer.start(100)

    # ---------- 布局 ----------
    def _build_docks(self) -> None:
        self.cone_table = ConeTable(self.model)
        self.params = ParamPanel(self.model)
        side = QWidget()
        lay = QVBoxLayout(side)
        lay.addWidget(QLabel("<b>锥桶</b>（按通过顺序；侧别 = 通过时桶在车的哪一侧）"))
        lay.addWidget(self.cone_table)
        self.issue = QLabel("")
        self.issue.setWordWrap(True)
        self.issue.setStyleSheet("color:#c00;")
        lay.addWidget(self.issue)
        self.snap_box = QCheckBox("吸附到 0.05 m 网格")
        self.snap_box.toggled.connect(lambda on: setattr(self.scene, "snap_enabled", on))
        lay.addWidget(self.snap_box)
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(self.params)
        lay.addWidget(scroll, 1)
        dock = QDockWidget("参数", self)
        dock.setWidget(side)
        dock.setFeatures(QDockWidget.DockWidgetMovable | QDockWidget.DockWidgetFloatable)
        self.addDockWidget(Qt.LeftDockWidgetArea, dock)
        dock.setMinimumWidth(420)

        self.report = QPlainTextEdit()
        self.report.setReadOnly(True)
        self.report.setMaximumHeight(170)
        self.report.setStyleSheet("font-family:Consolas;")
        rdock = QDockWidget("规划报告", self)
        rdock.setWidget(self.report)
        self.addDockWidget(Qt.BottomDockWidgetArea, rdock)

    def _build_actions(self) -> None:
        bar = QToolBar("工具")
        bar.setMovable(False)
        self.addToolBar(bar)

        def act(text, slot, shortcut=None, checkable=False, tip=None):
            a = QAction(text, self)
            a.setCheckable(checkable)
            if shortcut:
                a.setShortcut(QKeySequence(shortcut))
            if tip:
                a.setToolTip(tip)
            a.triggered.connect(slot)
            return a

        bar.addAction(act("打开", self.open_project, "Ctrl+O"))
        bar.addAction(act("保存", self.save_project, "Ctrl+S"))
        bar.addSeparator()
        bar.addAction(act("撤销", self.model.undo, "Ctrl+Z"))
        bar.addAction(act("重做", self.model.redo, "Ctrl+Y"))
        bar.addSeparator()
        self.mode_group = QActionGroup(self)
        self.mode_actions = {}
        for mode, text, tip in (
                ("select", "选择/拖动", "拖动锥桶与路线点；双击路线插入点"),
                ("add_cone", "加锥桶", "点击放置锥桶"),
                ("polyline", "画折线路线", "依次点击；右键/双击/Enter 结束"),
                ("freehand", "徒手画路线", "按住左键拖动；松开结束"),
                ("zone", "画草地", "按住左键拖出矩形，把这一片标成草地；右键可改类型/删除")):
            a = act(text, lambda _c=False, m=mode: self.scene.set_mode(m),
                    checkable=True, tip=tip)
            self.mode_group.addAction(a)
            self.mode_actions[mode] = a
            bar.addAction(a)
        bar.addSeparator()
        bar.addAction(act("自动路线→可编辑", self.expand_auto_guide,
                          tip="把自动生成的路点转成可拖动的路线"))
        bar.addAction(act("清除路线", self.model.clear_guide, tip="回到自动路线"))
        bar.addAction(act("按路线推断侧别", self.infer_sides_action,
                          tip="按已画路线重设每个锥桶的侧别"))
        bar.addAction(act("适应窗口", self.view.fit_content, "F"))
        bar.addSeparator()
        run = act("▶ 规划", self.run_plan, "F5")
        bar.addAction(run)
        bar.addAction(act("导出…", self.export, "Ctrl+E"))

    def _build_status(self) -> None:
        self.coord_label = QLabel("x: -   y: -")
        self.coord_label.setMinimumWidth(180)
        self.coord_label.setStyleSheet("font-family:Consolas;")
        self.hint = QLabel("")
        self.state = QLabel("就绪")
        sb = self.statusBar()
        sb.addWidget(self.coord_label)
        sb.addWidget(self.hint, 1)
        sb.addPermanentWidget(self.state)

    # ---------- 联动 ----------
    def _on_cursor(self, x: float, y: float) -> None:
        self.coord_label.setText(f"x:{x:8.3f} m   y:{y:8.3f} m")

    def _sync_mode_actions(self, mode: str) -> None:
        self.mode_actions[mode].setChecked(True)
        self.view.setCursor(Qt.CrossCursor if mode != "select" else Qt.ArrowCursor)

    def _scene_selection_to_table(self) -> None:
        # 场景重建/销毁时会连发 selectionChanged，此时图元可能已被 C++ 端删除
        if self.scene._rebuilding:
            return
        try:
            rows = [i.index for i in self.scene.cone_items if i.isSelected()]
        except RuntimeError:
            return
        self.cone_table.select_rows(rows)

    def _table_selection_to_scene(self, rows: list) -> None:
        self.scene.blockSignals(True)
        for item in self.scene.cone_items:
            item.setSelected(item.index in rows)
        self.scene.blockSignals(False)

    def _update_issue(self) -> None:
        self.issue.setText(f"⚠ 路线与锥桶侧别不一致：{self.scene.guide_issue}\n"
                           "可点\"按路线推断侧别\"，或拖动路线/改侧别。"
                           if self.scene.guide_issue else "")

    def _mark_stale(self) -> None:
        if self.plan is not None and not self.stale:
            self.stale = True
            self.scene.show_result(self.plan, stale=True)
            self.state.setText("结果已过期（参数/锥桶/路线已改动，需重新规划）")

    # ---------- 路线动作 ----------
    def expand_auto_guide(self) -> None:
        try:
            self.model.project.validate()
            self.model.set_guide(auto_guide(self.model.project))
        except ConfigError as exc:
            QMessageBox.warning(self, "无法生成", str(exc))

    def infer_sides_action(self) -> None:
        if not self.model.guide:
            QMessageBox.information(self, "提示", "还没有路线。先画一条路线。")
            return
        self.model.set_sides(infer_sides(self.model.project))

    # ---------- 规划 ----------
    def run_plan(self) -> None:
        if self.job is not None and not self.job.finished:
            self.job.cancel()
        self.params.commit_pending()
        try:
            self.model.project.validate()
        except ConfigError as exc:
            QMessageBox.warning(self, "参数错误", str(exc))
            return
        issues = check_guide(self.model.project)
        if issues:
            box = QMessageBox(self)
            box.setIcon(QMessageBox.Warning)
            box.setWindowTitle("路线与锥桶侧别不一致")
            box.setText("\n".join(issues))
            infer = box.addButton("按路线推断侧别并规划", QMessageBox.AcceptRole)
            ignore = box.addButton("忽略，直接规划", QMessageBox.DestructiveRole)
            box.addButton("取消", QMessageBox.RejectRole)
            box.exec()
            clicked = box.clickedButton()
            if clicked is infer:
                self.model.set_sides(infer_sides(self.model.project))
            elif clicked is not ignore:
                return
        self.state.setText("规划中…")
        self.job = PlanJob(self.model.project)

    def _poll(self) -> None:
        if self.job is None:
            return
        for kind, payload in self.job.poll():
            if kind == "msg":
                self.state.setText(payload)
            elif kind == "error":
                self.state.setText("规划失败")
                QMessageBox.critical(self, "规划失败", payload)
            else:
                self._show_plan(payload)

    def _show_plan(self, plan) -> None:
        from cli import summarize
        self.plan = plan
        self.stale = False
        self.scene.show_result(plan)
        self.report.setPlainText(summarize(plan) + f"\n指纹：{fingerprint(plan)}")
        self._replace_canvas(self.analysis_host, make_figure(plan))
        self._replace_canvas(self.time_host, make_time_figure(plan))
        ok = plan.report["pass"]
        self.state.setText(f"规划完成：{'验证通过' if ok else '验证未通过'}  "
                           f"T={plan.time_s:.2f}s")

    @staticmethod
    def _replace_canvas(host: QWidget, fig) -> None:
        lay = host.layout()
        while lay.count():
            w = lay.takeAt(0).widget()
            if w is not None:
                w.deleteLater()
        canvas = FigureCanvasQTAgg(fig)
        lay.addWidget(NavigationToolbar2QT(canvas, host))
        lay.addWidget(canvas)

    # ---------- 文件 ----------
    def open_project(self) -> None:
        name, _ = QFileDialog.getOpenFileName(self, "打开工程", "", "工程文件 (*.json)")
        if not name:
            return
        try:
            self.model.load(Project.load(name))
            self.path = Path(name)
            self._remember_current_path()
            self.plan = None
            self.scene.show_result(None)
            self.view.fit_content()
            self.setWindowTitle(f"{self.windowTitle().split(' - ', 1)[0]} - {self.path.name}")
        except ConfigError as exc:
            QMessageBox.warning(self, "打开失败", str(exc))

    def save_project(self) -> None:
        self.params.commit_pending()
        name = str(self.path) if self.path else QFileDialog.getSaveFileName(
            self, "保存工程", "project.json", "工程文件 (*.json)")[0]
        if not name:
            return
        try:
            self.model.project.validate()
            self.model.project.save(name)
            self.path = Path(name)
            self._remember_current_path()
            self.setWindowTitle(f"{self.windowTitle().split(' - ', 1)[0]} - {self.path.name}")
            self.state.setText(f"已保存 {name}")
        except (ConfigError, OSError) as exc:
            QMessageBox.warning(self, "保存失败", str(exc))

    def export(self) -> None:
        self.params.commit_pending()
        if self.plan is None:
            QMessageBox.information(self, "提示", "请先规划。")
            return
        if self.stale:
            if QMessageBox.question(self, "结果已过期",
                                    "当前结果不对应现在的锥桶/路线/参数，仍要导出吗？"
                                    ) != QMessageBox.Yes:
                return
        force = False
        if not self.plan.report["pass"]:
            if QMessageBox.question(self, "验证未通过",
                                    "验证未通过（碰撞/拓扑/动力学）。仍要导出吗？\n"
                                    "导出的轨迹不应直接上车。") != QMessageBox.Yes:
                return
            force = True
        directory = QFileDialog.getExistingDirectory(self, "选择导出目录")
        if not directory:
            return
        out = Path(directory)
        try:
            export_csv(self.plan, out / "trajectory.csv", force)
            export_json(self.plan, out / "trajectory.json", force)
            export_c(self.plan, out, "trajectory", force)
            export_nav_snippet(self.plan, out / "nav_path_points.inc", force)
            make_figure(self.plan).savefig(out / "analysis.png", dpi=110)
        except (OSError, ValueError) as exc:
            QMessageBox.critical(self, "导出失败", str(exc))
            return
        self.state.setText(f"已导出到 {out}（指纹 {fingerprint(self.plan)}）")

    def _remember_current_path(self) -> None:
        if self.path is not None:
            self.settings.setValue("last_project", str(self.path.resolve()))
            self.settings.sync()

    def closeEvent(self, event):
        if self.job is not None and not self.job.finished:
            self.job.cancel()
        # 先断开信号再让场景销毁，避免销毁过程中回调到已删除的图元
        try:
            self.scene.selectionChanged.disconnect(self._scene_selection_to_table)
        except (RuntimeError, TypeError):
            pass
        super().closeEvent(event)


def main() -> None:
    import sys
    app = QApplication(sys.argv)
    from viz.plots import _setup_font
    from ui.wheel_guard import WheelGuard
    _setup_font()
    # 滚轮经过数值/下拉控件时不改参数，改为滚动所在面板；画布缩放不受影响。
    wheel_guard = WheelGuard(app)
    app.installEventFilter(wheel_guard)
    settings = QSettings("smart-car", "pathplanning")
    project = None
    path = None
    last = settings.value("last_project", "", str)
    if last:
        candidate = Path(last)
        if candidate.is_file():
            try:
                project = Project.load(candidate)
                path = candidate
            except ConfigError:
                settings.remove("last_project")
    window = MainWindow(project=project, path=path, settings=settings)
    window.show()
    sys.exit(app.exec())

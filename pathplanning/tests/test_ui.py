"""界面交互测试（离屏 Qt，模拟真实鼠标/键盘事件）：
    cd pathplanning && python -m unittest tests.test_ui -v
没有安装 PySide6 时整组跳过。
"""
import os
import sys
import tempfile
import unittest
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

try:
    from PySide6.QtCore import QPoint, QPointF, QSettings, Qt
    from PySide6.QtTest import QTest
    from PySide6.QtWidgets import QApplication
    HAVE_QT = True
except ImportError:  # pragma: no cover
    HAVE_QT = False

if HAVE_QT:
    from cli import demo_project
    from planner.geometry import auto_guide
    from planner.config import Project
    from ui.main_window import MainWindow
    from ui.model import EditorModel
    from ui.panels import ConeTable, ParamPanel
    from ui.scene import EditorScene, EditorView, nearest_segment, thin_polyline

_app = None


def app():
    global _app
    if _app is None:
        _app = QApplication.instance() or QApplication([])
    return _app


@unittest.skipUnless(HAVE_QT, "需要 PySide6")
class SceneTests(unittest.TestCase):
    def setUp(self):
        app()
        self.m = EditorModel(demo_project())
        self.sc = EditorScene(self.m)
        self.v = EditorView(self.sc)
        self.v.resize(900, 600)
        self.v.show()
        app().processEvents()

    def tearDown(self):
        self.v.close()

    def pix(self, x, y):
        return self.v.mapFromScene(QPointF(x, y))

    def press_move_release(self, a, b):
        vp = self.v.viewport()
        QTest.mousePress(vp, Qt.LeftButton, Qt.NoModifier, a)
        QTest.mouseMove(vp, QPoint((a.x() + b.x()) // 2, (a.y() + b.y()) // 2))
        QTest.mouseMove(vp, b)
        app().processEvents()
        return vp

    def test_drag_cone_updates_model_and_shows_coordinates(self):
        a, b = self.pix(2.2, 0.0), self.pix(2.3, 0.2)
        vp = self.press_move_release(a, b)
        item = self.sc.cone_items[1]
        self.assertTrue(item.coord.isVisible())
        self.assertEqual(item.coord.text(), "(2.300, 0.200)")
        QTest.mouseRelease(vp, Qt.LeftButton, Qt.NoModifier, b)
        c = self.m.cones[1]
        self.assertAlmostEqual(c.x, 2.3, delta=0.01)
        self.assertAlmostEqual(c.y, 0.2, delta=0.01)
        self.assertFalse(item.coord.isVisible())

    def test_drag_is_one_undo_step(self):
        a, b = self.pix(2.2, 0.0), self.pix(2.3, 0.2)
        vp = self.press_move_release(a, b)
        QTest.mouseRelease(vp, Qt.LeftButton, Qt.NoModifier, b)
        self.assertEqual(len(self.m._undo), 1)
        self.m.undo()
        self.assertAlmostEqual(self.m.cones[1].x, 2.2)
        self.assertAlmostEqual(self.m.cones[1].y, 0.0)

    def test_click_empty_space_does_not_hit_cones(self):
        """回归：ItemIgnoresTransformations 手柄用场景坐标命中会误判。"""
        self.sc.set_mode("add_cone")
        QTest.mouseClick(self.v.viewport(), Qt.LeftButton, Qt.NoModifier, self.pix(4.0, 0.3))
        self.assertEqual(len(self.m.cones), 4)
        self.assertEqual(self.m.cones[-1].side, "R")     # 与上一个(L)相反

    def test_side_key_toggles_and_undoes(self):
        self.sc.cone_items[0].setSelected(True)
        self.v.setFocus()
        QTest.keyClick(self.v.viewport(), Qt.Key_S)
        self.assertEqual(self.m.cones[0].side, "R")
        self.m.undo()
        self.assertEqual(self.m.cones[0].side, "L")

    def test_polyline_route(self):
        self.sc.set_mode("polyline")
        vp = self.v.viewport()
        for x, y in [(1.0, -0.3), (2.0, 0.3), (3.0, -0.3), (0.3, 0.7)]:
            QTest.mouseClick(vp, Qt.LeftButton, Qt.NoModifier, self.pix(x, y))
        QTest.mouseClick(vp, Qt.RightButton, Qt.NoModifier, self.pix(0.3, 0.7))
        self.assertEqual(len(self.m.guide), 4)
        self.assertEqual(self.sc.mode, "select")
        self.assertAlmostEqual(self.m.guide[0][0], 1.0, delta=0.01)

    def test_freehand_route_is_thinned(self):
        self.sc.set_mode("freehand")
        vp = self.v.viewport()
        QTest.mousePress(vp, Qt.LeftButton, Qt.NoModifier, self.pix(1.0, -0.3))
        for k in range(1, 30):
            QTest.mouseMove(vp, self.pix(1.0 + 0.1 * k, -0.3 + 0.02 * k))
        QTest.mouseRelease(vp, Qt.LeftButton, Qt.NoModifier, self.pix(3.9, 0.3))
        self.assertGreaterEqual(len(self.m.guide), 3)
        self.assertLess(len(self.m.guide), 29)

    def test_drag_guide_point(self):
        self.m.set_guide(auto_guide(self.m.project))
        app().processEvents()
        g0 = list(self.m.guide[3])
        a, b = self.pix(*g0), self.pix(g0[0], g0[1] + 0.1)
        vp = self.press_move_release(a, b)
        QTest.mouseRelease(vp, Qt.LeftButton, Qt.NoModifier, b)
        self.assertAlmostEqual(self.m.guide[3][1], g0[1] + 0.1, delta=0.01)

    def test_guide_conflict_flagged_and_inferred(self):
        self.m.set_guide(auto_guide(self.m.project))
        self.assertIsNone(self.sc.guide_issue)
        self.m.set_sides(["L", "L", "L"])
        self.assertIsNotNone(self.sc.guide_issue)

    def test_snap_to_grid(self):
        self.sc.snap_enabled = True
        self.sc.set_mode("add_cone")
        QTest.mouseClick(self.v.viewport(), Qt.LeftButton, Qt.NoModifier, self.pix(4.013, 0.288))
        c = self.m.cones[-1]
        self.assertAlmostEqual(c.x, 4.0, places=6)
        self.assertAlmostEqual(c.y, 0.30, places=6)

    def test_draw_grass_zone_by_dragging(self):
        self.sc.set_mode("zone")
        vp = self.v.viewport()
        a, b = self.pix(2.8, 0.3), self.pix(1.9, -0.3)           # 反向拖也应得到规范矩形
        QTest.mousePress(vp, Qt.LeftButton, Qt.NoModifier, a)
        QTest.mouseMove(vp, QPoint((a.x() + b.x()) // 2, (a.y() + b.y()) // 2))
        QTest.mouseMove(vp, b)
        self.assertTrue(self.sc.zone_draft.isVisible())
        QTest.mouseRelease(vp, Qt.LeftButton, Qt.NoModifier, b)
        self.assertEqual(len(self.m.zones), 1)
        z = self.m.zones[0]
        self.assertEqual(z.surface, "grass")
        self.assertLess(z.x0, z.x1)
        self.assertLess(z.y0, z.y1)
        self.assertEqual(len(self.sc.zone_items), 1)
        self.assertFalse(self.sc.zone_draft.isVisible())
        self.m.undo()
        self.assertEqual(len(self.m.zones), 0)
        self.assertEqual(len(self.sc.zone_items), 0)

    def test_tiny_zone_drag_is_ignored(self):
        self.sc.set_mode("zone")
        p = self.pix(2.0, 0.0)
        QTest.mouseClick(self.v.viewport(), Qt.LeftButton, Qt.NoModifier, p)
        self.assertEqual(len(self.m.zones), 0)

    def test_zone_toggle_and_remove_via_model(self):
        self.m.add_zone(2.0, -0.3, 3.0, 0.3)
        self.m.toggle_zone_surface(0)
        self.assertEqual(self.m.zones[0].surface, "floor")
        self.m.remove_zone(0)
        self.assertEqual(self.m.zones, [])

    def test_delete_key_removes_selected_cone(self):
        self.sc.cone_items[2].setSelected(True)
        self.v.setFocus()
        QTest.keyClick(self.v.viewport(), Qt.Key_Delete)
        self.assertEqual(len(self.m.cones), 2)

    def test_double_click_inserts_guide_point(self):
        self.m.set_guide(auto_guide(self.m.project))
        n = len(self.m.guide)
        QTest.mouseDClick(self.v.viewport(), Qt.LeftButton, Qt.NoModifier, self.pix(0.8, -0.2))
        self.assertEqual(len(self.m.guide), n + 1)


@unittest.skipUnless(HAVE_QT, "需要 PySide6")
@unittest.skipUnless(HAVE_QT, "需要 PySide6")
class WheelGuardTests(unittest.TestCase):
    def test_wheel_scrolls_panel_instead_of_changing_values(self):
        from PySide6.QtCore import QPoint, QPointF, Qt
        from PySide6.QtGui import QWheelEvent
        from PySide6.QtWidgets import (QComboBox, QDoubleSpinBox, QScrollArea,
                                       QVBoxLayout, QWidget)
        from ui.wheel_guard import WheelGuard

        application = app()
        guard = WheelGuard(application)
        application.installEventFilter(guard)
        self.addCleanup(application.removeEventFilter, guard)

        area = QScrollArea()
        area.resize(300, 120)
        content = QWidget()
        layout = QVBoxLayout(content)
        spin = QDoubleSpinBox()
        spin.setRange(0.0, 10.0)
        spin.setValue(5.0)
        combo = QComboBox()
        combo.addItems(["a", "b", "c"])
        for _ in range(25):
            layout.addWidget(QWidget())
        layout.addWidget(spin)
        layout.addWidget(combo)
        for _ in range(25):
            layout.addWidget(QWidget())
        area.setWidget(content)
        area.show()
        application.processEvents()
        bar = area.verticalScrollBar()
        before = bar.value()

        for widget in (spin, combo):
            QApplication.sendEvent(widget, QWheelEvent(
                QPointF(5, 5), QPointF(5, 5), QPoint(0, 0), QPoint(0, -120),
                Qt.NoButton, Qt.NoModifier, Qt.NoScrollPhase, False))
        application.processEvents()
        self.assertEqual(spin.value(), 5.0)
        self.assertEqual(combo.currentIndex(), 0)
        self.assertGreater(bar.value(), before)
        area.close()


class HelperTests(unittest.TestCase):
    def test_thin_polyline_keeps_endpoints(self):
        pts = [[0.01 * i, 0.0] for i in range(101)]
        out = thin_polyline(pts, 0.2)
        self.assertEqual(out[0], [0.0, 0.0])
        self.assertAlmostEqual(out[-1][0], 1.0)
        self.assertLess(len(out), 12)

    def test_nearest_segment(self):
        guide = [[1.0, 0.0], [2.0, 0.0], [3.0, 0.0]]
        self.assertEqual(nearest_segment(guide, (0.5, 0.1)), 0)    # 起点→guide[0]
        self.assertEqual(nearest_segment(guide, (1.5, 0.1)), 1)
        self.assertEqual(nearest_segment(guide, (2.5, 0.1)), 2)


@unittest.skipUnless(HAVE_QT, "需要 PySide6")
class ModelTableTests(unittest.TestCase):
    def setUp(self):
        app()
        self.m = EditorModel(demo_project())
        self.t = ConeTable(self.m)

    def test_table_edit_updates_model_and_rejects_bad_input(self):
        self.t.table.item(0, 1).setText("1.500")
        self.assertAlmostEqual(self.m.cones[0].x, 1.5)
        self.t.table.item(0, 1).setText("abc")
        self.assertAlmostEqual(self.m.cones[0].x, 1.5)             # 非法输入被恢复
        self.assertEqual(self.t.table.item(0, 1).text(), "1.500")
        self.t.table.item(0, 3).setText("-1")
        self.assertGreater(self.m.cones[0].radius_m, 0)

    def test_rebuild_does_not_leak_combo_boxes(self):
        """回归：每次重建表格都新建下拉框而不释放，会越积越多并在第 0 列留下残影。"""
        from PySide6.QtCore import QCoreApplication, QEvent
        from PySide6.QtWidgets import QComboBox
        for _ in range(3):
            self.m.add_zone(1, 1, 2, 2)
        for i in range(3):
            self.m.add_cone(5 + i, 0)
        QCoreApplication.sendPostedEvents(None, QEvent.DeferredDelete)
        app().processEvents()
        self.assertEqual(len(self.t.table.findChildren(QComboBox)), 6)
        self.assertEqual(self.t.table.rowCount(), 6)

    def test_side_combo_edits_correct_row_after_reorder(self):
        """下拉框复用后，改侧别必须落在它当前所在的行，而不是创建时的行号。"""
        self.m.add_cone(9.0, 0.0, "L")             # 现在 4 行：L R L L
        self.t.table.cellWidget(1, 4).setCurrentText("L")
        self.assertEqual(self.m.cones[1].side, "L")
        self.assertEqual([c.side for c in self.m.cones], ["L", "L", "L", "L"])
        self.m.remove_cone(0)                       # 删第 0 行后，原第 1 行变第 0 行
        self.t.table.cellWidget(0, 4).setCurrentText("R")
        self.assertEqual(self.m.cones[0].side, "R")
        self.assertEqual(len(self.m.cones), 3)

    def test_reorder_and_sort(self):
        self.m.cones[0].x = 9.0
        self.t._sort_x()
        self.assertEqual([c.x for c in self.m.cones], [2.2, 3.2, 9.0])
        self.m.undo()
        self.assertEqual(self.m.cones[0].x, 9.0)

    def test_undo_redo_restores_structure(self):
        self.m.add_cone(5.0, 0.0)
        self.assertEqual(self.t.table.rowCount(), 4)
        self.m.undo()
        self.assertEqual(self.t.table.rowCount(), 3)
        self.m.redo()
        self.assertEqual(self.t.table.rowCount(), 4)

    def test_save_load_roundtrip_with_guide(self):
        from planner.config import Project
        self.m.set_guide(auto_guide(self.m.project))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "p.json"
            self.m.project.save(path)
            self.assertEqual(Project.load(path).track.guide, self.m.guide)


@unittest.skipUnless(HAVE_QT, "需要 PySide6")
class ParamPanelTests(unittest.TestCase):
    def setUp(self):
        app()
        self.model = EditorModel(demo_project())
        self.panel = ParamPanel(self.model)

    def tearDown(self):
        self.panel.close()

    def test_uncommitted_spinbox_text_is_committed_before_save(self):
        spin = self.panel.spins[("vehicle", "v_max_m_s")]
        self.assertEqual(self.model.project.vehicle.v_max_m_s, 0.6)
        spin.lineEdit().selectAll()
        QTest.keyClicks(spin, "5.00")
        self.assertEqual(self.model.project.vehicle.v_max_m_s, 0.6)
        self.panel.commit_pending()
        self.assertAlmostEqual(self.model.project.vehicle.v_max_m_s, 5.0)

    def test_save_button_path_commits_and_remembers_project(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            project_path = root / "current.json"
            settings = QSettings(str(root / "settings.ini"),
                                  QSettings.Format.IniFormat)
            window = MainWindow(project=demo_project(), path=project_path,
                                settings=settings)
            try:
                spin = window.params.spins[("vehicle", "v_max_m_s")]
                spin.lineEdit().selectAll()
                QTest.keyClicks(spin, "5.00")
                window.save_project()
                self.assertAlmostEqual(
                    Project.load(project_path).vehicle.v_max_m_s, 5.0)
                self.assertEqual(settings.value("last_project"),
                                 str(project_path.resolve()))
            finally:
                window.close()


if __name__ == "__main__":
    unittest.main()

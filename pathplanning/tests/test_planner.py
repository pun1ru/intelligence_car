"""单元测试（本机没有 pytest，用标准库 unittest）：
    cd pathplanning && python -m unittest discover -s tests -v
"""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from planner import speed as S
from planner.bspline import BasisCache, greville
from planner.config import (ConfigError, Cone, Project, SurfaceZone, Track,
                            VehicleConfig, surface_at)
from planner.export import (SURFACE_CODE, c_array_text, surface_codes, export_c, export_nav_snippet, fingerprint,
                            nav_path_snippet, parse_c_array, table)
from planner.geometry import (auto_guide, build_geometry, check_guide, check_topology,
                              infer_sides, initial_curve)
from planner.pipeline import plan
from planner.resample import resample


def demo(side_pattern="LRL", spacing=1.0):
    cones = [Cone(1.2 + i * spacing, 0.0, side=s) for i, s in enumerate(side_pattern)]
    return Project(track=Track(cones=cones))


class ConfigTests(unittest.TestCase):
    def test_defaults_valid(self):
        demo().validate()

    def test_body_radius_defaults_to_half_track(self):
        self.assertAlmostEqual(VehicleConfig().radius_m, 0.1)

    def test_rejects_bad_values(self):
        p = demo()
        p.vehicle.a_dec_m_s2 = -1
        with self.assertRaises(ConfigError):
            p.validate()
        p = demo()
        p.vehicle.kappa_max_1_m = 10.0   # >= 2/b，内侧轮会倒转
        with self.assertRaises(ConfigError):
            p.validate()
        p = demo()
        p.track.cones[0].side = "X"
        with self.assertRaises(ConfigError):
            p.validate()
        p = demo()
        p.surface = "ice"
        with self.assertRaises(ConfigError):
            p.validate()

    def test_json_roundtrip_and_unknown_field(self):
        p = demo()
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "p.json"
            p.save(path)
            q = Project.load(path)
            self.assertEqual(q.to_dict(), p.to_dict())
            data = json.loads(path.read_text(encoding="utf-8"))
            data["vehicle"]["bogus"] = 1
            path.write_text(json.dumps(data), encoding="utf-8")
            with self.assertRaises(ConfigError):
                Project.load(path)


class BSplineTests(unittest.TestCase):
    def test_circle_curvature(self):
        """圆弧上解析曲率与 1/R 的误差 < 1e-3（验收标准第 2 步）。"""
        r = 0.8
        n = 40
        th = np.linspace(0.0, math.pi, n)
        # 用 Greville 点处的圆上点作控制点的近似插值：先求使样条过圆的控制点
        u = greville(n)
        target = np.column_stack([r * np.cos(math.pi * u), r * np.sin(math.pi * u)])
        basis = BasisCache(n, u).b0
        ctrl = np.linalg.solve(basis, target)
        g = BasisCache(n, np.linspace(0.1, 0.9, 200)).evaluate(ctrl)
        self.assertLess(np.max(np.abs(g.kappa - 1.0 / r)), 1e-3)

    def test_kappa_s_matches_finite_difference(self):
        """解析 dκ/ds 与对 κ(s) 的有限差分一致。三次样条的 κ_s 在节点处不连续，
        有限差分会在节点附近出现尖峰，所以比较中位数误差而不是最大值。"""
        n = 20
        th = np.linspace(0, 2.5, n)
        ctrl = np.column_stack([np.sin(th) + 0.05 * np.cos(5 * th), 1 - np.cos(th)])
        u = np.linspace(0.05, 0.95, 6000)
        g = BasisCache(n, u).evaluate(ctrl)
        s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(g.pos, axis=0).T))])
        fd = np.gradient(g.kappa, s)
        inner = slice(30, -30)
        self.assertLess(np.median(np.abs(fd[inner] - g.kappa_s()[inner])), 1e-4)


class GeometryTests(unittest.TestCase):
    def test_initial_path_passes_topology(self):
        for pattern in ("L", "LR", "LRL", "RLRL"):
            p = demo(pattern)
            g = build_geometry(p)
            curve = initial_curve(g, 1500)
            res = check_topology(p, g, curve)
            self.assertTrue(res["side_ok"] and res["gates_ok"], (pattern, res))

    def test_gates_only_between_opposite_sides(self):
        g = build_geometry(demo("LLR"))
        self.assertEqual(g.gates, [(1, 2)])


class SpeedTests(unittest.TestCase):
    def setUp(self):
        self.p = demo()
        self.s = np.linspace(0.0, 6.0, 241)

    def test_straight_line_reaches_vmax_and_stops(self):
        kappa = np.zeros_like(self.s)
        z = S.scan(self.p, self.s, kappa)
        v = np.sqrt(z)
        self.assertAlmostEqual(v[0], 0.0)
        self.assertAlmostEqual(v[-1], 0.0)
        self.assertAlmostEqual(v.max(), self.p.vehicle.v_max_m_s, places=6)
        dyn = S.dynamics(self.p, self.s, z, kappa, kappa)
        viol = S.violations(self.p, dyn)
        self.assertLessEqual(viol["ax_acc"], 1e-6)
        self.assertLessEqual(viol["ax_dec"], 1e-6)

    def test_curvature_limits_speed(self):
        kappa = np.full_like(self.s, 2.0)
        z = S.point_limit_z(self.p, kappa)
        self.assertLessEqual(np.max(z * 2.0), self.p.vehicle.ay_max_m_s2 + 1e-9)

    def test_segment_time_matches_constant_acceleration(self):
        """从静止匀加速 s=½at²：z=2as，T=√(2s/a)；离散时间应与解析值一致。"""
        a = 0.5
        s = np.linspace(0.0, 2.0, 2001)
        z = 2.0 * a * s
        t = float(np.sum(S.segment_times(s, z)))
        self.assertAlmostEqual(t, math.sqrt(2 * 2.0 / a), delta=1e-3)

    def test_wheel_speed_formula(self):
        """vL,R = v(1∓bκ/2)，且 (vR+vL)/2=v、(vR-vL)/b=ω。"""
        z = np.full(5, 0.36)
        k = np.array([-1.0, -0.5, 0.0, 0.5, 1.0])
        s = np.linspace(0, 1, 5)
        d = S.dynamics(self.p, s, z, k, np.zeros(5))
        b = self.p.vehicle.wheel_track_m
        np.testing.assert_allclose((d["vr"] + d["vl"]) / 2, d["v"])
        np.testing.assert_allclose((d["vr"] - d["vl"]) / b, d["omega"])

    def test_wheel_acceleration_matches_numeric_derivative(self):
        """用数值微分核对 adot_vL,R 公式（时间导数）。"""
        b = self.p.vehicle.wheel_track_m
        s = np.linspace(0.0, 3.0, 3001)
        kappa = 1.2 * np.sin(1.5 * s)
        kappa_s = 1.8 * np.cos(1.5 * s)
        z = 0.2 + 0.1 * s
        d = S.dynamics(self.p, s, z, kappa, kappa_s)
        t = np.concatenate([[0.0], np.cumsum(S.segment_times(s, z))])
        num_l = np.gradient(d["vl"], t)
        num_r = np.gradient(d["vr"], t)
        inner = slice(50, -50)
        self.assertLess(np.max(np.abs(num_l[inner] - d["al"][inner])), 2e-2)
        self.assertLess(np.max(np.abs(num_r[inner] - d["ar"][inner])), 2e-2)

    def test_slp_respects_tight_jerk(self):
        p = demo()
        p.vehicle.jerk_max_m_s3 = 0.8
        pl = plan(p)
        jerk = S.dynamics(p, pl.resampled.s, pl.speed.z, pl.resampled.kappa,
                          pl.resampled.kappa_s)["jerk"]
        self.assertLessEqual(np.max(np.abs(jerk)), 0.8 + 2e-3)
        self.assertTrue(S.stall_free(pl.speed.v))


class GuideTests(unittest.TestCase):
    def test_auto_guide_roundtrip_same_result(self):
        p = demo()
        base = plan(p)
        p.track.guide = auto_guide(p)
        again = plan(p)
        self.assertAlmostEqual(again.time_s, base.time_s, places=2)

    def test_conflict_detected_and_inferred(self):
        p = demo()
        g = auto_guide(p)
        q = demo("LLL")
        q.track.guide = g
        self.assertTrue(check_guide(q))
        self.assertEqual(infer_sides(q), ["L", "R", "L"])
        q.track.cones[1].side = "R"
        self.assertEqual(check_guide(q), [])

    def test_guide_rejects_bad_points(self):
        p = demo()
        p.track.guide = [[1.0, float("nan")]]
        with self.assertRaises(ConfigError):
            p.validate()

    def test_guide_json_roundtrip(self):
        p = demo()
        p.track.guide = auto_guide(p)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "g.json"
            p.save(path)
            self.assertEqual(Project.load(path).track.guide, p.track.guide)


class SurfaceTests(unittest.TestCase):
    def setUp(self):
        self.p = demo()
        self.p.track.zones = [SurfaceZone(3.0, 0.3, 2.0, -0.3)]    # 故意写反角点

    def test_zone_normalized_and_lookup(self):
        self.assertEqual(surface_at(self.p, 2.5, 0.0), "grass")
        self.assertEqual(surface_at(self.p, 0.5, 0.0), "floor")
        self.p.surface = "grass"                       # 整场默认草地时，分区外也是草地
        self.assertEqual(surface_at(self.p, 0.5, 0.0), "grass")

    def test_later_zone_wins(self):
        self.p.track.zones.append(SurfaceZone(2.4, -0.1, 2.6, 0.1, "floor"))
        self.assertEqual(surface_at(self.p, 2.5, 0.0), "floor")
        self.assertEqual(surface_at(self.p, 2.1, 0.0), "grass")

    def test_validation(self):
        self.p.track.zones = [SurfaceZone(1, 1, 1, 2)]
        with self.assertRaises(ConfigError):
            self.p.validate()
        self.p.track.zones = [SurfaceZone(0, 0, 1, 1, "lava")]
        with self.assertRaises(ConfigError):
            self.p.validate()

    def test_json_roundtrip(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "z.json"
            self.p.save(path)
            q = Project.load(path)
            self.assertEqual(q.track.zones, self.p.track.zones)

    def test_does_not_change_planning(self):
        """草地目前只是标识：有无分区，轨迹和通行时间必须完全一致。"""
        a = plan(demo())
        b = plan(self.p)
        self.assertAlmostEqual(a.time_s, b.time_s, places=9)
        self.assertEqual(fingerprint(a), fingerprint(b))

    def test_export_marks_surface_per_point(self):
        import re
        pl = plan(self.p)
        codes = surface_codes(pl)
        self.assertEqual(len(codes), len(pl.resampled.x))
        self.assertGreater(codes.count("grass"), 5)
        header, source = c_array_text(pl)
        start = source.index("trajectory_surface[TRAJECTORY_POINT_COUNT]")
        body = source[start:].split("{", 1)[1].split("}", 1)[0]
        vals = [int(t) for t in body.replace(",", " ").split()]
        self.assertEqual(len(vals), len(codes))
        self.assertEqual(vals, [SURFACE_CODE[c] for c in codes])
        self.assertIn("unsigned char trajectory_surface", header)
        snippet_vals = [int(v) for v in re.findall(
            r"\{\s*-?\d+(?:\.\d+)?f\s*,\s*-?\d+(?:\.\d+)?f\s*,\s*(\d+)[uU]\s*\}",
            nav_path_snippet(pl))]
        self.assertEqual(snippet_vals, [SURFACE_CODE[c] for c in codes])
        self.assertFalse(any(line.endswith(" ") for line in nav_path_snippet(pl).splitlines()))


class PipelineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = plan(demo())

    def test_validation_passes(self):
        r = self.plan.report
        self.assertTrue(r["pass"], r)
        self.assertEqual(r["collisions"], [])
        self.assertTrue(r["start_ok"] and r["end_heading_ok"] and r["stall_ok"])

    def test_faster_than_baseline(self):
        """时间最优路径应严格快于未优化的基线（验收：不能等同最短路径）。"""
        self.assertLess(self.plan.time_s, self.plan.baseline_time_s - 0.1)

    def test_clearance_respected(self):
        for c in self.plan.report["clearance"]:
            self.assertGreaterEqual(c["margin_left_m"], -1e-6)

    def test_uniform_spacing(self):
        self.assertLess(self.plan.report["ds_error_ratio"], 0.01)

    def test_tail_is_straight_and_stops(self):
        rs = self.plan.resampled
        self.assertAlmostEqual(self.plan.speed.v[-1], 0.0)
        tail_k = rs.kappa[rs.finish_index + 1:]
        self.assertTrue(np.all(tail_k == 0.0))
        self.assertGreater(rs.s[-1] - rs.length_to_finish_m, 0.3)

    def test_deterministic(self):
        again = plan(demo())
        self.assertEqual(fingerprint(again), fingerprint(self.plan))

    def test_cone_move_changes_path(self):
        p = demo()
        p.track.cones[1].y = 0.15
        other = plan(p)
        self.assertNotEqual(fingerprint(other), fingerprint(self.plan))
        self.assertTrue(other.report["collisions"] == [])

    def test_infeasible_layout_is_flagged(self):
        """锥桶太近、车过不去：必须报告未通过，不能静默输出。"""
        p = demo(spacing=0.18)
        pl = plan(p)
        self.assertFalse(pl.report["pass"])
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError):
                export_c(pl, d)


class ExportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = plan(demo())

    def test_c_array_roundtrip(self):
        """没有 C 编译器时，用文本回读代替编译测试：数值与表一致，数组长度与宏一致。"""
        header, source = c_array_text(self.plan)
        back = parse_c_array(source)
        tab = table(self.plan)
        self.assertEqual(back.shape, tab.shape)
        self.assertLess(np.max(np.abs(back - tab)), 1e-3)
        self.assertIn(f"TRAJECTORY_POINT_COUNT {len(tab)}U", header)
        self.assertIn("float yaw;", header)
        self.assertIn("const TrajectoryPoint trajectory_points", source)

    def test_yaw_in_degrees_continuous(self):
        tab = table(self.plan)
        yaw = tab[:, 2]
        self.assertLess(np.max(np.abs(np.diff(yaw))), 30.0)       # 无 ±180 跳变
        self.assertAlmostEqual(yaw[0], 0.0, places=2)
        self.assertGreater(abs(yaw[self.plan.resampled.finish_index]), 90.0)

    def test_nav_snippet_parsed_by_upper_parser(self):
        """与上位机 upper/main.py 的解析正则一致，能被直接识别。"""
        import re
        pattern = re.compile(
            r"\{\s*(-?\d+(?:\.\d+)?)f\s*,\s*(-?\d+(?:\.\d+)?)f\s*"
            r"(?:,\s*([^,}]+)\s*)?\}")
        text = nav_path_snippet(self.plan)
        start = text.find("nav_path_points[]")
        end = text.find("};", start)
        pts = pattern.findall(text[start:end])
        self.assertEqual(len(pts), len(self.plan.resampled.x))
        self.assertEqual([int(surface.rstrip("uU") or 0)
                          for _, _, surface in pts],
                         [SURFACE_CODE[c] for c in surface_codes(self.plan)])

    def test_nav_snippet_speed_table(self):
        import re
        text = nav_path_snippet(self.plan)
        match = re.search(r"nav_path_speed_cm_s\[\]\s*=\s*\{(.*?)\}\;", text, re.S)
        self.assertIsNotNone(match)
        vals = [int(v) for v in re.findall(r"(\d+)U", match.group(1))]
        self.assertEqual(len(vals), len(self.plan.resampled.x))
        expect = np.clip(np.round(np.asarray(self.plan.speed.v) * 100.0),
                         0, 65535).astype(int).tolist()
        self.assertEqual(vals, expect)

        scaled = nav_path_snippet(self.plan, speed_scale=2.0, speed_max_mps=0.5)
        match = re.search(r"nav_path_speed_cm_s\[\]\s*=\s*\{(.*?)\}\;", scaled, re.S)
        scaled_vals = [int(v) for v in re.findall(r"(\d+)U", match.group(1))]
        expect_scaled = np.clip(np.round(np.asarray(self.plan.speed.v) * 2.0 * 100.0),
                                0, 50).astype(int).tolist()
        self.assertEqual(scaled_vals, expect_scaled)

    def test_export_files(self):
        with tempfile.TemporaryDirectory() as d:
            h, c = export_c(self.plan, d)
            self.assertTrue(h.exists() and c.exists())
            export_nav_snippet(self.plan, Path(d) / "n.inc")
            self.assertTrue((Path(d) / "n.inc").exists())


if __name__ == "__main__":
    unittest.main()

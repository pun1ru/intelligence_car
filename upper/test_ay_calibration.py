"""ay_calibration 的离线自测：用构造日志验证窗口和判定逻辑。"""

import csv
import math
import tempfile
import unittest
from pathlib import Path

import ay_calibration as ac

COLUMNS = (
    "elapsed_s", "vehicle_mode", "lift", "roll_deg", "pitch_deg",
    "pitch_rate_dps", "gyro_y_dps", "left_speed_m_s", "right_speed_m_s",
    "pose_valid", "pose_navigating", "pose_path_length_m",
    "nav_active", "nav_paused", "nav_target_speed_m_s",
    "nav_cross_track_m", "nav_target_index",
)


def write_log(path: Path, radius: float, speed_scale: float = 1.0,
              cross_scale: float = 1.0, lift: int = 0,
              protect_from: float | None = None) -> None:
    lead = 2.0
    arc = math.pi * radius
    brake = 2.0
    total = lead + arc + brake
    last_index = int(round(total / 0.05))
    target = math.sqrt(4.6 * radius) * speed_scale
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(COLUMNS)
        step = 0.02
        s = 0.0
        while s <= total:
            if s < lead:
                speed = target * s / lead
            elif s < lead + arc:
                speed = target
            else:
                remaining = total - s
                speed = target * remaining / brake
            if speed < 0.0:
                speed = 0.0
            if lead <= s <= lead + arc:
                yaw_rate = speed / radius
                cross = 0.02 * cross_scale * math.sin(
                    (s - lead) / arc * math.pi)
                roll = 6.0
            else:
                yaw_rate = 0.0
                cross = 0.0
                roll = 2.0
            gyro_y = -math.degrees(yaw_rate)
            diff = yaw_rate * ac.WHEEL_TRACK_M
            left = speed - 0.5 * diff
            right = speed + 0.5 * diff
            index = min(last_index, max(0, int(round(s / 0.05))))
            target_speed = speed if s < total - 0.1 else 0.01
            protected = (protect_from is not None and
                         s >= protect_from * total)
            writer.writerow([
                f"{s / target if target > 0 else 0:.3f}",
                0 if protected else 2, lift,
                f"{roll:.2f}", -75.0, 0.0, f"{gyro_y:.2f}",
                f"{left:.4f}", f"{right:.4f}", 1,
                0 if protected else 1, f"{s:.4f}",
                1, 0, f"{target_speed:.4f}", f"{cross:.4f}", index,
            ])
            s += step


class AyCalibrationTests(unittest.TestCase):
    def test_pass_case(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav_test.csv"
            write_log(path, 0.30)
            stats = ac.analyse(ac.load_rows(path), 0.30, 4.6)
        self.assertTrue(stats.passed, stats.checks)
        self.assertAlmostEqual(stats.mean_speed, math.sqrt(4.6 * 0.3),
                               places=2)
        self.assertGreater(stats.yaw_ratio, 0.99)
        self.assertTrue(stats.complete)
        self.assertTrue(stats.brake_done)

    def test_cross_track_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav_test.csv"
            write_log(path, 0.30, cross_scale=20.0)
            stats = ac.analyse(ac.load_rows(path), 0.30, 4.6)
        self.assertFalse(stats.passed)
        self.assertFalse(stats.checks["cross_peak"])
        self.assertFalse(stats.checks["cross_rms"])

    def test_post_run_protect_is_not_a_failure(self):
        """跑完/静止后才 Protect（收车、扶车）不算失败。"""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav_test.csv"
            write_log(path, 0.50, protect_from=0.98)
            stats = ac.analyse(ac.load_rows(path), 0.50, 4.8)
        self.assertTrue(stats.post_protect)
        self.assertFalse(stats.protect)
        self.assertTrue(stats.passed, stats.checks)

    def test_mid_run_protect_fails(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav_test.csv"
            write_log(path, 0.50, protect_from=0.30)
            stats = ac.analyse(ac.load_rows(path), 0.50, 4.8)
        self.assertTrue(stats.protect)
        self.assertFalse(stats.passed)
        self.assertFalse(stats.checks["no_protect"])

    def test_lift_flag_is_not_a_failure(self):
        """遥测 lift 位在轮速 >2 m/s 时会误报，不应参与判定。"""
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav_test.csv"
            write_log(path, 0.30, lift=1)
            stats = ac.analyse(ac.load_rows(path), 0.30, 4.6)
        self.assertTrue(stats.lifted)
        self.assertTrue(stats.passed, stats.checks)

    def test_slow_failure(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav_test.csv"
            write_log(path, 0.60, speed_scale=0.8)
            stats = ac.analyse(ac.load_rows(path), 0.60, 4.6)
        self.assertFalse(stats.passed)
        self.assertFalse(stats.checks["mean_speed"])


class SummaryTests(unittest.TestCase):
    @staticmethod
    def _rows(entries):
        rows = []
        for radius, ay, verdicts in entries:
            for verdict in verdicts:
                rows.append({
                    "radius_m": f"{radius:.2f}",
                    "ay_target_m_s2": f"{ay:.2f}",
                    "verdict": verdict,
                })
        return rows

    def test_last_pass_and_first_fail(self):
        rows = self._rows([(0.40, 4.4, ["PASS", "PASS"]),
                           (0.40, 4.6, ["FAIL"])])
        summaries, _ = ac.summarize(rows)
        self.assertEqual(summaries[0]["last_pass"], 4.4)
        self.assertEqual(summaries[0]["first_fail"], 4.6)

    def test_no_stable_point(self):
        rows = self._rows([(0.50, 4.6, ["PASS", "FAIL", "PASS"]),
                           (0.50, 4.8, ["PASS", "FAIL"])])
        summaries, _ = ac.summarize(rows)
        self.assertIsNone(summaries[0]["last_pass"])
        self.assertEqual(summaries[0]["first_fail"], 4.6)

    def test_two_consecutive_after_fail(self):
        rows = self._rows([(0.50, 4.6, ["PASS", "FAIL", "PASS", "PASS"]),
                           (0.50, 4.8, ["PASS", "FAIL"])])
        summaries, _ = ac.summarize(rows)
        self.assertEqual(summaries[0]["last_pass"], 4.6)
        self.assertEqual(summaries[0]["first_fail"], 4.8)

    def test_invalid_rows_skipped(self):
        rows = self._rows([(0.40, 4.6, ["INVALID(pre-fix)"])])
        summaries, invalid = ac.summarize(rows)
        self.assertEqual(invalid, 1)
        self.assertEqual(summaries, [])


if __name__ == "__main__":
    unittest.main()

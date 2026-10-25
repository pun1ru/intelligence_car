import csv
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from nav_log import NAV_LOG_COLUMNS, NavLogWriter
from protocol import (
    NAVIGATION, POSE_VALID_DATA, POSE_VALID_NAVIGATION, POSE_VALID_TRACKING,
    VALID_ATTITUDE, VALID_CONTROL, VALID_IMU, VALID_MOTION, VALID_STATE,
)


def sample_telemetry():
    return SimpleNamespace(
        sequence=42,
        valid=(VALID_STATE | VALID_ATTITUDE | VALID_IMU | VALID_MOTION
               | VALID_CONTROL),
        control_mode=0,
        vehicle_mode=NAVIGATION,
        uptime_ms=12345,
        roll_deg=1.0,
        pitch_deg=-90.0,
        yaw_deg=10.0,
        pitch_rate_dps=0.5,
        gyro_x_dps=0.1,
        gyro_y_dps=0.2,
        gyro_z_dps=0.3,
        acc_x_g=0.0,
        acc_y_g=0.0,
        acc_z_g=1.0,
        left_speed_m_s=0.4,
        right_speed_m_s=0.42,
        left_delta_count=10,
        right_delta_count=11,
        left_pwm=1500,
        right_pwm=1600,
        target_speed_m_s=0.4,
        target_yaw_deg=12.0,
        target_pitch_deg=-92.0,
    )


def sample_pose():
    return SimpleNamespace(
        sequence=43,
        valid=(POSE_VALID_DATA | POSE_VALID_NAVIGATION
               | POSE_VALID_TRACKING),
        x_m=1.0,
        y_m=-0.2,
        heading_deg=5.0,
        path_length_m=1.2,
        yaw_rate_rad_s=0.1,
        nav_active=True,
        nav_paused=False,
        nav_target_speed_m_s=0.4,
        nav_target_yaw_deg=6.0,
        nav_cross_track_m=0.02,
        nav_target_index=12,
    )


class NavLogTest(unittest.TestCase):
    def test_writes_one_row_per_frame_and_starts_new_file_per_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = NavLogWriter(Path(tmp))
            first = writer.start(now_mono=1.0, now_wall=1_700_000_000.0)
            writer.write("telemetry", sample_telemetry(), sample_pose(),
                         now_mono=1.5, extra={"lost": 0, "bad_frames": 0})
            writer.write("pose", sample_telemetry(), sample_pose(),
                         now_mono=1.6, extra={"lost": 1, "bad_frames": 2})
            writer.stop()

            with first.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 2)
            self.assertEqual(list(rows[0].keys()), list(NAV_LOG_COLUMNS))
            self.assertEqual(rows[0]["source"], "telemetry")
            self.assertEqual(rows[0]["vehicle_mode_name"], "Navigation")
            self.assertEqual(rows[0]["control_mode_name"], "Button")
            self.assertEqual(rows[0]["sequence"], "42")
            self.assertAlmostEqual(float(rows[0]["elapsed_s"]), 0.5, places=3)
            self.assertEqual(rows[0]["lift"], "0")
            self.assertEqual(rows[0]["attitude_valid"], "1")
            self.assertEqual(rows[0]["left_pwm"], "1500")
            self.assertEqual(rows[1]["source"], "pose")
            self.assertEqual(rows[1]["sequence"], "43")
            self.assertEqual(rows[1]["nav_active"], "1")
            self.assertEqual(rows[1]["nav_paused"], "0")
            self.assertEqual(rows[1]["lost"], "1")
            self.assertEqual(rows[1]["bad_frames"], "2")
            self.assertAlmostEqual(float(rows[1]["pose_x_m"]), 1.0, places=6)
            self.assertAlmostEqual(float(rows[1]["nav_target_yaw_deg"]), 6.0,
                                   places=6)

            second = writer.start(now_mono=10.0, now_wall=1_700_000_060.0)
            self.assertNotEqual(first, second)
            writer.stop()

    def test_missing_snapshot_is_written_as_blank(self):
        with tempfile.TemporaryDirectory() as tmp:
            writer = NavLogWriter(Path(tmp))
            path = writer.start(now_mono=0.0, now_wall=1_700_000_000.0)
            writer.write("telemetry", sample_telemetry(), None, now_mono=0.1)
            writer.stop()
            with path.open(newline="", encoding="utf-8") as handle:
                row = next(csv.DictReader(handle))
            self.assertEqual(row["pose_x_m"], "")
            self.assertEqual(row["nav_active"], "")
            self.assertEqual(row["roll_deg"], "1.000000")


if __name__ == "__main__":
    unittest.main()

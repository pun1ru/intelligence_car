"""CSV logger for navigation runs.

The upper monitor feeds this module from the existing 0x80 telemetry and
0x82 pose frames.  A new file is opened every time the vehicle enters
NAVIGATION, so each run can be analysed independently after a fall or a
bad turn.  Rows are flushed immediately: if the vehicle falls, the link
drops, or the console is closed, everything received up to that moment is
already on disk.

Columns are deliberately flat (one row per received frame, with the latest
snapshot of the other frame type filled in).  The ``source`` column says
which frame triggered the row; ``elapsed_s`` starts at the moment the
first navigation telemetry frame was seen.
"""

from __future__ import annotations

import csv
import time
from pathlib import Path
from typing import Any, Optional

from protocol import (
    POSE_VALID_DATA, POSE_VALID_NAVIGATION, VALID_ATTITUDE, VALID_CONTROL,
    VALID_IMU, VALID_LIFT, VALID_MOTION, VALID_STATE,
)

MODE_NAMES = ("Button", "Serial", "Calibration")
STATE_NAMES = ("Protect", "Balance", "Navigation", "Support")

NAV_LOG_COLUMNS = (
    "wall_time", "elapsed_s", "source", "sequence",
    "valid", "state_valid", "attitude_valid", "imu_valid",
    "motion_valid", "control_valid",
    "control_mode", "control_mode_name",
    "vehicle_mode", "vehicle_mode_name", "uptime_ms",
    "lift", "lost", "bad_frames",
    "roll_deg", "pitch_deg", "yaw_deg", "pitch_rate_dps",
    "gyro_x_dps", "gyro_y_dps", "gyro_z_dps",
    "acc_x_g", "acc_y_g", "acc_z_g",
    "left_speed_m_s", "right_speed_m_s",
    "left_delta_count", "right_delta_count",
    "left_pwm", "right_pwm",
    "target_speed_m_s", "target_yaw_deg", "target_pitch_deg",
    "pose_valid", "pose_navigating",
    "pose_x_m", "pose_y_m", "pose_heading_deg",
    "pose_path_length_m", "pose_yaw_rate_rad_s",
    "nav_active", "nav_paused",
    "nav_target_speed_m_s", "nav_target_yaw_deg",
    "nav_cross_track_m", "nav_target_index",
)


def _value(value: Any) -> Any:
    if value is None:
        return ""
    if isinstance(value, bool):
        return 1 if value else 0
    if isinstance(value, float):
        return f"{value:.6f}"
    return value


def _name(names: tuple[str, ...], index: Any) -> str:
    return names[index] if isinstance(index, int) and 0 <= index < len(names) else ""


class NavLogWriter:
    """Write navigation-run CSV files into ``log_dir``."""

    def __init__(self, log_dir: Path | str) -> None:
        self.log_dir = Path(log_dir)
        self._path: Optional[Path] = None
        self._file = None
        self._writer: Optional[csv.DictWriter] = None
        self._start_mono = 0.0
        self._rows = 0
        self._run = 0

    @property
    def active(self) -> bool:
        return self._file is not None

    @property
    def path(self) -> Optional[Path]:
        return self._path

    @property
    def rows(self) -> int:
        return self._rows

    def start(self, now_mono: Optional[float] = None,
              now_wall: Optional[float] = None) -> Path:
        """Open a new run file.  An active file is closed first."""
        self.stop()
        now_mono = time.monotonic() if now_mono is None else now_mono
        now_wall = time.time() if now_wall is None else now_wall
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(now_wall))
        self._run += 1
        path = self.log_dir / f"nav_{stamp}_run{self._run:02d}.csv"
        while path.exists():
            self._run += 1
            path = self.log_dir / f"nav_{stamp}_run{self._run:02d}.csv"
        self._file = path.open("w", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(self._file, fieldnames=NAV_LOG_COLUMNS)
        self._writer.writeheader()
        self._file.flush()
        self._path = path
        self._start_mono = now_mono
        self._rows = 0
        return path

    def write(self, source: str, telemetry: Any = None, pose: Any = None,
              now_mono: Optional[float] = None,
              extra: Optional[dict[str, Any]] = None) -> None:
        """Append one row.  Both snapshots may be passed; missing ones are blank."""
        if (self._writer is None) or (self._file is None):
            return
        now_mono = time.monotonic() if now_mono is None else now_mono
        wall = time.time()
        trigger = telemetry if source == "telemetry" else pose
        row: dict[str, Any] = {name: "" for name in NAV_LOG_COLUMNS}
        row.update(self._telemetry_fields(telemetry))
        row.update(self._pose_fields(pose))
        if extra:
            row.update(extra)
        row["wall_time"] = (
            time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(wall)) +
            f".{int((wall % 1.0) * 1000.0):03d}")
        row["elapsed_s"] = f"{now_mono - self._start_mono:.3f}"
        row["source"] = source
        row["sequence"] = getattr(trigger, "sequence", "")
        self._writer.writerow({name: _value(row[name])
                               for name in NAV_LOG_COLUMNS})
        self._rows += 1
        self._file.flush()

    def stop(self) -> None:
        if self._file is not None:
            try:
                self._file.flush()
            finally:
                self._file.close()
                self._file = None
                self._writer = None

    @staticmethod
    def _telemetry_fields(t: Any) -> dict[str, Any]:
        if t is None:
            return {}
        valid = getattr(t, "valid", 0)
        control_mode = getattr(t, "control_mode", 0)
        vehicle_mode = getattr(t, "vehicle_mode", 0)
        return {
            "valid": valid,
            "state_valid": 1 if valid & VALID_STATE else 0,
            "attitude_valid": 1 if valid & VALID_ATTITUDE else 0,
            "imu_valid": 1 if valid & VALID_IMU else 0,
            "motion_valid": 1 if valid & VALID_MOTION else 0,
            "control_valid": 1 if valid & VALID_CONTROL else 0,
            "control_mode": control_mode,
            "control_mode_name": _name(MODE_NAMES, control_mode),
            "vehicle_mode": vehicle_mode,
            "vehicle_mode_name": _name(STATE_NAMES, vehicle_mode),
            "uptime_ms": getattr(t, "uptime_ms", None),
            "lift": 1 if valid & VALID_LIFT else 0,
            "roll_deg": getattr(t, "roll_deg", None),
            "pitch_deg": getattr(t, "pitch_deg", None),
            "yaw_deg": getattr(t, "yaw_deg", None),
            "pitch_rate_dps": getattr(t, "pitch_rate_dps", None),
            "gyro_x_dps": getattr(t, "gyro_x_dps", None),
            "gyro_y_dps": getattr(t, "gyro_y_dps", None),
            "gyro_z_dps": getattr(t, "gyro_z_dps", None),
            "acc_x_g": getattr(t, "acc_x_g", None),
            "acc_y_g": getattr(t, "acc_y_g", None),
            "acc_z_g": getattr(t, "acc_z_g", None),
            "left_speed_m_s": getattr(t, "left_speed_m_s", None),
            "right_speed_m_s": getattr(t, "right_speed_m_s", None),
            "left_delta_count": getattr(t, "left_delta_count", None),
            "right_delta_count": getattr(t, "right_delta_count", None),
            "left_pwm": getattr(t, "left_pwm", None),
            "right_pwm": getattr(t, "right_pwm", None),
            "target_speed_m_s": getattr(t, "target_speed_m_s", None),
            "target_yaw_deg": getattr(t, "target_yaw_deg", None),
            "target_pitch_deg": getattr(t, "target_pitch_deg", None),
        }

    @staticmethod
    def _pose_fields(p: Any) -> dict[str, Any]:
        if p is None:
            return {}
        valid = getattr(p, "valid", 0)
        return {
            "pose_valid": 1 if valid & POSE_VALID_DATA else 0,
            "pose_navigating": 1 if valid & POSE_VALID_NAVIGATION else 0,
            "pose_x_m": getattr(p, "x_m", None),
            "pose_y_m": getattr(p, "y_m", None),
            "pose_heading_deg": getattr(p, "heading_deg", None),
            "pose_path_length_m": getattr(p, "path_length_m", None),
            "pose_yaw_rate_rad_s": getattr(p, "yaw_rate_rad_s", None),
            "nav_active": 1 if getattr(p, "nav_active", False) else 0,
            "nav_paused": 1 if getattr(p, "nav_paused", False) else 0,
            "nav_target_speed_m_s": getattr(p, "nav_target_speed_m_s", None),
            "nav_target_yaw_deg": getattr(p, "nav_target_yaw_deg", None),
            "nav_cross_track_m": getattr(p, "nav_cross_track_m", None),
            "nav_target_index": getattr(p, "nav_target_index", None),
        }

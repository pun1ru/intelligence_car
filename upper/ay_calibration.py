"""AY 横向加速度标定分析：读一次模式 4 的导航日志，按标定规范出判定。

用法（在 upper 目录下）：

    py -3.14 ay_calibration.py logs/nav_xxx.csv --radius 0.30 --ay 4.60

固件的目标 AY 是编译期常量，日志里没有，所以要手动传 `--ay`（就是你烧录时
`NAV_LATERAL_LIMIT_TEST_AY_MPS2` 的值）。判定口径见
`docs/AY_CALIBRATION_PROTOCOL.md`：

* 速度、AY、打滑统计取圆弧中段（入弯 45°~135°）；
* 横向偏移和 Roll 统计整个弯道；
* 任一项不满足即判该 AY 失败。

`--record` 可以把每次结果追加到 CSV，方便当天汇总拟合。
"""

from __future__ import annotations

import argparse
import csv
import math
import statistics
import sys
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable, Optional

# 车体参数：与 general_define.h 的 WHEEL_TRACK_M 一致。
WHEEL_TRACK_M = 0.200
# 遥测里的 yaw 角速度取反才是车辆正航向角速度（ATTITUDE_YAW_RATE_SIGN=-1）。
YAW_RATE_SIGN = -1.0

# 判定门限（docs/AY_CALIBRATION_PROTOCOL.md）。
SPEED_MEAN_LOW = 0.90
SPEED_MEAN_HIGH = 1.20
SPEED_PEAK_HIGH = 1.20
CROSS_PEAK_MAX_M = 0.13
CROSS_RMS_MAX_M = 0.06
ROLL_HIGH_RISK_DEG = 18.0
ROLL_MAX_DEG = 20.0
YAW_RATIO_MIN = 0.92
WHEEL_DIFF_MAX_MPS = 1.3


@dataclass
class Stats:
    rows_total: int = 0
    rows_window: int = 0
    mean_speed: float = float("nan")
    peak_speed: float = float("nan")
    ay_actual: float = float("nan")
    cross_peak: float = float("nan")
    cross_rms: float = float("nan")
    cross_mean: float = float("nan")
    cross_rms_about_mean: float = float("nan")
    roll_max: float = float("nan")
    yaw_ratio: float = float("nan")
    yaw_samples: int = 0
    wheel_diff_peak: float = float("nan")
    pitch_min: float = float("nan")
    pitch_max: float = float("nan")
    pitch_rate_peak: float = float("nan")
    reversals: int = 0
    protect: bool = False
    post_protect: bool = False
    lifted: bool = False
    arc_entered: bool = False
    complete: bool = False
    brake_done: bool = False
    target_index_max: int = -1
    target_index_last: int = -1
    checks: dict[str, bool] = None

    def __post_init__(self) -> None:
        if self.checks is None:
            self.checks = {}

    @property
    def passed(self) -> bool:
        return all(self.checks.values())


def _get(row: dict[str, str], key: str) -> Optional[float]:
    value = row.get(key)
    if value is None or value == "":
        return None
    try:
        number = float(value)
    except ValueError:
        return None
    return number if math.isfinite(number) else None


def _mean(values: Iterable[float]) -> float:
    values = list(values)
    return statistics.fmean(values) if values else float("nan")


def _rms(values: Iterable[float]) -> float:
    values = list(values)
    if not values:
        return float("nan")
    return math.sqrt(sum(v * v for v in values) / len(values))


def load_rows(path: Path) -> list[dict[str, str]]:
    with path.open("r", newline="", encoding="utf-8-sig") as handle:
        return list(csv.DictReader(handle))


def analyse(rows: list[dict[str, str]], radius_m: float, ay_target: float,
            lead_m: float = 2.0, brake_m: float = 2.0,
            spacing_m: float = 0.05) -> Stats:
    stats = Stats()
    stats.rows_total = len(rows)
    if radius_m <= 0.0 or spacing_m <= 0.0:
        raise ValueError("radius/spacing must be positive")

    target_speed = math.sqrt(ay_target * radius_m)
    arc_start = lead_m
    arc_end = lead_m + math.pi * radius_m
    window_start = lead_m + radius_m * math.radians(45.0)
    window_end = lead_m + radius_m * math.radians(135.0)
    lead_steps = int(round(lead_m / spacing_m))
    arc_steps = int(round(math.pi * radius_m / spacing_m))
    brake_steps = int(round(brake_m / spacing_m))
    stats.target_index_last = lead_steps + arc_steps + brake_steps

    window_speeds: list[float] = []
    arc_cross: list[float] = []
    arc_roll: list[float] = []
    arc_wheel_diff: list[float] = []
    arc_wheel_yaw: list[float] = []
    arc_imu_yaw: list[float] = []
    arc_pitch: list[float] = []
    arc_pitch_rate: list[float] = []
    arc_speeds: list[float] = []
    target_speeds_tail: list[float] = []

    previous_speed: Optional[float] = None
    last_target_index = -1
    arc_seen = False
    arc_finished = False

    for row in rows:
        # Pose-only rows repeat pose fields and must not contribute wheel
        # speeds or a second pass through the arc.  Source-less rows are
        # retained for synthetic unit tests.
        source = row.get("source")
        if (source is not None) and (source != "telemetry"):
            continue
        # 先更新路径进度再判 Protect：跑完（target_index 到终点）之后的
        # Protect 是收车/静止后摔倒，不属于规范里的“冲线或制动前”失败。
        target_index = _get(row, "nav_target_index")
        if target_index is not None:
            last_target_index = max(last_target_index, int(target_index))
        mode = _get(row, "vehicle_mode")
        if mode == 0.0:
            if last_target_index >= stats.target_index_last - 2:
                stats.post_protect = True
            else:
                stats.protect = True
        if (_get(row, "lift") or 0.0) >= 1.0:
            stats.lifted = True

        if (_get(row, "pose_valid") or 0.0) < 1.0:
            continue
        if (_get(row, "pose_navigating") or 0.0) < 1.0:
            continue
        if (_get(row, "nav_paused") or 0.0) >= 1.0:
            continue

        length = _get(row, "pose_path_length_m")
        left = _get(row, "left_speed_m_s")
        right = _get(row, "right_speed_m_s")
        if length is None or left is None or right is None:
            continue
        speed = 0.5 * (left + right)
        if arc_seen and length > arc_end:
            # Once the vehicle has left the arc, pose odometry may move
            # backwards while the vehicle is stopped, picked up, or spun by
            # hand.  Do not treat that motion as a second pass through the arc.
            arc_finished = True
        logged_target = _get(row, "nav_target_speed_m_s")
        if logged_target is not None and length > arc_start:
            target_speeds_tail.append(logged_target)

        if not arc_finished and arc_start <= length <= arc_end:
            arc_seen = True
            cross = _get(row, "nav_cross_track_m")
            roll = _get(row, "roll_deg")
            pitch = _get(row, "pitch_deg")
            pitch_rate = _get(row, "pitch_rate_dps")
            gyro_y = _get(row, "gyro_y_dps")
            if cross is not None:
                arc_cross.append(cross)
            if roll is not None:
                arc_roll.append(roll)
            if pitch is not None:
                arc_pitch.append(pitch)
            if pitch_rate is not None:
                arc_pitch_rate.append(pitch_rate)
            arc_speeds.append(speed)
            arc_wheel_diff.append(abs(right - left))
            if gyro_y is not None:
                wheel_yaw = (right - left) / WHEEL_TRACK_M
                imu_yaw = YAW_RATE_SIGN * math.radians(gyro_y)
                if abs(imu_yaw) > math.radians(5.0):
                    arc_wheel_yaw.append(wheel_yaw)
                    arc_imu_yaw.append(imu_yaw)
            if previous_speed is not None:
                if ((previous_speed > 0.05 and speed < -0.05) or
                        (previous_speed < -0.05 and speed > 0.05)):
                    stats.reversals += 1
            previous_speed = speed

        if not arc_finished and window_start <= length <= window_end:
            window_speeds.append(speed)
            stats.rows_window += 1

    stats.arc_entered = arc_seen
    stats.target_index_max = last_target_index
    stats.complete = last_target_index >= stats.target_index_last - 2
    stats.brake_done = (len(target_speeds_tail) > 0 and
                        min(target_speeds_tail[-5:]) < 0.1)

    stats.mean_speed = _mean(window_speeds)
    stats.peak_speed = max(window_speeds) if window_speeds else float("nan")
    valid_ay = [v * v / radius_m for v in window_speeds]
    stats.ay_actual = _mean(valid_ay)
    if arc_cross:
        stats.cross_peak = max(abs(v) for v in arc_cross)
        stats.cross_rms = _rms(arc_cross)
        stats.cross_mean = _mean(arc_cross)
        variance = stats.cross_rms * stats.cross_rms - \
            stats.cross_mean * stats.cross_mean
        stats.cross_rms_about_mean = math.sqrt(max(0.0, variance))
    if arc_roll:
        stats.roll_max = max(abs(v) for v in arc_roll)
    if arc_wheel_diff:
        stats.wheel_diff_peak = max(arc_wheel_diff)
    if arc_pitch:
        stats.pitch_min = min(arc_pitch)
        stats.pitch_max = max(arc_pitch)
    if arc_pitch_rate:
        stats.pitch_rate_peak = max(abs(v) for v in arc_pitch_rate)
    if arc_wheel_yaw and arc_imu_yaw:
        denom = sum(abs(v) for v in arc_imu_yaw)
        if denom > 1e-6:
            stats.yaw_ratio = sum(abs(v) for v in arc_wheel_yaw) / denom
            stats.yaw_samples = len(arc_wheel_yaw)

    stats.checks = {
        "mean_speed": (SPEED_MEAN_LOW * target_speed <= stats.mean_speed
                       <= SPEED_MEAN_HIGH * target_speed),
        "peak_speed": stats.peak_speed <= SPEED_PEAK_HIGH * target_speed,
        "cross_peak": stats.cross_peak <= CROSS_PEAK_MAX_M,
        "cross_rms": stats.cross_rms <= CROSS_RMS_MAX_M,
        "roll": stats.roll_max <= ROLL_MAX_DEG,
        "yaw_ratio": stats.yaw_ratio >= YAW_RATIO_MIN,
        "wheel_diff": stats.wheel_diff_peak <= WHEEL_DIFF_MAX_MPS,
        "no_protect": not stats.protect,
        "complete": stats.complete,
        "no_sustained_reversal": stats.reversals < 3,
    }
    return stats


def _flag(ok: bool) -> str:
    return "OK " if ok else "FAIL"


def print_report(path: Path, radius: float, ay: float, stats: Stats) -> None:
    target_speed = math.sqrt(ay * radius)
    print(f"=== AY 标定分析：{path.name} ===")
    print(f"半径 R = {radius:.3f} m   目标 AY = {ay:.2f} m/s^2   "
          f"目标速度 = {target_speed:.3f} m/s")
    print(f"数据行 {stats.rows_total}，圆弧中段 {stats.rows_window} 行")
    print("--- 圆弧中段 45°~135° ---")
    print(f"实际平均速度 : {stats.mean_speed:.3f} m/s "
          f"({stats.mean_speed / target_speed * 100.0:5.1f}%)  "
          f"[{SPEED_MEAN_LOW*100:.0f}~{SPEED_MEAN_HIGH*100:.0f}% "
          f"{_flag(stats.checks['mean_speed'])}]")
    print(f"实际速度峰值 : {stats.peak_speed:.3f} m/s "
          f"({stats.peak_speed / target_speed * 100.0:5.1f}%)  "
          f"[≤{SPEED_PEAK_HIGH*100:.0f}% {_flag(stats.checks['peak_speed'])}]")
    print(f"实际 AY      : {stats.ay_actual:.2f} m/s^2")
    print("--- 整个弯道 ---")
    print(f"横偏峰值     : {stats.cross_peak:.3f} m  "
          f"[≤{CROSS_PEAK_MAX_M:.2f} {_flag(stats.checks['cross_peak'])}]")
    print(f"横偏 RMS     : {stats.cross_rms:.3f} m  "
          f"[≤{CROSS_RMS_MAX_M:.2f} {_flag(stats.checks['cross_rms'])}]")
    print(f"  横偏均值   : {stats.cross_mean:+.3f} m（稳态偏差，仅供参考）")
    print(f"  去均值 RMS : {stats.cross_rms_about_mean:.3f} m（波动量，仅供参考）")
    print(f"最大 Roll    : {stats.roll_max:.1f}°  "
          f"[≤{ROLL_MAX_DEG:.0f} {_flag(stats.checks['roll'])}"
          f"{'  （>18° 高风险）' if ROLL_HIGH_RISK_DEG < stats.roll_max <= ROLL_MAX_DEG else ''}]")
    print(f"轮速/IMU yaw : {stats.yaw_ratio:.3f} "
          f"(样本 {stats.yaw_samples})  "
          f"[≥{YAW_RATIO_MIN:.2f} {_flag(stats.checks['yaw_ratio'])}]")
    print(f"左右轮速差   : 峰值 {stats.wheel_diff_peak:.2f} m/s  "
          f"[≤{WHEEL_DIFF_MAX_MPS:.1f} {_flag(stats.checks['wheel_diff'])}]")
    print(f"Pitch        : {stats.pitch_min:.1f}~{stats.pitch_max:.1f}°，"
          f"角速度峰值 {stats.pitch_rate_peak:.0f} dps")
    print("--- 流程 ---")
    if stats.protect:
        print("Protect      : 是（冲线/制动前）  FAIL")
    elif stats.post_protect:
        print("Protect      : 跑完后触发（不计入判定）")
    else:
        print("Protect      : 否  OK ")
    print(f"悬空标志     : {'是' if stats.lifted else '否'}  "
          f"（遥测诊断位，轮速>2 m/s 会触发；不作为判定依据）")
    print(f"路线完成     : {'是' if stats.complete else '否'}  "
          f"(target_index {stats.target_index_max}/{stats.target_index_last})  "
          f"{_flag(stats.checks['complete'])}")
    print(f"末端制动     : {'是' if stats.brake_done else '否'}")
    print(f"轮速反转     : {stats.reversals} 次  "
          f"{_flag(stats.checks['no_sustained_reversal'])}")
    print(f"结论: {'PASS（可记 AY_last_pass）' if stats.passed else 'FAIL'}")


def append_record(path: Path, log_path: Path, radius: float, ay: float,
                  stats: Stats) -> None:
    header = [
        "time", "log", "radius_m", "ay_target_m_s2", "target_speed_m_s",
        "mean_speed_m_s", "peak_speed_m_s", "ay_actual_m_s2",
        "cross_peak_m", "cross_rms_m", "roll_max_deg", "yaw_ratio",
        "wheel_diff_mps", "protect", "complete", "verdict",
    ]
    row = [
        datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        log_path.name,
        f"{radius:.2f}",
        f"{ay:.2f}",
        f"{math.sqrt(ay * radius):.4f}",
        f"{stats.mean_speed:.4f}",
        f"{stats.peak_speed:.4f}",
        f"{stats.ay_actual:.4f}",
        f"{stats.cross_peak:.4f}",
        f"{stats.cross_rms:.4f}",
        f"{stats.roll_max:.2f}",
        f"{stats.yaw_ratio:.3f}",
        f"{stats.wheel_diff_peak:.3f}",
        "1" if stats.protect else "0",
        "1" if stats.complete else "0",
        "PASS" if stats.passed else "FAIL",
    ]
    exists = path.exists()
    try:
        with path.open("a", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            if not exists:
                writer.writerow(header)
            writer.writerow(row)
    except OSError as exc:
        print(f"[警告] 无法写入记录 {path}: {exc}；"
              "如果文件正在 Excel 里打开，请关闭后重跑本命令补记。",
              file=sys.stderr)
        return
    print(f"已追加记录: {path}")


def _max_consecutive_passes(verdicts: list[str]) -> int:
    best = 0
    current = 0
    for verdict in verdicts:
        if verdict == "PASS":
            current += 1
            best = max(best, current)
        else:
            current = 0
    return best


def summarize(record_rows: list[dict[str, str]]) -> tuple[list[dict], int]:
    """按半径汇总 last_pass / first_fail（只认连续两趟 PASS）。"""
    groups: dict[tuple[float, float], list[str]] = {}
    invalid = 0
    for row in record_rows:
        verdict = (row.get("verdict") or "").strip().upper()
        if verdict.startswith("INVALID"):
            invalid += 1
            continue
        if verdict not in ("PASS", "FAIL"):
            continue
        try:
            radius = float(row["radius_m"])
            ay = float(row["ay_target_m_s2"])
        except (KeyError, TypeError, ValueError):
            continue
        groups.setdefault((radius, ay), []).append(verdict)

    by_radius: dict[float, list[tuple[float, list[str]]]] = {}
    for (radius, ay), verdicts in groups.items():
        by_radius.setdefault(radius, []).append((ay, verdicts))

    summaries = []
    for radius in sorted(by_radius):
        entries = []
        for ay, verdicts in sorted(by_radius[radius]):
            entries.append({
                "ay": ay,
                "verdicts": verdicts,
                "max_run": _max_consecutive_passes(verdicts),
                "has_fail": "FAIL" in verdicts,
            })
        stable = [e["ay"] for e in entries if e["max_run"] >= 2]
        last_pass = max(stable) if stable else None
        fails = [e["ay"] for e in entries if e["has_fail"]]
        if last_pass is None:
            first_fail = min(fails) if fails else None
        else:
            above = [a for a in fails if a > last_pass]
            first_fail = min(above) if above else None
        fail_below = [a for a in fails
                      if last_pass is not None and a <= last_pass]
        summaries.append({
            "radius": radius,
            "entries": entries,
            "last_pass": last_pass,
            "first_fail": first_fail,
            "fail_below": fail_below,
        })
    return summaries, invalid


def print_summary(path: Path) -> bool:
    if not path.exists():
        print(f"找不到记录: {path}", file=sys.stderr)
        return False
    with path.open("r", newline="", encoding="utf-8-sig") as handle:
        rows = list(csv.DictReader(handle))
    summaries, invalid = summarize(rows)
    print(f"=== AY 标定汇总：{path} ===")
    if invalid:
        print(f"（跳过 {invalid} 条 INVALID 记录）")
    if not summaries:
        print("还没有有效记录。")
        return True
    for item in summaries:
        print(f"R = {item['radius']:.2f} m")
        for entry in item["entries"]:
            seq = " ".join("P" if v == "PASS" else "F"
                           for v in entry["verdicts"])
            if entry["max_run"] >= 2:
                tag = "两连过"
            elif entry["has_fail"]:
                tag = "无两连过，有失败"
            else:
                tag = "无两连过"
            print(f"  AY {entry['ay']:.2f} : {seq:<12} {tag}")
        if item["last_pass"] is not None:
            line = f"  结论: last_pass = {item['last_pass']:.2f}"
            if item["first_fail"] is not None:
                line += f", first_fail = {item['first_fail']:.2f}"
            print(line)
        elif item["first_fail"] is not None:
            print(f"  结论: 未确定 last_pass（最低失败 AY = "
                  f"{item['first_fail']:.2f}）；先在最低有失败的 AY 补到"
                  "连续两趟 PASS，或降 0.05 找稳定点。")
        else:
            print("  结论: 还没有失败点；继续提高 AY。")
        if item["fail_below"]:
            print(f"  注意: {item['fail_below']} 在 last_pass 以下也有失败，"
                  "复核是否无效趟。")
        print()
    return True


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="AY 标定日志分析与汇总")
    parser.add_argument("log", type=Path, nargs="?",
                        help="nav_*.csv 日志（--summary 时可省略）")
    parser.add_argument("--radius", type=float, default=None,
                        help="测试半径（m），与固件 NAV_TEST_MEDIUM_TURN_RADIUS_M 一致")
    parser.add_argument("--ay", type=float, default=None,
                        help="目标 AY（m/s^2），与固件 NAV_LATERAL_LIMIT_TEST_AY_MPS2 一致")
    parser.add_argument("--lead", type=float, default=2.0, help="直行段长度（m）")
    parser.add_argument("--brake", type=float, default=2.0, help="制动段长度（m）")
    parser.add_argument("--spacing", type=float, default=0.05, help="点距（m）")
    parser.add_argument("--record", type=Path, default=None,
                        help="结果 CSV；单项分析时追加一行，--summary 时作为输入")
    parser.add_argument("--summary", action="store_true",
                        help="只汇总记录 CSV 的 last_pass / first_fail")
    args = parser.parse_args(argv)

    if args.summary:
        record = args.record if args.record is not None else Path("logs/ay_results.csv")
        return 0 if print_summary(record) else 2
    if (args.log is None) or (args.radius is None) or (args.ay is None):
        parser.error("log / --radius / --ay are required unless --summary is used")
    if not args.log.exists():
        print(f"找不到日志: {args.log}", file=sys.stderr)
        return 2
    rows = load_rows(args.log)
    stats = analyse(rows, args.radius, args.ay, args.lead, args.brake,
                    args.spacing)
    print_report(args.log, args.radius, args.ay, stats)
    if args.record is not None:
        append_record(args.record, args.log, args.radius, args.ay, stats)
    return 0 if stats.passed else 1


if __name__ == "__main__":
    raise SystemExit(main())

"""导出：CSV、JSON、STM32 C 数组、与当前固件兼容的 {x,y,surface} 路径表片段。

TrajectoryPoint 单位：x/y 为 m，yaw 为**度**（逆时针为正，0°=发车时车头方向，与
docs/VEHICLE_CONVENTIONS.md 一致），curvature 为 1/m，velocity 为 m/s。
当前固件的 pure_pursuit 只用 x、y 做几何和限速；surface 随点保存但暂未改变
控制行为，yaw/curvature/velocity 也尚未使用。
"""
from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path

import numpy as np

from .pipeline import Plan

HEADER_FIELDS = ("x", "y", "yaw", "curvature", "velocity")


def table(plan: Plan) -> np.ndarray:
    rs = plan.resampled
    return np.column_stack([rs.x, rs.y, rs.yaw_deg, rs.kappa, plan.speed.v])


SURFACE_CODE = {"floor": 0, "grass": 1}


def surface_codes(plan: Plan) -> list[str]:
    """每个点所在的地面类型（按特殊分区判定，不在分区内取整场默认类型）。"""
    from .config import surface_at
    rs = plan.resampled
    return [surface_at(plan.project, float(x), float(y)) for x, y in zip(rs.x, rs.y)]


def fingerprint(plan: Plan) -> str:
    """路径指纹：车端/上位机核对"烧进去的是不是这一份"。"""
    return hashlib.sha1(np.round(table(plan), 5).tobytes()).hexdigest()[:8]


def _check_exportable(plan: Plan, force: bool) -> None:
    if not plan.report.get("pass") and not force:
        raise ValueError("验证未通过（碰撞/拓扑/动力学），拒绝导出；确认风险后可 force=True")


def export_csv(plan: Plan, path: str | Path, force: bool = False) -> None:
    _check_exportable(plan, force)
    rs = plan.resampled
    with open(path, "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["index", "s_m", "x_m", "y_m", "yaw_deg", "curvature_1_m",
                    "velocity_m_s", "after_finish", "surface"])
        surf = surface_codes(plan)
        for i, row in enumerate(table(plan)):
            w.writerow([i, f"{rs.s[i]:.5f}", f"{row[0]:.5f}", f"{row[1]:.5f}",
                        f"{row[2]:.4f}", f"{row[3]:.6f}", f"{row[4]:.5f}",
                        int(i > rs.finish_index), surf[i]])


def export_json(plan: Plan, path: str | Path, force: bool = False) -> None:
    _check_exportable(plan, force)
    rs = plan.resampled
    data = {
        "units": {"x": "m", "y": "m", "yaw": "deg", "curvature": "1/m",
                  "velocity": "m/s"},
        "surface": plan.project.surface,
        "fingerprint": fingerprint(plan),
        "finish_index": rs.finish_index,
        "ds_m": plan.project.planner.ds_m,
        "time_to_finish_s": plan.speed.time_s,
        "project": plan.project.to_dict(),
        "report": plan.report,
        "points": [dict(zip(HEADER_FIELDS, map(float, row)), surface=surf)
                   for row, surf in zip(table(plan), surface_codes(plan))],
    }
    Path(path).write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")


def c_array_text(plan: Plan, name: str = "trajectory") -> tuple[str, str]:
    """返回 (头文件文本, 源文件文本)。数组为 const，放 flash。"""
    rs = plan.resampled
    rows = table(plan)
    n = len(rows)
    guard = f"{name.upper()}_H"
    header = f"""#ifndef {guard}
#define {guard}

/* 由 pathplanning 离线工具生成，请勿手改。重新生成后覆盖本文件即可。
 * 单位：x/y=m，yaw=度（逆时针为正，0=发车时车头方向），curvature=1/m，velocity=m/s。
 * 坐标系：发车点为原点，+X 向前，+Y 向左（docs/VEHICLE_CONVENTIONS.md）。 */

typedef struct
{{
    float x;
    float y;
    float yaw;
    float curvature;
    float velocity;
}} TrajectoryPoint;

#define {name.upper()}_POINT_COUNT {n}U
#define {name.upper()}_FINISH_INDEX {rs.finish_index}U  /* 过线点序号，之后是制动尾段 */
#define {name.upper()}_SPACING_M {plan.project.planner.ds_m:.4f}f
#define {name.upper()}_FINGERPRINT 0x{fingerprint(plan)}UL
#define {name.upper()}_SURFACE "{plan.project.surface}"

extern const TrajectoryPoint {name}_points[{name.upper()}_POINT_COUNT];

/* 每个点的地面类型，与 {name}_points 下标一一对应：0 = 平整地面，1 = 草地。
 * 单独放一个数组是为了不改变 TrajectoryPoint 的结构（现有固件按它的布局读取）。 */
#define {name.upper()}_SURFACE_FLOOR 0U
#define {name.upper()}_SURFACE_GRASS 1U
extern const unsigned char {name}_surface[{name.upper()}_POINT_COUNT];

#endif
"""
    lines = [f'#include "{name}.h"', "",
             f"/* 预计到过线点用时 {plan.speed.time_s:.3f} s；"
             f"过线点序号 {rs.finish_index}；路径长度 {rs.length_to_finish_m:.3f} m */",
             f"const TrajectoryPoint {name}_points[{name.upper()}_POINT_COUNT] =", "{"]
    for row in rows:
        lines.append("    {%.5ff, %.5ff, %.4ff, %.6ff, %.5ff}," % tuple(row))
    lines += ["};", "",
              "/* 每点地面类型：0 = 平整地面，1 = 草地（与上面的数组下标一一对应） */",
              f"const unsigned char {name}_surface[{name.upper()}_POINT_COUNT] =", "{"]
    codes = [SURFACE_CODE[c] for c in surface_codes(plan)]
    for i in range(0, len(codes), 20):
        lines.append("    " + ", ".join(str(c) for c in codes[i:i + 20]) + ",")
    lines += ["};", ""]
    return header, "\n".join(lines)


def export_c(plan: Plan, directory: str | Path, name: str = "trajectory",
             force: bool = False) -> tuple[Path, Path]:
    _check_exportable(plan, force)
    out = Path(directory)
    out.mkdir(parents=True, exist_ok=True)
    header, source = c_array_text(plan, name)
    h_path, c_path = out / f"{name}.h", out / f"{name}.c"
    h_path.write_text(header, encoding="utf-8", newline="\n")
    c_path.write_text(source, encoding="utf-8", newline="\n")
    return h_path, c_path


def nav_path_snippet(plan: Plan, speed_scale: float = 1.0,
                     speed_min_mps: float = 0.0,
                     speed_max_mps: float | None = None) -> str:
    """与固件 app_nav_path.c 的 nav_path_points[] 同格式；上位机的解析器可直接识别。
    只导出到过线点之后的尾段（尾段让车越过发车线，与现有测试路径一致）。

    同时在点表后导出每点速度上限 nav_path_speed_cm_s[]（0.01 m/s），来源是
    规划器的速度剖面；固件 NAV_PATH_SPEED_TABLE_ENABLE=1 时直接读取该表。
    规划器 vehicle 参数（v_max / ay_max / a_acc / a_dec）必须与实车能力一致，
    否则导出的限速会偏保守或偏乐观。"""
    rows = table(plan)
    codes = [SURFACE_CODE[c] for c in surface_codes(plan)]
    lines = ["static const pure_pursuit_point_t nav_path_points[] =", "{"]
    for i, row in enumerate(rows):
        comma = "," if i + 1 < len(rows) else ""
        lines.append("    {%.3ff, %.3ff, %dU}%s" %
                     (row[0], row[1], codes[i], comma))
    lines += ["};", "",
              "/* 每点速度上限，0.01 m/s；与上面的路径点一一对应。"
              "由规划器速度剖面导出，可用 speed_scale/min/max 调整。 */",
              "static const uint16_t nav_path_speed_cm_s[] =", "{"]
    limits = np.asarray(plan.speed.v, dtype=float) * float(speed_scale)
    limits = np.maximum(limits, float(speed_min_mps))
    if speed_max_mps is not None:
        limits = np.minimum(limits, float(speed_max_mps))
    cm = np.clip(np.round(limits * 100.0), 0.0, 65535.0).astype(int)
    for i in range(0, len(cm), 16):
        lines.append("    " + ", ".join("%dU" % v for v in cm[i:i + 16]) + ",")
    lines.append("};")
    return "\n".join(lines) + "\n"


def export_nav_snippet(plan: Plan, path: str | Path, force: bool = False,
                       speed_scale: float = 1.0,
                       speed_min_mps: float = 0.0,
                       speed_max_mps: float | None = None) -> None:
    _check_exportable(plan, force)
    Path(path).write_text(
        nav_path_snippet(plan, speed_scale=speed_scale,
                         speed_min_mps=speed_min_mps,
                         speed_max_mps=speed_max_mps),
        encoding="utf-8", newline="\n")


def parse_c_array(text: str) -> np.ndarray:
    """把导出的 .c 读回 (N,5) 数组，用于回读校验（本机没有 C 编译器时代替编译测试）。"""
    import re
    pattern = re.compile(r"\{\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,"
                         r"\s*(-?[\d.]+)f,\s*(-?[\d.]+)f\}")
    return np.array([[float(v) for v in m] for m in pattern.findall(text)])

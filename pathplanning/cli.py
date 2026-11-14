"""命令行入口。

    python cli.py run  project.json --out out/            规划并导出全部格式 + 图
    python cli.py demo --out out/                          用内置三桶 S 形示例跑一遍
    python cli.py new  project.json                        写出一份可编辑的示例工程文件
验证未通过时默认拒绝导出（--force 可强制，导出内容自负风险）。
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from planner.config import Cone, ConfigError, Project, Track
from planner.export import (export_c, export_csv, export_json, export_nav_snippet,
                            fingerprint)
from planner.pipeline import plan


def demo_project() -> Project:
    cones = [Cone(1.2, 0.0, side="L"), Cone(2.2, 0.0, side="R"),
             Cone(3.2, 0.0, side="L")]
    return Project(track=Track(cones=cones))


def summarize(p) -> str:
    r = p.report
    lines = [f"验证：{'通过' if r['pass'] else '未通过'}",
             f"通行时间（到过线点）：{r['time_s']:.3f} s"
             + (f"（基线 {r['baseline_time_s']:.3f} s）" if r['baseline_time_s'] else ""),
             f"路径长度：{r['path_length_m']:.3f} m，制动尾段：{r['tail_m']:.2f} m",
             f"路径状态：{r['path_status']}，速度状态：{r['speed_status']}",
             f"最大曲率：{r['kappa_max']:.3f} 1/m"]
    if r["collisions"]:
        lines.append(f"碰桶：{r['collisions']}")
    lines += [f"拓扑：{d}" for d in r["topology"]["details"]]
    bad = {k: v for k, v in r["dynamics_violation"].items() if v > 1e-3}
    if bad:
        lines.append(f"动力学违反：{bad}")
    return "\n".join(lines)


def run(project: Project, out: Path, force: bool) -> int:
    out.mkdir(parents=True, exist_ok=True)
    p = plan(project, progress=lambda m: print(" ", m))
    print(summarize(p))
    if not p.report["pass"] and not force:
        print("验证未通过，未导出。可检查参数，或加 --force 强制导出。")
        return 2
    export_csv(p, out / "trajectory.csv", force)
    export_json(p, out / "trajectory.json", force)
    export_c(p, out, "trajectory", force)
    export_nav_snippet(p, out / "nav_path_points.inc", force)
    from viz.plots import make_figure, make_time_figure
    make_figure(p).savefig(out / "analysis.png", dpi=110)
    make_time_figure(p).savefig(out / "time.png", dpi=110)
    print(f"已导出到 {out}（指纹 {fingerprint(p)}）")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("project")
    r.add_argument("--out", default="out")
    r.add_argument("--force", action="store_true")
    d = sub.add_parser("demo")
    d.add_argument("--out", default="out")
    d.add_argument("--force", action="store_true")
    n = sub.add_parser("new")
    n.add_argument("project")
    args = ap.parse_args(argv)
    try:
        if args.cmd == "new":
            demo_project().save(args.project)
            print(f"已写出 {args.project}")
            return 0
        project = demo_project() if args.cmd == "demo" else Project.load(args.project)
        project.validate()
        return run(project, Path(args.out), args.force)
    except ConfigError as exc:
        print(f"配置错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

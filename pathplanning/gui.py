"""图形界面入口（PySide6）。界面代码在 ui/ 包里；规划算法在 planner/，两者互不依赖界面。"""
from __future__ import annotations

if __name__ == "__main__":
    # 规划在独立进程里跑（runner.py，spawn）；子进程会重新导入本文件，
    # 所以界面的导入和启动必须放在这个判断里面。
    from ui.main_window import main
    main()

"""在独立进程里跑规划，供 GUI 使用。

不用线程：实测 Tk 事件循环 + 子线程里调用 scipy/HiGHS 会触发 access violation（Windows、
Python 3.14）。独立进程既不卡界面，规划崩溃也不会带走界面。
"""
from __future__ import annotations

import multiprocessing as mp
import queue


def _worker(project, out) -> None:
    from planner.pipeline import plan
    try:
        result = plan(project, progress=lambda m: out.put(("msg", m)))
        out.put(("done", result))
    except Exception as exc:  # 任何错误都回传给界面，不让进程悄悄死掉
        out.put(("error", f"{type(exc).__name__}: {exc}"))


class PlanJob:
    """一次后台规划。poll() 不阻塞，返回 [(kind, payload), ...]。"""

    def __init__(self, project):
        ctx = mp.get_context("spawn")
        self._queue = ctx.Queue()
        self._proc = ctx.Process(target=_worker, args=(project, self._queue), daemon=True)
        self._proc.start()
        self._finished = False

    def poll(self) -> list:
        events = []
        try:
            while True:
                events.append(self._queue.get_nowait())
        except queue.Empty:
            pass
        if any(kind in ("done", "error") for kind, _ in events):
            self._finished = True
        elif not self._finished and not self._proc.is_alive():
            # 进程已退出但没有结果：崩溃。再取一次，避免漏掉刚好写入的结果
            try:
                while True:
                    events.append(self._queue.get_nowait())
            except queue.Empty:
                pass
            if not any(kind in ("done", "error") for kind, _ in events):
                events.append(("error", f"规划进程异常退出（退出码 {self._proc.exitcode}）"))
            self._finished = True
        return events

    @property
    def finished(self) -> bool:
        return self._finished

    def cancel(self) -> None:
        if self._proc.is_alive():
            self._proc.terminate()
        self._finished = True

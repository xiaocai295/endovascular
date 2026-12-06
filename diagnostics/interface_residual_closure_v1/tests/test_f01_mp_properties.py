"""F01：SimulationMP 属性读取失败语义（真实子进程 + 真实队列）。

覆盖：
- 第 1/2/3 个属性读取阶段分别超时（worker 存活但不回复）；
- 第 1/2/3 个属性读取阶段分别 worker 异常退出；
- 结果队列失效注入（不启动进程）；
- 失败后禁止访问失效队列、禁止部分提交、全部属性置 None；
- 原始异常原因保留（_error_reason / _error_detail），不出现 AttributeError；
- close() 幂等且不遗留子进程；
- 全部成功时统一提交。

worker 是真实 OS 子进程（multiprocessing.Process），完全不依赖 SOFA。
"""
from __future__ import annotations

import multiprocessing as mp
import os
import queue
import sys
import time
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench", ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from _harness import Recorder  # noqa: E402

from eve.intervention.simulation.simulationmp import SimulationMP  # noqa: E402

PROPERTIES = ("dof_positions", "inserted_lengths", "rotations")
VALUES = {
    "dof_positions": [[0.11, 0.22, 0.33]],
    "inserted_lengths": [0.12, 0.0],
    "rotations": [4.0, 1.7],
}


class _FakeSimulation:
    def get_config_dict(self):
        return {}


class _RecordingQueue:
    """只记录 put 的假队列：用于精确断言失败后不再访问队列。"""

    def __init__(self):
        self.puts = []
        self.closed = False

    def put(self, item):
        self.puts.append(item)

    def get_nowait(self):
        raise queue.Empty

    def close(self):
        self.closed = True


def _fake_worker(task_queue, result_queue, shutdown_event, scenario):
    """真实子进程 worker：只实现本测试用到的 RPC。"""
    # 父进程可能先关闭队列；不要在解释器退出时 join feeder 线程，
    # 否则日志里会出现与测试目标无关的 BrokenPipeError 噪声。
    task_queue.cancel_join_thread()
    result_queue.cancel_join_thread()
    while True:
        if shutdown_event.is_set():
            return
        try:
            task = task_queue.get(timeout=0.05)
        except queue.Empty:
            continue
        name = task[0]
        if name in ("step", "reset", "reset_devices"):
            result_queue.put(None)
            continue
        if name in VALUES:
            if scenario == f"hang_{name}":
                # 存活但不回复：父进程必须靠 step_timeout 判定失败。
                while not shutdown_event.is_set():
                    time.sleep(0.02)
                return
            if scenario == f"crash_{name}":
                os._exit(7)
            result_queue.put(VALUES[name])
            continue
        result_queue.put(None)


def _start(sim, scenario):
    sim._shutdown_event = mp.Event()
    sim._task_queue = mp.Queue()
    sim._result_queue = mp.Queue()
    proc = mp.Process(target=_fake_worker,
                      args=(sim._task_queue, sim._result_queue,
                            sim._shutdown_event, scenario),
                      daemon=True)
    proc.start()
    sim._sofa_process = proc


def _preseed(sim):
    sim._dof_positions = np.full((1, 3), 9.9)
    sim._inserted_lengths = [9.9, 9.9]
    sim._rotations = [9.9, 9.9]


def _assert_failed_state(sim, expect_queue_released=True):
    problems = []
    if not sim.simulation_error:
        problems.append("simulation_error=False")
    if sim._dof_positions is not None:
        problems.append("dof_positions_not_none")
    if sim._inserted_lengths is not None:
        problems.append("inserted_lengths_not_none")
    if sim._rotations is not None:
        problems.append("rotations_not_none")
    if expect_queue_released and sim._task_queue is not None:
        problems.append("task_queue_not_released")
    if expect_queue_released and sim._result_queue is not None:
        problems.append("result_queue_not_released")
    if expect_queue_released and sim._sofa_process is not None:
        problems.append("sofa_process_not_released")
    if not str(sim._error_reason or "").startswith("mp_worker_failure:"):
        problems.append(f"bad_reason={sim._error_reason!r}")
    if not sim._error_detail:
        problems.append("missing_error_detail")
    return problems


def run_timeout_stage(rec, stage):
    sim = SimulationMP(simulation=_FakeSimulation(), step_timeout=0.25)
    _start(sim, f"hang_{stage}")
    _preseed(sim)
    escaped = None
    try:
        sim.step(np.zeros((2, 2)), 0.132)
    except Exception as exc:  # noqa: BLE001
        escaped = f"{type(exc).__name__}: {exc}"
    problems = _assert_failed_state(sim)
    if escaped:
        problems.append(f"escaped_exception={escaped}")
    # 二次 step 不得再访问失效队列/旧状态
    try:
        sim.step(np.zeros((2, 2)), 0.132)
        second_ok = not sim.simulation_error or sim._dof_positions is None
    except Exception as exc:  # noqa: BLE001
        second_ok = False
        problems.append(f"second_step_raised={type(exc).__name__}: {exc}")
    else:
        if not second_ok:
            problems.append("second_step_reused_state")
    alive = sim._sofa_process is not None
    sim.close()
    sim.close()
    if sim._sofa_process is not None:
        problems.append("close_left_process")
    rec.check(f"F01-timeout-{stage}", f"属性阶段 {stage} 超时立即中止",
              not problems, "; ".join(problems),
              {"stage": stage, "escaped": escaped, "child_alive_after": alive})


def run_crash_stage(rec, stage):
    sim = SimulationMP(simulation=_FakeSimulation(), step_timeout=1.0)
    _start(sim, f"crash_{stage}")
    _preseed(sim)
    escaped = None
    try:
        sim.step(np.zeros((2, 2)), 0.132)
    except Exception as exc:  # noqa: BLE001
        escaped = f"{type(exc).__name__}: {exc}"
    problems = _assert_failed_state(sim)
    if escaped:
        problems.append(f"escaped_exception={escaped}")
    reason = str(sim._error_reason or "")
    allowed = ("mp_worker_failure:Empty", "mp_worker_failure:EOFError",
               "mp_worker_failure:OSError", "mp_worker_failure:BrokenPipeError")
    if reason not in allowed:
        problems.append(f"unexpected_reason={reason!r}")
    sim.close()
    sim.close()
    if sim._sofa_process is not None:
        problems.append("close_left_process")
    rec.check(f"F01-crash-{stage}", f"属性阶段 {stage} worker 异常退出",
              not problems, "; ".join(problems),
              {"stage": stage, "reason": reason, "detail": sim._error_detail})


def run_queue_injection(rec):
    sim = SimulationMP(simulation=_FakeSimulation(), step_timeout=0.2)
    sim._task_queue = _RecordingQueue()
    sim._result_queue = None  # 注入：结果队列已失效
    _preseed(sim)
    escaped = None
    try:
        sim._update_properties()
    except Exception as exc:  # noqa: BLE001
        escaped = f"{type(exc).__name__}: {exc}"
    problems = _assert_failed_state(sim, expect_queue_released=False)
    if escaped:
        problems.append(f"escaped_exception={escaped}")
    if sim._error_reason != "mp_worker_failure:QueueUnavailable":
        problems.append(f"unexpected_reason={sim._error_reason!r}")
    puts = list(sim._task_queue.puts)
    if len(puts) != 1 or puts[0][0] != "dof_positions":
        problems.append(f"unexpected_puts={puts}")
    sim._task_queue.close()
    sim._task_queue = None
    rec.check("F01-queue-unavailable", "结果队列失效后立即中止且不再 put",
              not problems, "; ".join(problems),
              {"escaped": escaped, "puts": [p[0] for p in puts]})


def run_success(rec):
    sim = SimulationMP(simulation=_FakeSimulation(), step_timeout=2.0)
    _start(sim, "ok")
    escaped = None
    try:
        sim.step(np.zeros((2, 2)), 0.132)
    except Exception as exc:  # noqa: BLE001
        escaped = f"{type(exc).__name__}: {exc}"
    problems = []
    if escaped:
        problems.append(f"escaped_exception={escaped}")
    if sim.simulation_error:
        problems.append(f"simulation_error={sim._error_reason}")
    if sim._dof_positions is None or np.asarray(sim._dof_positions).shape != (1, 3):
        problems.append("dof_positions_not_committed")
    if list(sim._inserted_lengths or []) != VALUES["inserted_lengths"]:
        problems.append("inserted_lengths_not_committed")
    if list(sim._rotations or []) != VALUES["rotations"]:
        problems.append("rotations_not_committed")
    proc = sim._sofa_process
    pid = None if proc is None else proc.pid
    sim.close()
    sim.close()
    live_pids = {p.pid for p in mp.active_children()}
    if sim._sofa_process is not None or sim._task_queue is not None:
        problems.append("close_not_idempotent")
    if pid is not None and pid in live_pids:
        problems.append("child_still_alive_after_close")
    rec.check("F01-success-commit", "三属性全部成功后才统一提交",
              not problems, "; ".join(problems))


def main() -> int:
    rec = Recorder("f01_mp_properties")
    try:
        for stage in PROPERTIES:
            run_timeout_stage(rec, stage)
        for stage in PROPERTIES:
            run_crash_stage(rec, stage)
        run_queue_injection(rec)
        run_success(rec)
    except Exception:  # noqa: BLE001
        rec.check("F01-harness", "测试脚本自身未崩溃", False,
                  traceback.format_exc()[-2000:])
    return rec.finish()


if __name__ == "__main__":
    raise SystemExit(main())

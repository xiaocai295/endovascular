from typing import Any, Dict, List, Optional, Tuple
import logging
import queue
import multiprocessing as mp
import numpy as np
from ..device import Device
from .simulation import Simulation


def run(
    simu_dict: Dict,
    task_queue: queue.Queue,
    results_queue: queue.Queue,
    shutdown_event,
):
    simulation = Simulation.from_config_dict(simu_dict)
    while not shutdown_event.is_set():
        try:
            task = task_queue.get(timeout=0.1)
        except queue.Empty:
            continue
        task_name = task[0]
        args = task[1]
        kwargs = task[2]
        attribute = getattr(simulation, task_name)
        if callable(attribute):
            results = attribute(*args, **kwargs)
        else:
            results = attribute

        results_queue.put(results)

    simulation.close()
    while True:
        try:
            results_queue.get(timeout=0.1)
        except queue.Empty:
            results_queue.close()
            break
    while True:
        try:
            task_queue.get(timeout=0.1)
        except queue.Empty:
            task_queue.close()
            break


class SimulationMP(Simulation):
    # pylint: disable=super-init-not-called
    def __init__(
        self,
        simulation: Simulation,
        step_timeout: float = 2,
        restart_n_resets: int = 200,
    ) -> None:
        self.logger = logging.getLogger(self.__module__)

        self.simulation = simulation
        self.step_timeout = step_timeout
        self.restart_n_resets = restart_n_resets

        self._reset_count = 0

        self._closed = False  # close() 后禁止 step/reset，避免静默重开或空转

        self.simulation_error = False
        self._error_reason: Optional[str] = None
        # 原始异常消息（不与 _error_reason 的既有格式混用）
        self._error_detail: Optional[str] = None

        self._sofa_process: mp.Process = None
        self._task_queue: mp.Queue = None
        self._result_queue: mp.Queue = None
        self._shutdown_event: mp.Event = None
        self._last_dof_positions = np.array([[0.0, 0.0, 0.0]])
        self._last_inserted_lengths = None
        self._last_rotations = None

        self._insertion_point = np.empty(())
        self._insertion_direction = np.empty(())
        self._mesh_path: str = None
        self._dof_positions = None
        self._inserted_lengths = None
        self._rotations = None

    @property
    def dof_positions(self) -> np.ndarray:
        return self._dof_positions

    @property
    def inserted_lengths(self) -> List[float]:
        return self._inserted_lengths

    @property
    def rotations(self) -> List[float]:
        return self._rotations

    def close(self):
        """幂等关闭；关闭后任何 step/reset 都必须显式失败，而不是静默空转。"""
        if self._closed:
            return
        self._closed = True
        self._close_sofa_process()

    def step(self, action: np.ndarray, duration):
        if self._closed:
            raise RuntimeError("SimulationMP.step called after close()")
        # 超时/worker 死亡后禁止继续用旧状态“假装”推进：直接置错并让属性变 None。
        if self.simulation_error:
            return
        if self._task_queue is not None:
            self._task_queue.put(["step", [action, duration], {}])
            self._get_result(timeout=self.step_timeout)
        self._update_properties()

    def reset_devices(self):
        if self._closed:
            raise RuntimeError("SimulationMP.reset_devices called after close()")
        if self.simulation_error:
            return
        if self._task_queue is not None:
            self._task_queue.put(["reset_devices", [], {}])
            self._get_result(timeout=self.step_timeout)
        self._update_properties()

    def reset(
        self,
        insertion_point,
        insertion_direction,
        mesh_path,
        devices: List[Device],
        coords_high: Optional[Tuple[float, float, float]] = None,
        coords_low: Optional[Tuple[float, float, float]] = None,
        vessel_visual_path: Optional[str] = None,
        seed: int = None,
    ):
        if self._closed:
            raise RuntimeError("SimulationMP.reset called after close()")
        if self._sofa_process is None:
            self._new_sofa_process()
        elif self._reset_count > 0 and self._reset_count % self.restart_n_resets == 0:
            self._close_sofa_process()
            self._new_sofa_process()

        # 每个 episode 都必须向 worker 下发 reset：器械的滚转/插入量/DOF 形变
        # 不能跨 episode 复用。几何不变时 worker 内部只重置器械状态，不重建场景。
        self.simulation_error = False
        self._error_reason = None
        self._error_detail = None
        if self._task_queue is None:
            raise RuntimeError(
                "SimulationMP.reset: task queue 不可用（worker 未启动或已失效）")
        self._task_queue.put(
            [
                "reset",
                [
                    insertion_point,
                    insertion_direction,
                    mesh_path,
                    devices,
                    coords_high,
                    coords_low,
                    vessel_visual_path,
                    seed,
                ],
                {},
            ]
        )

        self._get_result(timeout=60)
        if not self.simulation_error:
            self._insertion_point = insertion_point
            self._insertion_direction = insertion_direction
            self._mesh_path = mesh_path
        self._reset_count += 1
        self._update_properties()

    def get_current_state(self) -> Dict[str, Any]:
        state = {
            "dof_positions": self._dof_positions,
            "inserted_lengths": self._inserted_lengths,
            "rotations": self._rotations,
        }
        return state

    def set_state(self, state: Dict[str, Any]) -> None:
        self._dof_positions = state["dof_positions"]
        self._inserted_lengths = state["inserted_lengths"]
        self._rotations = state["rotations"]

    def add_interim_targets(self, positions: List[Tuple[float, float, float]]):
        raise RuntimeError("This Class can't be used with visualization stuff")

    def remove_interim_target(self, interim_target):
        raise RuntimeError("This Class can't be used with visualization stuff")

    def _update_properties(self) -> None:
        """读取三个物理属性；任一 RPC 失败立即中止并整批作废。

        历史缺陷：第一次读取失败后 ``_kill_sofa_process()`` 已把
        ``_task_queue`` 置为 None，旧实现仍继续 ``self._task_queue.put(...)``，
        于是抛 ``AttributeError`` 把真正的超时/worker 死亡原因掩盖掉。

        现语义：
        - 三个属性先收集到局部变量，全部成功后才统一提交；
        - 任意一次失败立即 ``_invalidate_properties()`` 并返回，不再访问
          已失效的队列，也不会留下"部分新 + 部分旧"的混合状态。
        """
        if self._task_queue is None or self.simulation_error:
            self._invalidate_properties()
            return

        pending: Dict[str, Any] = {}
        for name in ("dof_positions", "inserted_lengths", "rotations"):
            self._task_queue.put([name, (), {}])
            value = self._get_result(timeout=self.step_timeout,
                                     default_value=None)
            if self.simulation_error:
                # 队列/worker 已失效：禁止继续 put，也不提交部分结果。
                self._invalidate_properties()
                return
            pending[name] = value

        self._dof_positions = pending["dof_positions"]
        self._inserted_lengths = pending["inserted_lengths"]
        self._rotations = pending["rotations"]

    def _invalidate_properties(self) -> None:
        """出错后不得再暴露“看起来正常”的旧状态。"""
        self._dof_positions = None
        self._inserted_lengths = None
        self._rotations = None

    def _new_sofa_process(self):
        simu_dict = self.simulation.get_config_dict()
        self.logger.debug("Starting new sofa process")
        self._shutdown_event = mp.Event()
        self._task_queue = mp.Queue()
        self._result_queue = mp.Queue()
        self._sofa_process = mp.Process(
            target=run,
            args=[
                simu_dict,
                self._task_queue,
                self._result_queue,
                self._shutdown_event,
            ],
        )
        self._sofa_process.start()
        self._reset_count = 0
        self._insertion_point = np.empty(())
        self._insertion_direction = np.empty(())
        self._mesh_path = None

    def _get_result(self, timeout: float, default_value: Any = -1):
        if self._result_queue is None:
            # worker 已被清理：不能继续等一个不存在的队列，也不能把它当成
            # "没有新结果"而静默复用旧值。
            self.logger.warning(
                "Result queue unavailable; simulation marked as failed")
            self.simulation_error = True
            if self._error_reason is None:
                self._error_reason = "mp_worker_failure:QueueUnavailable"
                self._error_detail = "QueueUnavailable: result queue is None"
            return default_value
        try:
            return self._result_queue.get(timeout=timeout)
        except (queue.Empty, EOFError, OSError) as exc:
            self.logger.warning(
                "Killing sofa because of timeout/worker failure when getting results: %s",
                exc,
            )
            # 先记录原始故障，再清理进程：清理过程中的任何二次异常都不允许
            # 覆盖或替换真正的超时/worker 死亡原因。
            self.simulation_error = True
            self._error_reason = f"mp_worker_failure:{type(exc).__name__}"
            self._error_detail = f"{type(exc).__name__}: {exc}"
            try:
                self._kill_sofa_process()
            except Exception as kill_exc:  # noqa: BLE001
                self.logger.warning(
                    "Ignoring secondary failure while killing sofa worker: %s",
                    kill_exc)
            return default_value

    def _kill_sofa_process(self):
        if self._shutdown_event is not None:
            try:
                self._shutdown_event.set()
            except Exception:  # noqa: BLE001
                self.logger.warning("Failed to set shutdown event", exc_info=True)
        proc = self._sofa_process
        if proc is not None:
            try:
                proc.kill()
                proc.join(timeout=10)
            except Exception:  # noqa: BLE001
                self.logger.warning("Failed to kill sofa worker",
                                    exc_info=True)
        self._cleanup_sofa_process()

    def _close_sofa_process(self):
        if self._sofa_process is None:
            self._cleanup_sofa_process()
            return
        if self._shutdown_event is not None:
            try:
                self._shutdown_event.set()
            except Exception:  # noqa: BLE001
                self.logger.warning("Failed to set shutdown event", exc_info=True)
        proc = self._sofa_process
        proc.join(5)
        if proc.exitcode is None:
            proc.kill()
            proc.join()
        self._cleanup_sofa_process()

    def _cleanup_sofa_process(self):
        """幂等清理；任何一步失败都不影响其余资源的释放。"""
        proc = self._sofa_process
        if proc is not None:
            try:
                proc.close()
            except Exception:  # noqa: BLE001
                self.logger.warning("Failed to close sofa process handle",
                                    exc_info=True)
            self._sofa_process = None
        for attr in ("_task_queue", "_result_queue"):
            q = getattr(self, attr, None)
            if q is not None:
                try:
                    q.close()
                except Exception:  # noqa: BLE001
                    self.logger.warning("Failed to close %s", attr, exc_info=True)
                setattr(self, attr, None)
        self._shutdown_event = None

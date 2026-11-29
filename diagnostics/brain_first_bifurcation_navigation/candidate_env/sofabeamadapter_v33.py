"""v3.3：简化研究基线用的半径感知 SofaBeamAdapter（候选环境，不进入生产）。

v3.4（本轮最小修复，不改任何物理参数）：
1. 任何 `animate` / 映射 / 安全函数 / reset 中途异常都会保持失败锁存并抛出，
   不存在“异常后仍可继续 step()”的状态；
2. 每个子步缓存全部梁的 Bezier 控制点（`InstrumentKinematics.begin_substep`），
   纯记忆化，不改变任何安全判定；
3. 安全检查改用严格局部弧长余量与跨器械分段（见 `vessel_safety_v2.py`）。

基线：diagnostics/brain_navigation_physical_baseline/candidate_env/sofabeamadapter_v32.py
本版只做外部审查要求的最小修复（不改动 SOFA/BeamAdapter 共享安装、不改物理参数）：

1. 器械尖端不再由碰撞点映射 ID 推断：用真实材料坐标 + WireBeamInterpolation
   Data 的 Bezier 复算每台器械各自的尖端位置/切向（instrument_kinematics.py），
   因此导丝领先导管时导管尖端不会变成 NaN；
2. 安全检查升级为 VesselSafetyV2：离散球 + 相邻点实际空间间距 + 连续梁
   （Bezier 控制点给出弦偏差上界）细分包络；跨导管覆盖边界按真实材料坐标
   分段取半径；
3. 空活动点、映射缺失、内外不可判定显式失败；零插入单独定义为合法状态；
4. 失败锁存后的 reset 只有“新的初始化 + 初始安全检查确实通过”才能解锁；
5. 非活动球审计全量执行，无法检查即失败（不再 >64 唯一位置就默认通过）；
6. 保留全部真实安全检查，不存在任何直接修改尖端位置/速度/姿态的虚拟导航。

v3.2 已有的硬化（继续保留）：
- 读不到真实 listRadius 就停止，不回退 Python 重建值；
- updateOk 缺失/为空/不可读/False 都停止；
- 半径/材料坐标/归属/活动点长度不一致即停止；
- 半径必须与真实材料坐标一致（>1e-6 mm 停止）；
- 安全停止锁存，`step()` 入口直接返回；
- NaN/Inf 不自动 reset，锁存 + 抛异常；
- reset 后先 animate 一次取得真实半径映射并做初始安全检查；
- 不存在 set_tip_guide / _apply_tip_guide。
"""
from copy import deepcopy
import importlib
import math
import os
import time
from typing import Dict, List, Optional, Tuple
import logging
import numpy as np

from eve.intervention.simulation.simulation import Simulation
from eve.intervention.device import Device

# 本地诊断插件（只读导出 BeamAdapter 实际映射状态 + 真实半径写入）
_CPP_DIR = os.path.dirname(os.path.abspath(__file__))
os.environ["SOFA_PLUGIN_PATH"] = (
    _CPP_DIR + os.pathsep + os.environ.get("SOFA_PLUGIN_PATH", "")
)

try:
    from collision_radius import (
        compute_collision_distribution,
        envelope_radius_from_material,
        profile_from_device,
    )
    from instrument_kinematics import InstrumentKinematics
except ImportError:  # 作为包导入时
    from .collision_radius import (
        compute_collision_distribution,
        envelope_radius_from_material,
        profile_from_device,
    )
    from .instrument_kinematics import InstrumentKinematics

RADIUS_MISMATCH_TOL_MM = 1e-6


class SofaBeamAdapter(Simulation):
    def __init__(
        self,
        friction: float = 0.1,
        dt_simulation: float = 0.003,
        lmd_contact: float = 0.02,
        lmd_alarm: float = 0.8,
        lcp_build: bool = True,
        lcp_max_iterations: int = 3000,
        vessel_both_side: bool = False,
        radius_profiles=None,
        safety_fn=None,
        safety_tol: float = 0.02,
        record_substeps: bool = False,
        allow_no_safety: bool = False,
    ) -> None:
        self.logger = logging.getLogger(self.__module__)

        self.friction = friction
        self.dt_simulation = dt_simulation
        self.lmd_contact = lmd_contact
        self.lmd_alarm = lmd_alarm
        self.lcp_build = lcp_build
        self.lcp_max_iterations = lcp_max_iterations
        self.vessel_both_side = vessel_both_side

        self.root = None
        self.camera = None
        self.target_node = None
        self.interim_target_node = None
        self.interim_targets = []
        self.simulation_error = False

        self.init_visual_nodes = False
        self.display_size = (1, 1)
        self.target_size = 1
        self.interim_target_size = 1

        self._vessel_object = None
        self._guide_object = None
        self._guide_mesh_path = None
        self._guide_contact_listener = None
        self._guide_line_sphere_listener = None
        self._instruments_combined = None

        self._sofa = None
        self._sofa_runtime = None

        self._insertion_point = np.empty(())
        self._insertion_direction = np.empty(())
        self._mesh_path: str = None
        self._reset_add_visual: bool = None
        self._display_size = None
        self._coords_high = np.empty(())
        self._coords_low = np.empty(())
        self._target_size = None
        self._vessel_visual_path: str = None
        self._rng = np.random.default_rng()
        self._dof_positions = None
        self._inserted_lengths = None
        self._rotations = None

        # ---- 半径感知碰撞 ----
        self._radius_profiles = []
        self._sphere_model = None
        self._num_collis_points = 0
        self._last_radii = None
        self._last_distribution = None
        self._vessel_line_sphere_listener = None
        self._vessel_line_line_listener = None

        # ---- 实时计时 / 实际映射导出 / 安全 ----
        self._provided_profiles = radius_profiles
        if safety_fn is None and not allow_no_safety:
            raise ValueError(
                "SofaBeamAdapter: safety_fn is required in production; "
                "pass allow_no_safety=True only for non-physical diagnostics."
            )
        self._safety_fn = safety_fn
        self._allow_no_safety = bool(allow_no_safety)
        self._safety_tol = float(safety_tol)
        self._record_substeps = bool(record_substeps)
        self._substep_index = 0
        self._last_xtips_live = None
        self._actual_mapping = None
        self._mapping_snapshots = []
        self._safety_trace = []
        self._safety_stopped = False
        self._safety_info = None
        self._safety_failure = None
        self._prev_substep_snapshot = None
        self._initial_safety_info = None
        self._mapping_consistency = {}

        # ---- 器械尖端重建（真实材料坐标 + BeamInterpolation）----
        self._kinematics: Optional[InstrumentKinematics] = None
        self._last_tip_states: List[Dict] = []
        self._last_tip_error: Optional[str] = None
        # ---- 局部梁异常诊断（只保存最小必要证据，不参与安全判定）----
        self._anomaly_beams: List[Dict] = []
        self._pending_anomaly: Optional[Dict] = None
        self._anomaly_stretch_threshold = 8.0
        self._prev_sub_tip = None
        self._cur_action = None

        self.timing = {
            "animate_s": 0.0,
            "python_distribution_s": 0.0,
            "safety_s": 0.0,
            "safety_sphere_s": 0.0,
            "safety_capsule_s": 0.0,
            "safety_inactive_s": 0.0,
            "tip_reconstruct_s": 0.0,
            "n_substeps": 0,
        }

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
        self._unload_simulation()

    def _unload_simulation(self):
        if self.root is not None:
            self._sofa.Simulation.unload(self.root)

    # ------------------------------------------------------------------ step
    def step(self, action: np.ndarray, duration: float):
        """推进一个环境步。

        安全锁存后本方法立即返回，不做任何 animate —— 这是硬约束。
        """
        if self._safety_stopped:
            return
        if self._instruments_combined is None:
            self._latch({"ok": False, "reason": "scene_not_initialised",
                         "min_surface_gap": float("nan")})
            raise RuntimeError("SofaBeamAdapter.step 在场景未初始化时被调用")
        action = np.asarray(action, dtype=float)
        n_dev = len(self._radius_profiles)
        if action.ndim != 2 or action.shape[0] != n_dev or action.shape[1] != 2:
            self._latch({"ok": False, "reason": "bad_action_shape",
                         "min_surface_gap": float("nan")})
            raise RuntimeError(f"action 形状非法: {action.shape}, 器械数 {n_dev}")
        if not np.all(np.isfinite(action)):
            self._latch({"ok": False, "reason": "nan_inf_action",
                         "min_surface_gap": float("nan")})
            raise RuntimeError("action 含 NaN/Inf，已安全停止")

        n_steps = int(duration / self.dt_simulation)
        for _ in range(n_steps):
            inserted_lengths = np.asarray(
                self._instruments_combined.m_ircontroller.xtip.value, dtype=float)
            if len(inserted_lengths) > 1:
                max_id = np.argmax(inserted_lengths)
                new_length = inserted_lengths + action[:, 0] * self.dt_simulation
                new_max_id = np.argmax(new_length)
                if max_id != new_max_id:
                    if abs(action[max_id, 0]) > abs(action[new_max_id, 0]):
                        action[new_max_id, 0] = 0.0
                    else:
                        action[max_id, 0] = 0.0
            self._cur_action = np.array(action, float, copy=True)
            x_tip = self._instruments_combined.m_ircontroller.xtip
            tip_rot = self._instruments_combined.m_ircontroller.rotationInstrument
            for i in range(action.shape[0]):
                x_tip[i] += float(action[i][0] * self.dt_simulation)
                tip_rot[i] += float(action[i][1] * self.dt_simulation)
            self._instruments_combined.m_ircontroller.xtip = x_tip
            self._instruments_combined.m_ircontroller.rotationInstrument = tip_rot
            # 半径必须在本次碰撞检测前更新：C++ 在 AnimateBegin 写入真实半径；
            # 这里只重建 Python 诊断分布，用于逐点一致性核对。
            try:
                t0 = time.perf_counter()
                self._compute_python_distribution()
                self.timing["python_distribution_s"] += time.perf_counter() - t0
                t0 = time.perf_counter()
                self._sofa.Simulation.animate(self.root, self.dt_simulation)
                self.timing["animate_s"] += time.perf_counter() - t0
                self.timing["n_substeps"] += 1
                self._after_substep()
            except Exception as exc:
                # 任何 animate / 映射 / 安全检查异常都必须保持失败锁存，
                # 不允许调用方在异常后继续 step()。
                self._latch({
                    "ok": False,
                    "reason": f"substep_exception: {type(exc).__name__}: {exc}",
                    "min_surface_gap": float("nan"),
                })
                raise
            if self._safety_stopped:
                break
        self._update_properties()

    # --------------------------------------------------------------- 初始状态
    def _initial_xtip_rotations(self, n_devices: int):
        """器械初始状态的唯一定义：首次建场景/episode reset 共用。"""
        xtip = np.zeros(n_devices, dtype=float)
        if n_devices:
            # 与历史首次建场景一致：导丝初始插入 0.1mm，其余器械 0。
            xtip[0] = 0.1
        rotations = np.array(
            [self._rng.random() * math.pi * 2 for _ in range(n_devices)],
            dtype=float,
        )
        return xtip, rotations

    def _apply_initial_device_state(self) -> None:
        ctrl = self._instruments_combined.m_ircontroller
        n_devices = len(ctrl.xtip.value)
        xtip, rotations = self._initial_xtip_rotations(n_devices)
        ctrl.xtip.value = xtip.tolist()
        ctrl.rotationInstrument.value = rotations.tolist()
        ctrl.indexFirstNode.value = 0

    def reset_devices(self):
        """重置器械后必须重新通过“真实半径映射 + 初始安全检查”才能使用。"""
        try:
            self._apply_initial_device_state()
            self._sofa.Simulation.reset(self.root)
            self._update_properties()
            self._prime_mapping_and_initial_check()
        except Exception as exc:
            self._safety_stopped = True
            self._safety_info = {
                "ok": False,
                "reason": f"reset_devices_exception: {type(exc).__name__}: {exc}",
                "min_surface_gap": float("nan"),
            }
            if not self._safety_trace or self._safety_trace[-1].get("reason") != self._safety_info["reason"]:
                self._safety_trace.append(self._safety_info)
            raise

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
        guide_mesh_path: Optional[str] = None,
    ):
        """任何初始化中途异常都必须保持失败锁存。

        只有下一次 reset 完整执行并通过初始安全检查，才会解除锁存。
        """
        try:
            self._reset_impl(
                insertion_point, insertion_direction, mesh_path, devices,
                coords_high=coords_high, coords_low=coords_low,
                vessel_visual_path=vessel_visual_path, seed=seed,
                guide_mesh_path=guide_mesh_path)
        except Exception as exc:
            self._safety_stopped = True
            self._safety_info = {
                "ok": False,
                "reason": f"reset_exception: {type(exc).__name__}: {exc}",
                "min_surface_gap": float("nan"),
            }
            if not self._safety_trace or self._safety_trace[-1].get("reason") != self._safety_info["reason"]:
                self._safety_trace.append(self._safety_info)
            self._safety_failure = self._safety_failure or {
                "before": self._prev_substep_snapshot, "after": None,
                "info": self._safety_info}
            raise

    def _reset_impl(
        self,
        insertion_point,
        insertion_direction,
        mesh_path,
        devices: List[Device],
        coords_high: Optional[Tuple[float, float, float]] = None,
        coords_low: Optional[Tuple[float, float, float]] = None,
        vessel_visual_path: Optional[str] = None,
        seed: int = None,
        guide_mesh_path: Optional[str] = None,
    ):
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        if self._sofa is None:
            self._sofa = importlib.import_module("Sofa")
        if self._sofa_runtime is None:
            self._sofa_runtime = importlib.import_module("SofaRuntime")

        if (
            self.root is None
            or np.any(insertion_point != self._insertion_point)
            or np.any(insertion_direction != self._insertion_direction)
            or mesh_path != self._mesh_path
            or guide_mesh_path != self._guide_mesh_path
            or vessel_visual_path != self._vessel_visual_path
            or np.any(coords_high != self._coords_high)
            or np.any(coords_low != self._coords_low)
        ):
            if self.root is None:
                self.root = self._sofa.Core.Node()
            else:
                self._unload_simulation()

            self.root.gravity = [0.0, 0.0, 0.0]
            self.root.dt = self.dt_simulation
            self._load_plugins()
            self._basic_setup(self.friction)
            self._vessel_object = self._add_vessel_tree(
                mesh_path=mesh_path, name="vesselTree")
            self._guide_object = None
            if guide_mesh_path is not None:
                self._guide_object = self._add_vessel_tree(
                    mesh_path=guide_mesh_path, name="guideTree")
            self._add_devices(
                devices=devices,
                insertion_point=insertion_point,
                insertion_direction=insertion_direction,
            )
            if self.init_visual_nodes:
                self._add_visual(
                    self.display_size,
                    coords_low,
                    coords_high,
                    self.target_size,
                    self.interim_target_size,
                    devices=devices,
                    vessel_visual_path=vessel_visual_path,
                )

            self._sofa.Simulation.init(self.root)
            self._insertion_point = insertion_point
            self._insertion_direction = insertion_direction
            self._mesh_path = mesh_path
            self._guide_mesh_path = guide_mesh_path
            self._coords_high = coords_high
            self._coords_low = coords_low
            self._vessel_visual_path = vessel_visual_path
            self.simulation_error = False
            self.logger.debug("Sofa Initialized")
        else:
            # 几何不变也必须重置器械：仅重播种 RNG 不等于重新初始化器械状态。
            self._apply_initial_device_state()
            self._sofa.Simulation.reset(self.root)
            self.simulation_error = False
        self._update_properties()
        # 触发真实的 C++ 半径映射，做初始安全检查，全部通过后才解除锁存。
        self._prime_mapping_and_initial_check()

    def _prime_mapping_and_initial_check(self) -> None:
        """reset 后取得真实半径映射并做初始安全检查。

        修复点（v3.3）：旧实现在锁存状态下先检查 `_safety_stopped`，导致任何
        旧锁存都会让新的、合法的 reset 永远无法解锁。现在改为：

        1. 先清除旧锁存/旧失败记录（只清除状态，不放宽任何检查）；
        2. 在正常 dt 下 animate 一次（初速为 0，不推进物理）让 C++ 写入真实半径；
        3. 执行与运行时完全相同的安全检查；
        4. 只有检查通过才保持解锁；任何失败由 `_after_substep` 重新锁存并抛异常。
        """
        if self._instruments_combined is None:
            raise RuntimeError("reset 后场景未建立，无法执行初始安全检查")
        # 1) 旧锁存不参与本次判定；新判定完全由本次 animate 后的检查决定。
        self._safety_stopped = False
        self._safety_info = None
        self._safety_failure = None
        self._safety_trace = []
        self._substep_index = 0
        self._prev_substep_snapshot = None
        self._initial_safety_info = None

        self._compute_python_distribution()
        dt_backup = self.root.dt
        try:
            dt_backup = float(dt_backup)
        except TypeError:
            dt_backup = float(np.asarray(dt_backup.value).reshape(-1)[0])
        # 用正常 dt 触发一次 AnimateBegin：初始速度为零，不会推进物理，
        # 但避免极小 dt 让 EulerImplicit/BTD 的 Rayleigh 阻尼矩阵病态。
        prime_dt = float(self.dt_simulation)
        self.root.dt = prime_dt
        try:
            self._sofa.Simulation.animate(self.root, prime_dt)
        finally:
            self.root.dt = dt_backup
        self._after_substep()
        info = self._safety_trace[-1] if self._safety_trace else {"ok": False}
        if self._safety_stopped or not info.get("ok", False):
            raise RuntimeError(
                "reset 后的真实半径映射/初始安全检查未通过，保持安全锁存: "
                f"{info}"
            )
        self._initial_safety_info = dict(info)
        self._update_properties()
        # 初始检查通过：清除锁存与失败记录，但保留初始检查结果。
        self._safety_stopped = False
        self._safety_info = None
        self._safety_failure = None
        self._safety_trace = []
        self._substep_index = 0
        self._prev_substep_snapshot = None

    # ------------------------------------------------------------- 分布/映射
    def _compute_python_distribution(self) -> None:
        """只计算 Python 诊断分布，不写 listRadius。

        C++ DiagMultiAdaptiveBeamMapping 是实际碰撞球半径的唯一写入来源；
        这里的结果只用于逐点对照与安全检查所需的半径一致性核对。
        """
        if not self._radius_profiles:
            return
        xtips = np.asarray(
            self._instruments_combined.m_ircontroller.xtip.value, dtype=float)
        self._last_xtips_live = np.array(xtips, copy=True)
        dist = compute_collision_distribution(self._radius_profiles, xtips)
        self._last_radii = np.asarray(dist["radius_envelope"], dtype=float)
        self._last_distribution = dist

    def _read_actual_mapping(self) -> dict:
        """从 C++ DiagMultiAdaptiveBeamMapping 读取真实映射状态。"""
        m = self._instruments_combined.CollisionModel.collisMap
        self._actual_mapping = m
        out = {}
        for name, key, dtype in (
            ("xPointListOut", "xPointList", float),
            ("idInstrumentOut", "idInstrument", int),
            ("xtipOut", "xtip", float),
            ("nodeCurvAbsOut", "nodeCurvAbs", float),
            ("activatedPointsOut", "activated", bool),
            ("updateOk", "updateOk", bool),
            ("updateError", "updateError", str),
            ("nActivePoints", "nActive", int),
            ("nInactivePoints", "nInactive", int),
            ("firstActiveIndex", "firstActive", int),
        ):
            try:
                val = getattr(m, name).value
                out[key] = np.array(val, dtype=dtype, copy=True).reshape(-1)
            except Exception as exc:
                out[key] = None
                out[key + "_error"] = f"{type(exc).__name__}: {exc}"
        return out

    def _latch(self, info: dict, snap: Optional[dict] = None) -> None:
        info = dict(info)
        info.setdefault("substep", self._substep_index)
        info.setdefault("min_surface_gap", float("nan"))
        self._safety_trace.append(info)
        self._safety_stopped = True
        self._safety_info = info
        if self._safety_failure is None:
            self._safety_failure = {
                "before": self._prev_substep_snapshot,
                "after": snap,
                "info": info,
            }

    def _mapping_incomplete(self, reason: str, snap: Optional[dict]) -> dict:
        info = {"ok": False, "reason": reason, "min_surface_gap": float("nan")}
        if snap is not None:
            info["xtips"] = np.asarray(snap.get("xtips", []), dtype=float).tolist()
        return info

    def _after_substep(self) -> None:
        """子步后：读取真实半径 + 严格校验映射完整性 + 实体间隙安全检查。"""
        coll = np.array(
            self._instruments_combined.CollisionModel.CollisionDOFs.position.value,
            dtype=float, copy=True)
        tc = self._instruments_combined.CollisionModel
        # 真实半径：读不到就是安全失败，绝不回退到 Python 重建值。
        try:
            radii_actual = np.array(
                tc.instrument_spheres.listRadius.value, dtype=float, copy=True)
        except Exception as exc:
            snapshot = self._read_actual_mapping()
            snap = {"substep": self._substep_index, "coll": coll, "radii": None,
                    "xtips": np.array(
                        self._instruments_combined.m_ircontroller.xtip.value,
                        dtype=float, copy=True),
                    "mapping": snapshot, "py_dist": None}
            self._latch(self._mapping_incomplete(
                f"radii_read_failed: {type(exc).__name__}: {exc}", snap), snap)
            return
        xtips = np.array(
            self._instruments_combined.m_ircontroller.xtip.value,
            dtype=float, copy=True)
        snapshot = self._read_actual_mapping()
        py_dist = None
        if self._last_distribution is not None:
            py_dist = {
                k: np.array(v, copy=True)
                for k, v in self._last_distribution.items()
                if isinstance(v, np.ndarray)
            }
        snap = {
            "substep": self._substep_index,
            "coll": coll,
            "radii": radii_actual,
            "dofs": None,  # 由 _after_substep 在读取 dofs 后填入（失败取证用）
            "radii_python": (np.array(self._last_radii, copy=True)
                             if self._last_radii is not None else None),
            "xtips": xtips,
            "mapping": snapshot,
            "py_dist": py_dist,
        }
        self._substep_index += 1
        self._mapping_snapshots = [snap]

        # ---- BeamInterpolation 表刷新（梁数变化时重读刚体偏移）----
        t0 = time.perf_counter()
        try:
            self._refresh_kinematics()
        except Exception as exc:
            self._last_tip_error = f"{type(exc).__name__}: {exc}"
            self._latch(self._mapping_incomplete(
                f"kinematics_refresh_failed: {self._last_tip_error}", snap), snap)
            self._prev_substep_snapshot = snap
            return
        self.timing["tip_reconstruct_s"] += time.perf_counter() - t0

        # ---- updateOk：缺失/为空/不可读/False 都停止 ----
        upd = snapshot.get("updateOk")
        if upd is None or len(upd) == 0:
            self._latch(self._mapping_incomplete("updateOk_missing_or_unreadable", snap), snap)
            self._prev_substep_snapshot = snap
            return
        if not bool(upd[0]):
            err = snapshot.get("updateError")
            err_s = (str(err[0]) if (err is not None and len(err)) else "<unreadable>")
            self._latch(self._mapping_incomplete(
                f"radius_update_failed: {err_s}", snap), snap)
            self._prev_substep_snapshot = snap
            return

        # ---- 数据完整性：长度、器械归属、激活点、材料坐标 ----
        # nodeCurvAbs 是控制器梁节点的曲率横坐标（数量 != 碰撞点），只检查非空/有限。
        req = ("xPointList", "idInstrument", "activated")
        missing = [k for k in req if snapshot.get(k) is None or len(snapshot[k]) == 0]
        if missing:
            self._latch(self._mapping_incomplete(
                f"mapping_fields_missing: {missing}", snap), snap)
            self._prev_substep_snapshot = snap
            return
        curv = snapshot.get("nodeCurvAbs")
        if curv is None or len(curv) == 0 or not np.all(np.isfinite(curv)):
            self._latch(self._mapping_incomplete("nodeCurvAbs_missing_or_nonfinite", snap), snap)
            self._prev_substep_snapshot = snap
            return
        n = len(coll)
        lens = {k: len(snapshot[k]) for k in req}
        lens["coll"] = n
        lens["radii"] = len(radii_actual)
        if len(set(lens.values())) != 1:
            self._latch(self._mapping_incomplete(
                f"mapping_length_mismatch: {lens}", snap), snap)
            self._prev_substep_snapshot = snap
            return
        if not np.all(np.isfinite(radii_actual)) or np.any(radii_actual <= 0.0):
            self._latch(self._mapping_incomplete("radii_invalid", snap), snap)
            self._prev_substep_snapshot = snap
            return
        if not np.all(np.isfinite(snapshot["xPointList"])):
            self._latch(self._mapping_incomplete("material_coordinate_nonfinite", snap), snap)
            self._prev_substep_snapshot = snap
            return
        n_dev = len(self._radius_profiles)
        ids = snapshot["idInstrument"]
        if np.any(ids < 0) or np.any(ids >= max(n_dev, 1)):
            self._latch(self._mapping_incomplete(
                f"instrument_id_out_of_range: n_devices={n_dev}", snap), snap)
            self._prev_substep_snapshot = snap
            return
        act = snapshot["activated"]

        # ---- 半径必须与真实材料坐标一致（独立复算，不依赖 Python 分布重建）----
        try:
            exp_r = envelope_radius_from_material(
                self._radius_profiles, snapshot["xPointList"], ids, xtips)
        except Exception as exc:
            self._latch(self._mapping_incomplete(
                f"material_radius_recompute_failed: {type(exc).__name__}: {exc}", snap), snap)
            self._prev_substep_snapshot = snap
            return
        diff = np.abs(radii_actual - np.asarray(exp_r, dtype=float))
        max_diff = float(diff.max())
        py_x = py_dist["x_local"] if py_dist else None
        py_id = py_dist["instrument"] if py_dist else None
        self._mapping_consistency = {
            "max_abs_radius_diff": max_diff,
            "n_radius_mismatch": int(np.sum(diff > RADIUS_MISMATCH_TOL_MM)),
            "max_abs_xpl_diff_vs_python_reconstruction": (
                float(np.max(np.abs(snapshot["xPointList"] - py_x)))
                if py_x is not None and len(py_x) == n else float("nan")),
            "n_id_mismatch_vs_python": (
                int(np.sum(ids != py_id)) if py_id is not None and len(py_id) == n else -1),
            "n_active": int(np.sum(act)),
            "n_inactive": int(n - np.sum(act)),
        }
        if max_diff > RADIUS_MISMATCH_TOL_MM:
            self._latch(self._mapping_incomplete(
                f"radius_mapping_mismatch: max_abs_diff={max_diff:.3e} mm", snap), snap)
            self._prev_substep_snapshot = snap
            return

        # ---- 实体间隙安全检查（VesselSafetyV2：球 + 连续梁 + 显式失败）----
        if self._safety_fn is None:
            self._latch(self._mapping_incomplete("safety_fn_missing", snap), snap)
            self._prev_substep_snapshot = snap
            return
        dofs = np.array(
            self._instruments_combined.DOFs.position.value, dtype=float, copy=True)
        snap["dofs"] = dofs
        try:
            snap["dof_velocity"] = np.array(
                self._instruments_combined.DOFs.velocity.value, dtype=float, copy=True)
        except Exception:
            snap["dof_velocity"] = None
        # 同一子步内 DOF 不变：缓存全部梁的 Bezier 控制点（纯记忆化）。
        try:
            self._kinematics.begin_substep(dofs)
        except Exception as exc:
            self._latch(self._mapping_incomplete(
                f"kinematics_cache_failed: {type(exc).__name__}: {exc}", snap), snap)
            self._prev_substep_snapshot = snap
            return
        t0 = time.perf_counter()
        try:
            info = self._safety_fn(coll, radii_actual, xtips, snapshot, {
                "profiles": self._radius_profiles,
                "dofs": dofs,
                "kinematics": self._kinematics,
            })
        except Exception as exc:
            # 安全函数异常同样必须保持失败锁存（不允许可继续执行状态）
            self._latch(self._mapping_incomplete(
                f"safety_fn_exception: {type(exc).__name__}: {exc}", snap), snap)
            self._prev_substep_snapshot = snap
            raise
        self.timing["safety_s"] += time.perf_counter() - t0
        if not isinstance(info, dict) or "ok" not in info:
            self._latch(self._mapping_incomplete("safety_fn_invalid_result", snap), snap)
            self._prev_substep_snapshot = snap
            return
        ts = info.get("timing_s") or {}
        self.timing["safety_sphere_s"] += float(ts.get("sphere", 0.0))
        self.timing["safety_capsule_s"] += float(ts.get("capsule", 0.0))
        self.timing["safety_inactive_s"] += float(ts.get("inactive", 0.0))
        info["substep"] = snap["substep"]
        info["mapping_consistency"] = dict(self._mapping_consistency)

        # ---- 器械尖端重建：真实材料坐标 + BeamInterpolation ----
        t0 = time.perf_counter()
        try:
            self._last_tip_states = self._kinematics.tip_states(xtips, dofs)
            self._last_tip_error = None
            info["tips"] = deepcopy(self._last_tip_states)
        except Exception as exc:
            self._last_tip_error = f"{type(exc).__name__}: {exc}"
            self._latch(self._mapping_incomplete(
                f"tip_reconstruction_failed: {self._last_tip_error}", snap), snap)
            self._prev_substep_snapshot = snap
            return
        self.timing["tip_reconstruct_s"] += time.perf_counter() - t0

        self._maybe_capture_anomaly(info, snap, dofs)
        self._safety_trace.append(info)
        if not info.get("ok", False):
            self._safety_stopped = True
            self._safety_info = info
            if self._safety_failure is None:
                self._safety_failure = {
                    "before": self._prev_substep_snapshot,
                    "after": snap,
                    "info": info,
                }
        self._prev_substep_snapshot = snap

    def _maybe_capture_anomaly(self, info: dict, snap: dict, dofs: np.ndarray) -> None:
        """curve_stretch 上界异常时，只保存该子步的最小必要局部证据。

        该值只是 Bezier 导数上界，不是实际应变；不因它修改任何材料参数。
        """
        cap = info.get("capsule_check") or {}
        st = cap.get("curve_stretch")
        tips = self._last_tip_states
        tip_pos = None
        tip_delta = None
        if tips:
            tip_pos = tips[0].get("tip_pos_mm")
            if self._prev_sub_tip is not None and tip_pos is not None:
                tip_delta = float(np.linalg.norm(
                    np.asarray(tip_pos, float) - np.asarray(self._prev_sub_tip, float)))
            if tip_pos is not None:
                self._prev_sub_tip = np.asarray(tip_pos, float)
        if self._pending_anomaly is not None:
            self._pending_anomaly["next_substep_stretch"] = (
                None if st is None else float(st))
            self._pending_anomaly = None
        if st is None or float(st) <= self._anomaly_stretch_threshold:
            return
        if len(self._anomaly_beams) >= 10:
            return
        m = snap.get("mapping") or {}
        act = np.asarray(m.get("activated", []), bool).reshape(-1)
        rec = {
            "substep": int(snap.get("substep", -1)),
            "curve_stretch": float(st),
            "slack_mm": cap.get("max_slack_mm"),
            "min_surface_gap": info.get("min_surface_gap"),
            "capsule_min_gap": cap.get("min_gap"),
            "xtips": [float(x) for x in np.asarray(snap.get("xtips", []), float).ravel()],
            "base_action": (None if self._cur_action is None
                            else np.asarray(self._cur_action, float).ravel().tolist()),
            "tip_pos_mm": tip_pos,
            "tip_delta_mm": tip_delta,
            "n_active": int(act.sum()) if act.size else None,
            "n_points": int(act.size) if act.size else None,
            "beams": [],
        }
        try:
            vel = np.array(self._instruments_combined.DOFs.velocity.value,
                           dtype=float, copy=True)
        except Exception:
            vel = None
        for dev in range(len(self._radius_profiles)):
            try:
                b = self._kinematics.worst_beam_stretch(dev, dofs)
            except Exception as exc:
                b = {"error": f"{type(exc).__name__}: {exc}"}
            if not b:
                continue
            if vel is not None and "edge_nodes" in b:
                out = []
                for n in b["edge_nodes"]:
                    out.append(vel[n].tolist() if 0 <= n < len(vel) else None)
                b["node_velocity"] = out
            b["device"] = self._radius_profiles[dev].name
            rec["beams"].append(b)
        self._anomaly_beams.append(rec)
        self._pending_anomaly = rec

    def _update_properties(self) -> None:
        tracking = self._instruments_combined.DOFs.position.value[:, 0:3][::-1]
        if not np.all(np.isfinite(np.asarray(tracking))):
            # 不允许自动 reset_devices 掩盖 NaN/Inf：锁存并抛异常。
            self._latch({"ok": False, "reason": "nan_inf_dof",
                         "min_surface_gap": float("nan")})
            raise RuntimeError("DOF 轨迹出现 NaN/Inf，已安全停止（不自动 reset）")
        self._dof_positions = deepcopy(tracking)
        self._inserted_lengths = deepcopy(
            self._instruments_combined.m_ircontroller.xtip.value
        )
        self._rotations = deepcopy(
            self._instruments_combined.m_ircontroller.rotationInstrument.value
        )
    # ------------------------------------------------------------------ 场景
    def _load_plugins(self, root=None):
        root = self.root if root is None else root
        root.addObject(
            "RequiredPlugin",
            pluginName="\
            BeamAdapter\
            DiagBeamMapping\
            Sofa.Component.AnimationLoop\
            Sofa.Component.Collision.Detection.Algorithm\
            Sofa.Component.Collision.Detection.Intersection\
            Sofa.Component.Collision.Response.Contact\
            Sofa.Component.LinearSolver.Direct\
            Sofa.Component.IO.Mesh\
            Sofa.Component.ODESolver.Backward\
            Sofa.Component.Constraint.Lagrangian.Correction\
            Sofa.Component.Topology.Mapping",
        )

    def _basic_setup(self, friction: float, root=None):
        root = self.root if root is None else root
        root.addObject("FreeMotionAnimationLoop")
        self._pipeline = root.addObject("DefaultPipeline", draw="0", depth="6", verbose="1")
        root.addObject("BruteForceBroadPhase")
        root.addObject("BVHNarrowPhase")
        root.addObject(
            "LocalMinDistance",
            contactDistance=self.lmd_contact,
            alarmDistance=self.lmd_alarm,
            angleCone=0.02,
            name="localmindistance",
        )
        self._contact_manager = root.addObject(
            "DefaultContactManager", response="FrictionContactConstraint"
        )
        self._lcp = root.addObject(
            "LCPConstraintSolver",
            mu=friction,
            tolerance=1e-4,
            maxIt=self.lcp_max_iterations,
            name="LCP",
            build_lcp=self.lcp_build,
        )

    def _add_vessel_tree(self, mesh_path, root=None, name="vesselTree"):
        root = self.root if root is None else root
        vessel_object = root.addChild(name)
        vessel_object.addObject(
            "MeshObjLoader",
            filename=mesh_path,
            flipNormals=False,
            name="meshLoader",
        )
        vessel_object.addObject(
            "MeshTopology",
            position="@meshLoader.position",
            triangles="@meshLoader.triangles",
        )
        vessel_object.addObject("MechanicalObject", name="dofs", src="@meshLoader")
        vessel_object.addObject(
            "TriangleCollisionModel",
            moving=False,
            simulated=False,
            bothSide=self.vessel_both_side,
            name="vessel_triangles",
        )
        vessel_object.addObject("LineCollisionModel", moving=False, simulated=False,
                                name="vessel_lines")
        # 顶点通道（2026-11-28 修复）：SOFA v23.06 LocalMinDistance 的
        # Triangle–Sphere / Line–Sphere 交集都要求“球心在三角面平面/棱段上的投影
        # 落在图元内部”，因此在网格顶点正上方完全不生成接触（顶点盲区）。
        # 该盲区尺寸与三角面边长同阶（当前碰撞网格局部均值 0.47 mm），
        # 远大于导丝半径 0.1015 mm，实测导致 77.83 mm 处尖端球漏接触并下沉 28 µm。
        # Point–Sphere 通道没有投影约束，只用顶点法向锥过滤，正好补上该盲区。
        # 器械侧已无 PointCollisionModel，因此不存在历史上担心的“点-点非物理接触”。
        vessel_object.addObject("PointCollisionModel", moving=False, simulated=False,
                                name="vessel_points")
        # 血管侧三个通道齐全：Triangle（面内）/ Line（棱内）/ Point（顶点）。
        # 三者缺一即出现与图元尺度同阶的接触盲区（见本函数上方说明）。
        if name == "vesselTree":
            self._vessel_object = vessel_object
        return vessel_object

    def _add_devices(self, devices: List[Device], insertion_point, insertion_direction):
        return self._add_devices_combined(devices, insertion_point, insertion_direction)

    def _add_devices_combined(
        self, devices: List[Device], insertion_point, insertion_direction
    ):
        """所有器械共用一根 BeamAdapter 梁（一个 DOF 链，stEVE 原始设计）。

        半径感知：
        - 碰撞几何用 SphereCollisionModel（逐点外半径）；
        - 保留 LineCollisionModel 作为梁段–vessel 边的安全网；
        - 不使用 PointCollisionModel（其全局 0.15 mm 皮肤会覆盖球半径）。
        """
        self._radius_profiles = (
            list(self._provided_profiles)
            if self._provided_profiles is not None
            else [profile_from_device(d) for d in devices]
        )
        n_dev = len(devices)
        xtips0 = np.zeros(n_dev, dtype=float)
        if n_dev:
            xtips0[0] = 0.1
        dist0 = compute_collision_distribution(self._radius_profiles, xtips0)
        initial_radii = [0.1] * int(dist0["n_points"][0])
        self._num_collis_points = int(dist0["n_points"][0])

        for device in devices:
            sofa_device = device.sofa_device
            topo_lines = self.root.addChild("topolines_" + device.name)
            if not sofa_device.is_a_procedural_shape:
                topo_lines.addObject(
                    "MeshObjLoader",
                    filename=device.sofa_device.mesh_path,
                    name="loader",
                )
            topo_lines.addObject(
                "WireRestShape",
                name="rest_shape_" + device.name,
                isAProceduralShape=sofa_device.is_a_procedural_shape,
                straightLength=sofa_device.straight_length,
                length=sofa_device.length,
                spireDiameter=sofa_device.spire_diameter,
                radiusExtremity=sofa_device.radius_extremity,
                youngModulusExtremity=sofa_device.young_modulus_extremity,
                massDensityExtremity=sofa_device.mass_density_extremity,
                radius=sofa_device.radius,
                youngModulus=sofa_device.young_modulus,
                massDensity=sofa_device.mass_density,
                poissonRatio=sofa_device.poisson_ratio,
                keyPoints=sofa_device.key_points,
                densityOfBeams=sofa_device.density_of_beams,
                numEdgesCollis=sofa_device.num_edges_collis,
                numEdges=sofa_device.num_edges,
                spireHeight=sofa_device.spire_height,
                printLog=True,
                template="Rigid3d",
            )
            topo_lines.addObject(
                "EdgeSetTopologyContainer", name="meshLines_" + device.name
            )
            topo_lines.addObject("EdgeSetTopologyModifier", name="Modifier")
            topo_lines.addObject(
                "EdgeSetGeometryAlgorithms", name="GeomAlgo", template="Rigid3d"
            )
            topo_lines.addObject("MechanicalObject", name="dofTopo_" + device.name,
                                 template="Rigid3d")

        instruments_combined = self.root.addChild("InstrumentCombined")
        instruments_combined.addObject(
            "EulerImplicitSolver", rayleighStiffness=0.2, rayleighMass=0.1
        )
        instruments_combined.addObject(
            "BTDLinearSolver", verification=False, subpartSolve=False, verbose=False
        )
        nx = 0
        for device in devices:
            nx = sum([nx, sum(device.sofa_device.density_of_beams)])

        instruments_combined.addObject(
            "RegularGridTopology",
            name="MeshLines",
            nx=nx + 1,
            ny=1,
            nz=1,
            xmax=1.0,
            xmin=0.0,
            ymin=0,
            ymax=0,
            zmax=1,
            zmin=1,
            p0=[0, 0, 0],
        )
        instruments_combined.addObject(
            "MechanicalObject",
            showIndices=False,
            name="DOFs",
            template="Rigid3d",
        )
        x_tip, rotations = self._initial_xtip_rotations(len(devices))
        interpolations = ""

        for device in devices:
            wire_rest_shape = (
                "@../topolines_" + device.name + "/rest_shape_" + device.name
            )
            instruments_combined.addObject(
                "WireBeamInterpolation",
                name="Interpol_" + device.name,
                WireRestShape=wire_rest_shape,
                radius=device.sofa_device.radius,
                printLog=False,
            )
            instruments_combined.addObject(
                "AdaptiveBeamForceFieldAndMass",
                name="ForceField_" + device.name,
                massDensity=device.sofa_device.mass_density,
                interpolation="@Interpol_" + device.name,
            )
            interpolations += "Interpol_" + device.name + " "
        interpolations = interpolations[:-1]

        insertion_pose = self._calculate_insertion_pose(
            insertion_point, insertion_direction
        )

        instruments_combined.addObject(
            "InterventionalRadiologyController",
            name="m_ircontroller",
            template="Rigid3d",
            instruments=interpolations,
            startingPos=insertion_pose,
            xtip=x_tip.tolist(),
            printLog=True,
            rotationInstrument=rotations.tolist(),
            speed=0.0,
            listening=True,
            controlledInstrument=0,
        )

        instruments_combined.addObject(
            "LinearSolverConstraintCorrection", wire_optimization="true", printLog=False
        )
        instruments_combined.addObject(
            "FixedConstraint", indices=0, name="FixedConstraint"
        )
        instruments_combined.addObject(
            "RestShapeSpringsForceField",
            points="@m_ircontroller.indexFirstNode",
            angularStiffness=1e8,
            stiffness=1e8,
            external_points=0,
            external_rest_shape="@DOFs",
        )
        self._instruments_combined = instruments_combined

        beam_collis = instruments_combined.addChild("CollisionModel")
        beam_collis.activated = True
        beam_collis.addObject("EdgeSetTopologyContainer", name="collisEdgeSet")
        beam_collis.addObject("EdgeSetTopologyModifier", name="colliseEdgeModifier")
        beam_collis.addObject("MechanicalObject", name="CollisionDOFs")
        self._diag_map = beam_collis.addObject(
            "DiagMultiAdaptiveBeamMapping",
            controller="../m_ircontroller",
            useCurvAbs=True,
            printLog=False,
            name="collisMap",
        )
        # 器械截面 profile 交给 C++ 诊断映射：每个 AnimateBegin、碰撞检测前
        # 用真实 _xPointList/_idm_instrumentList 更新 listRadius。
        self._diag_map.profileLength.value = [float(p.length) for p in self._radius_profiles]
        self._diag_map.profileStraight.value = [float(p.straight_length) for p in self._radius_profiles]
        self._diag_map.profileRadius.value = [float(p.radius) for p in self._radius_profiles]
        self._diag_map.profileRadiusTip.value = [float(p.radius_extremity) for p in self._radius_profiles]
        self._diag_map.enableRadiusUpdate.value = True
        beam_collis.addObject(
            "LineCollisionModel", proximity=0.0, group=1, name="instrument_lines"
        )
        self._sphere_model = beam_collis.addObject(
            "SphereCollisionModel",
            proximity=0.0,
            group=1,
            listRadius=initial_radii,
            name="instrument_spheres",
        )
        self._contact_listener = self.root.addObject(
            "ContactListener",
            name="vessel_contact_listener",
            collisionModel1=self._vessel_object.vessel_triangles.getLinkPath(),
            collisionModel2=beam_collis.instrument_spheres.getLinkPath(),
        )
        self._line_contact_listener = self.root.addObject(
            "ContactListener",
            name="vessel_line_contact_listener",
            collisionModel1=self._vessel_object.vessel_triangles.getLinkPath(),
            collisionModel2=beam_collis.instrument_lines.getLinkPath(),
        )
        vessel_line = None
        for obj in self._vessel_object.objects:
            if obj.getClassName().startswith("LineCollisionModel"):
                vessel_line = obj
                break
        if vessel_line is not None:
            self._vessel_line_sphere_listener = self.root.addObject(
                "ContactListener",
                name="vessel_line_sphere_listener",
                collisionModel1=vessel_line.getLinkPath(),
                collisionModel2=beam_collis.instrument_spheres.getLinkPath(),
            )
            self._vessel_line_line_listener = self.root.addObject(
                "ContactListener",
                name="vessel_line_line_listener",
                collisionModel1=vessel_line.getLinkPath(),
                collisionModel2=beam_collis.instrument_lines.getLinkPath(),
            )
        vessel_point = None
        for obj in self._vessel_object.objects:
            if obj.getClassName().startswith("PointCollisionModel"):
                vessel_point = obj
                break
        self._vessel_point_sphere_listener = None
        if vessel_point is not None:
            self._vessel_point_sphere_listener = self.root.addObject(
                "ContactListener",
                name="vessel_point_sphere_listener",
                collisionModel1=vessel_point.getLinkPath(),
                collisionModel2=beam_collis.instrument_spheres.getLinkPath(),
            )
        self._guide_contact_listener = None
        self._guide_line_sphere_listener = None
        if self._guide_object is not None:
            self._guide_contact_listener = self.root.addObject(
                "ContactListener",
                name="guide_sphere_listener",
                collisionModel1=self._guide_object.vessel_triangles.getLinkPath(),
                collisionModel2=beam_collis.instrument_spheres.getLinkPath(),
            )
            guide_line = None
            for obj in self._guide_object.objects:
                if obj.getClassName().startswith("LineCollisionModel"):
                    guide_line = obj
                    break
            if guide_line is not None:
                self._guide_line_sphere_listener = self.root.addObject(
                    "ContactListener",
                    name="guide_line_sphere_listener",
                    collisionModel1=guide_line.getLinkPath(),
                    collisionModel2=beam_collis.instrument_spheres.getLinkPath(),
                )
        # 真实材料坐标 + BeamInterpolation 的尖端/曲线复算器
        self._kinematics = InstrumentKinematics(instruments_combined, self._radius_profiles)
        self._kinematics.set_insertion(insertion_point, insertion_direction)

    def _refresh_kinematics(self) -> None:
        if self._kinematics is None:
            raise RuntimeError("kinematics 未初始化（场景未建立）")
        self._kinematics.refresh()

    def instrument_tips(self) -> List[Dict]:
        """每台器械的真实尖端状态（最近一次子步；无 NaN 兜底）。"""
        if self._last_tip_error is not None:
            raise RuntimeError(f"器械尖端重建失败: {self._last_tip_error}")
        return deepcopy(self._last_tip_states)

    def _add_visual(
        self,
        display_size: Tuple[int, int],
        coords_low: Tuple[float, float, float],
        coords_high: Tuple[float, float, float],
        target_size: float,
        interim_target_size: float,
        devices: List[Device],
        vessel_visual_path: Optional[str] = None,
    ):
        coords_low = np.array(coords_low)
        coords_high = np.array(coords_high)
        self.root.addObject(
            "RequiredPlugin",
            pluginName="\
            Sofa.GL.Component.Rendering3D\
            Sofa.GL.Component.Shader",
        )

        if vessel_visual_path is None:
            self._vessel_object.addObject(
                "OglModel",
                src="@meshLoader",
                color=[0.55, 0.62, 0.72, 0.28],
            )
        else:
            visu_vessel = self._vessel_object.addChild("Visual Vessel")
            visu_vessel.addObject(
                "MeshObjLoader", name="loader", filename=vessel_visual_path
            )
            visu_vessel.addObject("MechanicalObject", name="visu")
            visu_vessel.addObject(
                "OglModel", name="Visu", src="@loader", color=[0.55, 0.62, 0.72, 0.28]
            )
            visu_vessel.addObject(
                "BarycentricMapping", input="@../dofs", output="@Visu"
            )

        for device in devices:
            visu_node = self._instruments_combined.addChild("Visu_" + device.name)
            visu_node.activated = True
            visu_node.addObject("MechanicalObject", name="Quads")
            visu_node.addObject(
                "QuadSetTopologyContainer", name="Container_" + device.name
            )
            visu_node.addObject("QuadSetTopologyModifier", name="Modifier")
            visu_node.addObject(
                "QuadSetGeometryAlgorithms",
                name="GeomAlgo",
                template="Vec3d",
            )
            mesh_lines = "@../../topolines_" + device.name + "/meshLines_" + device.name
            visu_node.addObject(
                "Edge2QuadTopologicalMapping",
                nbPointsOnEachCircle=10,
                radius=device.sofa_device.radius,
                flipNormals="true",
                input=mesh_lines,
                output="@Container_" + device.name,
            )
            visu_node.addObject(
                "AdaptiveBeamMapping",
                interpolation="@../Interpol_" + device.name,
                name="VisuMap_" + device.name,
                output="@Quads",
                isMechanical="false",
                input="@../DOFs",
                useCurvAbs="1",
                printLog="0",
            )
            visu_ogl = visu_node.addChild("VisuOgl")
            visu_ogl.activated = True
            visu_ogl.addObject(
                "OglModel",
                color=device.color,
                quads="@../Container_" + device.name + ".quads",
                material="texture Ambient 1 0.2 0.2 0.2 0.0 Diffuse 1 1.0 1.0 1.0 1.0 Specular 1 1.0 1.0 1.0 1.0 Emissive 0 0.15 0.05 0.05 0.0 Shininess 1 20",
                name="Visual",
            )
            visu_ogl.addObject(
                "IdentityMapping",
                input="@../Quads",
                output="@Visual",
            )

        file_dir = os.path.dirname(os.path.realpath(__file__))
        mesh_path = os.path.join(file_dir, "util", "unit_sphere.stl")
        target_node = self.root.addChild("main_target")
        target_node.addObject(
            "MeshSTLLoader",
            name="loader",
            triangulate=True,
            filename=mesh_path,
            scale=target_size,
            translation=[0, 0, 0],
        )
        target_node.addObject(
            "MechanicalObject",
            src="@loader",
            translation=(0, 0, 0),
            template="Rigid3d",
            name="MechanicalObject",
        )
        size_half = target_size / 2
        target_node.addObject(
            "OglModel",
            src="@loader",
            color=[0.0, 0.9, 0.5, 0.8],
            translation=[0, 0, -size_half],
            material="texture Ambient 1 0.2 0.2 0.2 0.0 Diffuse 1 1.0 1.0 1.0 1.0 Specular 1 1.0 1.0 1.0 1.0 Emissive 0 0.15 0.05 0.05 0.0 Shininess 1 20",
            name="ogl_model",
        )
        target_node.addObject("RigidMapping", input="@MechanicalObject")
        self.target_node = target_node

        self.interim_targets = []
        interim_target_node = self.root.addChild("interim_target")
        interim_target_node.addObject(
            "MeshSTLLoader",
            name="loader",
            triangulate=True,
            filename=mesh_path,
            scale=interim_target_size,
            translation=[0, 0, 0],
        )
        interim_target_node.addObject(
            "MechanicalObject",
            src="@loader",
            translation=(9999, 0, 0),
            template="Rigid3d",
            name="MechanicalObject",
        )
        self.interim_target_node = interim_target_node
        for i in range(100):
            interim_node = self.interim_target_node.addChild(f"interim_node_{i}")
            interim_node.addObject(
                "OglModel",
                src="@../loader",
                color=[0.0, 0.9, 0.5, 0.2],
                translation=[0.0, 0.0, 0.0],
                material="texture Ambient 1 0.2 0.2 0.2 0.0 Diffuse 1 1.0 1.0 1.0 1.0 Specular 1 1.0 1.0 1.0 1.0 Emissive 0 0.15 0.05 0.05 0.0 Shininess 1 20",
                name="ogl_model",
            )
            self.interim_targets.append(interim_node)

        self.root.addObject("DefaultVisualManagerLoop")
        self.root.addObject(
            "VisualStyle",
            displayFlags="showVisualModels\
                hideBehaviorModels\
                hideCollisionModels\
                hideWireframe\
                hideMappings\
                hideForceFields",
        )
        self.root.addObject("LightManager")
        self.root.addObject("DirectionalLight", direction=[0, -1, 0])
        self.root.addObject("DirectionalLight", direction=[0, 1, 0])

        look_at = (coords_high + coords_low) * 0.5
        distance_coefficient = 1.5
        distance = np.linalg.norm(look_at - coords_low) * distance_coefficient
        position = look_at + np.array([0.0, -distance, 0.0])
        scene_radius = np.linalg.norm(coords_high - coords_low)
        dist_cam_to_center = np.linalg.norm(position - look_at)
        z_clipping_coeff = 5
        z_near_coeff = 0.01
        z_near = dist_cam_to_center - scene_radius
        z_far = (z_near + 2 * scene_radius) * 2
        z_near = z_near * z_near_coeff
        z_min = z_near_coeff * z_clipping_coeff * scene_radius
        if z_near < z_min:
            z_near = z_min
        field_of_view = 70
        look_at = np.array(look_at)
        position = np.array(position)

        self.camera = self.root.addObject(
            "Camera",
            name="camera",
            lookAt=look_at,
            position=position,
            fieldOfView=field_of_view,
            widthViewport=display_size[0],
            heightViewport=display_size[1],
            zNear=z_near,
            zFar=z_far,
            fixedLookAt=False,
        )

    def add_interim_targets(self, positions: List[Tuple[float, float, float]]):
        n_targets = min(len(positions), len(self.interim_targets))
        for i in range(n_targets):
            position = tuple(positions[i])
            self.interim_targets[i].ogl_model.translation = position
        targets_to_remove = self.interim_targets[i + 1:]
        for target in targets_to_remove:
            self.remove_interim_target(target)

        self._sofa.Simulation.init(self.interim_target_node)
        return self.interim_targets.copy()

    def remove_interim_target(self, interim_target):
        self.interim_target_node.removeChild(interim_target)
        self.interim_targets.remove(interim_target)

    @staticmethod
    def _calculate_insertion_pose(
        insertion_point: np.ndarray, insertion_direction: np.ndarray
    ):
        insertion_direction = insertion_direction / np.linalg.norm(insertion_direction)
        original_direction = np.array([1.0, 0.0, 0.0])
        if np.all(insertion_direction == original_direction):
            w0 = 1.0
            xyz0 = [0.0, 0.0, 0.0]
        elif np.all(np.cross(insertion_direction, original_direction) == 0):
            w0 = 0.0
            xyz0 = [0.0, 1.0, 0.0]
        else:
            half = (original_direction + insertion_direction) / np.linalg.norm(
                original_direction + insertion_direction
            )
            w0 = np.dot(original_direction, half)
            xyz0 = np.cross(original_direction, half)
        xyz0 = list(xyz0)
        pose = list(insertion_point) + list(xyz0) + [w0]
        return pose

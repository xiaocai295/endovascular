from copy import deepcopy
import importlib
import math
import os
from typing import List, Optional, Tuple
import logging
import numpy as np
from .simulation import Simulation
from ..device import Device

from .collision_radius import (
    compute_collision_distribution,
    profile_from_device,
)


class SofaBeamAdapter(Simulation):
    def __init__(
        self,
        friction: float = 0.1,
        dt_simulation: float = 0.006,
        lmd_contact: float = 0.3,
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
        self.tip_guide_max = 3.0  # mm/s，速度级 tip 引导的上限
        self._tip_guide = np.zeros(3, dtype=float)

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

        # ---- radius-aware collision prototype (local copy) ----
        self._radius_profiles = []
        self._sphere_model = None
        self._num_collis_points = 0
        self._last_radii = None
        self._last_distribution = None
        self._vessel_line_sphere_listener = None
        self._vessel_line_line_listener = None

        # ---- v2: live timing / actual-mapping export / safety ----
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

    def step(self, action: np.ndarray, duration: float):
        # 安全停止是锁存状态：在进入本方法时就直接返回，禁止再次执行 animate。
        if self._safety_stopped:
            return
        n_steps = int(duration / self.dt_simulation)
        for _ in range(n_steps):
            # 用实时 controller xtip，而不是 _update_properties 的缓存。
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
            x_tip = self._instruments_combined.m_ircontroller.xtip
            tip_rot = self._instruments_combined.m_ircontroller.rotationInstrument
            for i in range(action.shape[0]):
                x_tip[i] += float(action[i][0] * self.dt_simulation)
                tip_rot[i] += float(action[i][1] * self.dt_simulation)
            self._instruments_combined.m_ircontroller.xtip = x_tip
            self._instruments_combined.m_ircontroller.rotationInstrument = tip_rot
            self._apply_tip_guide()
            # 半径必须在本次碰撞检测前更新：碰撞点分布由实时 xtip 决定。
            self._compute_python_distribution()
            self._sofa.Simulation.animate(self.root, self.dt_simulation)
            self._after_substep()
            if self._safety_stopped:
                break
        self._update_properties()

    def set_tip_guide(self, vec) -> None:
        """设置 tip 速度级引导（vessel 坐标系，mm/s）。

        这是控制辅助层（虚拟导轨），不改变路径、器械直径和接触模型；
        用于在分叉处给尖端一个有限幅的侧向速度，帮助其进入目标支。
        """
        self._tip_guide = np.asarray(vec, dtype=float).reshape(3)

    def _apply_tip_guide(self) -> None:
        g = self._tip_guide
        gn = float(np.linalg.norm(g))
        if gn < 1e-12 or self._instruments_combined is None:
            return
        if gn > self.tip_guide_max:
            g = g * (self.tip_guide_max / gn)
        mstate = self._instruments_combined.DOFs
        pos = np.asarray(mstate.position.value, dtype=float)
        vel = np.asarray(mstate.velocity.value, dtype=float).copy()
        n = len(pos)
        if n < 2:
            return
        cum = np.concatenate(
            [[0.0], np.cumsum(np.linalg.norm(np.diff(pos[:, :3], axis=0), axis=1))]
        )
        ins = float(self.inserted_lengths[0]) if len(self.inserted_lengths) else 0.0
        idx = int(np.argmin(np.abs(cum - ins)))
        m = min(3, idx + 1)
        for i in range(idx + 1 - m, idx + 1):
            vel[i, 0:3] += g
        mstate.velocity.value = vel.tolist()

    def _initial_xtip_rotations(self, n_devices: int):
        """器械初始状态的唯一定义：首次建场景/episode reset/NaN 恢复共用。"""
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
        self._tip_guide = np.zeros(3, dtype=float)
        self._apply_initial_device_state()
        self._sofa.Simulation.reset(self.root)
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
            # or self.init_visual_nodes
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
        self._compute_python_distribution()
        self._validate_initial_state_and_clear_latch()

    def _validate_initial_state_and_clear_latch(self) -> None:
        """reset 成功后校验初始状态，再清除安全停止锁存。

        若重建失败或初始状态非法，保留锁存并抛出异常，禁止在未知状态下继续仿真。
        """
        dof = self._dof_positions
        if dof is None or not np.all(np.isfinite(np.asarray(dof))):
            raise RuntimeError("reset 后 dof_positions 非法，保留安全锁存")
        xtips = np.asarray(
            self._instruments_combined.m_ircontroller.xtip.value, dtype=float)
        if not np.all(np.isfinite(xtips)):
            raise RuntimeError("reset 后 xtip 非法，保留安全锁存")
        self._safety_stopped = False
        self._safety_info = None
        self._safety_failure = None
        self._safety_trace = []
        self._substep_index = 0
        self._prev_substep_snapshot = None

    def _compute_python_distribution(self) -> None:
        """只计算 Python 诊断分布，不写 listRadius。

        v3：C++ DiagMultiAdaptiveBeamMapping 是实际碰撞球半径的唯一写入来源；
        这里的分布只用于逐点对照/日志，绝不参与实际碰撞参数。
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
        """从 C++ DiagMultiAdaptiveBeamMapping 读取真实映射状态（独立于 Python 重建）。"""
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

    def _after_substep(self) -> None:
        coll = np.array(
            self._instruments_combined.CollisionModel.CollisionDOFs.position.value,
            dtype=float, copy=True)
        radii_py = np.array(self._last_radii, dtype=float, copy=True) \
            if self._last_radii is not None else None
        try:
            radii_actual = np.array(
                self._instruments_combined.CollisionModel.instrument_spheres.listRadius.value,
                dtype=float, copy=True)
        except Exception:
            radii_actual = radii_py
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
            "radii_python": radii_py,
            "xtips": xtips,
            "mapping": snapshot,
            "py_dist": py_dist,
        }
        self._substep_index += 1
        if self._record_substeps:
            self._mapping_snapshots.append(snap)
        else:
            self._mapping_snapshots = [snap]
        up_ok = True
        err = ""
        if snapshot.get("updateOk") is not None:
            arr = np.asarray(snapshot["updateOk"]).reshape(-1)
            up_ok = bool(arr[0]) if len(arr) else True
        if snapshot.get("updateError") is not None:
            arr = np.asarray(snapshot["updateError"]).reshape(-1)
            err = str(arr[0]) if len(arr) else ""
        if not up_ok:
            info = {
                "ok": False,
                "reason": "radius_update_failed",
                "error": err,
                "substep": snap["substep"],
                "min_surface_gap": float("nan"),
                "xtips": xtips.tolist(),
            }
            self._safety_trace.append(info)
            self._safety_stopped = True
            self._safety_info = info
            if self._safety_failure is None:
                self._safety_failure = {
                    "before": self._prev_substep_snapshot,
                    "after": snap,
                    "info": info,
                }
        elif self._safety_fn is not None:
            info = self._safety_fn(coll, radii_actual, xtips, snapshot)
            info["substep"] = snap["substep"]
            self._safety_trace.append(info)
            if not info.get("ok", True):
                self._safety_stopped = True
                self._safety_info = info
                if self._safety_failure is None:
                    self._safety_failure = {
                        "before": self._prev_substep_snapshot,
                        "after": snap,
                        "info": info,
                    }
        self._prev_substep_snapshot = snap

    def _update_properties(self) -> None:
        tracking = self._instruments_combined.DOFs.position.value[:, 0:3][::-1]
        if np.any(np.isnan(tracking[0])):
            self.logger.warning("Tracking is NAN, resetting devices")
            self.simulation_error = True
            self.reset_devices()
            tracking = self._instruments_combined.DOFs.position.value[:, 0:3][::-1]
        self._dof_positions = deepcopy(tracking)
        self._inserted_lengths = deepcopy(
            self._instruments_combined.m_ircontroller.xtip.value
        )
        self._rotations = deepcopy(
            self._instruments_combined.m_ircontroller.rotationInstrument.value
        )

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
        root.addObject("DefaultPipeline", draw="0", depth="6", verbose="1")
        root.addObject("BruteForceBroadPhase")
        root.addObject("BVHNarrowPhase")
        root.addObject(
            "LocalMinDistance",
            contactDistance=self.lmd_contact,
            alarmDistance=self.lmd_alarm,
            angleCone=0.02,
            name="localmindistance",
        )
        root.addObject(
            "DefaultContactManager", response="FrictionContactConstraint"
        )
        root.addObject(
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
        vessel_object.addObject("LineCollisionModel", moving=False, simulated=False)
        # 注意：原始 stEVE 只有 Triangle + Line；这里不再额外加 PointCollisionModel，
        # 避免 vessel point 与 instrument point 产生非物理点-点接触。
        if name == "vesselTree":
            self._vessel_object = vessel_object
        return vessel_object

    def _add_devices(self, devices: List[Device], insertion_point, insertion_direction):
        return self._add_devices_combined(devices, insertion_point, insertion_direction)

    def _add_devices_combined(
        self, devices: List[Device], insertion_point, insertion_direction
    ):
        """所有器械共用一根 BeamAdapter 梁（一个 DOF 链，stEVE 原始设计）。

        半径感知原型：
        - 碰撞几何改用 SphereCollisionModel（逐点外半径）；
        - 保留 LineCollisionModel 作为梁段–vessel 边的安全网；
        - 不再使用 PointCollisionModel（其全局 0.15 mm 皮肤会覆盖球半径）。
        """
        self._radius_profiles = (
            list(self._provided_profiles)
            if self._provided_profiles is not None
            else [profile_from_device(d) for d in devices]
        )
        n_dev = len(devices)
        xtips0 = np.zeros(n_dev, dtype=float)
        if n_dev:
            xtips0[0] = 0.1  # 与 _initial_xtip_rotations 的历史初始值一致
        dist0 = compute_collision_distribution(self._radius_profiles, xtips0)
        # 仅用于确定碰撞点数量；实际半径由 C++ 在首个 AnimateBegin 写入。
        # 初始化 placeholder 不参与任何碰撞（首个 animate 前无碰撞检测）。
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
            topo_lines.addObject(
                "MechanicalObject", name="dofTopo_" + device.name, template="Rigid3d"
            )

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
        # 把器械截面 profile 交给 C++ 诊断映射：它在每个 AnimateBegin、
        # 碰撞检测前用真实 _xPointList/_idm_instrumentList 更新 listRadius。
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
        # 生产未监听的两条 vessel-line 通道（诊断用）。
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
        # 近端导引通道（可选的第二套固定碰撞几何）接触诊断。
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

        # Vessel Tree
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

        # Devices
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

        # Target
        # TODO: Fix necessary translation of ogl_model. Maybe unite_sphere.obj with center in origin?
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

        # Camera
        # TODO: Find out how to manipulate background. BackgroundSetting doesn't seem to work
        # self.root.addObject("BackgroundSetting", color=(0.5, 0.5, 0.5, 1.0))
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
        targets_to_remove = self.interim_targets[i + 1 :]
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

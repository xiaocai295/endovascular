"""脑血管（机械取栓 MT 第二阶段）双器械导航环境。

数据由 convert_brain_scene.py 生成：
    - cerebral_collision.obj / cerebral_visual.obj   (简化后的脑血管表面网格, mm)
    - branches.json                                  (157 条分支中心线, mm)

器械与力学参数来自论文 (arXiv:2503.24140, Robertshaw 2025)：
    - micro-guidewire : Synchro 14 (Stryker), 0.014" ~ 0.36 mm, Young 43 MPa
    - micro-catheter  : Echelon 10 (Medtronic), 1.7 F ~ 0.57 mm, Young 47 MPa
    - 血管壁刚体空腔（rigid wall, empty lumen）
    - 平移上限 40 mm/s，旋转上限 180 deg/s (~3.14 rad/s)
    - 到达阈值 5 mm

坐标系与单位：
    - 单位 mm。
    - mesh 与中心线已是同一世界坐标系（已对齐），故 rotation_yzx_deg=[0,0,0]，
      rotate_branches=False, rotate_ip=False，无需任何旋转缩放。

入口与目标：
    - insertion 取 brain_branch_1 半径最大端（r=2.08mm），即 ICA 入颅处。
    - 目标采样自 brain_branch_1（ICA -> MCA 主干）。
"""
import os
import json
from pathlib import Path
from typing import Optional
import numpy as np
import eve
from eve.intervention.vesseltree.util.branch import BranchWithRadii
from eve.intervention.vesseltree.vesseltree import Insertion
from .pathfinder import ReferencePathFinder, ReferencePathSet
from .brain_assets import scene_paths as _brain_scene_paths
from .device_profile import (
    DEVICE_PROFILE_DEFAULT,
    DeviceProfileError,
    PHYSICS_PROFILE_DEFAULT,
    validate_pairing,
)

HERE = Path(__file__).resolve().parent

# 训练目标分支集合（44 条，ICA 入口可达）：与 data/ica_paths/brain_stitched/manifest.json 对齐，
# 也是拼接路径生成脚本（gen_stitched_paths.py）的唯一名单来源。
# 注意：brain_stitched 是中心线拼接参考路径，不是 CA-DFR/LTTO 优化结果。
TARGET_BRANCHES = [
    "brain_branch_0", "brain_branch_1", "brain_branch_4",
    "brain_branch_5", "brain_branch_12", "brain_branch_17",
    "brain_branch_22", "brain_branch_23", "brain_branch_24",
    "brain_branch_32", "brain_branch_33", "brain_branch_37",
    "brain_branch_41", "brain_branch_47", "brain_branch_48",
    "brain_branch_49", "brain_branch_50", "brain_branch_51",
    "brain_branch_64", "brain_branch_65", "brain_branch_73",
    "brain_branch_74", "brain_branch_75", "brain_branch_77",
    "brain_branch_85", "brain_branch_96", "brain_branch_99",
    "brain_branch_106", "brain_branch_109", "brain_branch_115",
    "brain_branch_116", "brain_branch_119", "brain_branch_120",
    "brain_branch_123", "brain_branch_126", "brain_branch_131",
    "brain_branch_132", "brain_branch_137", "brain_branch_141",
    "brain_branch_149", "brain_branch_153", "brain_branch_154",
    "brain_branch_155", "brain_branch_156",
]

# 随机插入点距分叉出口的最小距离（mm）：插入点沿主支前段随机，但必须给器械留出转向空间
INSERTION_JUNCTION_MARGIN_MM = 5.0


def require_legacy_point_line_backend(phy: dict, physics_profile: str) -> None:
    """本训练 env 只能兑现历史 Point/Line 物理语义。

    旧 SofaBeamAdapter 没有逐点球半径映射；把 physics profile 改成 sphere_line
    只是改标签，不会换 Adapter，属于假迁移。此处在构造任何几何之前 fail-fast。
    """
    if phy.get("collision_model") != "point_line":
        raise DeviceProfileError(
            f"MechanicalThrombectomy 只支持历史 Point/Line 物理后端，"
            f"当前 physics_profile={physics_profile!r} 的 collision_model="
            f"{phy.get('collision_model')!r}。把训练参数改成 sphere_line 并不会"
            f"把旧 Adapter 换成半径感知 Adapter，属于假迁移。\n"
            f"  研究物理后端入口：diagnostics/brain_first_bifurcation_navigation/"
            f"candidate_env/research_entry.py（显式安全层 + 半径感知 Adapter）。"
        )


def _load_branches_json(path) -> list:
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    branches = []
    for b in data["branches"]:
        branches.append(
            BranchWithRadii(
                name=b["name"],
                coordinates=np.array(b["coordinates"], dtype=np.float32),
                radii=np.array(b["radii"], dtype=np.float32),
            )
        )
    return branches


class MechanicalThrombectomy(eve.intervention.MonoPlaneStatic):
    def __init__(
        self,
        stop_device_at_tree_end: bool = True,
        normalize_action: bool = False,
        reference_path_file: Optional[str] = None,
        path_unit: Optional[str] = None,
        reference_path_manifest: Optional[str] = None,
        path_split: str = "train",
        path_lookahead_mm: float = 5.0,
        # 唯一配置入口：器械与物理参数默认从 config/device_profile.json 解析。
        # 下列显式参数默认为 None；只有需要做单因素对照时才传值，传入即覆盖并在日志中记录。
        device_profile: str = DEVICE_PROFILE_DEFAULT,
        physics_profile: str = PHYSICS_PROFILE_DEFAULT,
        wire_only: bool = False,
        randomize_insertion: bool = True,
        lcp_max_iterations: Optional[int] = None,
        dt_simulation: Optional[float] = None,
        guidewire_velocity_limit: Optional[float] = None,
        guidewire_tip_radius: Optional[float] = None,
        guidewire_tip_angle: Optional[float] = None,
        catheter_shape: Optional[str] = None,
        catheter_tip_length: Optional[float] = None,
        catheter_tip_radius: Optional[float] = None,
        catheter_tip_angle: Optional[float] = None,
        guidewire_young_modulus_tip: Optional[float] = None,
        guidewire_young_modulus_straight: Optional[float] = None,
        catheter_young_modulus_tip: Optional[float] = None,
        catheter_young_modulus_straight: Optional[float] = None,
        guidewire_collis_edges_tip: Optional[float] = None,
        guidewire_collis_edges_straight: Optional[float] = None,
        catheter_collis_edges_tip: Optional[float] = None,
        catheter_collis_edges_straight: Optional[float] = None,
        vessel_collision_both_side: Optional[bool] = None,
        friction: Optional[float] = None,
        guidewire_beams_per_mm_tip: Optional[float] = None,
        guidewire_beams_per_mm_straight: Optional[float] = None,
        catheter_beams_per_mm_tip: Optional[float] = None,
        catheter_beams_per_mm_straight: Optional[float] = None,
        lcp_build: Optional[bool] = None,
    ) -> None:
        # ---- 唯一器械/物理配置 ----
        # validate_pairing 额外强制“器械离散密度 × 外径 > 1”，避免 sphere_line
        # 模型与 2 edges/mm 的旧 profile 配出带空洞的碰撞包络。
        phy, devices = validate_pairing(device_profile, physics_profile)
        require_legacy_point_line_backend(phy, physics_profile)
        gw = devices["micro_guidewire"]
        ct = devices["micro_catheter"]

        def _pick(value, default):
            return default if value is None else value

        # 存全 __init__ 参数：eve ConfigHandler 序列化按 __init__ 签名逐个 getattr
        self.reference_path_file = reference_path_file
        self.path_unit = path_unit
        self.reference_path_manifest = reference_path_manifest
        self.path_split = path_split
        self.path_lookahead_mm = path_lookahead_mm
        self.device_profile = device_profile
        self.physics_profile = physics_profile
        self.collision_model = phy["collision_model"]
        self.contact_distance_mm = phy["contact_distance_mm"]
        self.lcp_max_iterations = int(_pick(lcp_max_iterations, phy["lcp_max_iterations"]))
        self.dt_simulation = float(_pick(dt_simulation, phy["dt_simulation_s"]))
        self.lcp_build = bool(_pick(lcp_build, phy["lcp_build"]))
        self.friction = float(_pick(friction, phy["friction"]))
        self.vessel_collision_both_side = bool(
            _pick(vessel_collision_both_side, phy["vessel_both_side"])
        )
        self.wire_only = wire_only
        self.randomize_insertion = randomize_insertion
        self.guidewire_velocity_limit = float(_pick(guidewire_velocity_limit, gw["velocity_limit"][0]))
        self.guidewire_tip_radius = float(_pick(guidewire_tip_radius, gw["tip_radius"]))
        self.guidewire_tip_angle = float(_pick(guidewire_tip_angle, gw["tip_angle_rad"]))
        self.catheter_shape = str(_pick(catheter_shape, ct["shape"]))
        self.catheter_tip_length = float(_pick(catheter_tip_length, ct["straight_tip_length"]))
        self.catheter_tip_radius = float(_pick(catheter_tip_radius, ct["tip_radius"]))
        self.catheter_tip_angle = float(_pick(catheter_tip_angle, ct["tip_angle_rad"]))
        self.guidewire_young_modulus_tip = float(
            _pick(guidewire_young_modulus_tip, gw["young_modulus_tip"]))
        self.guidewire_young_modulus_straight = float(
            _pick(guidewire_young_modulus_straight, gw["young_modulus_straight"]))
        self.catheter_young_modulus_tip = float(
            _pick(catheter_young_modulus_tip, ct["young_modulus_tip"]))
        self.catheter_young_modulus_straight = float(
            _pick(catheter_young_modulus_straight, ct["young_modulus_straight"]))
        self.guidewire_collis_edges_tip = float(
            _pick(guidewire_collis_edges_tip, gw["collis_edges_per_mm_tip"]))
        self.guidewire_collis_edges_straight = float(
            _pick(guidewire_collis_edges_straight, gw["collis_edges_per_mm_straight"]))
        self.catheter_collis_edges_tip = float(
            _pick(catheter_collis_edges_tip, ct["collis_edges_per_mm_tip"]))
        self.catheter_collis_edges_straight = float(
            _pick(catheter_collis_edges_straight, ct["collis_edges_per_mm_straight"]))
        self.guidewire_beams_per_mm_tip = float(
            _pick(guidewire_beams_per_mm_tip, gw["beams_per_mm_tip"]))
        self.guidewire_beams_per_mm_straight = float(
            _pick(guidewire_beams_per_mm_straight, gw["beams_per_mm_straight"]))
        self.catheter_beams_per_mm_tip = float(
            _pick(catheter_beams_per_mm_tip, ct["beams_per_mm_tip"]))
        self.catheter_beams_per_mm_straight = float(
            _pick(catheter_beams_per_mm_straight, ct["beams_per_mm_straight"]))

        # 所有几何/体素路径来自 endovascular 内部 manifest，并在此校验 SHA256。
        scene = _brain_scene_paths(verify=True)
        mesh = str(scene["collision_mesh"])
        visu_mesh = str(scene["visual_mesh"])
        branches = _load_branches_json(scene["branches"])
        insertion = list(scene["insertion_mm"])
        insertion_direction = list(scene["insertion_direction"])
        self.brain_asset_manifest = scene["manifest_path"]
        self.brain_asset_manifest_sha256 = scene["manifest_sha256"]

        vessel_tree = eve.intervention.vesseltree.FromMesh(
            mesh,
            insertion,
            insertion_direction,
            branch_list=branches,
            rotation_yzx_deg=[0.0, 0.0, 0.0],
            scaling_xyz=[1.0, 1.0, 1.0],
            rotate_branches=False,
            rotate_ip=False,
            visu_mesh=visu_mesh,
        )

        # micro-guidewire: Medtronic Mirage 0.008"（远端 0.008"/0.203mm、近端 0.012"/0.305mm，货号 103-0608），
        # 锥形亲水导丝，官方 Features: taper profile .008" distal + soft coil tip，专用于脑血管远端。
        # 等效杨氏模量：由 Synchro 14 (0.36mm / 43MPa, Robertshaw 2025 实测) 按弯曲刚度 E·d^4 守恒分段推算：
        #   远端 43*(0.36/0.2032)^4 ≈ 423.6 MPa；近端 43*(0.36/0.3048)^4 ≈ 83.7 MPa。
        # 单位约定：stEVE/BeamAdapter 采用 mm-kg-s，young_modulus 数值 = MPa * 1e3 (= kPa)。
        # tip 几何显式化（2026-11-12）：旧版未传 tip_radius/tip_angle，继承 12.1 mm/72°、
        # tip 弧长 15.2 mm。脑血管用 2.0 mm/72°（弧长 2.51 mm）作为工程假设默认值；
        # 该值不是厂商实测常数，需通过敏感性验证确定。
        device_guide = eve.intervention.device.JShaped(
            name="micro_guidewire",
            length=gw["length"],
            velocity_limit=(self.guidewire_velocity_limit, gw["velocity_limit"][1]),
            visu_edges_per_mm=0.5,
            tip_radius=self.guidewire_tip_radius,
            tip_angle=self.guidewire_tip_angle,
            tip_outer_diameter=gw["tip_outer_diameter"],
            straight_outer_diameter=gw["straight_outer_diameter"],
            tip_inner_diameter=gw["tip_inner_diameter"],
            straight_inner_diameter=gw["straight_inner_diameter"],
            mass_density_tip=gw["mass_density_tip"],
            mass_density_straight=gw["mass_density_straight"],
            young_modulus_tip=self.guidewire_young_modulus_tip,
            young_modulus_straight=self.guidewire_young_modulus_straight,
            collis_edges_per_mm_tip=self.guidewire_collis_edges_tip,
            collis_edges_per_mm_straight=self.guidewire_collis_edges_straight,
            beams_per_mm_tip=self.guidewire_beams_per_mm_tip,
            beams_per_mm_straight=self.guidewire_beams_per_mm_straight,
        )

        # micro-catheter: Medtronic Marathon 1.5F (105-5056)
        # 几何/力学/离散参数全部来自 config/device_profile.json。
        # Marathon 1.5F 是 flow-directed 微导管，tip 应为直头软管；但当前 BeamAdapter 的
        # Straight 类会生成 spire_diameter=0 的退化 rest shape，实测（2026-11-12）直头导管
        # 在 branch_1 上把导丝锁死在 arc 2.6%。默认改用小 J 近似，仅作为支撑导管近似，
        # 不是 Marathon 实物形状。"straight" 分支保留但暂不推荐。
        if self.catheter_shape == "straight":
            device_cath = eve.intervention.device.Straight(
                name="micro_catheter",
                length=ct["length"],
                velocity_limit=tuple(ct["velocity_limit"]),
                visu_edges_per_mm=0.5,
                tip_length=self.catheter_tip_length,
                tip_outer_diameter=ct["tip_outer_diameter"],
                straight_outer_diameter=ct["straight_outer_diameter"],
                tip_inner_diameter=ct["tip_inner_diameter"],
                straight_inner_diameter=ct["straight_inner_diameter"],
                color=(1.0, 0.0, 0.0),
                mass_density_tip=ct["mass_density_tip"],
                mass_density_straight=ct["mass_density_straight"],
                young_modulus_tip=self.catheter_young_modulus_tip,
                young_modulus_straight=self.catheter_young_modulus_straight,
                collis_edges_per_mm_tip=self.catheter_collis_edges_tip,
                collis_edges_per_mm_straight=self.catheter_collis_edges_straight,
                beams_per_mm_tip=self.catheter_beams_per_mm_tip,
                beams_per_mm_straight=self.catheter_beams_per_mm_straight,
            )
        elif self.catheter_shape == "jshaped":
            device_cath = eve.intervention.device.JShaped(
                name="micro_catheter",
                length=ct["length"],
                velocity_limit=tuple(ct["velocity_limit"]),
                visu_edges_per_mm=0.5,
                tip_radius=self.catheter_tip_radius,
                tip_angle=self.catheter_tip_angle,
                tip_outer_diameter=ct["tip_outer_diameter"],
                straight_outer_diameter=ct["straight_outer_diameter"],
                tip_inner_diameter=ct["tip_inner_diameter"],
                straight_inner_diameter=ct["straight_inner_diameter"],
                color=(1.0, 0.0, 0.0),
                mass_density_tip=ct["mass_density_tip"],
                mass_density_straight=ct["mass_density_straight"],
                young_modulus_tip=self.catheter_young_modulus_tip,
                young_modulus_straight=self.catheter_young_modulus_straight,
                collis_edges_per_mm_tip=self.catheter_collis_edges_tip,
                collis_edges_per_mm_straight=self.catheter_collis_edges_straight,
                beams_per_mm_tip=self.catheter_beams_per_mm_tip,
                beams_per_mm_straight=self.catheter_beams_per_mm_straight,
            )
        else:
            raise ValueError(
                f"catheter_shape 只支持 'straight'/'jshaped'，实际 {self.catheter_shape!r}"
            )

        # 物理基线：参数来自 config/device_profile.json 的 physics_profile。
        # production_point_line_v1 -> LMD 0.15/0.5（历史 Point/Line 回归）；
        # candidate_sphere_line_v1 -> LMD 0.02/0.5（真实球半径，尚未进入生产）。
        simulation = eve.intervention.simulation.SofaBeamAdapter(
            friction=self.friction,
            dt_simulation=self.dt_simulation,
            lmd_contact=self.contact_distance_mm,
            lmd_alarm=phy["alarm_distance_mm"],
            lcp_build=self.lcp_build,
            lcp_max_iterations=self.lcp_max_iterations,
            vessel_both_side=self.vessel_collision_both_side,
        )

        fluoroscopy = eve.intervention.fluoroscopy.TrackingOnly(
            simulation=simulation,
            vessel_tree=vessel_tree,
            image_frequency=phy["image_frequency_hz"],
            image_rot_zx=list(phy["image_rot_zx_deg"]),
        )

        # 目标：默认从 ICA 入口可达、半径 >= 0.5mm 的主干分支集合（44 条）随机采样，
        # 使导航路径长得足够覆盖 ICA -> MCA 主干及中距离分支（最长 ~200mm）。
        # 若给定 reference_path_manifest（批量 LTTO 路径），每次 reset 从集合采样一条；
        # 若给定 reference_path_file（单条 LTTO 规划路径，(N,3)），则以路径终点为固定目标。
        if reference_path_manifest is not None:
            target = ReferencePathSet(
                vessel_tree=vessel_tree,
                fluoroscopy=fluoroscopy,
                threshold=5,
                manifest_file=reference_path_manifest,
                split=path_split,
                path_unit=path_unit,
                lookahead_mm=path_lookahead_mm,
            )
        elif reference_path_file is not None:
            target = ReferencePathFinder(
                vessel_tree=vessel_tree,
                fluoroscopy=fluoroscopy,
                threshold=5,
                path_file=reference_path_file,
                path_unit=path_unit,
                lookahead_mm=path_lookahead_mm,
            )
        else:
            target = eve.intervention.target.CenterlineRandom(
                vessel_tree=vessel_tree,
                fluoroscopy=fluoroscopy,
                threshold=5,
                branches=TARGET_BRANCHES,
            )

        super().__init__(
            vessel_tree,
            [device_guide] if wire_only else [device_guide, device_cath],
            simulation,
            fluoroscopy,
            target,
            stop_device_at_tree_end,
            normalize_action,
        )

        # ---- 随机插入点（保证起终点对可达） ----
        # 插入点沿主支 brain_branch_1 前段随机采样，上限 = 最大出口弧长 - margin；
        # reset 时把"插入弧长 + margin"作为下界传给 ReferencePathSet（min_progress_arc_mm），
        # 只采样出口弧长满足下界的目标路径 —— 插入点必然位于所选路径上，
        # 因此任何"插入点→目标"配对都可达。
        self._insertion_rng = np.random.default_rng()
        self._insertion_arc_max: Optional[float] = None
        b1 = vessel_tree["brain_branch_1"]
        self._b1_coords = np.asarray(b1.coordinates, dtype=np.float64)
        self._b1_arcs = np.concatenate(
            [[0.0], np.cumsum(np.linalg.norm(np.diff(self._b1_coords, axis=0), axis=1))]
        )
        if (
            randomize_insertion
            and reference_path_manifest is not None
            and os.path.exists(reference_path_manifest)
        ):
            with open(reference_path_manifest, encoding="utf-8") as f:
                mf = json.load(f)
            if not isinstance(mf, dict) or mf.get("schema_version") != "reference_path_manifest_v2":
                raise ValueError(
                    f"参考路径 manifest 必须是 reference_path_manifest_v2: {reference_path_manifest}"
                )
            entries = [e for e in mf.get("paths", []) if e.get("status") == "ok"]
            exits = [e.get("exit_arc_mm") for e in entries]
            exits = [float(v) for v in exits if isinstance(v, (int, float))]
            if exits:
                self._insertion_arc_max = max(exits)

    def reset(
        self,
        episode_number: int = 0,
        seed: Optional[int] = None,
        options=None,
    ) -> None:
        self._randomize_insertion(seed)
        super().reset(episode_number, seed, options)

    def _randomize_insertion(self, seed: Optional[int] = None) -> None:
        """在主支前段随机采样插入点（位置 + 切向），并把可达性下界传给目标采样器。

        仅当配置了带 exit_arc_mm 的 manifest 时生效；否则保持构造时的固定插入点
        （CenterlineRandom / 单路径模式，行为同历史版本）。
        """
        if not self.randomize_insertion or self._insertion_arc_max is None:
            return
        margin = INSERTION_JUNCTION_MARGIN_MM
        arc_max = self._insertion_arc_max - margin
        if arc_max <= 1.0:
            return
        rng = np.random.default_rng(seed) if seed is not None else self._insertion_rng
        arc = float(rng.uniform(0.0, arc_max))
        idx = min(
            int(np.searchsorted(self._b1_arcs, arc, side="right")),
            len(self._b1_arcs) - 2,
        )
        pos = self._b1_coords[idx]
        direc = self._b1_coords[idx + 1] - self._b1_coords[idx]
        direc = direc / np.linalg.norm(direc)
        self.vessel_tree.insertion = Insertion(
            pos.astype(np.float32), direc.astype(np.float32)
        )
        # 目标采样器只允许"出口弧长 >= 插入弧长 + margin"的路径（路径包含插入点）
        target = self.target
        if hasattr(target, "min_progress_arc_mm"):
            target.min_progress_arc_mm = arc + margin
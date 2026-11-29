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

HERE = Path(__file__).resolve().parent
DATA_DIR = HERE.parent / "data/cerebrovascular"

# 训练目标分支集合（44 条，ICA 入口可达）：与 data/ica_paths/brain_stitched/manifest.json 对齐，
# 也是拼接路径生成脚本（gen_stitched_paths.py）的唯一名单来源。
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
        path_unit: str = "mm",
        reference_path_manifest: Optional[str] = None,
        path_split: str = "train",
        path_lookahead_mm: float = 5.0,
        lcp_max_iterations: int = 3000,
        dt_simulation: float = 0.003,
        wire_only: bool = False,
        randomize_insertion: bool = True,
        # 器械几何显式参数（2026-11-12）：旧版未传 tip_radius/tip_angle，
        # 导致导丝和导管都继承 JShaped 默认 12.1 mm / 72°（tip 弧长 15.2 mm）。
        # 这里把几何暴露出来，默认值改为脑血管器械的工程假设，用于敏感性验证；
        # 不是厂商实测常数，论文中必须标注为待验证参数。
        guidewire_velocity_limit: float = 40.0,
        guidewire_tip_radius: float = 2.0,
        guidewire_tip_angle: float = 0.4 * np.pi,
        catheter_shape: str = "jshaped",
        catheter_tip_length: float = 15.0,
        catheter_tip_radius: float = 2.0,
        catheter_tip_angle: float = 0.4 * np.pi,
        # 刚度参数（待验证）：当前 wire tip 423600 / shaft 83700 是按 E·d^4 从
        # Synchro14 推算的“等效模量”，会让 0.203mm tip 与 0.36mm 导丝等刚度，
        # 且 tip 比 shaft 更硬，与真实软 tip 相反。原版 stEVE 双器械用 1e3。
        # 默认保留历史值以复现旧 run；敏感性扫描通过参数下调。
        guidewire_young_modulus_tip: float = 423600,
        guidewire_young_modulus_straight: float = 83700,
        catheter_young_modulus_tip: float = 79400,
        catheter_young_modulus_straight: float = 79400,
        guidewire_collis_edges_tip: float = 2.0,
        guidewire_collis_edges_straight: float = 2.0,
        catheter_collis_edges_tip: float = 2.0,
        catheter_collis_edges_straight: float = 2.0,
        vessel_collision_both_side: bool = False,
        friction: float = 0.1,
        guidewire_beams_per_mm_tip: float = 1.4,
        catheter_beams_per_mm_tip: float = 1.4,
        lcp_build: bool = False,
    ) -> None:
        # 存全 __init__ 参数：eve ConfigHandler 序列化按 __init__ 签名逐个 getattr
        self.reference_path_file = reference_path_file
        self.path_unit = path_unit
        self.reference_path_manifest = reference_path_manifest
        self.path_split = path_split
        self.path_lookahead_mm = path_lookahead_mm
        self.lcp_max_iterations = lcp_max_iterations
        self.dt_simulation = dt_simulation
        self.wire_only = wire_only
        self.randomize_insertion = randomize_insertion
        self.guidewire_velocity_limit = guidewire_velocity_limit
        self.guidewire_tip_radius = guidewire_tip_radius
        self.guidewire_tip_angle = guidewire_tip_angle
        self.catheter_shape = catheter_shape
        self.catheter_tip_length = catheter_tip_length
        self.catheter_tip_radius = catheter_tip_radius
        self.catheter_tip_angle = catheter_tip_angle
        self.guidewire_young_modulus_tip = guidewire_young_modulus_tip
        self.guidewire_young_modulus_straight = guidewire_young_modulus_straight
        self.catheter_young_modulus_tip = catheter_young_modulus_tip
        self.catheter_young_modulus_straight = catheter_young_modulus_straight
        self.guidewire_collis_edges_tip = guidewire_collis_edges_tip
        self.guidewire_collis_edges_straight = guidewire_collis_edges_straight
        self.catheter_collis_edges_tip = catheter_collis_edges_tip
        self.catheter_collis_edges_straight = catheter_collis_edges_straight
        self.vessel_collision_both_side = vessel_collision_both_side
        self.friction = friction
        self.lcp_build = lcp_build
        self.guidewire_beams_per_mm_tip = guidewire_beams_per_mm_tip
        self.catheter_beams_per_mm_tip = catheter_beams_per_mm_tip

        mesh = os.path.join(DATA_DIR, "cerebral_collision.obj")
        visu_mesh = os.path.join(DATA_DIR, "cerebral_visual.obj")
        branches = _load_branches_json(os.path.join(DATA_DIR, "branches.json"))

        # ICA 入颅处：brain_branch_1 半径最大端 (r=2.08mm)
        insertion = [57.28, 86.30, 5.91]
        # 沿 branch_1 起点切线方向（朝向 MCA）
        insertion_direction = [-0.33, 0.41, 0.85]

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
            length=300,  # 脑血管最长路径 ~200mm，900 是主动脉冗余，缩短提速
            # 平移上限默认保留 stEVE 的 40 mm/s；脑血管 wire-only A/B 用
            # --wire-vmax 15 限制"高速顶住"局部最优，旋转上限不变。
            velocity_limit=(guidewire_velocity_limit, 3.14),
            visu_edges_per_mm=0.5,
            tip_radius=guidewire_tip_radius,
            tip_angle=guidewire_tip_angle,
            tip_outer_diameter=0.203,      # 0.008" 远端
            straight_outer_diameter=0.305, # 0.012" 近端
            tip_inner_diameter=0.0,
            straight_inner_diameter=0.0,   # 导丝实心
            mass_density_tip=6.45e-6,      # 镍钛 ≈ 6450 kg/m^3
            mass_density_straight=6.45e-6,
            young_modulus_tip=guidewire_young_modulus_tip,
            young_modulus_straight=guidewire_young_modulus_straight,
            collis_edges_per_mm_tip=guidewire_collis_edges_tip,
            collis_edges_per_mm_straight=guidewire_collis_edges_straight,
            beams_per_mm_tip=guidewire_beams_per_mm_tip,
            beams_per_mm_straight=0.6,
        )

        # micro-catheter: Medtronic Marathon 1.5F（远端 1.5F/0.50mm、近端 2.7F/0.90mm，货号 105-5056/105-5061C），
        # flow-directed 微导管，官方明示兼容 Mirage 0.008"、max guidewire 0.010"；
        # 内腔 近端 0.015"(0.381mm) → 远端 0.013"(0.330mm)。
        # 等效杨氏模量：由 Echelon 10 (0.57mm/47MPa, Robertshaw 2025 实测) 按 E·d^4 守恒推算：
        #   远端 47*(0.57/0.50)^4 ≈ 79.4 MPa；近端缺 Echelon 近端基准，按定案与远端同值（见 handoff 第 5 节）。
        # Marathon 1.5F 是 flow-directed 微导管，tip 应为直头软管；但当前 BeamAdapter 的
        # Straight 类会生成 spire_diameter=0 的退化 rest shape，实测（2026-11-12）直头导管
        # 在 branch_1 上把导丝锁死在 arc 2.6%，调 friction=0.02 / tip_length=5 均无效。
        # 因此默认改用小 J 近似（2 mm/72°，tip 弧长 2.5 mm），这是当前唯一走通 branch_1 的
        # 导管几何；仅作为“支撑导管近似”，不是 Marathon 实物形状，论文中必须标注。
        # "straight" 分支保留但暂不推荐，除非先修复 Straight/ProceduralShape。
        if catheter_shape == "straight":
            device_cath = eve.intervention.device.Straight(
                name="micro_catheter",
                length=300,  # 同 guidewire，缩短提速
                velocity_limit=(40, 3.14),
                visu_edges_per_mm=0.5,
                tip_length=catheter_tip_length,
                tip_outer_diameter=0.50,        # 1.5F 远端
                straight_outer_diameter=0.90,   # 2.7F 近端
                tip_inner_diameter=0.33,        # 0.013" 远端内腔
                straight_inner_diameter=0.381,  # 0.015" 近端内腔
                color=(1.0, 0.0, 0.0),
                mass_density_tip=2.0e-6,        # 聚合物+编织复合 ≈ 2000 kg/m^3
                mass_density_straight=2.0e-6,
                young_modulus_tip=catheter_young_modulus_tip,
                young_modulus_straight=catheter_young_modulus_straight,
                collis_edges_per_mm_tip=catheter_collis_edges_tip,
                collis_edges_per_mm_straight=catheter_collis_edges_straight,
                beams_per_mm_tip=catheter_beams_per_mm_tip,
                beams_per_mm_straight=0.6,
            )
        elif catheter_shape == "jshaped":
            # 默认：小 J 支撑导管近似；2 mm/72°（tip 弧长 2.5 mm）是 2026-11-12 唯一
            # 走通 branch_1 的配置。tip_radius/tip_angle 可调用于敏感性验证。
            device_cath = eve.intervention.device.JShaped(
                name="micro_catheter",
                length=300,
                velocity_limit=(40, 3.14),
                visu_edges_per_mm=0.5,
                tip_radius=catheter_tip_radius,
                tip_angle=catheter_tip_angle,
                tip_outer_diameter=0.50,
                straight_outer_diameter=0.90,
                tip_inner_diameter=0.33,
                straight_inner_diameter=0.381,
                color=(1.0, 0.0, 0.0),
                mass_density_tip=2.0e-6,
                mass_density_straight=2.0e-6,
                young_modulus_tip=catheter_young_modulus_tip,
                young_modulus_straight=catheter_young_modulus_straight,
                collis_edges_per_mm_tip=catheter_collis_edges_tip,
                collis_edges_per_mm_straight=catheter_collis_edges_straight,
                beams_per_mm_tip=catheter_beams_per_mm_tip,
                beams_per_mm_straight=0.6,
            )
        else:
            raise ValueError(
                f"catheter_shape 只支持 'straight'/'jshaped'，实际 {catheter_shape!r}"
            )

        # 物理基线（已验证：200 步 / 370 接触零穿壁、主支 reached=True）：
        #   dt=0.003 压缩单步隧穿窗口；LMD contact 0.15/alarm 0.5 提高接触刚性；
        #   关闭 build_lcp（LCP 约束矩阵构建）单步提速约 6 倍。
        # 详见 debug-sofa-tip-penetration.md。
        simulation = eve.intervention.simulation.SofaBeamAdapter(
            friction=friction,
            dt_simulation=dt_simulation,
            lmd_contact=0.15,
            lmd_alarm=0.5,
            lcp_build=lcp_build,
            lcp_max_iterations=lcp_max_iterations,
            vessel_both_side=vessel_collision_both_side,
        )

        fluoroscopy = eve.intervention.fluoroscopy.TrackingOnly(
            simulation=simulation,
            vessel_tree=vessel_tree,
            image_frequency=7.5,
            image_rot_zx=[20, 5],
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
                entries = [e for e in json.load(f) if e.get("status") == "ok"]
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
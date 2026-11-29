"""腹主动脉双器械场景：stEVE FromMesh + SofaBeamAdapter（导丝 + 微导管）。

只读接入 vascular_navigation 的腹主动脉 STL 与中心线图；不修改其数据。
"""
import json
import os

import numpy as np
import eve
from eve.intervention.vesseltree.util.branch import BranchWithRadii
from eve_bench.pathfinder import ReferencePathFinder

HERE = os.path.dirname(os.path.abspath(__file__))
VASC = "/data1/wangtao/lerobot_training/vascular_navigation"
SCENE = os.path.join(VASC, "data/processed/abdominal_aorta")
RAW_STL = os.path.join(VASC, "data/raw/abdominal_aorta/Abdominal_Aorta_raw_original.stl")
# 原始 STL 法向朝外；单面碰撞下导丝会穿出管壁。
# 这份是仅翻转三角面绕向（法向朝内）的毫米制碰撞网格，物理尺寸未改。
COLLISION_STL = os.path.join(HERE, "aorta_collision_flipped.stl")

# 器械参数沿用脑血管双器械（Mirage 0.008" + Marathon 1.5F 等效参数），
# 直径不修改；长度加长到 450 mm 以覆盖 273 mm 路径。
GUIDE = dict(
    name="micro_guidewire", length=450, velocity_limit=(40.0, 3.14),
    visu_edges_per_mm=0.5, tip_radius=2.0, tip_angle=0.4 * np.pi,
    tip_outer_diameter=0.203, straight_outer_diameter=0.305,
    tip_inner_diameter=0.0, straight_inner_diameter=0.0,
    mass_density_tip=6.45e-6, mass_density_straight=6.45e-6,
    young_modulus_tip=423600.0, young_modulus_straight=83700.0,
    collis_edges_per_mm_tip=2.0, collis_edges_per_mm_straight=2.0,
    beams_per_mm_tip=1.4, beams_per_mm_straight=0.6,
)
CATH = dict(
    name="micro_catheter", length=450, velocity_limit=(40.0, 3.14),
    visu_edges_per_mm=0.5, tip_radius=2.0, tip_angle=0.4 * np.pi,
    tip_outer_diameter=0.50, straight_outer_diameter=0.90,
    tip_inner_diameter=0.33, straight_inner_diameter=0.381,
    color=(1.0, 0.0, 0.0),
    mass_density_tip=2.0e-6, mass_density_straight=2.0e-6,
    young_modulus_tip=79400.0, young_modulus_straight=79400.0,
    collis_edges_per_mm_tip=2.0, collis_edges_per_mm_straight=2.0,
    beams_per_mm_tip=1.4, beams_per_mm_straight=0.6,
)


def load_branches():
    g = json.load(open(os.path.join(SCENE, "centerline_graph.json")))
    P = np.asarray(g["points"], float) * 1000.0  # mm
    rad = np.asarray(g["point_radius_m"], float) * 1000.0  # mm
    out = []
    for b in g["branches"]:
        idx = list(b["point_indices"])
        out.append(BranchWithRadii(
            name="aorta_branch_%d" % b["branch_id"],
            coordinates=P[idx].astype(np.float32),
            radii=rad[idx].astype(np.float32),
        ))
    return out


def make_scene(path_file, seed=0, visual=False, display_size=(600, 860)):
    branches = load_branches()
    ins = np.load(os.path.join(HERE, "aorta_insertion.npy"))
    ip_pos, ip_dir = ins[0], ins[1]

    vt = eve.intervention.vesseltree.FromMesh(
        COLLISION_STL, ip_pos, ip_dir, branch_list=branches,
        rotation_yzx_deg=[0.0, 0.0, 0.0],
        scaling_xyz=[1.0, 1.0, 1.0],
        rotate_branches=False, rotate_ip=False,
        visu_mesh=COLLISION_STL,
    )

    guide = eve.intervention.device.JShaped(**GUIDE)
    cath = eve.intervention.device.JShaped(**CATH)

    sim = eve.intervention.simulation.SofaBeamAdapter(
        friction=0.1, dt_simulation=0.003,
        lmd_contact=0.15, lmd_alarm=0.5,
        lcp_build=False, lcp_max_iterations=3000,
        vessel_both_side=False,
    )
    sim.display_size = display_size
    if visual:
        sim.init_visual_nodes = True
    fluoro = eve.intervention.fluoroscopy.TrackingOnly(
        simulation=sim, vessel_tree=vt,
        image_frequency=7.5, image_rot_zx=[20, 5],
    )
    target = ReferencePathFinder(
        vessel_tree=vt, fluoroscopy=fluoro, threshold=5.0,
        path_file=path_file, path_unit="mm",
        goal_at_end=True, lookahead_mm=10.0,
    )
    inter = eve.intervention.MonoPlaneStatic(
        vt, [guide, cath], sim, fluoro, target,
        stop_device_at_tree_end=True, normalize_action=False,
    )
    inter.reset(0, seed)
    inter.reset_devices()
    return inter

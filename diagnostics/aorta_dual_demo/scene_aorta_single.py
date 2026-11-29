"""单导丝、髂动脉入口、弓上分支目标。"""
import os

import numpy as np
import eve
from eve_bench.pathfinder import ReferencePathFinder

from scene_aorta import (COLLISION_STL, GUIDE, load_branches)

HERE = os.path.dirname(os.path.abspath(__file__))
PATH_FILE = os.path.join(HERE, "aorta_iliac_path.npy")

GUIDE_SINGLE = dict(GUIDE, length=550)


def make_single_scene(path_file=PATH_FILE, seed=0, visual=False, display_size=(700, 1000)):
    branches = load_branches()
    path = np.load(path_file).astype(np.float64)
    ip_pos = path[0]
    ip_dir = path[min(8, len(path) - 1)] - path[0]
    ip_dir = ip_dir / np.linalg.norm(ip_dir)

    vt = eve.intervention.vesseltree.FromMesh(
        COLLISION_STL, ip_pos, ip_dir, branch_list=branches,
        rotation_yzx_deg=[0.0, 0.0, 0.0],
        scaling_xyz=[1.0, 1.0, 1.0],
        rotate_branches=False, rotate_ip=False,
        visu_mesh=COLLISION_STL,
    )
    guide = eve.intervention.device.JShaped(**GUIDE_SINGLE)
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
        path_file=os.path.abspath(path_file), path_unit="mm",
        goal_at_end=True, lookahead_mm=10.0,
    )
    inter = eve.intervention.MonoPlaneStatic(
        vt, [guide], sim, fluoro, target,
        stop_device_at_tree_end=True, normalize_action=False,
    )
    inter.reset(0, seed)
    inter.reset_devices()
    return inter

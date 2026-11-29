"""用 43/47 MPa（脑血管器械刚度）在现有血管 mesh 上跑 1 个 seed，
验证导丝/导管推进行为是否合理（软不软、有无穿透/NaN）。

背景：真正的颅内脑血管 mesh 尚未就位，这里先复用 DualDeviceNav 的
`vessel_architecture_collision.obj` + LCCA/LVA/RCCA/RVA 中心线做"器械绝对刚度"
验证——因为"43/47 MPa 软不软、会不会穿透血管"是器械力学参数问题，用任意真实
血管 mesh 都能暴露，跟具体是哪套血管关系不大。

用法：
    source activate.sh
    DISPLAY=:99 python verify_device_stiffness.py
"""
import os
import numpy as np
import eve
from eve_bench.dualdevicenav import load_branches, DATA_DIR


def main():
    mesh = os.path.join(DATA_DIR, "vessel_architecture_collision.obj")
    visu_mesh = os.path.join(DATA_DIR, "vessel_architecture_visual.obj")
    branches = load_branches(os.path.join(DATA_DIR, "Centrelines_comb"))
    insertion = [65.0, -5.0, 35.0]

    vessel_tree = eve.intervention.vesseltree.FromMesh(
        mesh,
        insertion,
        [-1.0, 0.0, 1.0],
        branch_list=branches,
        rotation_yzx_deg=[90, -90, 0],
        scaling_xyz=[1.0, 1.0, 1.0],
        rotate_branches=False,
        rotate_ip=False,
        visu_mesh=visu_mesh,
    )

    # micro-guidewire 43 MPa / 0.36 mm
    guide = eve.intervention.device.JShaped(
        name="micro_guidewire",
        length=900,
        velocity_limit=(40, 3.14),
        visu_edges_per_mm=0.5,
        tip_outer_diameter=0.36,
        straight_outer_diameter=0.36,
        tip_inner_diameter=0.0,
        straight_inner_diameter=0.36,
        mass_density_tip=0.000005,
        mass_density_straight=0.000005,
        young_modulus_tip=43,
        young_modulus_straight=43,
        beams_per_mm_straight=0.6,
    )

    # micro-catheter 47 MPa / 0.57 mm
    cath = eve.intervention.device.JShaped(
        name="micro_catheter",
        length=900,
        velocity_limit=(40, 3.14),
        visu_edges_per_mm=0.5,
        tip_outer_diameter=0.57,
        straight_outer_diameter=0.57,
        tip_inner_diameter=0.4,
        straight_inner_diameter=0.4,
        color=(1.0, 0.0, 0.0),
        mass_density_tip=0.000005,
        mass_density_straight=0.000005,
        young_modulus_tip=47,
        young_modulus_straight=47,
        beams_per_mm_straight=0.6,
    )

    simulation = eve.intervention.simulation.SofaBeamAdapter(friction=0.001)
    fluoroscopy = eve.intervention.fluoroscopy.TrackingOnly(
        simulation=simulation,
        vessel_tree=vessel_tree,
        image_frequency=7.5,
        image_rot_zx=[20, 5],
    )
    target = eve.intervention.target.CenterlineRandom(
        vessel_tree=vessel_tree,
        fluoroscopy=fluoroscopy,
        threshold=5,
        branches=[
            "Centerline curve - LCCA.mrk",
            "Centerline curve - LVA.mrk",
            "Centerline curve - RCCA.mrk",
            "Centerline curve - RVA.mrk",
        ],
    )

    intervention = eve.intervention.MonoPlaneStatic(
        vessel_tree,
        [guide, cath],
        simulation,
        fluoroscopy,
        target,
    )

    intervention.reset(0)
    # 双器械都以 40 mm/s 直线推进，不旋转（每步推进 ~5.3mm @7.5Hz）
    action = np.array([[40.0, 0.0], [40.0, 0.0]], dtype=float)

    print("step | inserted(guide,cath) | tip_3d(x,y,z)")
    n_steps = 120
    for i in range(n_steps):
        intervention.step(action)
        inserted = intervention.device_lengths_inserted
        tip = simulation.dof_positions[0]
        if not np.all(np.isfinite(tip)):
            print(f"[!] step {i}: tip 出现 NaN/inf，力学发散！")
            break
        print(
            f"{i:4d} | ({inserted[0]:7.2f},{inserted[1]:7.2f}) | "
            f"({tip[0]:8.2f},{tip[1]:8.2f},{tip[2]:8.2f})"
        )

    print("\nfinal inserted:", intervention.device_lengths_inserted)

    if hasattr(simulation, "close"):
        simulation.close()


if __name__ == "__main__":
    main()
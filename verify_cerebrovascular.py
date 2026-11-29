"""在脑血管场景（MechanicalThrombectomy 环境）跑 1 个 seed，
验证 43/47 MPa 器械的推进/弯曲是否正常、是否穿透血管。

用法：
    source activate.sh
    DISPLAY=:99 python verify_cerebrovascular.py
"""
import numpy as np
from eve_bench import MechanicalThrombectomy


def main():
    intervention = MechanicalThrombectomy()
    intervention.reset(0)

    # 收集所有中心线点与其半径，用于"穿透血管"检测
    vessel_tree = intervention.vessel_tree
    coords = []
    radii = []
    for b in vessel_tree.branches:
        coords.append(b.coordinates)
        radii.append(b.radii)
    centerline = np.vstack(coords)          # (N,3) mm
    centerline_r = np.concatenate(radii)     # (N) mm

    # 双器械都以 40 mm/s 直线推进（每步 ~5.3mm @7.5Hz）
    action = np.array([[40.0, 0.0], [40.0, 0.0]], dtype=float)

    print("step | inserted(guide,cath) | tip_3d | 距中心线(min_dist/该点半径)")
    max_steps = 130
    for i in range(max_steps):
        intervention.step(action)
        inserted = intervention.device_lengths_inserted
        tip = intervention.simulation.dof_positions[0]

        if not np.all(np.isfinite(tip)):
            print(f"[!] step {i}: tip 出现 NaN/inf，力学发散！")
            break

        d = np.linalg.norm(centerline - tip, axis=1)
        j = int(np.argmin(d))
        min_dist = d[j]
        r_at = centerline_r[j]
        # 穿透判据：tip 距最近中心线超过该点半径 + 1mm 容差
        pierced = min_dist > r_at + 1.0
        flag = "  <-- 疑似穿透!" if pierced else ""
        print(
            f"{i:4d} | ({inserted[0]:7.2f},{inserted[1]:7.2f}) | "
            f"({tip[0]:8.2f},{tip[1]:8.2f},{tip[2]:8.2f}) | "
            f"{min_dist:6.2f}/{r_at:.2f}{flag}"
        )

    print("\nfinal inserted:", intervention.device_lengths_inserted)

    if hasattr(intervention.simulation, "close"):
        intervention.simulation.close()


if __name__ == "__main__":
    main()
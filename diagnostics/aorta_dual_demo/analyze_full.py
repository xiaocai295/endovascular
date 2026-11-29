"""分析腹主动脉双器械运行：路径进度、偏差、导管跟随、管内/穿壁、终点。"""
import json
import os

import numpy as np
import pyvista as pv

HERE = os.path.dirname(os.path.abspath(__file__))


def main(case_dir="run_full", case="full"):
    z = np.load(os.path.join(HERE, case_dir, f"{case}.npz"))
    meta = json.load(open(os.path.join(HERE, case_dir, f"{case}.json")))["meta"]
    tips = z["tip"]
    ins = z["ins"]
    path = z["path"]
    seg = np.diff(path, axis=0)
    sl = np.linalg.norm(seg, axis=1)
    s = np.concatenate([[0.0], np.cumsum(sl)])

    def proj(p):
        a = path[:-1]
        ab = seg
        den = np.maximum((ab * ab).sum(1), 1e-12)
        t = np.clip(((p[None, :] - a) * ab).sum(1) / den, 0.0, 1.0)
        q = a + t[:, None] * ab
        dd = np.linalg.norm(p[None, :] - q, axis=1)
        k = int(np.argmin(dd))
        return float(dd[k]), float(s[k] + t[k] * sl[k])

    arcs, devs = [], []
    for p in tips:
        d, a = proj(p)
        devs.append(d)
        arcs.append(a)
    arcs = np.array(arcs)
    devs = np.array(devs)
    move = np.linalg.norm(np.diff(tips, axis=0), axis=1)

    m = pv.read(os.path.join(HERE, "aorta_collision_flipped.stl"))
    sel = pv.PolyData(tips).select_enclosed_points(m, check_surface=False, tolerance=1e-3)
    inside = np.asarray(sel["SelectedPoints"]).astype(bool)

    print("case", case, "steps", len(tips) - 1, "stopped", meta["stopped_by"])
    print("path_len %.2f mm | final arc %.2f | max arc %.2f (%.1f%%)"
          % (s[-1], arcs[-1], arcs.max(), 100 * arcs.max() / s[-1]))
    print("ins_w final %.2f | ins_c final %.2f | catheter lag %.2f mm"
          % (ins[-1, 0], ins[-1, 1], ins[-1, 0] - ins[-1, 1]))
    print("deviation: mean %.2f max %.2f final %.2f mm"
          % (devs.mean(), devs.max(), devs[-1]))
    print("inside mesh: %d/%d; outside steps: %s"
          % (inside.sum(), len(inside),
             np.where(~inside)[0][:20].tolist() if (~inside).any() else "none"))
    print("step move: mean %.2f max %.2f mm; max jump %.3f"
          % (move.mean(), move.max(), move.max()))
    print("final tip", np.round(tips[-1], 2), "goal", np.round(path[-1], 2),
          "dist_to_goal %.2f mm" % np.linalg.norm(tips[-1] - path[-1]))
    # 进度时间线（每 20 步）
    print("t   arc   dev   ins_w  ins_c  inside")
    for t in range(0, len(tips), 20):
        print("%3d %6.1f %5.2f %6.2f %6.2f %s"
              % (t, arcs[t], devs[t], ins[t, 0], ins[t, 1], inside[t]))
    out = {"meta": meta, "path_len": float(s[-1]),
           "final_arc": float(arcs[-1]), "max_arc": float(arcs.max()),
           "final_ins": ins[-1].tolist(),
           "dev_mean": float(devs.mean()), "dev_max": float(devs.max()),
           "inside_frac": float(inside.mean()),
           "dist_to_goal": float(np.linalg.norm(tips[-1] - path[-1]))}
    with open(os.path.join(HERE, case_dir, "analysis.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1, ensure_ascii=False)
    print("wrote analysis.json")


if __name__ == "__main__":
    main()

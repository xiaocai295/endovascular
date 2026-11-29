"""跑一条腹主动脉双器械路径（脚本路径跟随，无训练）。"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, "/data1/wangtao/lerobot_training/endovascular/diagnostics/branch37_scripted_feasibility")

from scene_aorta import make_scene
from controller_aorta import PathFollow
import diag_lib as L


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=250)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--v-w", type=float, default=10.0)
    ap.add_argument("--lag", type=float, default=40.0)
    ap.add_argument("--out", default=os.path.join(HERE, "run_baseline"))
    ap.add_argument("--case", default="aorta_dual_baseline")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    path = np.load(os.path.join(HERE, "aorta_path.npy"))
    ctrl = PathFollow(path, v_w=a.v_w, lag_mm=a.lag)

    t0 = time.time()
    inter = make_scene(os.path.join(HERE, "aorta_path.npy"), seed=a.seed)
    print("build+reset %.1f s" % (time.time() - t0), flush=True)

    st = L.read_state(inter, with_internals=False)
    tip, d, bend, axis = L.tip_frame(st["dof"])
    recs = [{"step": -1, "tip": tip.tolist(), "dir": d.tolist(),
             "ins": st["ins"].tolist(), "rot": st["rot"].tolist(),
             "arc": 0.0, "dist": 0.0, "tag": {}}]
    dofs, tips, ins_hist, rot_hist = [st["dof"].copy()], [tip.copy()], [st["ins"].copy()], [st["rot"].copy()]

    stopped = "max_steps"
    for step in range(a.steps):
        act, tag = ctrl.act(tip, st["ins"])
        t = time.time()
        inter.step(act)
        dt = time.time() - t
        try:
            st = L.read_state(inter, with_internals=False)
        except Exception as e:
            stopped = "read_error:%s" % e
            break
        if st["sim_error"] or st["dof"] is None:
            stopped = "sim_error"
            break
        if not np.all(np.isfinite(st["dof"])):
            stopped = "nan"
            break
        tip, d, bend, axis = L.tip_frame(st["dof"])
        rec = {"step": step, "tip": tip.tolist(), "dir": d.tolist(),
               "ins": st["ins"].tolist(), "rot": st["rot"].tolist(),
               "arc": tag["arc"], "dist": tag["dist"], "tag": tag,
               "wall_s": round(dt, 2)}
        recs.append(rec)
        dofs.append(st["dof"].copy())
        tips.append(tip.copy())
        ins_hist.append(st["ins"].copy())
        rot_hist.append(st["rot"].copy())
        if step % 10 == 0 or step < 5:
            print("step %3d  %.1fs  ins=(%.1f,%.1f)  arc=%.1f  dist=%.2f  tip=%s"
                  % (step, dt, st["ins"][0], st["ins"][1], tag["arc"], tag["dist"],
                     np.round(tip, 1)), flush=True)
        if tag["arc"] >= ctrl.s[-1] - 2.0:
            stopped = "goal"
            break

    meta = {"case": a.case, "seed": a.seed, "steps_requested": a.steps,
            "steps_run": len(recs) - 1, "stopped_by": stopped,
            "path_len_mm": float(ctrl.s[-1]), "wall_s": round(time.time() - t0, 1),
            "v_w": a.v_w, "lag_mm": a.lag}
    with open(os.path.join(a.out, f"{a.case}.json"), "w", encoding="utf-8") as f:
        json.dump({"meta": meta, "records": recs}, f, ensure_ascii=False)
    np.savez_compressed(os.path.join(a.out, f"{a.case}.npz"),
                        dof=np.asarray(dofs, float), tip=np.asarray(tips, float),
                        ins=np.asarray(ins_hist, float), rot=np.asarray(rot_hist, float),
                        path=path)
    print("DONE", meta, flush=True)


if __name__ == "__main__":
    main()

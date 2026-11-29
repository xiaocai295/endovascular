"""单导丝髂动脉→弓上分支：路径跟随运行。"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, "/data1/wangtao/lerobot_training/endovascular/diagnostics/branch37_scripted_feasibility")

import diag_lib as L
from scene_aorta_single import make_single_scene, PATH_FILE


class WireFollow:
    def __init__(self, path, v=10.0, v_slow=6.0, dev_limit=12.0):
        self.path = np.asarray(path, float)
        self.seg = np.linalg.norm(np.diff(self.path, axis=0), axis=1)
        self.s = np.concatenate([[0.0], np.cumsum(self.seg)])
        self.v, self.v_slow, self.dev_limit = v, v_slow, dev_limit

    def project(self, p):
        a = self.path[:-1]
        ab = self.path[1:] - a
        den = np.maximum((ab * ab).sum(1), 1e-12)
        t = np.clip(((p[None] - a) * ab).sum(1) / den, 0, 1)
        q = a + t[:, None] * ab
        d = np.linalg.norm(p[None] - q, axis=1)
        k = int(np.argmin(d))
        return float(d[k]), float(self.s[k] + t[k] * self.seg[k])

    def act(self, tip):
        dist, arc = self.project(np.asarray(tip, float))
        v = self.v if dist < self.dev_limit else self.v_slow
        return np.array([[v, 0.0]], dtype=float), {"arc": arc, "dist": dist, "v": v}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--steps", type=int, default=5)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--v", type=float, default=10.0)
    ap.add_argument("--out", default=os.path.join(HERE, "run_single_iliac"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    path = np.load(PATH_FILE)
    ctrl = WireFollow(path, v=a.v)
    t0 = time.time()
    inter = make_single_scene(PATH_FILE, seed=a.seed)
    print("build+reset %.1f s" % (time.time() - t0), flush=True)

    st = L.read_state(inter, with_internals=False)
    tip, _, _, _ = L.tip_frame(st["dof"])
    dofs, ins_hist, tips, arcs, devs = [st["dof"].copy()], [st["ins"].copy()], [tip.copy()], [0.0], [0.0]
    stopped = "max_steps"
    for step in range(a.steps):
        act, tag = ctrl.act(tip)
        inter.step(act)
        st = L.read_state(inter, with_internals=False)
        if st["sim_error"] or st["dof"] is None or not np.all(np.isfinite(st["dof"])):
            stopped = "sim_error" if st["sim_error"] else "nan"
            break
        tip, _, _, _ = L.tip_frame(st["dof"])
        dofs.append(st["dof"].copy()); ins_hist.append(st["ins"].copy())
        tips.append(tip.copy()); arcs.append(tag["arc"]); devs.append(tag["dist"])
        if step % 5 == 0 or step < 5:
            print("step %3d ins=%.1f arc=%.1f dev=%.2f tip=%s"
                  % (step, st["ins"][0], tag["arc"], tag["dist"], np.round(tip, 1)), flush=True)
        if tag["arc"] >= ctrl.s[-1] - 3.0:
            stopped = "goal"
            break

    meta = {"steps_run": len(dofs) - 1, "stopped_by": stopped,
            "wall_s": round(time.time() - t0, 1), "v": a.v,
            "path_len_mm": float(ctrl.s[-1]), "seed": a.seed}
    with open(os.path.join(a.out, "single_iliac.json"), "w", encoding="utf-8") as f:
        json.dump({"meta": meta, "arc": arcs, "dev": devs}, f, ensure_ascii=False)
    np.savez_compressed(os.path.join(a.out, "single_iliac.npz"),
                        dof=np.asarray(dofs, float), ins=np.asarray(ins_hist, float),
                        tip=np.asarray(tips, float), path=path)
    print("DONE", meta, flush=True)


if __name__ == "__main__":
    main()

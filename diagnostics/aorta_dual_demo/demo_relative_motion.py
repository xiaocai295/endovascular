"""短演示：导丝与导管独立伸缩，验证相对运动。"""
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, "/data1/wangtao/lerobot_training/endovascular/diagnostics/branch37_scripted_feasibility")

import diag_lib as L
from scene_aorta import make_scene

OUT = os.path.join(HERE, "relative_motion")
os.makedirs(OUT, exist_ok=True)
N_ACTIVE = 273


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def point_at(p, s, q):
    q = float(np.clip(q, 0, s[-1]))
    k = min(max(int(np.searchsorted(s, q, side="right") - 1), 0), len(p) - 2)
    t = (q - s[k]) / max(s[k + 1] - s[k], 1e-12)
    return p[k] + t * (p[k + 1] - p[k])


path = np.load(os.path.join(HERE, "aorta_path.npy"))
inter = make_scene(os.path.join(HERE, "aorta_path.npy"), seed=0)

st = L.read_state(inter, with_internals=False)
tip, _, _, _ = L.tip_frame(st["dof"])
recs = [{"step": -1, "tip": tip.tolist(), "ins": st["ins"].tolist(),
         "lag": float(st["ins"][0] - st["ins"][1]), "phase": "start"}]
dofs, ins_hist, tips = [st["dof"].copy()], [st["ins"].copy()], [tip.copy()]
cath_tips = [None]

V = 12.0
PHASE_A, PHASE_B, PHASE_C = 15, 12, 5
t0 = time.time()
stopped = "max_steps"
for step in range(PHASE_A + PHASE_B + PHASE_C):
    iw, ic = float(st["ins"][0]), float(st["ins"][1])
    if step < PHASE_A:
        act = np.array([[V, 0.0], [0.0, 0.0]])
        phase = "wire_only"
    elif step < PHASE_A + PHASE_B:
        act = np.array([[0.0, 0.0], [V, 0.0]])
        phase = "cath_catchup"
    else:
        act = np.array([[V, 0.0], [V, 0.0]])
        phase = "both"
    # 不允许导管超过导丝，保留至少 3 mm 导丝外露
    if act[1, 0] > 0 and ic + act[1, 0] * 0.14 > iw - 3.0:
        act[1, 0] = 0.0
    inter.step(act)
    try:
        st = L.read_state(inter, with_internals=False)
    except Exception as e:
        stopped = "read_error:%s" % e
        break
    if st["sim_error"] or st["dof"] is None or not np.all(np.isfinite(st["dof"])):
        stopped = "sim_error" if st["sim_error"] else "nan"
        break
    tip, _, _, _ = L.tip_frame(st["dof"])
    d = st["dof"][:N_ACTIVE]
    cum = arc(d)
    lag = float(st["ins"][0] - st["ins"][1])
    ct = point_at(d, cum, lag) if lag > 0 else d[0]
    recs.append({"step": step, "tip": tip.tolist(), "ins": st["ins"].tolist(),
                 "lag": lag, "phase": phase, "cath_tip": ct.tolist()})
    dofs.append(st["dof"].copy())
    ins_hist.append(st["ins"].copy())
    tips.append(tip.copy())
    cath_tips.append(ct.copy())
    print("step %2d %-12s ins=(%.1f,%.1f) lag=%.1f tip=%s"
          % (step, phase, st["ins"][0], st["ins"][1], lag, np.round(tip, 1)), flush=True)

meta = {"steps_run": len(recs) - 1, "stopped_by": stopped,
        "wall_s": round(time.time() - t0, 1), "v": V,
        "phases": {"wire_only": PHASE_A, "cath_catchup": PHASE_B, "both": PHASE_C}}
with open(os.path.join(OUT, "relative_motion.json"), "w", encoding="utf-8") as f:
    json.dump({"meta": meta, "records": recs}, f, ensure_ascii=False)
np.savez_compressed(os.path.join(OUT, "relative_motion.npz"),
                    dof=np.asarray(dofs, float), ins=np.asarray(ins_hist, float),
                    tip=np.asarray(tips, float), path=path)
print("DONE", meta, flush=True)

"""单导丝髂动脉→弓上分支：弓部/分支弯曲分析。"""
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(HERE, "run_single_iliac_full")

z = np.load(os.path.join(RUN, "single_iliac.npz"))
dofs, ins, path = z["dof"], z["ins"], z["path"]
T = len(dofs)


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def project_arc(q, p, s):
    a, ab = p[:-1], p[1:] - p[:-1]
    t = np.clip(((q[None] - a) * ab).sum(1) / np.maximum((ab * ab).sum(1), 1e-12), 0, 1)
    d = np.linalg.norm(q[None] - (a + t[:, None] * ab), axis=1)
    k = int(np.argmin(d))
    return float(d[k]), float(s[k] + t[k] * (s[k + 1] - s[k]))


def shape(p):
    if len(p) < 3:
        return None
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    turn = 0.0
    mx = 0.0
    for i in range(len(p) - 2):
        u, v = p[i + 1] - p[i], p[i + 2] - p[i + 1]
        nu, nv = np.linalg.norm(u), np.linalg.norm(v)
        if nu > 1e-9 and nv > 1e-9:
            ang = np.degrees(np.arccos(np.clip(u @ v / nu / nv, -1, 1)))
            turn += ang
            mx = max(mx, ang)
    chord = np.linalg.norm(p[-1] - p[0])
    if chord > 1e-9:
        u = (p[-1] - p[0]) / chord
        rel = p - p[0]
        lat = np.linalg.norm(rel - np.outer(rel @ u, u), axis=1).max()
    else:
        lat = np.nan
    return {"n": len(p), "arc": float(seg.sum()), "chord": float(chord),
            "turn": float(turn), "max_vertex": float(mx), "lateral": float(lat)}


s_path = arc(path)
records = []
for t in range(T):
    d = dofs[t]
    iw = float(ins[t][0])
    cum = arc(d)
    n = int(min(np.searchsorted(cum, iw), len(d) - 1))
    w = d[:n + 1]
    if len(w) < 2:
        continue
    dev, s_tip = project_arc(w[0], path, s_path)
    # 远端 41 mm
    k41 = int(min(np.searchsorted(cum[:n + 1], 41.0), n))
    dist41 = shape(w[:k41 + 1])
    # 远端 10 mm（J 头）
    k10 = int(min(np.searchsorted(cum[:n + 1], 10.0), n))
    jtip = shape(w[:k10 + 1])
    records.append({"step": t, "ins": iw, "s_tip": s_tip, "dev": dev,
                    "tip": w[0].tolist(), "dist41": dist41, "jtip10": jtip})

# 关键节点：进入 z>-150（弓部）、最后 100 mm、最后 30 mm（分支）
key = {}
for label, cond in [
    ("arch_z_gt_-150", lambda r: r["tip"][2] > -150),
    ("last_100mm", lambda r: r["s_tip"] > s_path[-1] - 100),
    ("last_30mm", lambda r: r["s_tip"] > s_path[-1] - 30),
]:
    hits = [r for r in records if cond(r)]
    key[label] = hits[0] if hits else None

out = {"n_steps": T, "path_len": float(s_path[-1]),
       "final": records[-1] if records else None,
       "key": {k: (v["step"] if v else None) for k, v in key.items()},
       "key_records": {k: v for k, v in key.items() if v}}
with open(os.path.join(RUN, "bending_analysis.json"), "w", encoding="utf-8") as f:
    json.dump(out, f, ensure_ascii=False, indent=1)

for k, v in key.items():
    if v is None:
        print(k, "not reached")
        continue
    print(k, "step", v["step"], "s_tip %.1f" % v["s_tip"], "dev %.2f" % v["dev"])
    print("  dist41", {kk: round(vv, 2) for kk, vv in v["dist41"].items()})
    print("  jtip10", {kk: round(vv, 2) for kk, vv in v["jtip10"].items()})
print("final step", records[-1]["step"], "s_tip %.1f" % records[-1]["s_tip"],
      "dev %.2f" % records[-1]["dev"], "dist_to_goal %.1f"
      % float(np.linalg.norm(np.asarray(records[-1]["tip"]) - path[-1])))

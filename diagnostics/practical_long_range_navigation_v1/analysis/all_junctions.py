"""branch_137 / branch_37 全部分叉的几何关系（修正分支方向朝外）。

对每个分叉给出：
- 参考路径切线（进入分叉前 1 mm 的平均方向）
- 目标支 / 竞争支的“向外”方向（从交汇点指向分支远端）
- 目标支相对切线角度、竞争支相对切线角度、两者夹角
- 分叉处局部管腔净空
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

ROOT = "/data1/wangtao/lerobot_training/endovascular"
CAND = os.path.join(ROOT, "diagnostics/brain_first_bifurcation_navigation/candidate_env")
sys.path.insert(0, CAND)
sys.path.insert(0, os.path.join(ROOT, "repositories/stEVE"))
sys.path.insert(0, os.path.join(ROOT, "repositories/stEVE_bench"))

BR = os.path.join(ROOT, "repositories/stEVE_bench/data/cerebrovascular/branches.json")
TASKS = {
    "branch_137": os.path.join(ROOT, "diagnostics/multi_path_long_range_validation_v1/tasks/task_A_branch_137.json"),
    "branch_37": os.path.join(ROOT, "diagnostics/multi_path_long_range_validation_v1/tasks/task_B_branch_37.json"),
}


def arc(p):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


def unit(v):
    n = np.linalg.norm(v)
    return v / n if n > 1e-12 else v


def main():
    d = json.load(open(BR))
    br = {b["name"].replace("brain_branch_", "b"): np.asarray(b["coordinates"], float)
          for b in d["branches"]}
    for tag, tp in TASKS.items():
        if not os.path.exists(tp):
            print("missing", tp); continue
        task = json.load(open(tp))
        P = np.load(os.path.join(ROOT, task["reference_path"]["file"])) * 1000.0
        s = arc(P)
        print(f"\n===== {tag}  L={s[-1]:.2f} mm  route={'->'.join(task['route'])} =====")
        for j in task["junctions"]:
            a = float(j["arc_on_reference_mm"])
            i1 = int(np.clip(np.searchsorted(s, a - 0.2), 0, len(s) - 1))
            i0 = int(np.clip(np.searchsorted(s, a - 2.2), 0, len(s) - 1))
            t_in = unit(P[i1] - P[i0])
            i2 = int(np.clip(np.searchsorted(s, a + 2.0), 0, len(s) - 1))
            t_out = unit(P[i2] - P[i1])
            jp = np.asarray(j["point_mm"], float)
            rows = []
            comps = [c if isinstance(c, str) else c["branch"] for c in j["competitors"]]
            for role, name in [("target", j["outgoing_branch"])] + \
                              [(f"comp", c) for c in comps]:
                c = br[name.replace("brain_branch_", "b")]
                # 分支坐标顺序不定：取距交汇点更远的端点为“远端”
                if np.linalg.norm(c[0] - jp) > np.linalg.norm(c[-1] - jp):
                    far = c[0]; near = c[-1]
                else:
                    far = c[-1]; near = c[0]
                out = unit(far - jp)
                ang_t = float(np.degrees(np.arccos(np.clip(np.dot(t_in, out), -1, 1))))
                ang_o = float(np.degrees(np.arccos(np.clip(np.dot(t_out, out), -1, 1))))
                rows.append((role, name, ang_t, ang_o, far))
            print(f" {j['name']} arc={a:7.2f}  t_in.curv->{1000:.0f}")
            for role, name, ang_t, ang_o, far in rows:
                print(f"    {role:6s} {name:16s} angle_vs_in={ang_t:6.1f} deg  "
                      f"angle_vs_out={ang_o:6.1f} deg  far={np.round(far,1).tolist()}")
            # 目标支与竞争支夹角
            if len(rows) >= 2:
                a1 = rows[0][4] - jp
                a2 = rows[1][4] - jp
                print(f"    target-vs-comp: {float(np.degrees(np.arccos(np.clip(np.dot(unit(a1),unit(a2)),-1,1)))):.1f} deg")
            # 净空
            print(f"    ref path turn across junction: in->out {float(np.degrees(np.arccos(np.clip(np.dot(t_in,t_out),-1,1)))):.1f} deg over 4.2 mm")


if __name__ == "__main__":
    main()

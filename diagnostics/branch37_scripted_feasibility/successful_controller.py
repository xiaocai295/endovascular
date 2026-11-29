#!/usr/bin/env python
"""已验证可复现的脚本控制器（G1：进入 branch_156）。

验证结果（见 entry_summary.csv / final_report.md）：
    - 初始条件：env.reset(seed=2)，器械初始滚转 [0.9778, 6.2177] rad
    - 控制器：无卡滞恢复的路径跟随律（只输出基端平移/旋转）
    - 结果：t=56..64 连续 9 步位于 branch_156 管腔内，沿 156 前进 10.13mm，
      到碰撞网格有符号距离 >= +0.150mm（无穿壁）
    - 独立冷启动重复 3 次，dof/tip/ins/rot/actions/contacts 逐位相同

不做的事情：不调用 set_tip_guide，不修改远端节点状态，不修改任何物理参数。

用法：
    source activate.sh
    DISPLAY=:99 python successful_controller.py --seed 2 --steps 70
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

os.environ.setdefault("DISPLAY", ":99")
import multiprocessing as mp

mp.set_start_method("spawn", force=True)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import diag_lib as L  # noqa: E402
from run_case import Ctx, SteerPolicy  # noqa: E402


def run(seed: int = 2, steps: int = 70, out: str | None = None):
    inter = L.make_runner("nonmp")
    path = L.PathIndex(np.load(L.PATH_FILE).astype(np.float64))
    L.reset_episode(inter, seed)
    vidx = L.VesselIndex(inter.vessel_tree)
    policy = SteerPolicy(v_push=15.0, v_cath_max=12.0, no_recovery=True,
                         lookahead_mm=10.0)
    state = L.read_state(inter, with_internals=True)
    rot0 = np.asarray(state["rot"], dtype=float).copy()
    tip, d_tip, bend, axis = L.tip_frame(state["dof"])

    log = []
    for step in range(steps):
        s, i, d, _ = path.project(tip)
        ctx = Ctx(step=step, tip=tip, dir=d_tip, axis=axis, ins=state["ins"],
                  rot=state["rot"], path=path, path_idx=i, path_s=s,
                  path_radii=np.asarray(inter.target.path_radii, dtype=float),
                  dof=state["dof"], actual=None, branch_state=None)
        act, tag = policy.act(ctx)
        inter.step(np.asarray(act, dtype=float).reshape(2, 2))
        state = L.read_state(inter, with_internals=True)
        tip, d_tip, bend, axis = L.tip_frame(state["dof"])
        s, i, d, _ = path.project(tip)
        actual, bstate, ad, aalign, local_r = vidx.identify(tip, d_tip)
        d156 = vidx.branch_distance(tip, "brain_branch_156")[0]
        log.append({"step": step, "path_s": s, "d156": d156, "actual": actual,
                    "ins": state["ins"].tolist(), "tag": tag})
        if s >= 80.0:
            break

    result = {
        "seed": seed,
        "initial_rot": rot0.tolist(),
        "steps": len(log),
        "final_path_s": log[-1]["path_s"] if log else None,
        "final_d156": log[-1]["d156"] if log else None,
    }
    if out:
        with open(out, "w", encoding="utf-8") as f:
            json.dump({"result": result, "log": L.jsonable(log)}, f,
                      ensure_ascii=False, indent=1)
    inter.close()
    print(json.dumps(result, ensure_ascii=False, indent=1))
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--seed", type=int, default=2)
    p.add_argument("--steps", type=int, default=70)
    p.add_argument("--out", default=None)
    a = p.parse_args()
    run(a.seed, a.steps, a.out)

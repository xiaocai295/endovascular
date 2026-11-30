"""v4 符号修复前后对照图（只读历史帧，不参与运行）。

用法：python fig_sign_fix.py
输出：figures/sign_fix_compare.png（v4 目录）
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
ENDO = HERE.parents[1]
CAND = ENDO / "diagnostics/brain_first_bifurcation_navigation/candidate_env"
V3RUN = ENDO / "diagnostics/long_range_dual_nav_v3/run_goal"
for p in (CAND, ENDO):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from vessel_safety_v2 import SurfaceQuery, read_obj  # noqa: E402
from vessel_safety_v3 import SurfaceQueryV3  # noqa: E402

MESH = ENDO / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
OUT = HERE / "figures"


def main():
    V, F = read_obj(str(MESH))
    q2 = SurfaceQuery(V, F, "v2")
    q3 = SurfaceQueryV3(V, F, "v3")
    z = np.load(V3RUN / "failure_frames.npz", allow_pickle=True)
    info = json.loads(str(z["info_json"]))
    idx = int(info["worst_global_index"])
    act = np.asarray(z["after_activated"], bool)
    coll = np.asarray(z["after_coll"], float)[act]
    radii = np.asarray(z["after_radii"], float)[act]
    order = np.flatnonzero(act)  # 全局索引映射
    local_idx = int(np.flatnonzero(order == idx)[0])
    sd2 = q2.signed_clearance_simple(coll)
    sd3, amb3, st3 = q3.signed_clearance(coll, 0.02)

    OUT.mkdir(parents=True, exist_ok=True)
    fig, axes = plt.subplots(3, 1, figsize=(11, 10))
    axes[0].plot(np.arange(len(coll)), sd2 - radii, ".", ms=2, color="tab:blue",
                 label="v2 (nearest-face normal sign)")
    axes[0].plot(np.arange(len(coll)), sd3 - radii, ".", ms=2, color="tab:red",
                 label="v4 (closed-mesh inside/outside)")
    axes[0].axhline(0.0, color="k", lw=0.8)
    axes[0].axhline(-0.02, color="r", ls="--", lw=1, label="-0.02 mm tolerance")
    axes[0].scatter([local_idx], [sd2[local_idx] - radii[local_idx]], s=90,
                    marker="X", color="magenta", zorder=5, label="failing sphere 2957")
    axes[0].set_ylabel("sphere gap (mm)"); axes[0].set_xlabel("active sphere index")
    axes[0].legend(fontsize=8); axes[0].grid(alpha=0.3)
    axes[0].set_title("sign fix effect on the failing substep frame (n=%d active spheres)"
                      % len(coll))

    # 面板 2：偏移/伪法向余弦分布
    P = coll
    Q, d, cid = q3.closest(P)
    cid = np.asarray(cid).reshape(-1)
    nvec, kind, _ = q3._pseudo_normals(P, Q, cid)
    ratio = np.einsum("ij,ij->i", P - Q, nvec) / np.maximum(d, 1e-12)
    axes[1].hist(ratio[np.abs(ratio) >= 0.5], bins=60, color="tab:green",
                 label="normal points (|ratio|>=0.5)")
    axes[1].hist(ratio[np.abs(ratio) < 0.5], bins=10, color="magenta",
                 label="ray-parity fallback (|ratio|<0.5)")
    axes[1].axvline(0.5, color="k", ls=":", lw=1)
    axes[1].axvline(-0.5, color="k", ls=":", lw=1)
    axes[1].set_xlabel("cos(offset, pseudo-normal)"); axes[1].set_ylabel("count")
    axes[1].legend(fontsize=8); axes[1].grid(alpha=0.3)
    axes[1].set_title("ambiguity detector separation (failing point ratio = %.3f)"
                      % ratio[local_idx])

    # 面板 3：失败点射线票数
    ex = (st3.get("sign") or {})
    votes = None
    for e in (st3.get("sign", {}).get("examples") or []):
        pass
    ins_b, v_b = q3._ray_inside(np.asarray(z["before_coll"], float)[idx])
    ins_a, v_a = q3._ray_inside(np.asarray(z["after_coll"], float)[idx])
    axes[2].plot(np.arange(1, len(v_a) + 1), [v % 2 for v in v_a], "o-",
                 color="tab:red", label="after frame (inside=%s)" % ins_a)
    axes[2].plot(np.arange(1, len(v_b) + 1), [v % 2 for v in v_b], "s--",
                 color="tab:blue", label="before frame (inside=%s)" % ins_b)
    axes[2].set_ylim(-0.2, 1.2); axes[2].set_xlabel("ray index")
    axes[2].set_ylabel("parity (1=odd/inside)")
    axes[2].legend(fontsize=8); axes[2].grid(alpha=0.3)
    axes[2].set_title("ray parity votes at the failing sphere")
    fig.tight_layout()
    fig.savefig(OUT / "sign_fix_compare.png", dpi=150)
    print("saved", OUT / "sign_fix_compare.png")
    print("flips:", int((np.sign(sd2) != np.sign(sd3)).sum()),
          "ambiguous:", int(amb3.sum()), "ratio_failing:", float(ratio[local_idx]))
    print("votes after:", v_a, "before:", v_b)


if __name__ == "__main__":
    main()

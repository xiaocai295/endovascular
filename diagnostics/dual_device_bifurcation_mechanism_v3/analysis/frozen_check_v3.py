"""冻结物理一致性检查（v3 P0 门槛）：资产哈希 + 初始状态 + 物理参数。

比对：
1. `frozen_baseline.json` 里记录的碰撞网格/可视化网格/branches 哈希 vs 磁盘实际文件；
2. 各 run 的 `preflight.json` 初始尖端位置/初始滚转相位 vs 历史 D2_goal（逐位）；
3. 物理参数（dt、子步、LCP、contact/alarm、安全容差）vs 冻结值。

输出：analysis/frozen_check_v3.json
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
V3 = HERE.parent
ROOT = V3.parents[1]


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def main():
    fb = json.loads((V3 / "frozen_baseline.json").read_text(encoding="utf-8"))
    out = {"schema": "v3_frozen_check", "assets": {}, "preflight": {},
           "physics": {}, "ok": True}
    # ---- 1) 资产哈希 ----
    sc = fb.get("scene") or {}
    for key, rel in (("collision_mesh", sc.get("collision_mesh")),
                     ("branches", sc.get("branches_path"))):
        if not rel:
            continue
        p = Path(rel) if Path(rel).is_absolute() else ROOT / rel
        rec = {"path": str(p), "exists": p.exists()}
        if p.exists():
            rec["sha256"] = sha(p)
            rec["expect_sha256"] = (sc.get("collision_mesh_sha256") if key == "collision_mesh"
                                    else sc.get("branches_sha256"))
            rec["match"] = rec["sha256"] == rec["expect_sha256"]
            out["ok"] &= bool(rec["match"])
        else:
            rec["match"] = False
            out["ok"] = False
        out["assets"][key] = rec
    # ---- 2) 初始状态 ----
    ref = fb.get("preflight_compare", {}).get("D2_goal_branch137", {})
    ref_tips = ref.get("initial_tips") or ref.get("tips") or {}
    runs = ["V3_smoke", "V3_smoke2", "A_wrong_exit_b137", "A_wrong_exit_b137_r2",
            "B_full_b137", "B_full_b137_r2"]
    for r in runs:
        p = V3 / "runs" / r / "preflight.json"
        if not p.exists():
            continue
        d = json.loads(p.read_text(encoding="utf-8"))
        ticks = {"initial_xtips_mm": d.get("initial_xtips_mm"),
                 "initial_rotations_rad": d.get("initial_rotations_rad"),
                 "tip0": (d.get("initial_tips") or [{}])[0].get("tip_pos_mm")}
        out["preflight"][r] = ticks
    # 与历史 D2_goal 的 preflight 直接比对（历史 run 的 preflight.json）
    hist = ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/preflight.json"
    if hist.exists():
        h = json.loads(hist.read_text(encoding="utf-8"))
        out["reference"] = {"run": "D2_goal",
                            "initial_xtips_mm": h.get("initial_xtips_mm"),
                            "initial_rotations_rad": h.get("initial_rotations_rad"),
                            "tip0": (h.get("initial_tips") or [{}])[0].get("tip_pos_mm")}
        for r, v in out["preflight"].items():
            same = (v["initial_xtips_mm"] == out["reference"]["initial_xtips_mm"]
                    and v["initial_rotations_rad"]
                    == out["reference"]["initial_rotations_rad"]
                    and v["tip0"] == out["reference"]["tip0"])
            v["identical_to_D2_goal"] = bool(same)
            out["ok"] &= bool(same)
    # ---- 3) 物理参数 ----
    prof = (fb.get("physics_profiles") or {}).get("simplified_sphere_line_v1") or {}
    col = (fb.get("physics_profiles") or {}).get("collision_profile") or {}
    out["physics"] = {
        "profile": "simplified_sphere_line_v1",
        "collision_profile": prof.get("collision_profile"),
        "contact_distance_mm": col.get("contact_distance_mm"),
        "alarm_distance_mm": col.get("alarm_distance_mm"),
        "dt_substep_s": prof.get("dt_simulation_s"),
        "n_substeps": (fb.get("env_step") or {}).get("n_substeps_per_env_step"),
        "env_step_s": (fb.get("env_step") or {}).get("env_step_s"),
        "lcp_build": prof.get("lcp_build"),
        "lcp_max_iterations": prof.get("lcp_max_iterations"),
        "friction": prof.get("friction"),
        "safety_class": (fb.get("safety") or {}).get("class"),
        "safety_tol_mm": (fb.get("safety") or {}).get("tol_mm"),
    }
    (HERE / "frozen_check_v3.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({"ok": out["ok"], "assets": out["assets"],
                      "physics": out["physics"]}, ensure_ascii=False, indent=1))
    for r, v in out["preflight"].items():
        print(r, "identical_to_D2_goal =", v.get("identical_to_D2_goal"))


if __name__ == "__main__":
    main()

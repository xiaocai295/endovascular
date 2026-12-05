"""v3.3 目标分支接近段早期偏离识别的离线验证（只观测，不改动作）。

真实记录重放：
- B2（J3 真实进入 b85）在 J3 接近窗口 lateral≈0.48 → 必须发出 approach_deviation；
- D2_goal（J3 正常通过）lateral≈0.66 → 必须发出 approach_ok；
- 事件必须落在 [arc−4, arc−0.2] 且每个分叉只发一次；
- guide_enable=False 时不得产生任何 approach_* 事件（与 v3.2 行为一致）。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import test_v3_regression as T                          # noqa: E402
from tal_controller_v33 import TALControllerV33         # noqa: E402

RES = {"pass": 0, "fail": 0, "failures": []}
ROOT = T.ROOT
RUNS = {
    "D2_goal": ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/run_nav.json",
    "B2": T.V3 / "runs/B_full_b137_r2/run_nav.json",
}


def check(name, cond, detail=""):
    if cond:
        RES["pass"] += 1
        print(f"[PASS] {name} {detail}")
    else:
        RES["fail"] += 1
        RES["failures"].append(f"{name}: {detail}")
        print(f"[FAIL] {name} {detail}")


def replay(enable=True):
    T.TALControllerV3 = TALControllerV33
    out = {}
    for name, p in RUNS.items():
        c, task, ref, _ = T.build_ctrl(T.TAL_FULL)
        c.tal_cfg["guide_enable"] = bool(enable)
        recs = json.loads(Path(p).read_text())["records"]
        for r in recs:
            sw = r.get("arc_mm")
            if sw is None:
                continue
            c._step_idx = int(r["step"])
            st = T.make_st(c, ref, task, float(sw),
                           lateral=float(r.get("lateral_mm") or 0.0))
            c._guide_observe(st)
        out[name] = [e for e in c.tal_events
                     if e.get("event", "").startswith("approach_")]
    return out


def main():
    evs = replay(True)
    j3_arc = 97.86154383616471
    for name in ("B2", "D2_goal"):
        j3 = [e for e in evs[name] if e.get("junction") == "J3"]
        disp = [(e["event"], round(e["s_w"], 2), round(e["lateral_mm"], 3),
                 round(e["to_junction_mm"], 2)) for e in j3]
        print(f"  {name} J3 events: {disp}")
    b2 = [e for e in evs["B2"] if e.get("junction") == "J3"]
    d2 = [e for e in evs["D2_goal"] if e.get("junction") == "J3"]
    b2_dev = [e for e in b2 if e["event"] == "approach_deviation"]
    d2_ok = [e for e in d2 if e["event"] == "approach_ok"]
    check("T33-A B2 在 J3 接近窗口发出 approach_deviation",
          len(b2_dev) == 1 and b2_dev[0]["lateral_mm"] < 0.55, f"{b2_dev}")
    check("T33-B D2_goal 在同一窗口发出 approach_ok（不误报偏离）",
          len(d2_ok) == 1 and d2_ok[0]["lateral_mm"] >= 0.55, f"{d2_ok}")
    ok_win = all(0.2 - 1e-6 <= e["to_junction_mm"] <= 4.0 + 1e-6
                 for e in b2 + d2)
    check("T33-C 事件只落在 [arc−4, arc−0.2] 接近窗口内", ok_win,
          f"n={len(b2 + d2)}")
    check("T33-D 每个分叉每类事件只发一次",
          len([e for e in b2 if e["event"] == "approach_deviation"]) <= 1
          and len([e for e in b2 if e["event"] == "approach_ok"]) <= 1,
          f"b2={len(b2)}")
    off = replay(False)
    n_off = sum(len(v) for v in off.values())
    check("T33-E guide_enable=False 时零 approach_* 事件（v3.2 等价）",
          n_off == 0, f"n={n_off}")
    # ---- pause guard：只在分叉近区**调用期间**临时抑制 pause_realign ----
    # v3.3 修复后守卫必须使用局部作用域：抑制值只能在 _prac_step 内部可见，
    # 调用结束（正常/提前返回/异常）后 err_pause 必须恢复初始阈值。
    from controller_practical import PracticalController
    orig_prac = PracticalController._prac_step
    seen = []

    def _rec(self, st):
        seen.append(float(self.err_pause))
        return orig_prac(self, st)

    T.TALControllerV3 = TALControllerV33
    c, task, ref, _ = T.build_ctrl(T.TAL_FULL)
    base = float(c._err_pause_base)
    c.tal_cfg["guide_pause_guard"] = True
    st0 = T.make_st(c, ref, task, 96.5)
    c._begin("J3", 97.86154383616471, 96.5, st0)
    PracticalController._prac_step = _rec
    try:
        c._prac_step(T.make_st(c, ref, task, 96.5))      # d_j=1.36 ≤ 1.5
        near = seen[-1]
        c._prac_step(T.make_st(c, ref, task, 95.0))      # d_j=2.86 > 1.5
        far = seen[-1]
    finally:
        PracticalController._prac_step = orig_prac
    after = float(c.err_pause)
    check("T33-F guard=True 时仅在 d_j≤1.5 抑制 pause_realign，且调用后恢复",
          near >= 1e8 and abs(far - base) < 1e-12
          and abs(after - base) < 1e-12,
          f"near={near:.3g} far={far:.3g} after={after:.3g} base={base:.3g}")
    # prac 缺失时也必须恢复（历史缺陷：p is None 会把 1e9 永久留在对象上）
    c3, task3, ref3, _ = T.build_ctrl(T.TAL_FULL)
    c3.tal_cfg["guide_pause_guard"] = True
    c3._begin("J3", 97.86154383616471, 96.5,
              T.make_st(c3, ref3, task3, 96.5))
    c3.prac = None
    c3._prac_step(T.make_st(c3, ref3, task3, 96.5))
    check("T33-F2 prac 缺失后 err_pause 恢复初始阈值",
          abs(float(c3.err_pause) - float(c3._err_pause_base)) < 1e-12,
          f"err_pause={c3.err_pause:.3g}")
    c2, task2, ref2, _ = T.build_ctrl(T.TAL_FULL)
    st1 = T.make_st(c2, ref2, task2, 96.5)
    c2._begin("J3", 97.86154383616471, 96.5, st1)
    c2._prac_step(T.make_st(c2, ref2, task2, 96.5))
    check("T33-G guard 默认关闭时 err_pause 不变（v3.2 等价）",
          abs(float(c2.err_pause) - float(c2._err_pause_base)) < 1e-12,
          f"err_pause={c2.err_pause:.3g}")
    print(f"\n== v3.3 guide observe: {RES['pass']} PASS / {RES['fail']} FAIL ==")
    for f in RES["failures"]:
        print(" -", f)
    raise SystemExit(0 if RES["fail"] == 0 else 1)


if __name__ == "__main__":
    main()

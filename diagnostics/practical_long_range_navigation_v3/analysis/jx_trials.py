#!/usr/bin/env python3
"""J2 试验级证据表：把每条 run 的 `j2_events.jsonl` 整理成表（写 analysis/jx_trials.md）。

每行一次“推—评估”（`trial_eval`）：相位累计指令、深度、Δ深度、目标/竞争支距离、
尖端真实位移方向与支轴夹角、判定。另附每次回撤（release_done）与受阻/进入事件。
"""
from __future__ import annotations

import json
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_RUNS = _HERE.parent / "runs"


def load(rd: Path):
    f = rd / "j2_events.jsonl"
    if not f.exists():
        return []
    out = []
    for line in f.read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            out.append(json.loads(line))
        except Exception:
            pass
    return out


def fmt(v, n=2):
    if v is None:
        return "-"
    try:
        return f"{float(v):.{n}f}"
    except Exception:
        return str(v)


def main():
    lines = ["# J2 试验级证据（只读自各 run 的 j2_events.jsonl）", ""]
    for rd in sorted(p for p in _RUNS.iterdir() if p.is_dir()
                     and not p.name.startswith("_")):
        evs = load(rd)
        if not evs:
            continue
        lines.append(f"## {rd.name}")
        begins = [e for e in evs if e.get("event") == "j2_begin"]
        for e in begins:
            lines.append(f"- 接管：reason={e.get('reason')} s_w={fmt(e.get('s_w'))} "
                         f"depth={fmt(e.get('depth'))} d_target={fmt(e.get('d_target'))} "
                         f"d_sib={fmt(e.get('d_sib'))} expo={fmt(e.get('expo'))} "
                         f"g={fmt(e.get('g'), 3)} eff={e.get('eff')} plan={e.get('plan')}")
        lines.append("")
        lines.append("| trial | probe | roll_cmd | s_w | depth | Δdepth | d_target | d_sib | "
                     "Δd_target | Δd_sib | feed | tip_adv | align° | verdict |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|")
        for e in evs:
            if e.get("event") != "trial_eval":
                continue
            lines.append(
                f"| {e.get('trial')} | {int(bool(e.get('probe')))} | "
                f"{fmt(e.get('roll_cmd'))} | {fmt(e.get('s_w'))} | {fmt(e.get('depth'))} | "
                f"{fmt(e.get('d_depth'))} | {fmt(e.get('d_target'))} | {fmt(e.get('d_sib'))} | "
                f"{fmt(e.get('d_d_target'))} | {fmt(e.get('d_d_sib'))} | "
                f"{fmt(e.get('feed_mm'))} | {fmt(e.get('tip_adv_mm'))} | "
                f"{fmt(e.get('motion_align_deg'), 1)} | {e.get('verdict')} |")
        others = [e for e in evs if e.get("event") not in ("trial_eval", "j2_begin")]
        if others:
            lines.append("")
            lines.append("其他事件：")
            for e in others:
                kv = " ".join(f"{k}={fmt(v)}" for k, v in e.items()
                              if k not in ("event",) and not isinstance(v, (dict, list)))
                lines.append(f"- {e.get('event')}: {kv}")
        lines.append("")
    txt = "\n".join(lines) + "\n"
    (_HERE / "jx_trials.md").write_text(txt, encoding="utf-8")
    print(txt[:4000])


if __name__ == "__main__":
    main()

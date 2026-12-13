"""当前研究实验状态摘要（只读）。

用法：python tools/status.py [--root results]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def _json(p: Path, default=None):
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except Exception:
        return default


def _last_nav(path: Path):
    try:
        lines = path.read_text(encoding="utf-8", errors="replace").splitlines()
    except Exception:
        return None
    for line in reversed(lines):
        if line.startswith("[nav "):
            return line[:150]
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", default="results")
    args = ap.parse_args()
    root = Path(args.root).resolve()
    rows = []
    for d in sorted(p for p in root.iterdir() if p.is_dir()):
        man = _json(d / "research_manifest.json", {}) or {}
        summary = (_json(d / "run_nav.json", {}) or {}).get("summary", {}) or {}
        evp = d / "research_events.jsonl"
        n_hand = n_cand = n_guide = 0
        if evp.is_file():
            for line in open(evp, encoding="utf-8", errors="replace"):
                if '"research_handover"' in line:
                    n_hand += 1
                elif '"m2_candidate_eval"' in line:
                    n_cand += 1
                elif '"m2_guidance"' in line:
                    n_guide += 1
        rows.append({
            "tag": d.name,
            "mode": man.get("mode"),
            "prefix_n": (man.get("prefix") or {}).get("n_prefix"),
            "handover": n_hand,
            "m2_cand": n_cand,
            "m2_guide": n_guide,
            "stop": summary.get("stop_reason"),
            "steps": summary.get("n_control_steps"),
            "arrived": summary.get("arrived"),
            "prefix_bad": (d / "research_prefix_mismatch.json").is_file(),
            "last_nav": _last_nav(d.parent.parent / "logs" / f"{d.name}.log"),
        })
    for r in rows:
        print(json.dumps(r, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

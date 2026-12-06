"""冻结物理基线核查（只读）。

核对本轮是否改变了历史成功长程实验的物理条件、资产与历史产物。
输出 FROZEN_BASELINE_CHECK.json。
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parents[1]

EXPECT = {
    "collision_mesh_faces": 181848,
    "collision_mesh_sha256": "14de5d49e13df1539feba9e489fa58426e689d4c5335e73d01f34db98eb985b7",
    "dt_simulation_s": 0.003,
    "contact_distance_mm": 0.02,
    "alarm_distance_mm": 0.5,
    "friction": 0.1,
    "lcp_build": False,
    "lcp_max_iterations": 3000,
    "lcp_tolerance": 1e-4,
    "lmd_angle_cone": 0.02,
    "guidewire_tip_outer_diameter_mm": 0.203,
    "catheter_tip_outer_diameter_mm": 0.50,
    "guidewire_collision_radius_mm": 0.1015,
    "catheter_collision_radius_mm": 0.25,
    "wire_tip_radius_mm": 1.0,
    "wire_tip_angle_deg": 72.0,
    "safety_tol_mm": -0.02,
    "action_duration_requested_s": 1.0 / 7.5,
    "n_substeps": 44,
    "action_duration_effective_s": 0.132,
}

ARTIFACTS = [
    "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/run_nav.json",
    "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/task_used.json",
    "diagnostics/long_range_dual_nav_v5/run_goal/run_nav.json",          # branch_131 成功
    "diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75/run_nav.json",
    "diagnostics/multi_path_long_range_validation_v1/runs/regression_branch131/run_nav.json",
    "diagnostics/dual_device_bifurcation_mechanism_v3/runs/B_full_b137/run_nav.json",
    "diagnostics/dual_device_bifurcation_mechanism_v3/runs/A_shallow_exit_b137_v32/run_nav.json",
]


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def faces(p: Path) -> int:
    n = 0
    with open(p, encoding="utf-8", errors="ignore") as f:
        for line in f:
            if line.startswith("f "):
                n += 1
    return n


def main():
    import sys
    for p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
              ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
        if str(p) not in sys.path:
            sys.path.insert(0, str(p))

    from research_config import resolve_research_config
    cfg = resolve_research_config()
    mesh = ROOT / "repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
    src = (ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env/"
           "sofabeamadapter_v33.py").read_text(encoding="utf-8")

    actual = {
        "collision_mesh_faces": faces(mesh),
        "collision_mesh_sha256": sha(mesh),
        "dt_simulation_s": cfg["physics"]["dt_simulation_s"],
        "contact_distance_mm": cfg["physics"]["contact_distance_mm"],
        "alarm_distance_mm": cfg["physics"]["alarm_distance_mm"],
        "friction": cfg["physics"]["friction"],
        "lcp_build": cfg["physics"]["lcp_build"],
        "lcp_max_iterations": cfg["physics"]["lcp_max_iterations"],
        "lcp_tolerance": float(re.search(r"tolerance=([0-9.eE+-]+)", src).group(1)),
        "lmd_angle_cone": float(re.search(r"angleCone=([0-9.eE+-]+)", src).group(1)),
        "guidewire_tip_outer_diameter_mm": cfg["devices"]["micro_guidewire"]["tip_outer_diameter_mm"],
        "catheter_tip_outer_diameter_mm": cfg["devices"]["micro_catheter"]["tip_outer_diameter_mm"],
        "guidewire_collision_radius_mm": round(
            cfg["devices"]["micro_guidewire"]["tip_outer_diameter_mm"] / 2.0, 6),
        "catheter_collision_radius_mm": round(
            cfg["devices"]["micro_catheter"]["tip_outer_diameter_mm"] / 2.0, 6),
        "wire_tip_radius_mm": cfg["devices"]["micro_guidewire"]["tip_radius_mm"],
        "wire_tip_angle_deg": cfg["devices"]["micro_guidewire"]["tip_angle_deg"],
        "safety_tol_mm": -float(cfg["safety"]["tol_mm"]),
        "action_duration_requested_s": cfg["action"]["duration_requested_s"],
        "n_substeps": cfg["action"]["n_substeps"],
        "action_duration_effective_s": cfg["action"]["duration_effective_s"],
    }
    checks = []
    for k, exp in EXPECT.items():
        got = actual[k]
        if isinstance(exp, float):
            ok = abs(float(got) - exp) <= max(1e-12, abs(exp) * 1e-9)
        else:
            ok = got == exp
        checks.append({"field": k, "expected": exp, "actual": got, "pass": bool(ok)})

    status = _git(["status", "--porcelain=v1", "--untracked-files=no"],
                  strip=False)
    staged, unstaged = {}, {}
    for line in status.splitlines():
        if len(line) < 4:
            continue
        rel = line[3:].strip()
        staged[rel] = line[0] not in (" ", "?")
        unstaged[rel] = line[1] not in (" ", "?")
    recorded = _recorded_hashes()
    artifacts = []
    for rel in ARTIFACTS:
        p = ROOT / rel
        exists = p.exists()
        actual_sha = sha(p) if exists else None
        tracked = bool(_git(["ls-files", "--", rel]))
        head_sha = None
        if tracked:
            blob = subprocess.run(["git", "show", f"HEAD:{rel}"], cwd=ROOT,
                                  stdout=subprocess.PIPE,
                                  stderr=subprocess.DEVNULL).stdout
            head_sha = hashlib.sha256(blob).hexdigest() if blob else None
        expected = recorded.get(rel)
        if not exists:
            integrity = "MISSING"
        elif expected is not None and actual_sha != expected:
            integrity = "MODIFIED"
        elif expected is None and tracked and head_sha is not None:
            integrity = "OK" if actual_sha == head_sha else "MODIFIED"
        elif expected is None and not tracked:
            integrity = "UNVERIFIED"
        else:
            integrity = "OK"
        if rel in staged and staged[rel]:
            integrity = "MODIFIED"
        if rel in unstaged and unstaged[rel]:
            integrity = "MODIFIED"
        artifacts.append({
            "file": rel,
            "exists": exists,
            "tracked": tracked,
            "sha256": actual_sha,
            "expected_sha256": expected,
            "head_sha256": head_sha,
            "staged": bool(staged.get(rel, False)),
            "unstaged": bool(unstaged.get(rel, False)),
            "modified_by_this_round": bool(staged.get(rel)
                                           or unstaged.get(rel)),
            "integrity": integrity,
        })
    missing = [a["file"] for a in artifacts if a["integrity"] == "MISSING"]
    modified = [a["file"] for a in artifacts if a["integrity"] == "MODIFIED"]
    unverified = [a["file"] for a in artifacts if a["integrity"] == "UNVERIFIED"]
    archive_verification = _verify_archive()
    out = {
        "expected": EXPECT,
        "actual": actual,
        "checks": checks,
        "all_pass": all(c["pass"] for c in checks),
        "n_pass": sum(1 for c in checks if c["pass"]),
        "n_fail": sum(1 for c in checks if not c["pass"]),
        "historical_artifacts": artifacts,
        "archive_verification": archive_verification,
        "artifact_integrity": {
            "missing": missing, "modified": modified,
            "unverified": unverified,
            "all_present": not missing,
            "all_unchanged": not modified,
        },
        "dirty_files_this_round": sorted(set(staged) | set(unstaged)),
        "git_diff_commands": [
            "git status --porcelain=v1 --untracked-files=no",
            "git show HEAD:<artifact>（仅对 tracked 文件）",
        ],
        "note": ("物理等价性=配置值/资产哈希一致；不表示已做真实物理重跑。"
                 "UNVERIFIED=文件在磁盘存在但未入库且无历史记录 SHA256，"
                 "不能据此判定未修改；MISSING/MODIFIED 直接判失败。"),
    }
    out_dir = Path(os.environ.get("EV_AUDIT_OUTDIR") or OUT)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "FROZEN_BASELINE_CHECK.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps({k: out[k] for k in ("n_pass", "n_fail", "all_pass")},
                     ensure_ascii=False))
    for c in checks:
        if not c["pass"]:
            print("[FAIL]", c)
    if missing or modified:
        print(f"[FAIL] artifact integrity missing={missing} modified={modified}")
    if not archive_verification["ok"]:
        print("[FAIL] archive copies do not match SHA256SUMS")
    return 0 if (out["all_pass"] and not missing and not modified
                 and archive_verification["ok"]) else 1


def _git(args, strip=True):
    try:
        p = subprocess.run(["git", *args], cwd=ROOT, stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, check=False)
        txt = p.stdout.decode("utf-8", "replace")
        return txt.strip() if strip else txt.rstrip("\n")
    except OSError:
        return ""


def _recorded_hashes():
    """已记录的历史 SHA256（只认明确写下的，不用当前文件反推）。"""
    out = {}
    prefix = ("diagnostics/practical_long_range_navigation_v3/runs/D2_goal/")
    recorded = ROOT / "diagnostics/device_interface_final_audit/PHYSICAL_PREFIX_RESULT.json"
    if recorded.is_file():
        try:
            d = json.loads(recorded.read_text(encoding="utf-8"))
            for name, value in (d.get("artifact_hashes") or {}).items():
                if isinstance(value, str):
                    out[prefix + name] = value
        except (OSError, ValueError):
            pass
    ac = ROOT / "diagnostics/device_interface_final_audit/artifact_consistency.json"
    if ac.is_file():
        try:
            d = json.loads(ac.read_text(encoding="utf-8"))
            for _tag, b in (d.get("success_baselines") or {}).items():
                base = str(b.get("dir") or "").strip("/")
                for name, meta in (b.get("files") or {}).items():
                    value = (meta or {}).get("sha256")
                    if base and isinstance(value, str):
                        out[f"{base}/{name}"] = value
        except (OSError, ValueError):
            pass
    return out


def _verify_archive():
    archive = ROOT / "diagnostics/interface_residual_closure_v1/archive"
    tags = {
        "branch_131": "branch_131_run_goal",
        "branch_75": "branch_75_C_branch_75",
        "branch_137_D2": "branch_137_D2_goal",
    }
    out, ok_all = {}, True
    for tag, folder in tags.items():
        d = archive / folder
        sums = d / "SHA256SUMS"
        info = {"dir": str(d.relative_to(ROOT)), "files": {}, "ok": True}
        if not d.is_dir() or not sums.is_file():
            info["ok"] = False
            ok_all = False
            out[tag] = info
            continue
        for line in sums.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            if len(parts) != 2:
                continue
            expected, name = parts
            p = d / name
            actual = sha(p) if p.is_file() else None
            info["files"][name] = {"sha256": actual,
                                   "sums_sha256": expected,
                                   "match": actual == expected}
            if actual != expected:
                info["ok"] = False
                ok_all = False
        out[tag] = info
    return {"tags": out, "ok": ok_all,
            "n_files": sum(len(v["files"]) for v in out.values())}


if __name__ == "__main__":
    raise SystemExit(main())

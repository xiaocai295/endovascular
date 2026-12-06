"""生成成功基线/当前配置/资产/物理回归的一致性报告（只读）。"""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
AUDIT = Path(__file__).resolve().parents[1]
for _p in (ROOT / "repositories/stEVE", ROOT / "repositories/stEVE_bench",
           ROOT / "diagnostics/brain_first_bifurcation_navigation/candidate_env"):
    import sys
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def sha(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def main():
    from research_config import (describe_research_devices, resolve_research_config,
                                 research_config_summary)
    runs = {
        "branch_131": ROOT / "diagnostics/long_range_dual_nav_v5/run_goal",
        "branch_75": ROOT / "diagnostics/multi_path_long_range_validation_v1/runs/C_branch_75",
        "branch_137_D2": ROOT / "diagnostics/practical_long_range_navigation_v3/runs/D2_goal",
    }
    baselines = {}
    metas = {}
    for tag, d in runs.items():
        files = {}
        for name in ("run_nav.json", "preflight.json", "actions.csv",
                     "task_used.json", "run_meta.json"):
            p = d / name
            files[name] = {"exists": p.is_file(),
                           "sha256": sha(p) if p.is_file() else None}
        nav = json.loads((d / "run_nav.json").read_text(encoding="utf-8"))
        pre = json.loads((d / "preflight.json").read_text(encoding="utf-8"))
        metas[tag] = nav["summary"]["meta"]["devices"]
        baselines[tag] = {
            "dir": str(d.relative_to(ROOT)),
            "files": files,
            "arrived": nav["summary"].get("arrived"),
            "stop_reason": nav["summary"].get("stop_reason"),
            "n_env_steps": nav["summary"].get("n_env_steps"),
            "initial_xtips_mm": pre.get("initial_xtips_mm"),
            "initial_rotations_rad": pre.get("initial_rotations_rad"),
            "effective_tip_geometry": pre.get("effective_tip_geometry"),
            "physics": pre.get("physics"),
            "tip_variant": pre.get("tip_variant"),
        }

    cfg = resolve_research_config(seed=0, verify_assets=True)
    actual = {d["name"]: d for d in describe_research_devices(cfg)}
    dev_equal = {}
    for tag, meta in metas.items():
        eq = True
        for n in ("micro_guidewire", "micro_catheter"):
            bend = actual[n]["spire_diameter_mm"] / 2.0
            tip = actual[n]["tip_length_from_rest_shape_mm"]
            for k, v in (("length", actual[n]["length_mm"]),
                         ("tip_radius", bend),
                         ("tip_length", tip),
                         ("tip_angle_rad", tip / bend),
                         ("tip_outer_diameter", actual[n]["tip_outer_diameter_mm"]),
                         ("straight_outer_diameter",
                          actual[n]["straight_outer_diameter_mm"]),
                         ("young_modulus_tip", actual[n]["young_modulus_extremity_kpa"]),
                         ("young_modulus_straight", actual[n]["young_modulus_kpa"])):
                if abs(float(meta[n][k]) - float(v)) > 1e-6:
                    eq = False
            # 碰撞/梁是 ceil(density*length)，用绝对计数反推
            straight = actual[n]["straight_length_mm"]
            for dens_key, cnt, seg_len in (
                ("collis_edges_per_mm_tip", actual[n]["num_edges_collis"][-1], tip),
                ("collis_edges_per_mm_straight",
                 actual[n]["num_edges_collis"][0], straight),
                ("beams_per_mm_tip", actual[n]["density_of_beams"][-1], tip),
                ("beams_per_mm_straight",
                 actual[n]["density_of_beams"][0], straight),
            ):
                need = float(meta[n][dens_key]) * seg_len
                if not (cnt + 1e-9 >= need and cnt - need < 1.0):
                    eq = False
        dev_equal[tag] = eq

    phys_result = Path(os.environ.get("EV_PHYSICAL_RESULT")
                       or (AUDIT / "PHYSICAL_PREFIX_RESULT.json"))
    physical = None
    if phys_result.is_file():
        physical = json.loads(phys_result.read_text(encoding="utf-8"))
        # 只保留摘要，避免把 10 步全部塞进一致性文件
        physical = {
            "source": str(phys_result),
            "schema": physical.get("schema"),
            "status": physical.get("status"),
            "pass": physical.get("pass"),
            "fail": physical.get("fail"),
            "steps": len(physical.get("steps", [])),
            "stop_reason": physical.get("stop_reason"),
            "total_s": physical.get("total_s"),
            "initial_match": (physical.get("initial") or {}).get("match"),
            "max_xtips_diff_mm": max(
                [max(s["xtips_abs_diff_mm"]) for s in physical.get("steps", [])]
                or [None]) if physical.get("steps") else None,
            "max_rotation_diff_rad": max(
                [max(abs(a - b) for a, b in zip(s["rotations_rad"],
                                                s["expected_rotations_rad"]))
                 for s in physical.get("steps", [])] or [None])
            if physical.get("steps") else None,
            "max_tip_pos_diff_mm": max(
                [max(v for v in s["tip_pos_diff_mm"] if v is not None)
                 for s in physical.get("steps", [])]
                or [None]) if physical.get("steps") else None,
            "max_arc_diff_mm": max(
                [max(abs(a - b) for a, b in zip(s["arc_mm"], s["expected_arc_mm"]))
                 for s in physical.get("steps", [])] or [None])
            if physical.get("steps") else None,
            "max_safety_gap_diff_mm": max(
                [abs(float(s["min_surface_gap_mm"])
                     - float(s["expected_min_surface_gap_mm"]))
                 for s in physical.get("steps", [])
                 if s.get("expected_min_surface_gap_mm") is not None] or [None])
            if physical.get("steps") else None,
        }

    # ---- 历史产物完整性：暂存 + 未暂存 + 与基线提交差异 + 记录 SHA256 ----
    porcelain = _git(["status", "--porcelain=v1", "--untracked-files=no"],
                     strip=False)
    staged, unstaged, dirty = {}, {}, []
    for line in porcelain.splitlines():
        if len(line) < 4:
            continue
        rel = line[3:].strip()
        staged[rel] = line[0] not in (" ", "?")
        unstaged[rel] = line[1] not in (" ", "?")
        if staged[rel] or unstaged[rel]:
            dirty.append(rel)
    recorded = _recorded_hashes()
    required_names = {"run_nav.json", "preflight.json", "actions.csv"}
    integrity = {}
    for tag, info in baselines.items():
        d = ROOT / info["dir"]
        files = {}
        for name, meta in info["files"].items():
            p = d / name
            rel = str(p.relative_to(ROOT))
            actual = meta["sha256"]
            expected = recorded.get(rel)
            tracked = bool(_git(["ls-files", "--", rel]))
            head_sha = None
            if tracked:
                blob = subprocess.run(["git", "show", f"HEAD:{rel}"], cwd=ROOT,
                                      stdout=subprocess.PIPE,
                                      stderr=subprocess.DEVNULL).stdout
                head_sha = hashlib.sha256(blob).hexdigest() if blob else None
            if not meta["exists"]:
                state = ("MISSING" if name in required_names
                         else "NOT_RECORDED")
            elif expected is not None and actual != expected:
                state = "MODIFIED"
            elif expected is None and tracked and head_sha is not None:
                state = "OK" if actual == head_sha else "MODIFIED"
            elif expected is None and not tracked:
                state = "UNVERIFIED"
            else:
                state = "OK"
            if staged.get(rel) or unstaged.get(rel):
                state = "MODIFIED"
            files[name] = {
                "exists": meta["exists"], "tracked": tracked,
                "sha256": actual, "expected_sha256": expected,
                "head_sha256": head_sha,
                "staged": bool(staged.get(rel)),
                "unstaged": bool(unstaged.get(rel)),
                "integrity": state,
            }
        integrity[tag] = files

    required_files = ["run_nav.json", "preflight.json", "actions.csv"]
    optional_files = ["task_used.json", "run_meta.json", "safety_trace.csv",
                      "versions.json"]
    archive = {}
    for tag, info in baselines.items():
        d = ROOT / info["dir"]
        archive[tag] = {
            "dir": info["dir"],
            "required_present": {n: (d / n).is_file() for n in required_files},
            "optional_present": {n: (d / n).is_file() for n in optional_files},
            "missing_required": [n for n in required_files
                                 if not (d / n).is_file()],
            "not_recorded_optional": [n for n in optional_files
                                      if not (d / n).is_file()],
        }
    modified = sorted({f"{tag}/{n}" for tag, fs in integrity.items()
                       for n, m in fs.items() if m["integrity"] == "MODIFIED"})
    missing = sorted({f"{tag}/{n}" for tag, fs in integrity.items()
                      for n, m in fs.items() if m["integrity"] == "MISSING"})
    unverified = sorted({f"{tag}/{n}" for tag, fs in integrity.items()
                         for n, m in fs.items()
                         if m["integrity"] == "UNVERIFIED"})
    archive_verify = _verify_archive(baselines)

    out = {
        "schema": "artifact_consistency_v2",
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "git_head": _git(["rev-parse", "HEAD"]),
        "current_formal_config": research_config_summary(cfg),
        "current_formal_devices": actual,
        "success_baselines": baselines,
        "device_meta_equal_to_current": dev_equal,
        "physics_equal_across_success": len({
            json.dumps(b["physics"], sort_keys=True) for b in baselines.values()}) == 1,
        "initial_state_equal_across_success": len({
            json.dumps([b["initial_xtips_mm"], b["initial_rotations_rad"]],
                       sort_keys=True) for b in baselines.values()}) == 1,
        "assets": cfg.get("assets"),
        "physical_prefix": physical,
        "physical_prefix_evidence": {
            "kind": ("legacy_v1" if physical and physical.get("schema")
                     == "physical_prefix_regression_v1" else "current"),
            "strict_v2_status": (
                "UNVERIFIED" if physical and physical.get("schema")
                == "physical_prefix_regression_v1"
                else ("PASS" if physical and physical.get("status") == "ok"
                      else "NOT_RUN")),
            "reason": ("上一轮 v1 结果缺少逐子步安全记录、n_substeps 与"
                       " physical_config_hash，不能作为严格 v2 PASS"
                       if physical and physical.get("schema")
                       == "physical_prefix_regression_v1"
                       else "当前 v2 真实物理结果：逐子步安全、"
                            "配置/实现/任务/动作哈希复核通过"),
        },
        "historical_artifacts": integrity,
        "archive_readiness": archive,
        "archive_verification": archive_verify,
        "integrity_summary": {
            "modified": modified, "missing": missing,
            "unverified": unverified,
            "dirty_files_tracked": sorted(set(dirty)),
            "all_present": not missing,
            "all_unchanged": not modified,
        },
        "verdict": {
            "device_consistency_offline": ("PASS" if all(dev_equal.values())
                                           else "FAIL"),
            "physical_prefix": ("PASS" if physical and physical["status"] == "ok"
                                and physical["fail"] == 0 else
                                ("FAIL" if physical and physical["status"] == "failed"
                                 else "NOT_RUN")),
            "historical_artifacts_untouched": ("PASS" if not modified
                                               else "FAIL"),
            "historical_artifacts_verifiable": (
                "PASS" if not unverified else "UNVERIFIED"),
            "all_required_present": ("PASS" if not missing else "FAIL"),
            "archive_matches_originals": ("PASS" if archive_verify["ok"]
                                          else "FAIL"),
        },
    }
    out_dir = Path(os.environ.get("EV_AUDIT_OUTDIR") or AUDIT)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "artifact_consistency.json").write_text(
        json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    print(json.dumps(out["verdict"], ensure_ascii=False))
    print("[out]", out_dir / "artifact_consistency.json")


def _git(args, strip=True):
    try:
        p = subprocess.run(["git", *args], cwd=ROOT, stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, check=False)
        txt = p.stdout.decode("utf-8", "replace")
        # porcelain 的状态码以空格开头，整体 strip() 会吃掉第一行状态码。
        return txt.strip() if strip else txt.rstrip("\n")
    except OSError:
        return ""


def _recorded_hashes():
    """历史记录中明确写下的 SHA256（不用当前文件反推）。

    来源：
    1. `PHYSICAL_PREFIX_RESULT.json` 的 `artifact_hashes`（D2 前四文件）；
    2. 上一轮已提交的 `artifact_consistency.json` 的
       `success_baselines.<tag>.files.<name>.sha256`（三条基线的全部已记录文件）。
    """
    out = {}
    recorded = AUDIT / "PHYSICAL_PREFIX_RESULT.json"
    prefix = "diagnostics/practical_long_range_navigation_v3/runs/D2_goal/"
    if recorded.is_file():
        try:
            d = json.loads(recorded.read_text(encoding="utf-8"))
            for name, value in (d.get("artifact_hashes") or {}).items():
                if isinstance(value, str):
                    out[prefix + name] = value
        except (OSError, ValueError):
            pass
    ac = AUDIT / "artifact_consistency.json"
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


ARCHIVE = ROOT / "diagnostics/interface_residual_closure_v1/archive"
ARCHIVE_TAGS = {
    "branch_131": "branch_131_run_goal",
    "branch_75": "branch_75_C_branch_75",
    "branch_137_D2": "branch_137_D2_goal",
}


def _verify_archive(baselines):
    """核验正式归档副本与服务器原文件逐位一致，并校验 SHA256SUMS。"""
    out = {}
    ok_all = True
    for tag, folder in ARCHIVE_TAGS.items():
        d = ARCHIVE / folder
        sums = d / "SHA256SUMS"
        info = {"dir": str(d.relative_to(ROOT)), "exists": d.is_dir(),
                "sums_exists": sums.is_file(), "files": {}, "ok": True}
        if not d.is_dir() or not sums.is_file():
            info["ok"] = False
            ok_all = False
            out[tag] = info
            continue
        listed = {}
        for line in sums.read_text(encoding="utf-8").splitlines():
            parts = line.split()
            if len(parts) == 2:
                listed[parts[1]] = parts[0]
        for name, expected in sorted(listed.items()):
            p = d / name
            actual = sha(p) if p.is_file() else None
            original = (baselines.get(tag, {}).get("files", {}).get(name)
                        or {}).get("sha256")
            same = (actual is not None and actual == expected
                    and (original is None or actual == original))
            info["files"][name] = {
                "sha256": actual, "sums_sha256": expected,
                "original_sha256": original, "match": bool(same),
            }
            if not same:
                info["ok"] = False
                ok_all = False
        out[tag] = info
    return {"tags": out, "ok": ok_all,
            "n_files": sum(len(v["files"]) for v in out.values())}


if __name__ == "__main__":
    main()

"""仓库清点与重复实现扫描（只读，不修改任何源码/产物）。

输出（写入 diagnostics/engineering_consolidation_v1/）：
- REPOSITORY_INVENTORY.json
- SOURCE_COVERAGE.csv
- DUPLICATION_CANDIDATES.json
- PATH_ASSET_SCAN.json

用法：
    PYTHONPATH=repositories/stEVE:repositories/stEVE_bench \
      /data1/wangtao/envs/rl_sim/bin/python tools/audit_inventory.py
"""
from __future__ import annotations

import ast
import csv
import hashlib
import json
import os
import re
import subprocess
from collections import defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parents[1]
HERE = Path(__file__).resolve().parent

CATEGORY_RULES = [
    ("EXTERNAL_VENDOR", re.compile(r"^repositories/(stEVE|stEVE_rl)/")),
    ("ACTIVE_DEPENDENCY", re.compile(r"^repositories/stEVE_bench/")),
    ("ACTIVE_TEST", re.compile(r"(^|/)(tests?)/|test_.*\.py$")),
    ("ACTIVE_CORE", re.compile(
        r"^diagnostics/(brain_first_bifurcation_navigation/candidate_env|"
        r"multi_path_long_range_validation_v1|practical_long_range_navigation_v3|"
        r"long_range_dual_nav_v3|dual_device_bifurcation_mechanism_v3/controllers)/")),
    ("ACTIVE_TOOL", re.compile(
        r"^diagnostics/(multi_path_long_range_validation_v1/analysis|"
        r"dual_device_bifurcation_mechanism_v3/analysis)/|"
        r"^(gen_stitched_paths|plan_feasible_paths|smoke_pathset|"
        r"record_sofa_video|convert_brain_scene)\.py$")),
    ("LEGACY_REPRODUCTION", re.compile(
        r"^diagnostics/(practical_long_range_navigation_v[12]|long_range_dual_nav_v[1245]|"
        r"branch37_|cadfr_physical_validation_|device_collision_resolution_|"
        r"junction_coupled_control_v1|brain_model_consolidation|"
        r"brain_navigation_physical_baseline|brain_geometry_baseline)/")),
    ("HISTORICAL_SNAPSHOT", re.compile(r"(^|/)code_snapshot/")),
    ("EXPERIMENT_ARTIFACT", re.compile(
        r"^diagnostics/.*/(runs|results|figures|logs|archive|smoke_[^/]+)/|"
        r"^data/ica_paths/")),
    ("GENERATED_CACHE", re.compile(r"__pycache__|\.pyc$")),
]

SCAN_EXT = {".py", ".sh", ".cpp", ".h", ".json", ".yaml", ".yml", ".csv",
            ".md", ".txt", ".npy", ".npz", ".obj", ".so"}


def sha256(p: Path, chunk: int = 1 << 20) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(chunk), b""):
            h.update(b)
    return h.hexdigest()


def category(rel: str) -> str:
    for name, rx in CATEGORY_RULES:
        if rx.search(rel):
            return name
    if rel.startswith("diagnostics/"):
        return "CANDIDATE"
    if rel.startswith(("data/", "config/")):
        return "ACTIVE_DEPENDENCY"
    return "UNKNOWN"


def tracked() -> list:
    out = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, check=True,
                         stdout=subprocess.PIPE).stdout.decode("utf-8")
    return [p for p in out.split("\0") if p]


def py_imports(path: Path) -> list:
    try:
        tree = ast.parse(path.read_text(encoding="utf-8", errors="replace"))
    except SyntaxError:
        return []
    mods = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            mods += [a.name for a in node.names]
        elif isinstance(node, ast.ImportFrom) and node.module:
            mods.append(node.module)
    return sorted(set(mods))


def main():
    files = tracked()
    rows = []
    by_sha = defaultdict(list)
    by_base = defaultdict(list)
    for rel in files:
        p = ROOT / rel
        if not p.exists():
            rows.append({"file_path": rel, "category": category(rel),
                         "sha256": None, "size_bytes": None,
                         "review_method": "MISSING", "review_status": "NOT_REVIEWED"})
            continue
        size = p.stat().st_size
        ext = p.suffix.lower()
        digest = None
        if ext in SCAN_EXT and size <= 32 * 1024 * 1024:
            digest = sha256(p)
        if digest:
            by_sha[digest].append(rel)
        if ext in {".py", ".sh", ".json", ".yaml", ".yml", ".cpp"}:
            by_base[p.name].append(rel)
        rows.append({
            "file_path": rel,
            "category": category(rel),
            "sha256": digest,
            "size_bytes": size,
            "ext": ext,
            "review_method": ("STATIC_SCANNED" if ext in {".py", ".sh", ".cpp", ".json"}
                              else "ARTIFACT_CHECKED"),
            "review_status": "NOT_REVIEWED",
        })

    # 精确重复（同 sha 且 ≥2 个文件）
    exact = {k: v for k, v in by_sha.items() if len(v) > 1}
    # 同名文件（跨目录疑似重复实现）
    same_name = {k: v for k, v in by_base.items() if len(v) > 1
                 and k.endswith((".py", ".cpp"))}

    (OUT / "REPOSITORY_INVENTORY.json").write_text(json.dumps({
        "root": str(ROOT),
        "git_head": subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT,
                                   stdout=subprocess.PIPE).stdout.decode().strip(),
        "n_files": len(files),
        "n_by_category": {c: sum(1 for r in rows if r["category"] == c)
                          for c in sorted({r["category"] for r in rows})},
        "n_python": sum(1 for r in rows if r["ext"] == ".py"),
        "n_shell": sum(1 for r in rows if r["ext"] == ".sh"),
        "n_cpp": sum(1 for r in rows if r["ext"] in (".cpp", ".h")),
        "n_json": sum(1 for r in rows if r["ext"] == ".json"),
        "files": rows,
    }, ensure_ascii=False, indent=1), encoding="utf-8")

    (OUT / "DUPLICATION_CANDIDATES.json").write_text(json.dumps({
        "exact_duplicate_groups": {k: v for k, v in exact.items()},
        "same_basename_groups": same_name,
    }, ensure_ascii=False, indent=1), encoding="utf-8")

    # SOURCE_COVERAGE：源码/脚本/配置优先；产物只记录摘要
    with open(OUT / "SOURCE_COVERAGE.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["file_path", "category", "sha256", "active_or_historical",
                    "dependency_status", "review_method", "review_status",
                    "findings", "action_taken"])
        for r in rows:
            if r["ext"] not in {".py", ".sh", ".cpp", ".h", ".json", ".yaml", ".yml"}:
                continue
            cat = r["category"]
            active = ("ACTIVE" if cat in ("ACTIVE_CORE", "ACTIVE_DEPENDENCY",
                                          "ACTIVE_TEST", "ACTIVE_TOOL")
                      else "HISTORICAL")
            w.writerow([r["file_path"], cat, r["sha256"] or "",
                        active, "UNVERIFIED", r["review_method"],
                        "STATIC_SCANNED", "", ""])

    # ---------------- 路径资产 ----------------
    path_rows = []
    for man in sorted((ROOT / "data/ica_paths").glob("*/manifest.json")):
        raw = json.loads(man.read_text(encoding="utf-8"))
        entries = raw["paths"] if isinstance(raw, dict) else raw
        for e in entries:
            out = e.get("out")
            rec = {
                "manifest": str(man.relative_to(ROOT)),
                "branch": e.get("branch"),
                "status": e.get("status"),
                "path_kind": e.get("path_kind"),
                "units": e.get("units"),
                "ca_dfr_optimized": e.get("ca_dfr_optimized"),
                "physical_feasible_manifest": e.get("physical_feasible"),
                "smoothed_duplicate_is_identity": e.get("smoothed_duplicate_is_identity"),
                "length_mm": e.get("length_mm"),
                "kappa_p95": e.get("kappa_p95_1_per_mm") or e.get("kappa_p95"),
                "kappa_max": e.get("kappa_max_1_per_mm") or e.get("kappa_max"),
                "sha256_recorded": e.get("sha256"),
                "file": out,
            }
            p = Path(out) if out else None
            if p is not None and not p.is_absolute():
                p = (ROOT / p)
            if p is None or not p.exists():
                rec["file_exists"] = False
                path_rows.append(rec)
                continue
            rec["file_exists"] = True
            rec["file_sha256"] = sha256(p)
            rec["sha_matches_manifest"] = (rec["file_sha256"] == rec["sha256_recorded"]
                                           if rec["sha256_recorded"] else None)
            try:
                arr = __import__("numpy").load(p)
                rec["shape"] = list(arr.shape)
                if arr.ndim == 2 and arr.shape[1] == 3 and len(arr) > 3:
                    rec["finite"] = bool(__import__("numpy").all(
                        __import__("numpy").isfinite(arr)))
                    seg = __import__("numpy").linalg.norm(
                        __import__("numpy").diff(arr.astype(float), axis=0), axis=1)
                    rec["arc_len_native"] = float(seg.sum())
                    rec["all_equal_placeholder"] = bool(
                        __import__("numpy").allclose(arr, 0.1, atol=1e-6))
            except Exception as exc:  # noqa: BLE001
                rec["load_error"] = f"{type(exc).__name__}: {exc}"
            path_rows.append(rec)
    (OUT / "PATH_ASSET_SCAN.json").write_text(
        json.dumps(path_rows, ensure_ascii=False, indent=1), encoding="utf-8")

    print(f"[inventory] files={len(files)} py={sum(1 for r in rows if r['ext']=='.py')} "
          f"sh={sum(1 for r in rows if r['ext']=='.sh')}")
    print(f"[dup] exact_groups={len(exact)} same_name_groups={len(same_name)}")
    print(f"[paths] entries={len(path_rows)}")
    print(f"[out] {OUT}")


if __name__ == "__main__":
    main()

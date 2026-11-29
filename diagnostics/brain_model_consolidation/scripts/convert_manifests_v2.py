"""把参考路径 manifest 升级为 reference_path_manifest_v2。

- 相对 endovascular 根目录的路径
- 显式 units / path_kind / ca_dfr_optimized
- 每条路径记录 sha256 / n_points / goal_mm
- 原始 manifest 备份到 diagnostics/brain_model_consolidation/original_manifests/
"""
from __future__ import annotations

import hashlib
import json
import shutil
from pathlib import Path

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
BACKUP = ENDO / "diagnostics/brain_model_consolidation/original_manifests"
BACKUP.mkdir(parents=True, exist_ok=True)


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def rel(p: Path) -> str:
    p = p.resolve()
    return str(p.relative_to(ENDO))


def upgrade(path: Path, path_kind: str, units: str, ca_dfr: bool, extra: dict):
    old = json.load(open(path))
    if isinstance(old, dict) and old.get("schema_version") == "reference_path_manifest_v2":
        print("already v2:", path)
        return
    backup = BACKUP / path.name
    if not backup.exists():
        shutil.copyfile(path, backup)
    entries = []
    for e in old:
        p = Path(e["out"]).resolve()
        arr_sha = sha256(p)
        new = dict(e)
        new["out"] = rel(p)
        new["sha256"] = arr_sha
        new["units"] = units
        new["path_kind"] = path_kind
        new["ca_dfr_optimized"] = ca_dfr
        if path_kind == "centerline_stitched_unsmoothed":
            sm = p.with_name(p.stem + "_smoothed.npy")
            new["smoothed_duplicate"] = rel(sm)
            new["smoothed_duplicate_is_identity"] = bool(sm.exists() and sha256(sm) == arr_sha)
        entries.append(new)
    out = {
        "schema_version": "reference_path_manifest_v2",
        "path_kind": path_kind,
        "ca_dfr_optimized": ca_dfr,
        "units": units,
        "curvature_constraint": {"kappa_p95_1_per_mm_max": 1.5, "wall_clearance_min_mm": 0.2},
        "generated": "2026-11-24",
        "n_paths": len(entries),
        "paths": entries,
        **extra,
    }
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, indent=2, ensure_ascii=False)
    print(f"upgraded {path} -> {len(entries)} paths")


def main():
    upgrade(
        ENDO / "data/ica_paths/brain_stitched/manifest.json",
        "centerline_stitched_unsmoothed", "mm", False,
        {"provenance_note": "gen_stitched_paths.py Dijkstra on centerline graph; NOT CA-DFR/LTTO optimized. "
                            "The *_smoothed.npy duplicates are byte-identical and are NOT smoothed; the name is historical."},
    )
    for split in ("train", "val"):
        upgrade(
            ENDO / f"data/ica_paths/brain_wire_only_{split}/manifest.json",
            "centerline_stitched_unsmoothed", "mm", False,
            {"benchmark": "wire_only", "split": split},
        )
    upgrade(
        ENDO / "data/ica_paths/brain_feasible/manifest.json",
        "postprocessed_feasible_centerline", "mm", False,
        {"provenance_note": "plan_feasible_paths.py post-processing; not CA-DFR/LTTO."},
    )


if __name__ == "__main__":
    main()

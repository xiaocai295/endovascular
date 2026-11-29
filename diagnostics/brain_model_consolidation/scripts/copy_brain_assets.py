"""把 brain 场景资产从 vascular_navigation 复制到 endovascular 内部。

- 真实独立文件（不用符号链接/硬链接）
- 复制前/后 SHA256 校验
- 目标已存在且内容一致则跳过
- 输出 asset_copy_verification.csv 供交付
"""
from __future__ import annotations

import csv
import hashlib
import os
import shutil
import sys
import time
from pathlib import Path

SRC_ROOT = Path("/data1/wangtao/lerobot_training/vascular_navigation")
DST_ROOT = Path("/data1/wangtao/lerobot_training/endovascular")
OUT_CSV = DST_ROOT / "diagnostics/brain_model_consolidation/asset_copy_verification.csv"

FILES = [
    ("data/raw/brain/brain_vascular.stl", "data/brain/raw/brain_vascular.stl", "raw_stl"),
    ("data/processed/brain/meta.yaml", "data/brain/processed/meta.yaml", "grid_meta"),
    ("data/processed/brain/inside.npy", "data/brain/processed/inside.npy", "lumen_mask"),
    ("data/processed/brain/occupancy.npy", "data/brain/processed/occupancy.npy", "wall_mask"),
    ("data/processed/brain/esdf.npy", "data/brain/processed/esdf.npy", "band_esdf"),
    ("data/processed/brain/centerline.vtp", "data/brain/processed/centerline.vtp", "centerline_vtp"),
    ("data/processed/brain/centerline_m.npy", "data/brain/processed/centerline_m.npy", "centerline_points"),
    ("data/processed/brain/centerline_m_feats.npy", "data/brain/processed/centerline_m_feats.npy", "centerline_feats"),
    ("data/processed/brain/centerline_graph.json", "data/brain/processed/centerline_graph.json", "centerline_graph"),
    ("data/processed/brain/obstacles.yaml", "data/brain/processed/obstacles.yaml", "virtual_obstacles"),
    ("data/manifests/scene_manifest.json", "data/brain/manifests/scene_manifest_source.json", "scene_manifest"),
]


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


def sha256(p: Path, chunk=1 << 22) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        while True:
            b = f.read(chunk)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def main():
    OUT_CSV.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    for src_rel, dst_rel, role in FILES:
        src = SRC_ROOT / src_rel
        dst = DST_ROOT / dst_rel
        if not src.exists():
            rows.append({"role": role, "src": str(src), "dst": str(dst), "status": "SOURCE_MISSING",
                         "src_sha256": "", "dst_sha256": "", "size": "", "note": ""})
            log(f"MISSING {src}")
            continue
        src_sha = sha256(src)
        dst.parent.mkdir(parents=True, exist_ok=True)
        if dst.exists():
            dst_sha = sha256(dst)
            if dst_sha == src_sha:
                rows.append({"role": role, "src": str(src), "dst": str(dst), "status": "SKIP_IDENTICAL",
                             "src_sha256": src_sha, "dst_sha256": dst_sha,
                             "size": dst.stat().st_size, "note": "already identical"})
                log(f"SKIP identical {dst_rel}")
                continue
            log(f"OVERWRITE {dst_rel} (differs)")
        tmp = dst.with_suffix(dst.suffix + ".copying")
        log(f"COPY {src_rel} ({src.stat().st_size/1e9:.2f} GB) ...")
        shutil.copyfile(src, tmp)
        dst_sha = sha256(tmp)
        ok = dst_sha == src_sha
        if not ok:
            tmp.unlink()
            rows.append({"role": role, "src": str(src), "dst": str(dst), "status": "HASH_MISMATCH",
                         "src_sha256": src_sha, "dst_sha256": dst_sha, "size": "",
                         "note": "copy removed"})
            log(f"FAIL {dst_rel}")
            continue
        os.replace(tmp, dst)
        rows.append({"role": role, "src": str(src), "dst": str(dst), "status": "COPIED_VERIFIED",
                     "src_sha256": src_sha, "dst_sha256": dst_sha,
                     "size": dst.stat().st_size, "note": ""})
        log(f"OK {dst_rel}")

    with open(OUT_CSV, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    log(f"wrote {OUT_CSV}")
    bad = [r for r in rows if r["status"] not in ("COPIED_VERIFIED", "SKIP_IDENTICAL")]
    if bad:
        log(f"FAILURES: {len(bad)}")
        sys.exit(1)


if __name__ == "__main__":
    main()

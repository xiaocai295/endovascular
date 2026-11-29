"""清理已被 v3 取代的 v1/v2 可执行实现。

先整目录归档到 endovascular 之外，再删除明确列出的可执行实现/冗余配置；
保留 results/、final_report.md、missing_evidence.md 等历史证据。
"""
from __future__ import annotations

import csv
import hashlib
import json
import shutil
import tarfile
from pathlib import Path

ENDO = Path("/data1/wangtao/lerobot_training/endovascular")
ARCHIVE = Path("/data1/wangtao/lerobot_training/_archive_endovascular_deprecated/2026-11-24")
OUT = ENDO / "diagnostics/brain_model_consolidation"

V1 = ENDO / "diagnostics/device_collision_resolution_v1"
V2 = ENDO / "diagnostics/device_collision_resolution_v2"

DELETE = [
    V1 / "src",
    V1 / "integration.patch",
    V1 / "reproduce.sh",
    V2 / "src",
    V2 / "cpp",
    V2 / "integration.patch",
    V2 / "reproduce.sh",
    V2 / "INTEGRATION.md",
]


def sha256(p: Path) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for c in iter(lambda: f.read(1 << 22), b""):
            h.update(c)
    return h.hexdigest()


def main():
    ARCHIVE.mkdir(parents=True, exist_ok=True)
    for d, name in ((V1, "device_collision_resolution_v1"),
                    (V2, "device_collision_resolution_v2")):
        tar = ARCHIVE / f"{name}.tar.gz"
        with tarfile.open(tar, "w:gz") as tf:
            tf.add(d, arcname=name)
        (ARCHIVE / f"{name}.tar.gz.sha256").write_text(f"{sha256(tar)}  {tar.name}\n")
        print("archived", tar, tar.stat().st_size)

    rows = []
    for p in DELETE:
        if not p.exists():
            continue
        if p.is_dir():
            files = [f for f in p.rglob("*") if f.is_file()]
        else:
            files = [p]
        for f in files:
            tar_name = ("device_collision_resolution_v1.tar.gz"
                        if V1 in f.parents or f == V1 else "device_collision_resolution_v2.tar.gz")
            rows.append({
                "path": str(f.relative_to(ENDO)),
                "sha256": sha256(f),
                "size_bytes": f.stat().st_size,
                "reason": "v1/v2 executable implementation superseded by v3 candidate",
                "replacement": "diagnostics/device_collision_resolution_v3/{cpp,src} + "
                               "diagnostics/brain_model_consolidation/integration.patch",
                "archive": str(ARCHIVE / tar_name),
                "deleted": False,
            })
    with open(OUT / "deleted_files_manifest.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f"manifest rows: {len(rows)}")

    for p in DELETE:
        if not p.exists():
            continue
        if p.is_dir():
            shutil.rmtree(p)
        else:
            p.unlink()
        print("deleted", p)

    for r in rows:
        r["deleted"] = True
    with open(OUT / "deleted_files_manifest.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print("done")


if __name__ == "__main__":
    main()

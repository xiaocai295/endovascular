"""endovascular 内部 brain 场景资产的唯一入口。

所有生产/诊断脚本必须通过本模块解析几何与体素路径：
- manifest 路径相对于 endovascular 根目录；
- 拒绝绝对路径、`..`、越出工程根目录；
- 校验 size + SHA256（大文件用 size+mtime 侧缓存，变化时强制重算）；
- 校验 meta.yaml 的栅格参数与 manifest 一致；
- 任何缺失/不匹配/单位错误都 raise，不做文件名搜索或旧路径回退。
"""
from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
from typing import Any, Dict, Iterable, Optional

import yaml

ENDO_ROOT = Path(__file__).resolve().parents[3]
MANIFEST_PATH = ENDO_ROOT / "data/brain/asset_manifest.json"
SHA_CACHE_PATH = ENDO_ROOT / "data/brain/.sha256_cache.json"
_LARGE_FILE_BYTES = 256 * 1024 * 1024

_INPROC_SHA: Dict[str, str] = {}


class BrainAssetError(RuntimeError):
    pass


def _sha256(p: Path, chunk: int = 1 << 22) -> str:
    h = hashlib.sha256()
    with open(p, "rb") as f:
        while True:
            b = f.read(chunk)
            if not b:
                break
            h.update(b)
    return h.hexdigest()


def _load_sha_cache() -> Dict[str, Any]:
    if not SHA_CACHE_PATH.exists():
        return {}
    try:
        with open(SHA_CACHE_PATH, encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def _save_sha_cache(cache: Dict[str, Any]) -> None:
    tmp = SHA_CACHE_PATH.with_suffix(".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(cache, f, indent=2)
    os.replace(tmp, SHA_CACHE_PATH)


def load_manifest(verify: bool = True, force_sha: bool = False) -> Dict[str, Any]:
    if not MANIFEST_PATH.exists():
        raise BrainAssetError(f"brain 资产 manifest 不存在: {MANIFEST_PATH}")
    with open(MANIFEST_PATH, encoding="utf-8") as f:
        m = json.load(f)
    if m.get("schema_version") != "endovascular_brain_assets_v1":
        raise BrainAssetError(f"asset_manifest schema 不匹配: {m.get('schema_version')!r}")
    assets = m.get("assets")
    if not isinstance(assets, dict) or not assets:
        raise BrainAssetError("asset_manifest.assets 为空")
    for key, a in assets.items():
        for field in ("path", "sha256", "size_bytes", "units", "frame", "role"):
            if field not in a:
                raise BrainAssetError(f"asset {key} 缺少字段 {field!r}")
        _resolve(Path(a["path"]))
        if verify:
            verify_asset(key, manifest=m, force_sha=force_sha)
    _verify_grid(m)
    return m


def _resolve(rel: Path) -> Path:
    rel = Path(rel)
    if rel.is_absolute():
        raise BrainAssetError(f"资产路径必须是相对路径: {rel}")
    if ".." in rel.parts:
        raise BrainAssetError(f"资产路径不允许包含 '..': {rel}")
    p = (ENDO_ROOT / rel).resolve()
    if ENDO_ROOT not in p.parents:
        raise BrainAssetError(f"资产路径越出 endovascular 根目录: {rel} -> {p}")
    return p


def _verify_grid(m: Dict[str, Any]) -> None:
    grid = m.get("scene", {}).get("grid")
    if not grid:
        raise BrainAssetError("asset_manifest.scene.grid 缺失")
    meta_path = _resolve(Path(m["assets"][grid["meta_asset"]]["path"]))
    with open(meta_path, encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    checks = {
        "voxel": (float(grid["voxel_mm"]), float(meta["voxel"]) * 1000.0),
        "origin_x": (float(grid["origin_mm"][0]), float(meta["origin_xyz"][0]) * 1000.0),
        "origin_y": (float(grid["origin_mm"][1]), float(meta["origin_xyz"][1]) * 1000.0),
        "origin_z": (float(grid["origin_mm"][2]), float(meta["origin_xyz"][2]) * 1000.0),
    }
    for name, (a, b) in checks.items():
        if abs(a - b) > 1e-6:
            raise BrainAssetError(f"栅格参数不一致 {name}: manifest={a} meta.yaml={b}")
    if tuple(int(x) for x in grid["shape_zyx"]) != tuple(int(x) for x in meta["shape_zyx"]):
        raise BrainAssetError("栅格 shape 不一致: manifest vs meta.yaml")


def verify_asset(key: str, manifest: Optional[Dict[str, Any]] = None,
                 force_sha: bool = False) -> Path:
    m = manifest or load_manifest(verify=False)
    if key not in m["assets"]:
        raise BrainAssetError(f"未知资产 {key!r}; 可用: {sorted(m['assets'])}")
    a = m["assets"][key]
    p = _resolve(Path(a["path"]))
    if not p.exists():
        raise BrainAssetError(f"资产缺失 {key}: {p}")
    size = p.stat().st_size
    if size != int(a["size_bytes"]):
        raise BrainAssetError(f"资产大小不匹配 {key}: {size} != {a['size_bytes']}")
    expected = a["sha256"]
    st = p.stat()
    if size <= _LARGE_FILE_BYTES and not force_sha:
        if key not in _INPROC_SHA:
            _INPROC_SHA[key] = _sha256(p)
        actual = _INPROC_SHA[key]
    else:
        cache = _load_sha_cache()
        rec = cache.get(a["path"])
        stamp = [size, st.st_mtime_ns]
        if (not force_sha and rec and rec.get("size") == stamp[0]
                and rec.get("mtime_ns") == stamp[1] and rec.get("sha256")):
            actual = rec["sha256"]
        else:
            actual = _sha256(p)
            cache[a["path"]] = {"size": stamp[0], "mtime_ns": stamp[1], "sha256": actual}
            _save_sha_cache(cache)
    if actual != expected:
        raise BrainAssetError(f"资产 SHA256 不匹配 {key}: {actual} != {expected}")
    return p


def asset(key: str, verify: bool = True) -> Path:
    if verify:
        return verify_asset(key)
    return _resolve(Path(load_manifest(verify=False)["assets"][key]["path"]))


def scene_paths(verify: bool = True) -> Dict[str, Any]:
    """生产场景需要的路径与几何常量（全部位于 endovascular 内）。"""
    m = load_manifest(verify=verify)
    scene = m["scene"]
    return {
        "collision_mesh": asset(scene["collision_mesh"], verify=verify),
        "visual_mesh": asset(scene["visual_mesh"], verify=verify),
        "branches": asset(scene["branches"], verify=verify),
        "insertion_mm": list(map(float, scene["insertion_mm"])),
        "insertion_direction": list(map(float, scene["insertion_direction"])),
        "grid": dict(scene["grid"]),
        "normal_convention": scene["normal_convention"],
        "manifest_path": str(MANIFEST_PATH),
        "manifest_sha256": _sha256(MANIFEST_PATH),
    }


def verify_all(force_sha: bool = True) -> Dict[str, str]:
    m = load_manifest(verify=False)
    out = {}
    for key in m["assets"]:
        verify_asset(key, manifest=m, force_sha=force_sha)
        out[key] = m["assets"][key]["sha256"]
    _verify_grid(m)
    return out


def iter_assets() -> Iterable[str]:
    return load_manifest(verify=False)["assets"].keys()

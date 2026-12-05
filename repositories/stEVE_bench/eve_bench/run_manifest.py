"""统一运行清单（run manifest）：在运行**开始时**记录真实源码与配置状态。

动机
----
历史实验存在 as-run 源码与归档快照不一致的问题（运行结束后再复制当前文件
冒充 as-run 版本）。本模块只读取运行开始时刻的磁盘状态，不做事后补写：

- `git_head` / `dirty_worktree_status` / `dirty_files`：工作区是否被修改；
- `source_hashes`：显式传入的源码/配置文件的 SHA256；
- `resolved_config_hash`：由调用方解析后的配置字典的规范化哈希；
- `asset_hashes`：几何/路径资产的 SHA256；
- `controller_class` / `controller_version` / `physics_backend` /
  `safety_backend` / `device_configuration` / `seed` / `initial_rotation`；
- `command_line` / `task_id` / `stop_reason`。

本轮只实现记录机制与离线测试；下一阶段真实物理运行时启用。
"""
from __future__ import annotations

import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from typing import Any, Dict, Iterable, Optional

SCHEMA = "endovascular_run_manifest_v1"


def sha256_file(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def canonical_hash(obj: Any) -> str:
    raw = json.dumps(obj, ensure_ascii=False, sort_keys=True,
                     separators=(",", ":")).encode("utf-8")
    return hashlib.sha256(raw).hexdigest()


def _git(root: Path, *args: str, strip: bool = True) -> Optional[str]:
    try:
        out = subprocess.run(
            ["git", *args], cwd=str(root), stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, check=False, timeout=20)
    except (OSError, subprocess.SubprocessError):
        return None
    if out.returncode != 0:
        return None
    txt = out.stdout.decode("utf-8", "replace")
    # porcelain 的 XY 状态码以空格开头，整体 strip() 会把第一行状态码
    # 吃掉（" M a.py" -> "M a.py"，再取 [3:] 得到 ".py"）。
    return txt.strip() if strip else txt.rstrip("\n")


def git_state(root) -> Dict[str, Any]:
    """运行开始时刻的 git 状态（只读命令，不修改工作区）。"""
    root = Path(root)
    head = _git(root, "rev-parse", "HEAD")
    branch = _git(root, "branch", "--show-current")
    porcelain = _git(root, "status", "--porcelain", strip=False)
    dirty_files = [ln[3:] for ln in (porcelain or "").splitlines() if ln.strip()]
    return {
        "git_head": head,
        "git_branch": branch,
        "dirty_worktree_status": bool(dirty_files),
        "dirty_files": dirty_files,
        "git_available": head is not None,
    }


def source_hashes(root, paths: Iterable[str]) -> Dict[str, str]:
    root = Path(root)
    out = {}
    for rel in paths:
        p = root / rel
        if p.is_file():
            out[str(rel)] = sha256_file(p)
        else:
            out[str(rel)] = None
    return out


def build_run_manifest(
    *,
    project_root,
    run_id: str,
    command_line=None,
    source_files: Iterable[str] = (),
    resolved_config: Optional[Dict[str, Any]] = None,
    asset_hashes: Optional[Dict[str, str]] = None,
    controller_class: Optional[str] = None,
    controller_version: Optional[str] = None,
    physics_backend: Optional[str] = None,
    safety_backend: Optional[str] = None,
    device_configuration: Optional[Dict[str, Any]] = None,
    seed: Optional[int] = None,
    initial_rotation=None,
    task_id: Optional[str] = None,
    stop_reason: Optional[str] = None,
    extra: Optional[Dict[str, Any]] = None,
) -> Dict[str, Any]:
    root = Path(project_root).resolve()
    manifest: Dict[str, Any] = {
        "schema": SCHEMA,
        "run_id": str(run_id),
        "recorded_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "command_line": list(command_line) if command_line is not None else list(sys.argv),
        "cwd": os.getcwd(),
        "python": sys.executable,
        "task_id": task_id,
        "controller_class": controller_class,
        "controller_version": controller_version,
        "physics_backend": physics_backend,
        "safety_backend": safety_backend,
        "device_configuration": device_configuration,
        "seed": None if seed is None else int(seed),
        "initial_rotation": initial_rotation,
        "stop_reason": stop_reason,
        "resolved_config": resolved_config,
        "resolved_config_hash": (None if resolved_config is None
                                 else canonical_hash(resolved_config)),
        "asset_hashes": dict(asset_hashes or {}),
    }
    manifest.update(git_state(root))
    manifest["source_hashes"] = source_hashes(root, source_files)
    if extra:
        manifest.update(extra)
    return manifest


def write_run_manifest(path, manifest: Dict[str, Any]) -> Path:
    p = Path(path)
    p.parent.mkdir(parents=True, exist_ok=True)
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(json.dumps(manifest, ensure_ascii=False, indent=1,
                              default=str), encoding="utf-8")
    os.replace(tmp, p)
    return p


def finalize_run_manifest(path, stop_reason: str,
                          extra: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
    """运行结束时只增量写入 stop_reason / 结束时间，不重算源码哈希。"""
    p = Path(path)
    manifest = json.loads(p.read_text(encoding="utf-8"))
    manifest["stop_reason"] = str(stop_reason)
    manifest["finished_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
    if extra:
        manifest.update(extra)
    write_run_manifest(p, manifest)
    return manifest

#!/usr/bin/env python3
"""登记/更新 R1 台账：把已完成的 r1a/r1b 落账，并登记 b22/b137/b116 无前缀 C1 任务。

只做原子写账（临时文件 + os.replace），不启动任何实验。
"""
import json
import os
import time
from pathlib import Path

R1 = Path("/data1/wangtao/lerobot_training/endovascular/"
          "diagnostics/branch_recovery_research_r1")
LED = R1 / "ledger"
QUEUE = LED / "queue.json"
TL = LED / "tasks_ledger.json"
LOCK = LED / "tasks_ledger.json.lock"
TASKD = Path("/data1/wangtao/lerobot_training/endovascular/diagnostics/"
             "unified_long_range_navigation_v1/tasks")

PHYS = "f86a9af322f380c98f9a4543e8804ac2b98633164baf27125d2008ebc70a0c9e"
C1_SOURCES = {
    "c1:v5_controller.py": "089d07a37ab23b259e2a0efc2732b6a0ca58e4b493bdd91334a4dd3a5472eccf",
    "c1:v5_monitor.py": "a1251aa7964a926d13629b92faf8e0d7878683565ba4f99d6533a261ae37e550",
    "c1:v5_policy_hash.py": "22840aae8d6ea865551cb2ef4154beb14a5be3a7f51dd4e218e972604a993936",
    "c1:runner_v5.py": "fca07218d0a1a5e61ffa99321800d1844fe0f91382d272bdcaf1ac613e302f48",
}


def _atomic(p: Path, obj):
    tmp = p.with_suffix(p.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1),
                   encoding="utf-8")
    os.replace(tmp, p)


def _now():
    return time.strftime("%Y-%m-%d %H:%M:%S")


def sha(p: Path) -> str:
    import hashlib
    return hashlib.sha256(p.read_bytes()).hexdigest()


def main():
    queue = json.loads(QUEUE.read_text()) if QUEUE.is_file() else {"tasks": []}
    ledger = json.loads(TL.read_text()) if TL.is_file() else {"entries": []}

    # 1) 已完成的 r1a/r1b 落账（据 run_nav.json 实证）
    done = {
        "r1a_b49_B_c1_ext340": ("max_nav_steps", 0),
        "r1b_b131_J_r1cand360": ("max_nav_steps", 0),
    }
    for tag, (sr, rc) in done.items():
        outdir = R1 / "results" / tag
        nav = json.loads((outdir / "run_nav.json").read_text())
        s = nav.get("summary", {})
        for e in ledger.get("entries", []):
            if e.get("tag") == tag and e.get("status") == "running":
                e["status"] = "done"
                e["rc"] = rc
                e["stop_reason"] = sr
                e["arrived"] = bool(s.get("arrived"))
                e["n_control_steps"] = s.get("n_control_steps")
                e["updated_at"] = _now()
        for q in queue.get("tasks", []):
            if q.get("tag") == tag and q.get("status") == "running":
                q["status"] = "done"
                q["stop_reason"] = sr
                q["arrived"] = bool(s.get("arrived"))

    # 2) 登记 b22/b137/b116 无前缀 C1 任务（共同上限 540 步）
    new_tasks = [
        {"id": "P3a", "tag": "r1c_b22_nopfx_c1",
         "task": str(TASKD / "task_branch_22.json"),
         "orig_max_nav_steps": 375},
        {"id": "P3b", "tag": "r1d_b137_nopfx_c1",
         "task": str(TASKD / "task_branch_137.json"),
         "orig_max_nav_steps": 457},
        {"id": "P3c", "tag": "r1e_b116_nopfx_c1",
         "task": str(TASKD / "task_branch_116.json"),
         "orig_max_nav_steps": 425},
    ]
    for nt in new_tasks:
        tpath = Path(nt["task"])
        outdir = R1 / "results" / nt["tag"]
        key_payload = {
            "physical_config_hash": PHYS,
            "intervention": "C1",
            "revision": "c1_nopfx_diag",
            "sources": dict(C1_SOURCES),
            "task_sha256": sha(tpath),
            "prefix": None,
            "prefix_sha256": None,
            "seed": 0,
            "max_nav_steps": 540,
            "max_wall_min": 1080,
        }
        import hashlib
        key = hashlib.sha256(
            json.dumps(key_payload, sort_keys=True, ensure_ascii=False)
            .encode()).hexdigest()
        if not any(e.get("tag") == nt["tag"] for e in ledger.get("entries", [])):
            ledger.setdefault("entries", []).append({
                "key": key, "key_payload": key_payload,
                "status": "queued", "tag": nt["tag"], "pid": None,
                "outdir": str(outdir),
                "meta": {
                    "max_nav_steps": 540, "max_wall_min": 1080,
                    "orig_max_nav_steps": nt["orig_max_nav_steps"],
                    "prefix": None,
                },
                "created_at": _now(), "updated_at": _now(),
                "rc": None, "stop_reason": None,
            })
        if not any(q.get("tag") == nt["tag"] for q in queue.get("tasks", [])):
            queue.setdefault("tasks", []).append({
                "id": nt["id"], "tag": nt["tag"],
                "launcher": "c1_nopfx", "priority": 3,
                "task": nt["task"], "prefix": None,
                "outdir": str(outdir),
                "max_nav_steps": 540, "max_wall_min": 1080,
                "status": "queued",
                "key": key_payload, "pid": None,
            })

    _atomic(QUEUE, queue)
    _atomic(TL, ledger)
    print("ledger updated:")
    for e in ledger["entries"]:
        print(f"  {e['tag']} [{e['status']}] "
              f"stop={e.get('stop_reason')} steps={e.get('n_control_steps')}")


if __name__ == "__main__":
    main()

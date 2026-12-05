"""研究物理后端的显式接入入口（本轮只做配置解析与接口准备，不跑物理）。

用法（离线，不启动 SOFA）：
    python research_entry.py --outdir ../results/research_entry
    python research_entry.py --verify-assets --write-manifest ../results/run_manifest.json

下一阶段真实物理运行时（本轮不执行）：
    python research_entry.py --build-scene --confirm-physics --steps 5

与历史 runner 的区别：
- 不使用 `apply_tip()` 覆盖 `resolve_devices`；
- 不使用 `scene.VesselSafetyV2 = VesselSafetyV4`；
- 全部生效参数在建场景之前由 `resolve_research_config()` 解析并写入 manifest。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

_HERE = Path(__file__).resolve().parent
_ENDO = _HERE.parents[2]
for _p in (_ENDO / "repositories/stEVE", _ENDO / "repositories/stEVE_bench",
           _HERE):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from research_config import (  # noqa: E402
    DEVICE_PROFILE,
    DEVICE_VARIANT,
    PHYSICS_PROFILE,
    SAFETY_BACKEND,
    build_research_scene,
    research_config_summary,
    resolve_research_config,
)
from eve_bench.run_manifest import (  # noqa: E402
    build_run_manifest,
    write_run_manifest,
)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--device-profile", default=DEVICE_PROFILE)
    ap.add_argument("--device-variant", default=DEVICE_VARIANT)
    ap.add_argument("--physics-profile", default=PHYSICS_PROFILE)
    ap.add_argument("--safety-backend", default=SAFETY_BACKEND)
    ap.add_argument("--tol-mm", type=float, default=0.02)
    ap.add_argument("--safety-step-mm", type=float, default=0.02)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--wire-only", action="store_true")
    ap.add_argument("--verify-assets", action="store_true")
    ap.add_argument("--outdir", default=str(_ENDO / "results/research_entry"))
    ap.add_argument("--write-manifest", default=None)
    # 真实物理入口：本轮只准备，不执行
    ap.add_argument("--build-scene", action="store_true",
                    help="构建真实 SOFA 场景（本轮不执行；需同时给 --confirm-physics）")
    ap.add_argument("--confirm-physics", action="store_true")
    ap.add_argument("--steps", type=int, default=0)
    args = ap.parse_args(argv)

    cfg = resolve_research_config(
        device_profile=args.device_profile,
        device_variant=(args.device_variant or None),
        physics_profile=args.physics_profile,
        safety_backend=args.safety_backend,
        tol_mm=args.tol_mm,
        safety_step_mm=args.safety_step_mm,
        wire_only=args.wire_only,
        seed=args.seed,
        verify_assets=args.verify_assets,
    )

    out = Path(args.outdir)
    out.mkdir(parents=True, exist_ok=True)
    (out / "resolved_config.json").write_text(
        json.dumps(cfg, ensure_ascii=False, indent=1), encoding="utf-8")

    manifest_path = args.write_manifest
    if manifest_path:
        manifest = build_run_manifest(
            project_root=_ENDO,
            run_id=f"research_entry_seed{args.seed}",
            source_files=cfg["sources"].keys(),
            resolved_config=cfg,
            asset_hashes={k: v for k, v in (cfg.get("assets") or {}).items()
                          if k.endswith("sha256") and isinstance(v, str)},
            controller_class="RULE_BASED_NOT_SELECTED",
            controller_version=None,
            physics_backend=cfg["physics"]["profile"],
            safety_backend=cfg["safety"]["backend"],
            device_configuration={
                "profile": cfg["device"]["profile"],
                "variant": cfg["device"]["variant"],
                "devices": cfg["devices"],
            },
            seed=args.seed,
            initial_rotation=None,
            task_id=None,
            stop_reason="config_only",
            extra={"research_config_summary": research_config_summary(cfg)},
        )
        write_run_manifest(manifest_path, manifest)
        print(f"[manifest] {manifest_path}")

    print(json.dumps(research_config_summary(cfg), ensure_ascii=False, indent=1))
    print(f"[config] {out / 'resolved_config.json'}")

    if args.build_scene:
        if not args.confirm_physics:
            print("拒绝构建真实 SOFA 场景：需要显式 --confirm-physics。",
                  file=sys.stderr)
            return 3
        scene = build_research_scene(cfg, seed=args.seed)
        print(json.dumps(scene.meta, ensure_ascii=False, indent=1))
        if args.steps > 0:
            import numpy as np
            action = np.zeros((len(scene.devices), 2), float)
            for _ in range(int(args.steps)):
                scene.sim.step(action, cfg["action"]["duration_requested_s"])
                if scene.sim._safety_stopped:
                    print("[safety] latched", file=sys.stderr)
                    break
        try:
            scene.sim.close()
        except Exception:
            pass
    else:
        print("[info] 未构建物理场景（本轮为离线配置入口）。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

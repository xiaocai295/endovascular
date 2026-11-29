"""离线逐 seed 成功与失败原因分析。

默认只读取 checkpoint additional_info，不启动 SOFA。使用 --rollout 时，
重新执行指定 seeds 以补采最终目标距离和几何失败标签。
"""
import argparse
import csv
import json
import statistics
from collections import Counter
from pathlib import Path

import numpy as np
import torch


EVAL_SEEDS = [
    1, 2, 3, 5, 6, 7, 8, 9, 10, 12, 13, 14, 16, 17, 18, 21, 22, 23, 27,
    31, 34, 35, 37, 39, 42, 43, 44, 47, 48, 50, 52, 55, 56, 58, 61, 62, 63,
    68, 69, 70, 71, 73, 79, 80, 81, 84, 89, 91, 92, 93, 95, 97, 102, 103,
    108, 109, 110, 115, 116, 117, 118, 120, 122, 123, 124, 126, 127, 128,
    129, 130, 131, 132, 134, 136, 138, 139, 140, 141, 142, 143, 144, 147,
    148, 149, 150, 151, 152, 154, 155, 156, 158, 159, 161, 162, 167, 168,
    171, 175,
]

FIELDS = [
    "checkpoint", "seed", "path_id", "path_length_mm", "success",
    "metadata_success", "success_mismatch", "initial_d_mm", "final_d_mm",
    "reward", "steps", "terminal", "truncation", "timeout",
    "max_distance_step_mm", "geometry_divergence_proxy",
    "open_tree_end_ever", "open_tree_end_final", "nearest_branch",
    "nearest_branch_mismatch", "wall_violation_final", "wall_violation_proxy",
    "max_wall_excess_mm", "max_constraint_force_l2", "failure_category",
]


def parse_seed_argument(text):
    if not text:
        return None
    seeds = []
    for item in text.split(","):
        seed = int(item.strip())
        if seed not in seeds:
            seeds.append(seed)
    return seeds


def empty_row(checkpoint, seed):
    return {
        "checkpoint": str(checkpoint), "seed": seed, "path_id": None,
        "path_length_mm": None, "success": None, "metadata_success": None,
        "success_mismatch": None, "initial_d_mm": None, "final_d_mm": None,
        "reward": None, "steps": None, "terminal": None, "truncation": None,
        "timeout": None, "max_distance_step_mm": None,
        "geometry_divergence_proxy": None, "open_tree_end_ever": None,
        "open_tree_end_final": None, "nearest_branch": None,
        "nearest_branch_mismatch": None, "wall_violation_final": None,
        "wall_violation_proxy": None, "max_wall_excess_mm": None,
        "max_constraint_force_l2": None,
        "failure_category": "unclassified_metadata_only",
    }


def load_metadata(checkpoint):
    data = torch.load(checkpoint, map_location="cpu")
    episodes = data.get("additional_info", {}).get("episodes", [])
    rows = []
    for episode in episodes:
        seed = int(episode["seed"])
        success = bool(episode.get("quality", episode.get("success", False)))
        row = empty_row(checkpoint, seed)
        row["metadata_success"] = success
        row["success"] = success
        row["failure_category"] = (
            "success" if success else "unclassified_metadata_only"
        )
        rows.append(row)
    return rows


def classify_failure(row):
    if row["success"]:
        return "success"
    if row["geometry_divergence_proxy"]:
        return "geometry_divergence_proxy"
    if row["open_tree_end_final"]:
        return "open_tree_end"
    if row["wall_violation_proxy"]:
        return "wall_violation_proxy"
    if row["nearest_branch_mismatch"]:
        return "nearest_branch_mismatch"
    if row["timeout"]:
        return "timeout"
    if row["terminal"] or row["truncation"]:
        return "early_termination"
    return "target_not_reached"


def rollout(checkpoint, rows, device_name, max_steps, constraint_proxy):
    from eve_rl.util import get_env_from_checkpoint, flatten_obs
    from eve_rl.algo import AlgoPlayOnly
    from eve.intervention.vesseltree import (
        at_tree_end,
        find_nearest_branch_to_point,
    )
    from eve.util.coordtransform import tracking3d_to_vessel_cs

    env = get_env_from_checkpoint(str(checkpoint), "eval")
    env.intervention.make_non_mp()
    algo = AlgoPlayOnly.from_checkpoint(str(checkpoint))
    algo.to(torch.device(device_name))
    intervention = env.intervention
    lcp = None
    if constraint_proxy:
        lcp = intervention.simulation.root.getObject("LCP")
        lcp.computeConstraintForces = 1

    results = []
    try:
        for metadata in rows:
            seed = int(metadata["seed"])
            algo.reset()
            obs, _ = env.reset(seed=seed)
            flat_obs, _ = flatten_obs(obs)
            target = intervention.target
            initial_d = None
            final_d = None
            total_reward = 0.0
            open_ever = False
            open_final = False
            nearest_name = None
            branch_mismatch = False
            wall_violation = False
            max_wall_excess = 0.0
            max_force_l2 = 0.0
            terminal = False
            truncation = False
            info = {}
            step = 0
            initial_tip = np.asarray(
                intervention.fluoroscopy.device_trackings3d[0][0], dtype=float
            )
            initial_d = float(np.linalg.norm(initial_tip - target.coordinates3d))
            previous_d = initial_d
            max_distance_step = 0.0

            while step < max_steps:
                action = algo.get_eval_action(flat_obs)
                env_action = action.reshape(env.action_space.shape)
                env_action = (env_action + 1) / 2 * (
                    env.action_space.high - env.action_space.low
                ) + env.action_space.low
                obs, reward, terminal, truncation, info = env.step(env_action)
                flat_obs, _ = flatten_obs(obs)
                total_reward += float(reward)
                step += 1

                tip = np.asarray(
                    intervention.fluoroscopy.device_trackings3d[0][0], dtype=float
                )
                final_d = float(np.linalg.norm(tip - target.coordinates3d))
                max_distance_step = max(max_distance_step, abs(final_d - previous_d))
                previous_d = final_d

                projection = getattr(target, "_pathfollow_projection", None)
                index = (
                    int(projection["indices"][0])
                    if projection is not None
                    else int(target.closest_index(tip))
                )
                deviation = float(np.linalg.norm(tip - target.path3d[index]))
                excess = max(0.0, deviation - float(target.path_radii[index]))
                max_wall_excess = max(max_wall_excess, excess)
                wall_violation = excess > 0.0

                tip_vessel = tracking3d_to_vessel_cs(
                    tip,
                    intervention.fluoroscopy.image_rot_zx,
                    intervention.fluoroscopy.image_center,
                )
                nearest = find_nearest_branch_to_point(
                    tip_vessel, intervention.vessel_tree
                )
                nearest_name = getattr(nearest, "name", None)
                branch_mismatch = nearest_name != getattr(
                    target, "active_branch", None
                )
                open_final = bool(at_tree_end(tip_vessel, intervention.vessel_tree))
                open_ever = open_ever or open_final

                if lcp is not None:
                    forces = np.asarray(
                        lcp.constraintForces.value, dtype=float
                    ).reshape(-1)
                    if forces.size:
                        max_force_l2 = max(
                            max_force_l2, float(np.linalg.norm(forces))
                        )
                if terminal or truncation:
                    break

            success = bool(info.get("success", target.reached))
            row = empty_row(checkpoint, seed)
            row.update({
                "path_id": getattr(target, "active_branch", None),
                "path_length_mm": float(target.path_s[-1]),
                "success": success,
                "metadata_success": metadata.get("metadata_success"),
                "initial_d_mm": initial_d,
                "final_d_mm": final_d,
                "reward": total_reward,
                "steps": step,
                "terminal": bool(terminal),
                "truncation": bool(truncation),
                "timeout": bool(not success and step >= max_steps),
                "max_distance_step_mm": max_distance_step,
                "geometry_divergence_proxy": max_distance_step > 50.0,
                "open_tree_end_ever": open_ever,
                "open_tree_end_final": open_final,
                "nearest_branch": nearest_name,
                "nearest_branch_mismatch": branch_mismatch,
                "wall_violation_final": wall_violation,
                "wall_violation_proxy": wall_violation,
                "max_wall_excess_mm": max_wall_excess,
                "max_constraint_force_l2": (
                    max_force_l2 if lcp is not None else None
                ),
            })
            if row["metadata_success"] is not None:
                row["success_mismatch"] = row["metadata_success"] != success
            row["failure_category"] = classify_failure(row)
            results.append(row)
            print(
                f"seed={seed} success={success} steps={step} "
                f"final_d={final_d:.3f} category={row['failure_category']}",
                flush=True,
            )
    finally:
        algo.close()
        env.close()
    return results


def summarize(rows, checkpoint):
    successes = sum(bool(row["success"]) for row in rows)
    distances = [
        float(row["final_d_mm"]) for row in rows
        if not row["success"] and row["final_d_mm"] is not None
    ]
    return {
        "checkpoint": str(checkpoint),
        "episodes": len(rows),
        "unique_seeds": len({row["seed"] for row in rows}),
        "successes": successes,
        "success_rate": successes / len(rows) if rows else None,
        "failure_categories": dict(Counter(
            row["failure_category"] for row in rows if not row["success"]
        )),
        "timeout_count": sum(bool(row["timeout"]) for row in rows),
        "geometry_divergence_proxy_count": sum(
            bool(row["geometry_divergence_proxy"]) for row in rows
        ),
        "open_tree_end_ever_count": sum(
            bool(row["open_tree_end_ever"]) for row in rows
        ),
        "open_tree_end_final_count": sum(
            bool(row["open_tree_end_final"]) for row in rows
        ),
        "nearest_branch_mismatch_count": sum(
            bool(row["nearest_branch_mismatch"]) for row in rows
        ),
        "wall_violation_proxy_count": sum(
            bool(row["wall_violation_proxy"]) for row in rows
        ),
        "success_mismatch_count": sum(
            bool(row["success_mismatch"]) for row in rows
        ),
        "failed_final_d_mean_mm": (
            statistics.mean(distances) if distances else None
        ),
        "failed_final_d_median_mm": (
            statistics.median(distances) if distances else None
        ),
        "notes": [
            "additional_info 仅提供逐 seed quality，不含最终距离或几何状态。",
            "geometry_divergence_proxy 表示单步目标距离变化超过50mm，需优先排查仿真或跟踪发散。",
            "wall_violation_proxy 是中心线偏差超过局部半径的几何代理，不是独立碰撞力测量。",
            "nearest_branch_mismatch 是最近分支与目标分支不一致，需结合轨迹复核。",
            "timeout 与开放末端/分支异常可同时为真；failure_category 只是主分类。",
        ],
    }


def write_outputs(rows, summary, prefix):
    prefix = Path(prefix)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    csv_path = prefix.with_suffix(".csv")
    json_path = prefix.with_name(prefix.name + "_summary.json")
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    with json_path.open("w", encoding="utf-8") as handle:
        json.dump(summary, handle, ensure_ascii=False, indent=2)
    return csv_path, json_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", required=True)
    parser.add_argument("--seeds", help="逗号分隔的任意 seed 集合；默认使用 checkpoint 中的 seeds")
    parser.add_argument("--rollout", action="store_true", help="启动 SOFA 补采距离和几何标签")
    parser.add_argument("--device", default="cpu", choices=["cpu", "cuda:0"])
    parser.add_argument("--max-steps", type=int, default=200)
    parser.add_argument("--constraint-proxy", action="store_true", help="记录 LCP 约束力诊断代理")
    parser.add_argument("--output-prefix")
    args = parser.parse_args()

    checkpoint = Path(args.checkpoint).resolve()
    rows = load_metadata(checkpoint)
    requested = parse_seed_argument(args.seeds)
    if requested is not None:
        metadata_by_seed = {row["seed"]: row for row in rows}
        rows = [metadata_by_seed.get(seed, empty_row(checkpoint, seed)) for seed in requested]
    elif not rows:
        rows = [empty_row(checkpoint, seed) for seed in EVAL_SEEDS]
    if args.rollout:
        rows = rollout(checkpoint, rows, args.device, args.max_steps, args.constraint_proxy)

    summary = summarize(rows, checkpoint)
    prefix = args.output_prefix or str(checkpoint.with_name(checkpoint.stem + "_failure_analysis"))
    csv_path, json_path = write_outputs(rows, summary, prefix)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"逐 seed CSV: {csv_path}")
    print(f"汇总 JSON: {json_path}")
    if not args.rollout:
        print("当前为 metadata-only；最终距离和几何失败分类需使用 --rollout 补采。")


if __name__ == "__main__":
    main()

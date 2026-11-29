"""Load a saved .everl checkpoint and run a benchmark evaluation that is
aligned one-to-one with the official paper's reported metrics.

Official baseline (arXiv:2410.01956, Karstensen et al., Table 2, DualDeviceNav,
100-target pure-simulation evaluation):
    * Success rate = number of reached targets / number of attempted targets
    * Path Ratio   = mean over UNSUCCESSFUL episodes of
                      (remaining distance / initial distance), i.e. how much of
                      the path is still left when the episode ended.
    * Duration     = mean over SUCCESSFUL episodes of navigation time in seconds.

Protocol details reproduced here (so the numbers are directly comparable):
    * The eval environment is restored verbatim from inside the checkpoint
      (mode="eval", n_max_steps=1000 => 133 s at 7.5 Hz), exactly like the
      original DualDeviceNav_train.py `env_eval`.
    * A fixed seed set (the 98 seeds from DualDeviceNav_train.py EVAL_SEEDS,
      official uses 100 targets) is evaluated.
    * Duration is derived as steps / image_frequency, with image_frequency read
      off the restored fluoroscopy (DualDeviceNav uses 7.5 Hz).

Usage (project environment must be active):
    source activate.sh
    python evaluate_official.py                       # best_checkpoint, all 98 seeds
    python evaluate_official.py --n-parallel 24
    python evaluate_official.py --checkpoint results/.../best_checkpoint.everl
    python evaluate_official.py --seeds 20            # smoke test on first 20 seeds
"""
import os
import argparse
import multiprocessing as mp
import torch

from eve_rl.agent import SingleEvalOnly

PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))

# Same seed set used by DualDeviceNav_train.py (official lists 100 targets;
# this repo uses these 98 seeds for both training-time and offline eval).
EVAL_SEEDS = [
    1, 2, 3, 5, 6, 7, 8, 9, 10, 12, 13, 14, 16, 17, 18, 21, 22, 23, 27, 31,
    34, 35, 37, 39, 42, 43, 44, 47, 48, 50, 52, 55, 56, 58, 61, 62, 63, 68,
    69, 70, 71, 73, 79, 80, 81, 84, 89, 91, 92, 93, 95, 97, 102, 103, 108,
    109, 110, 115, 116, 117, 118, 120, 122, 123, 124, 126, 127, 128, 129, 130,
    131, 132, 134, 136, 138, 139, 140, 141, 142, 143, 144, 147, 148, 149, 150,
    151, 152, 154, 155, 156, 158, 159, 161, 162, 167, 168, 171, 175,
]

DEFAULT_CHECKPOINT = os.path.join(
    PROJECT_ROOT,
    "results/eve_paper/neurovascular/full/mesh_ben/"
    "2026-10-14_002818_run_large_resume/checkpoints/best_checkpoint.everl",
)

# DualDeviceNav fluoroscopy frequency (used as fallback if not readable off env).
DEFAULT_IMAGE_FREQUENCY = 7.5


def _image_frequency(agent) -> float:
    """Read image_frequency off the restored fluoroscopy, fallback to 7.5."""
    try:
        return float(agent.env_eval.intervention.fluoroscopy.image_frequency)
    except Exception:
        return DEFAULT_IMAGE_FREQUENCY


def _worker(checkpoint, device_str, seeds):
    """Child process: evaluate a chunk of seeds, return per-episode results."""
    device = torch.device(device_str)
    if device_str == "cpu":
        # Avoid every MP worker grabbing all 128 cores via torch's default
        # thread count, which saturated the machine (load ~500) at 24 workers.
        torch.set_num_threads(1)
    agent = SingleEvalOnly.from_checkpoint(checkpoint, device=device)
    freq = _image_frequency(agent)
    print(f"[worker] checkpoint loaded, image_frequency={freq}, {len(seeds)} seeds",
          flush=True)
    results = []
    for ep in agent.evaluate(seeds=list(seeds)):
        info = ep.infos[-1]
        # path_ratio from eve is the COMPLETED fraction
        # (1 - remaining/initial), so remaining fraction = 1 - portion.
        portion = info.get("path_ratio")
        remaining_ratio = None if portion is None else (1.0 - float(portion))
        success = bool(info.get("success"))
        steps = info.get("steps", 0)
        results.append(
            {
                "seed": ep.seed,
                "success": success,
                "reward": float(ep.episode_reward),
                "steps": steps,
                "duration_s": steps / freq,
                "completed_fraction": portion,
                "remaining_fraction": remaining_ratio,
            }
        )
        print(
            f"[worker] seed {ep.seed:>4}  success={int(success)}"
            f"  steps={steps}  duration={steps / freq:6.1f}s"
            f"  remaining={remaining_ratio if remaining_ratio is None else round(remaining_ratio, 3)}",
            flush=True,
        )
    agent.close()
    return results


def _run_chunk(checkpoint, device_str, chunk, queue):
    queue.put(_worker(checkpoint, device_str, chunk))


def _aggregate(results):
    results = sorted(results, key=lambda r: r["seed"])
    n = len(results)
    successes = [r for r in results if r["success"]]
    failures = [r for r in results if not r["success"]]

    def mean(xs):
        xs = list(xs)
        return sum(xs) / len(xs) if xs else float("nan")

    success_rate = len(successes) / n
    # Official "Path Ratio" = remaining/initial over unsuccessful episodes.
    remaining_fail = [r["remaining_fraction"] for r in failures
                      if r["remaining_fraction"] is not None]
    path_ratio_fail = mean(remaining_fail)
    # Official "Duration" = mean time of successful episodes (seconds).
    duration_success = mean(r["duration_s"] for r in successes)

    print("\n--- per-episode ---")
    for r in results:
        rem = r["remaining_fraction"]
        rem_str = " n/a" if rem is None else f"{rem:.3f}"
        print(
            f"seed {r['seed']:>4}  success={int(r['success'])}"
            f"  steps={r['steps']:>4}  duration={r['duration_s']:6.1f}s"
            f"  remaining_ratio={rem_str}"
        )

    print("\n--- official-aligned metrics (cf. paper Table 2) ---")
    print(f"episodes        : {n} (successful={len(successes)}, failed={len(failures)})")
    print(f"success rate    : {len(successes)}/{n} = {success_rate:.3f}")
    print(f"path_ratio(fail): {path_ratio_fail:.3f}   (remaining/initial, failed episodes)")
    print(f"duration(succ)  : {duration_success:.1f} s (mean over successful episodes)")

    print("\n--- auxiliary ---")
    print(f"mean reward             : {mean(r['reward'] for r in results):+.3f}")
    print(f"mean steps (all)        : {mean(r['steps'] for r in results):.1f}")
    print(f"mean duration (all)     : {mean(r['duration_s'] for r in results):.1f} s")
    print(
        f"mean completed fraction : "
        f"{mean(r['completed_fraction'] for r in results if r['completed_fraction'] is not None):.3f}"
    )


def main():
    parser = argparse.ArgumentParser(description="Official-aligned checkpoint evaluation")
    parser.add_argument("--checkpoint", type=str, default=DEFAULT_CHECKPOINT)
    parser.add_argument("--seeds", type=int, default=None,
                        help="Evaluate only the first N seeds (default: all 98)")
    parser.add_argument("--n-parallel", type=int, default=1)
    parser.add_argument("--device", type=str, default="cpu",
                        choices=["cpu", "cuda", "cuda:0", "cuda:1"])
    args = parser.parse_args()

    seeds = EVAL_SEEDS if args.seeds is None else EVAL_SEEDS[: args.seeds]

    print(f"checkpoint : {args.checkpoint}")
    print(f"device     : {args.device}")
    print(f"seeds      : {len(seeds)}")
    print(f"parallel   : {args.n_parallel}")
    print("", flush=True)

    if args.n_parallel <= 1 or len(seeds) == 1:
        results = _worker(args.checkpoint, args.device, seeds)
    else:
        # Round-robin chunks for load balance; use non-daemonic spawn Processes
        # because SOFA's SimulationMP spawns its own child process per worker.
        chunks = [[] for _ in range(args.n_parallel)]
        for i, seed in enumerate(seeds):
            chunks[i % args.n_parallel].append(seed)

        ctx = mp.get_context("spawn")
        queue = ctx.Queue()
        procs = [
            ctx.Process(target=_run_chunk,
                        args=(args.checkpoint, args.device, chunk, queue))
            for chunk in chunks
        ]
        for p in procs:
            p.start()
        results = []
        for _ in procs:
            results.extend(queue.get())
        for p in procs:
            p.join()

    _aggregate(results)


if __name__ == "__main__":
    main()
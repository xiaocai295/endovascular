import os, sys, time
sys.path.insert(0, "repositories/stEVE_training/training_scripts")
from util.env import BenchEnv
from eve_bench import MechanicalThrombectomy
import numpy as np

t0 = time.time()
inter = MechanicalThrombectomy(
    reference_path_manifest="data/ica_paths/brain_stitched/manifest.json",
    path_split="train",
)
env = BenchEnv(inter, mode="train", n_max_steps=50)
print(f"TIMING env构造 {time.time()-t0:.1f}s", flush=True)
t0 = time.time()
env.reset(seed=0)
print(f"TIMING reset {time.time()-t0:.1f}s", flush=True)
for i in range(10):
    t0 = time.time()
    obs, r, term, trunc, _ = env.step(
        np.array([[25.0, 0.2], [20.0, 0.0]], dtype=np.float64)
    )
    print(f"STEP {i} {time.time()-t0:.2f}s r={r:+.4f}", flush=True)
    if term or trunc:
        break
env.close()

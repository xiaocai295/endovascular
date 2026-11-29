#!/usr/bin/env python
"""A1 initial-state repeat probe: read the real rotationInstrument from both
MP worker and non-MP simulation. Read-only; no physics changes."""
import sys, os
sys.path.insert(0, '/data1/wangtao/lerobot_training/endovascular/repositories/stEVE_training/training_scripts')
import numpy as np
from eve_bench import MechanicalThrombectomy
from util.env import BenchEnv

PATH = '/data1/wangtao/lerobot_training/endovascular/data/ica_paths/brain_stitched/brain_branch_37_smoothed.npy'


def probe(mode: str, rep: int):
    inter = MechanicalThrombectomy(reference_path_file=PATH, path_unit='mm')
    env = BenchEnv(intervention=inter, mode='eval', n_max_steps=3)
    if mode == 'non_mp':
        env.intervention.make_non_mp()
    env.reset(seed=0)
    sim = inter.simulation
    print(
        f'PROBE|{mode}|{rep}|rot={None if sim.rotations is None else np.round(np.asarray(sim.rotations), 4).tolist()}|'
        f'ins={[round(float(x), 3) for x in inter.device_lengths_inserted]}|'
        f'tip={np.round(np.asarray(sim.dof_positions)[0], 3).tolist()}',
        flush=True,
    )
    env.close()


if __name__ == '__main__':
    for rep in range(2):
        probe('mp', rep)
    for rep in range(2):
        probe('non_mp', rep)

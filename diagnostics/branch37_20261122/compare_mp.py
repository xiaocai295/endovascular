import sys, os, json, math
sys.path.insert(0, '/data1/wangtao/lerobot_training/endovascular/repositories/stEVE_training/training_scripts')
import numpy as np
from scipy.spatial import cKDTree
import scripted_solvability_diag as diag
from eve_bench import MechanicalThrombectomy
from util.env import BenchEnv
from eve.util.coordtransform import tracking3d_to_vessel_cs

ROOT = '/data1/wangtao/lerobot_training/endovascular'
PATH = f'{ROOT}/data/ica_paths/brain_stitched/brain_branch_37_smoothed.npy'
L = 128.96
MAX_STEPS = 55
ACTION = np.array([[10.0, 0.0], [8.0, 0.0]], dtype=np.float32)
STALL_EPS = 0.3
STALL_STEPS = 5


def run(mode: str):
    inter = MechanicalThrombectomy(reference_path_file=PATH, path_unit='mm')
    env = BenchEnv(intervention=inter, mode='eval', n_max_steps=MAX_STEPS)
    if mode == 'non_mp':
        env.intervention.make_non_mp()
    try:
        env.intervention.simulation.step_timeout = 60.0
    except Exception:
        pass
    obs, info = env.reset(seed=0)
    sim = inter.simulation

    vpts, vrad, vnames, vowner = [], [], [], []
    branch_coords = {}
    for name in inter.vessel_tree.keys():
        br = inter.vessel_tree[name]
        if hasattr(br, 'radii'):
            c = np.asarray(br.coordinates, dtype=np.float64)
            vpts.append(c)
            vrad.append(np.asarray(br.radii, dtype=np.float64))
            vnames.extend([name] * len(c))
            vowner.extend([(name, j) for j in range(len(c))])
            branch_coords[name] = c
    vtree = cKDTree(np.vstack(vpts)); vrad = np.concatenate(vrad); vnames = np.asarray(vnames)
    raw_lab, exp_lab, junctions = diag._build_path_metadata(inter.target, vtree, vnames)

    def exp_at(sv):
        e = junctions[0]['from'] if junctions else None
        for j in junctions:
            if sv >= j['s'] - 0.3:
                e = j['to']
            else:
                break
        return e

    pos0 = np.asarray(sim.dof_positions, dtype=np.float64)
    ins0 = [float(x) for x in inter.device_lengths_inserted]
    rot0 = None
    try:
        rot0 = np.asarray(sim._instruments_combined.m_ircontroller.rotationInstrument.value).tolist()
    except Exception:
        pass
    recs = [{
        'step': -1, 'kind': 'initial', 'pos0_head': pos0[:6].tolist(), 'ins': ins0,
        'rot0': rot0, 'tip_v': pos0[0].tolist(),
    }]
    prev_i = None
    pos_list = []
    s_last = 0.0
    stall = 0
    stopped_by = 'max_steps'
    for step in range(MAX_STEPS):
        obs, reward, term, trunc, info = env.step(ACTION)
        tip_t = np.asarray(inter.fluoroscopy.device_trackings3d[0][0], dtype=np.float64)
        tip_v = tracking3d_to_vessel_cs(tip_t[None, :], inter.fluoroscopy.image_rot_zx,
                                        inter.fluoroscopy.image_center)[0]
        pos = np.asarray(sim.dof_positions, dtype=np.float64)
        pos_list.append(pos.tolist())
        dir_v = pos[0] - pos[1]; dir_v /= max(float(np.linalg.norm(dir_v)), 1e-9)
        i = int(inter.target.closest_index_continuous(tip_t, prev_i)); prev_i = i
        sv = float(inter.target.path_s[i]); s = sv / float(inter.target.path_s[-1]) * L
        actual, state_b, act_d, act_align, local_r = diag._identify_branch(
            tip_v, dir_v, (recs[-1].get('actual') if recs[-1].get('actual') else None),
            vtree, vrad, vnames, vowner, branch_coords)
        cp = cl = -1
        try:
            cp = len(sim._contact_listener.getContactPoints() or [])
            cl = len(sim._line_contact_listener.getContactPoints() or [])
        except Exception:
            pass
        rec = {
            'step': step, 'kind': 'step', 'action': ACTION.tolist(),
            'tip_v': tip_v.tolist(), 's': s, 'arc': s / L,
            'expected': exp_at(s), 'actual': actual, 'state': state_b,
            'actual_d': float(act_d), 'actual_align': float(act_align),
            'local_r': float(local_r), 'ins': [float(x) for x in inter.device_lengths_inserted],
            'contacts_point': cp, 'contacts_line': cl,
            'terminal': bool(term), 'truncated': bool(trunc),
        }
        recs.append(rec)
        if s >= 70.0:
            stopped_by = 's>=70'
            break
        if term or trunc:
            stopped_by = 'terminal'
            break
        if s - s_last >= STALL_EPS:
            s_last = s
            stall = 0
        else:
            stall += 1
        if stall >= STALL_STEPS:
            stopped_by = 'stall'
            break
    out = {'mode': mode, 'steps': len(recs) - 1, 'junctions': junctions,
           'stopped_by': stopped_by,
           'records': recs, 'final_s': recs[-1].get('s'), 'final_ins': recs[-1].get('ins')}
    if pos_list:
        np.savez(f'/tmp/cmp_{mode}_pos.npz',
                 pos=np.asarray(pos_list),
                 s=np.asarray([r.get('s', np.nan) for r in recs[1:]]),
                 ins=np.asarray([r.get('ins', [np.nan, np.nan]) for r in recs[1:]]))
    path_out = f'/tmp/cmp_{mode}.json'
    json.dump(out, open(path_out, 'w'), ensure_ascii=False, indent=1)
    print(mode, 'steps', out['steps'], 'stopped_by', out['stopped_by'],
          'final_s', out['final_s'], '->', path_out, flush=True)
    env.close()
    return out


if __name__ == '__main__':
    run('mp')
    run('non_mp')

    mp = json.load(open('/tmp/cmp_mp.json')); nm = json.load(open('/tmp/cmp_non_mp.json'))
    a = mp['records']; b = nm['records']
    n = min(len(a), len(b))
    print('\n=== compare ===')
    print('action identical:', all(a[k]['action'] == b[k]['action'] for k in range(1, n)))
    d0 = np.linalg.norm(np.array(a[0]['tip_v']) - np.array(b[0]['tip_v']))
    print('initial tip diff', round(float(d0), 4), 'ins', a[0]['ins'], b[0]['ins'], 'rot', a[0]['rot0'], b[0]['rot0'])
    diffs = [float(np.linalg.norm(np.array(a[k]['tip_v']) - np.array(b[k]['tip_v']))) for k in range(1, n)]
    print('tip diff max', round(max(diffs), 2), 'at step', int(np.argmax(diffs)) + 1)
    print('s diff max', round(max(abs(a[k]['s'] - b[k]['s']) for k in range(1, n)), 2))
    print('actual seq mp   ', [a[k].get('actual', '').replace('brain_branch_', '') for k in range(1, min(n, 71), 5)])
    print('actual seq nonmp', [b[k].get('actual', '').replace('brain_branch_', '') for k in range(1, min(n, 71), 5)])
    print('contacts nonmp max', max(x.get('contacts_point', -1) for x in b[1:]))

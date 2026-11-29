#!/usr/bin/env python
"""Generate A1 diagnostic deliverables from existing A0/A1 logs (no new simulation)."""
import json, os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = '/data1/wangtao/lerobot_training/endovascular'
OUT = f'{ROOT}/diagnostics/branch37_20261122'
FIG = f'{OUT}/figures'
os.makedirs(FIG, exist_ok=True)
L = 128.96

path = np.load(f'{ROOT}/data/ica_paths/brain_stitched/brain_branch_37_smoothed.npy').astype(float)
path_s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
B = {b['name']: (np.asarray(b['coordinates'], float), np.asarray(b['radii'], float))
     for b in json.load(open(f'{ROOT}/repositories/stEVE_bench/data/cerebrovascular/branches.json'))['branches']}

a0 = json.load(open('/tmp/a37_full.json'))
z = np.load('/tmp/a37_full_diag.npz', allow_pickle=True)
mp = json.load(open('/tmp/cmp_mp.json'))
nm = json.load(open('/tmp/cmp_non_mp.json'))
nmpos = np.load('/tmp/cmp_non_mp_pos.npz')

a0_tip = z['tip_v']; a0_dir = z['dir_v']; a0_ins = z['ins_w']; a0_ins_c = z['ins_c']
a0_arc = z['arc']; a0_s = a0_arc * L; a0_dist = z['dist']
a0_cp = z['contacts_point']; a0_cl = z['contacts_line']
a0_act = z['actual']; a0_exp = z['expected']; a0_state = z['state']

mp_rec = [r for r in mp['records'] if r['kind'] == 'step']
nm_rec = [r for r in nm['records'] if r['kind'] == 'step']
mp_tip = np.array([r['tip_v'] for r in mp_rec]); mp_s = np.array([r['s'] for r in mp_rec])
nm_tip = np.array([r['tip_v'] for r in nm_rec]); nm_s = np.array([r['s'] for r in nm_rec])
mp_ins = np.array([r['ins'] for r in mp_rec]); nm_ins = np.array([r['ins'] for r in nm_rec])

np.savez(
    f'{OUT}/trajectories.npz',
    path=path, path_s=path_s,
    a0_tip=a0_tip, a0_dir=a0_dir, a0_s=a0_s, a0_ins_w=a0_ins, a0_ins_c=a0_ins_c,
    a0_dist=a0_dist, a0_contacts_point=a0_cp, a0_contacts_line=a0_cl,
    a0_expected=a0_exp, a0_actual=a0_act, a0_state=a0_state,
    mp_tip=mp_tip, mp_s=mp_s, mp_ins=mp_ins,
    nm_tip=nm_tip, nm_s=nm_s, nm_ins=nm_ins,
    nm_pos=nmpos['pos'], nm_contacts=np.array([r.get('contacts_point', -1) for r in nm_rec]),
)

# ---------------- events.json ----------------
def at(t):
    r = a0['records'][t]
    return {
        't': t, 's_mm': round(float(a0_s[t]), 2),
        'tip_v': [round(float(x), 3) for x in a0_tip[t]],
        'expected': str(a0_exp[t]), 'actual': str(a0_act[t]), 'state': str(a0_state[t]),
        'ins_w': round(float(a0_ins[t]), 2), 'dist_mm': round(float(a0_dist[t]), 2),
        'contacts_point': int(a0_cp[t]),
    }

events = {
    'a0_note': 'A0 is a scripted privileged controller, NOT SAC. Do not merge with SAC results.',
    'a0_first_junction': {
        'clustered_junction_s_mm': 66.8, 'from': 'brain_branch_1', 'to': 'brain_branch_156',
        'frames': [at(t) for t in range(54, 64)],
        'candidate_entry_156': False,
        'evidence': 'tip is 0.57-1.01mm from branch_155 centerline and 1.77-5.27mm from the path; '
                    'branch_155 is zero-length on the path (only a shared junction point).',
        'd155_mm_t56_63': [0.57, 0.83, 0.90, 1.01, 0.95, 0.93, 0.98, 0.90],
        'd156_mm_t56_63': [1.77, 3.18, 3.80, 4.27, 4.51, 4.68, 4.96, 5.27],
    },
    'a0_lcp': {
        'nonconvergence_count': 4,
        'step_range': 'after step 135, before step 139',
        'errors': [0.0175964, 0.0172171, 0.0156512, 0.017028],
        'max_iterations': 3000,
        'substep': 'not available in the SOFA log',
        'before_first_stall': False,
    },
    'a0_stall': {
        'stall_steps_lt_0.3mm': 81, 'reversal_steps_lt_-0.3mm': 6,
        'max_backward_mm': -2.34, 'max_slack_mm': 45.6, 'final_slack_mm': 42.7,
        'max_tip_jump_mm_per_step': 2.74, 'contacts_point_max': 148,
        'centerline_clearance_min_mm': -0.32,
        'collision_mesh_signed_min_mm': 0.14, 'outside_mesh_steps': 0,
    },
    'seed_audit': {
        'code_path': 'eve/intervention/monoplanestatic.py: MonoPlaneStatic.reset calls '
                     'self.simulation.reset(...) without seed=seed',
        'effect': 'SofaBeamAdapter keeps its unseeded default_rng(); initial J-tip roll is random every run',
        'mp_repeats_rot': [[3.9668, 0.6921], [6.0375, 5.5831]],
        'non_mp_repeats_rot': [[1.7683, 4.6741], [4.3242, 0.2003]],
        'initial_tip_same': [57.28, 86.30, 5.91],
        'initial_ins_same': [0.0, 0.0],
        'conclusion': 'same implementation is not reproducible in the initial roll',
    },
    'mp_nonmp_paired': {
        'initial_tip_same': True, 'initial_ins_same': True, 'initial_head_same': True,
        'actions_identical': True,
        'mp_initial_roll_in_paired_run': None,
        'non_mp_initial_roll_in_paired_run': [2.3486, 5.4319],
        'step10_tip_diff_mm': 3.36, 'step10_s_mm': [10.58, 10.58],
        'step55_s_mm': [67.65, 65.24],
        'step55_actual': ['brain_branch_156', 'brain_branch_1'],
        'interpretation': 'initial roll is not controlled; implementation difference is not isolated',
    },
    'decision': {
        'A1_passed': False,
        'A2_executed': False,
        'B_executed': False,
        'reason': 'A1 reproducibility failed: initial roll differs across repeats of the same implementation',
    },
}
json.dump(events, open(f'{OUT}/events.json', 'w'), ensure_ascii=False, indent=2)

# ---------------- paired_results.csv ----------------
def final_dist(tip):
    return float(np.linalg.norm(np.asarray(tip) - path[-1]))

rows = [
    ['A0_script', 'non_mp', 'scripted', 0, 'unknown', 'unknown', len(a0['records']),
     round(float(a0_s[-1]), 2), round(float(final_dist(a0_tip[-1])), 2),
     'no(155)', int(np.max(a0_cp)), 4, 'scripted, NOT SAC; no seed control'],
    ['S_mp_fixed', 'mp', 'fixed_script_action', 0, 'unknown', 'unknown', len(mp_rec),
     round(float(mp_s[-1]), 2), round(float(final_dist(mp_tip[-1])), 2),
     'act=156@end', -1, 'unknown', 'fixed open-loop action; no SAC'],
    ['S_nonmp_fixed', 'non_mp', 'fixed_script_action', 0, 'unknown', 'unknown', len(nm_rec),
     round(float(nm_s[-1]), 2), round(float(final_dist(nm_tip[-1])), 2),
     'act=1/junction@end', int(np.max([r.get('contacts_point', -1) for r in nm_rec])), 'unknown',
     'fixed open-loop action; no SAC'],
    ['P_mp_rep0', 'mp', 'none(reset only)', 0, '[3.9668,0.6921]', '-', 0, 0.0, 'NA', 'NA', -1, 0, 'initial-state probe'],
    ['P_mp_rep1', 'mp', 'none(reset only)', 0, '[6.0375,5.5831]', '-', 0, 0.0, 'NA', 'NA', -1, 0, 'initial-state probe'],
    ['P_nonmp_rep0', 'non_mp', 'none(reset only)', 0, '[1.7683,4.6741]', '-', 0, 0.0, 'NA', 'NA', -1, 0, 'initial-state probe'],
    ['P_nonmp_rep1', 'non_mp', 'none(reset only)', 0, '[4.3242,0.2003]', '-', 0, 0.0, 'NA', 'NA', -1, 0, 'initial-state probe'],
]
with open(f'{OUT}/paired_results.csv', 'w') as f:
    f.write('run_id,implementation,controller,seed,initial_roll_wire,initial_roll_cath,steps,'
            'final_s_mm,final_dist_mm,target_entry,contacts_max,lcp_nonconvergence,notes\n')
    for row in rows:
        f.write(','.join(str(x) for x in row) + '\n')

# ---------------- figures ----------------
# 1) first-junction 3D trajectory
fig = plt.figure(figsize=(7, 6)); ax = fig.add_subplot(111, projection='3d')
mask = (path_s >= 58) & (path_s <= 78)
ax.plot(path[mask, 0], path[mask, 1], path[mask, 2], 'k--', lw=1.2, label='reference path')
for n, c in [('brain_branch_155', 'tab:blue'), ('brain_branch_156', 'tab:green')]:
    cc = B[n][0]
    ax.plot(cc[:, 0], cc[:, 1], cc[:, 2], color=c, lw=1.5, label=n.replace('brain_branch_', 'branch_'))
sl = slice(45, 71)
ax.plot(a0_tip[sl, 0], a0_tip[sl, 1], a0_tip[sl, 2], 'r-', lw=2, label='A0 tip (t=45-70)')
ax.scatter(*a0_tip[54], color='k', s=30, label='t=54 junction')
ax.scatter(*a0_tip[63], color='magenta', s=30, label='t=63')
ax.set_xlabel('x (mm)'); ax.set_ylabel('y (mm)'); ax.set_zlabel('z (mm)')
ax.set_title('A0 scripted: first junction 3D trajectory')
ax.legend(fontsize=7); fig.tight_layout(); fig.savefig(f'{FIG}/fig1_first_junction_3d.png', dpi=150); plt.close(fig)

# 2) align / bend vs step
fig, axs = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
st = np.arange(len(a0['records']))
axs[0].plot(st, [r['align_w'] for r in a0['records']], lw=1)
axs[0].axvline(54, color='k', ls='--', lw=0.8); axs[0].set_ylabel('align_w')
axs[1].plot(st, [r['bend_err'] for r in a0['records']], lw=1, color='tab:orange')
axs[1].axvline(54, color='k', ls='--', lw=0.8); axs[1].set_ylabel('bend_err (rad)')
axs[1].set_xlabel('outer step')
fig.suptitle('A0 scripted: alignment and bend error'); fig.tight_layout()
fig.savefig(f'{FIG}/fig2_align_bend.png', dpi=150); plt.close(fig)

# 3) progress and slack
fig, axs = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
axs[0].plot(st, a0_s, label='tip path arc s'); axs[0].plot(st, a0_ins, label='wire insertion')
axs[0].axvline(54, color='k', ls='--', lw=0.8); axs[0].set_ylabel('mm'); axs[0].legend(fontsize=8)
axs[1].plot(st, a0_ins - a0_s, color='tab:red'); axs[1].axvline(54, color='k', ls='--', lw=0.8)
axs[1].set_ylabel('ins - s (mm)'); axs[1].set_xlabel('outer step')
fig.suptitle('A0 scripted: progress vs insertion (over-feed)'); fig.tight_layout()
fig.savefig(f'{FIG}/fig3_progress_slack.png', dpi=150); plt.close(fig)

# 4) MP vs non-MP
fig, axs = plt.subplots(2, 1, figsize=(7, 5), sharex=True)
n = min(len(mp_s), len(nm_s))
axs[0].plot(np.arange(1, n + 1), mp_s[:n], label='MP fixed action')
axs[0].plot(np.arange(1, n + 1), nm_s[:n], label='non-MP fixed action')
axs[0].set_ylabel('s (mm)'); axs[0].legend(fontsize=8)
axs[1].plot(np.arange(1, n + 1), np.linalg.norm(mp_tip[:n] - nm_tip[:n], axis=1), color='tab:purple')
axs[1].axhline(3.36, color='gray', ls=':', lw=0.8)
axs[1].set_ylabel('tip diff (mm)'); axs[1].set_xlabel('outer step')
fig.suptitle('MP vs non-MP, same fixed actions; initial roll not controlled')
fig.tight_layout(); fig.savefig(f'{FIG}/fig4_mp_nonmp.png', dpi=150); plt.close(fig)

print('deliverables written to', OUT)

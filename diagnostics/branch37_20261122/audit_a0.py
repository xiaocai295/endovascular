import json, numpy as np
from scipy.spatial import cKDTree

ROOT='/data1/wangtao/lerobot_training/endovascular'
B={b['name']:(np.asarray(b['coordinates'],float),np.asarray(b['radii'],float))
   for b in json.load(open(f'{ROOT}/repositories/stEVE_bench/data/cerebrovascular/branches.json'))['branches']}
path=np.load(f'{ROOT}/data/ica_paths/brain_stitched/brain_branch_37_smoothed.npy').astype(float)
seg=np.linalg.norm(np.diff(path,axis=0),axis=1); s=np.concatenate([[0],np.cumsum(seg)]); L=s[-1]

print('=== 1.1 branch_1 / 155 / 156 connectivity ===')
for n in ['brain_branch_1','brain_branch_155','brain_branch_156']:
    c,r=B[n]; print(f'{n}: n={len(c)} first={np.round(c[0],3)} last={np.round(c[-1],3)} r=[{r.min():.2f},{r.max():.2f}]')
for a,b in [('brain_branch_1','brain_branch_155'),('brain_branch_1','brain_branch_156'),('brain_branch_155','brain_branch_156')]:
    ca=B[a][0]; cb=B[b][0]
    d=np.linalg.norm(ca[:,None,:]-cb[None,:,:],axis=2)
    i,j=np.unravel_index(d.argmin(),d.shape)
    print(f'  min|{a[-3:]}-{b[-3:]}|={d[i,j]:.4f}mm at {a} idx{i} {np.round(ca[i],3)} <-> {b} idx{j} {np.round(cb[j],3)}')
print('  endpoints: 1[-1],155[-1],156[-1] =',
      np.round(B['brain_branch_1'][0][-1],3),np.round(B['brain_branch_155'][0][-1],3),np.round(B['brain_branch_156'][0][-1],3))
print('  155[-1] to 156[-1] =',round(float(np.linalg.norm(B['brain_branch_155'][0][-1]-B['brain_branch_156'][0][-1])),4))
print('  155[0] to 1[-1]  =',round(float(np.linalg.norm(B['brain_branch_155'][0][0]-B['brain_branch_1'][0][-1])),4))

print('\n=== 1.1 raw branch labels along reference path (arc intervals) ===')
allp=[];owner=[]
for n,(c,r) in B.items():
    for j,p in enumerate(c): allp.append(p); owner.append((n,j))
tree=cKDTree(np.array(allp))
dcl,iil=tree.query(path); raw=np.array([owner[k][0] for k in iil])
chg=np.flatnonzero(raw[1:]!=raw[:-1])
starts=np.r_[0,chg+1]; ends=np.r_[chg,len(path)-1]
for a,b in zip(starts,ends):
    print(f'  s=[{s[a]:7.2f},{s[b]:7.2f}] len={s[b]-s[a]:6.2f}  {raw[a]}')

print('\n=== 1.2 t=54..63 tip / projection / branch distances ===')
z=np.load('/tmp/a37_full_diag.npz',allow_pickle=True)
tip=z['tip_v']; dirv=z['dir_v']; st=z['state']; act=z['actual']; ex=z['expected']; ins=z['ins_w']
# project onto path segments
def project(pt):
    best=(1e9,None,None)
    for k in range(len(path)-1):
        a=path[k]; b=path[k+1]; ab=b-a; den=float(ab@ab)
        t=0.0 if den<1e-12 else float(np.clip((pt-a)@ab/den,0,1))
        q=a+t*ab; dd=float(np.linalg.norm(pt-q))
        if dd<best[0]: best=(dd,s[k]+t*np.sqrt(den),k)
    return best
def branch_dist(pt,n):
    c=B[n][0]; dd=np.linalg.norm(c-pt,axis=1); k=int(dd.argmin()); return float(dd[k]),k,float(B[n][1][k])
print(f"{'t':>3s} {'tip_v':>24s} {'proj_s':>7s} {'d_path':>6s} {'ins':>6s} {'raw_act':>5s} {'clust_exp':>9s} {'st':>8s} {'d155':>5s} {'d156':>5s}")
junctions=[(66.8,'brain_branch_156'),(79.1,'brain_branch_48')]
def exp_at(sv):
    e='brain_branch_1'
    for sj,to in junctions:
        if sv>=sj-0.3: e=to
    return e
for t in range(54,64):
    dpath,sp,k=project(tip[t]); d155,k155,r155=branch_dist(tip[t],'brain_branch_155'); d156,k156,r156=branch_dist(tip[t],'brain_branch_156')
    print(f'{t:3d} {np.round(tip[t],2)} {sp:7.2f} {dpath:6.2f} {ins[t]:6.1f} '
          f'{str(act[t]).replace("brain_branch_",""):>5s} {exp_at(sp).replace("brain_branch_",""):>9s} '
          f'{str(st[t]):>8s} {d155:5.2f} {d156:5.2f}')

print('\n=== 1.3 expected/candidate audit ===')
print('raw labels near first junction:')
for k in range(len(path)):
    if 65.5<=s[k]<=68.5:
        print(f'  idx{k:3d} s={s[k]:6.2f} raw={raw[k].replace("brain_branch_","")}')
print('path arc interval through 155:',[(round(float(s[a]),2),round(float(s[b]),2)) for a,b in zip(starts,ends) if raw[a]=='brain_branch_155'])
print('tip projection at t=54..63 vs 155 interval:')
for t in range(54,64):
    dpath,sp,k=project(tip[t]); print(f'  t={t} proj_s={sp:.2f} -> raw path label at proj idx={raw[k].replace("brain_branch_","")}')

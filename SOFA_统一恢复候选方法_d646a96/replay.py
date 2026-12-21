"""Check one isolated, already patched copy. No SOFA and no git operations."""
from pathlib import Path
import tempfile,sys,json,hashlib,tarfile,subprocess,os
if len(sys.argv)!=3:raise SystemExit('python replay.py ISOLATED_PATCHED_REPO NEW_OUTPUT_DIR')
root=Path(sys.argv[1]).resolve()
out=Path(sys.argv[2]).resolve()
out.mkdir(exist_ok=False,parents=True)
v5=root/'diagnostics/branch_recovery_research_v5'
v4=v5.with_name('branch_recovery_research_v4')
def extract(path,digest,dest,required):
    if hashlib.sha256(path.read_bytes()).hexdigest()!=digest:
        raise ValueError('Unexpected archive: '+str(path))
    with tarfile.open(path) as z:
        for member in z:
            name=Path(member.name)
            if not member.isfile() or name not in required:continue
            target=dest/name
            target.parent.mkdir(exist_ok=True,parents=True)
            data=z.extractfile(member).read()
            if target.exists():
                if data != target.read_bytes():raise ValueError('Existing data differs: '+str(target))
            else:
                target.write_bytes(data)
            required.remove(name)
    if required:raise ValueError('Missing files: '+str(required))
cases=[
('137_s188',137,256,'b1g_c1_b137_s188',None,'v4_restore'),
('22_B_s280',22,441,'b5_c1_b22_B',310,'prealign'),
('116_B_s208',116,297,'b5_c1_b116_B',None,'v4_restore'),
('49_B_s140',49,300,'b4_c1_b49_B',220,'prealign'),
('131_J_s200',131,360,'b4_c1_b131_J',221,'jam_hold'),
('116_A_s195',116,303,'b4_c1_b116_A',None,'v4_restore'),
('22_A_s265',22,425,'b4_c1_b22_A',273,None)]
v4names={Path(d,f) for _,_,_,d,_,_ in cases if not d.startswith('b5_') for f in ('run_nav.json','actions.csv')}
v4names.add(Path('b3d_c1_b22_B/run_nav.json'))
v5names={Path('results',d,f) for _,_,_,d,_,_ in cases if d.startswith('b5_') for f in ('run_nav.json','actions.csv')}
extract(v4/'archive/results_essential.tar.gz','116f886654be4dfbcb11fdd1e0d64833f660d18c50445f281d30e253de4b1073',v4/'results',v4names)
extract(v5/'archive/results_essential_v5.tar.gz','4d178dc447e02fcab8272991fadf902fb25e850cc0e078e9ddf2e048b264c82d',out/'source',v5names)
env=dict(os.environ)
for k in ('RESEARCH_PREFIX','RESEARCH_OUTDIR','RESEARCH_V5_INTERVENTION'):
    env.pop(k,None)
def run(log,*cmd):
    with (out/log).open('w') as f:
        subprocess.run([sys.executable,*cmd],cwd=v5,stdout=f,stderr=subprocess.STDOUT,check=True,env=env)
run('tests.log','tests/test_v5_offline.py')
res={}
for tag,b,n,d,expected,mode in cases:
    h=out/tag
    loc=(out/'source' if d.startswith('b5_') else v4)/'results'/d
    run(tag+'.log','tools/replay_counterfactual_v5.py','--run',str(loc),'--task',
        '../unified_long_range_navigation_v1/tasks/task_branch_%s.json'%b,'--prefix',
        'prefixes/b'+tag+'.json','--max-steps',str(n),'--out',str(h))
    r=json.loads((h/'counterfactual_v5.json').read_text())
    a=r['steps'][-1]
    ok=(r['first_divergence_step']==expected and a['cs']==(expected or n)
        and r['prefix_max_action_err']<=1e-6 and (mode is None or a['mode'].endswith(mode))
        and not r.get('stop_reason') and 'crash_step' not in r)
    if expected is None:
        ok=ok and any(e['event']=='v4_target_recovered' and e['control_step']==n for e in r['candidate_events'])
    res[tag]={'source':d,'matches_reference_output':ok,
        'interpretation':'unresolved_parent_divergence' if mode is None else ('local_restoration_replayed' if expected is None else 'new_action_only'),
        'first_divergence':r['first_divergence_step'],'last':a,'events':r['candidate_events']}
    print(tag,res[tag]['interpretation'],a['cs'],a['mode'],ok)
(out/'evidence.json').write_text(json.dumps(res,ensure_ascii=False,indent=2))
if not all(r['matches_reference_output'] for r in res.values()):raise SystemExit('Replay output changed. Inspect data before drawing conclusions.')

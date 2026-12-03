#!/usr/bin/env bash
set -u
PDIR="/data1/wangtao/lerobot_training/endovascular/diagnostics/practical_long_range_navigation_v3"
source /data1/wangtao/lerobot_training/endovascular/activate.sh >/dev/null 2>&1
python3 - "$PDIR" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
d=json.loads((p/'runs/D2_goal/progress.json').read_text())
r=d['records'][-1] if d.get('records') else {}
ds=r.get('branch',{}).get('distances_mm',{})
line=f"{d['step']:4d} arc={r.get('arc_mm',0):7.3f} gd={r.get('goal_distance_mm',0):6.2f} lat={r.get('lateral_mm',0):4.2f} xw={r.get('material_mm',0):6.2f} xc={r.get('cath_material_mm',0):6.2f} {r.get('mode','')[:26]} b137={ds.get('b137',-1):5.2f} b85={ds.get('b85',-1):5.2f} stop={d.get('stop_reason')}"
try:
    w=(p/'analysis/prefix_watch.log').read_text().strip().splitlines()
    div=[x for x in w if 'first_divergence' in x]
    line += " | " + (div[-1].split('] ')[-1] if div else "no-watch")
except Exception as e:
    line += " | watch?"
print(line)
PY

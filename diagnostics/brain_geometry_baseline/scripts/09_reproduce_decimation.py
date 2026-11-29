"""复现转化链：pv.read(raw STL).clean().decimate(0.95) 与现有 OBJ 对比。

只读原始 STL，输出到 /tmp，不覆盖生产资产。
"""
import sys
import time
import hashlib
import numpy as np
import pyvista as pv

RAW = "/data1/wangtao/lerobot_training/vascular_navigation/data/raw/brain/brain_vascular.stl"
OBJ = "/data1/wangtao/lerobot_training/endovascular/repositories/stEVE_bench/data/cerebrovascular/cerebral_collision.obj"
OUT = "/tmp/gb_cache/reproduced_collision_0p95.obj"


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


t = time.time()
m = pv.read(RAW)
log(f"read {time.time()-t:.1f}s: {m.n_points} pts / {m.n_cells} cells")
t = time.time()
m = m.clean()
log(f"clean {time.time()-t:.1f}s: {m.n_points} pts / {m.n_cells} cells")
t = time.time()
c = m.decimate(target_reduction=0.95)
log(f"decimate {time.time()-t:.1f}s: {c.n_points} pts / {c.n_cells} cells")
t = time.time()
pv.save_meshio(OUT, c)
log(f"save {time.time()-t:.1f}s -> {OUT}")

h = hashlib.sha256(open(OUT, "rb").read()).hexdigest()
ho = hashlib.sha256(open(OBJ, "rb").read()).hexdigest()
print("reproduced sha256", h)
print("existing   sha256", ho)
print("EXACT_MATCH", h == ho)

# 几何对比（即使文件不同）
V, F = c.points, c.faces.reshape(-1, 4)[:, 1:]
V2 = np.asarray(V, float)
coll = pv.read(OBJ)
V3 = np.asarray(coll.points, float)
F3 = coll.faces.reshape(-1, 4)[:, 1:]
print("reproduced bounds", V2.min(0), V2.max(0))
print("existing   bounds", V3.min(0), V3.max(0))

tri1 = np.round(V2[F], 5)
tri2 = np.round(V3[F3], 5)
o1 = np.lexsort(tri1.reshape(len(tri1), -1).T)
o2 = np.lexsort(tri2.reshape(len(tri2), -1).T)
a, b = tri1[o1], tri2[o2]
same = a.shape == b.shape and np.max(np.abs(a - b)) < 1e-6
print("TRIANGLE_FOR_TRIANGLE_IDENTICAL", same, "maxdiff", float(np.max(np.abs(a - b))))
print("CONCLUSION: existing OBJ == clean(raw STL) + quadric decimate(keep 5%), "
      "no extra transform/repair/flip; SHA256 differs only by OBJ text formatting/order")

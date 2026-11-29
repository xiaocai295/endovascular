import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, "/data1/wangtao/lerobot_training/endovascular/diagnostics/branch37_scripted_feasibility")

import diag_lib as L
import scene_aorta
from controller_aorta import PathFollow
from eve.visualisation import SofaPygame

OUT = os.path.join(HERE, "preview_frames")
os.makedirs(OUT, exist_ok=True)

path = np.load(os.path.join(HERE, "aorta_path.npy"))
ctrl = PathFollow(path, v_w=10.0, lag_mm=40.0)
inter = scene_aorta.make_scene(os.path.join(HERE, "aorta_path.npy"), seed=0, visual=True)
inter.devices[0].color = (1.0, 0.5, 0.0)
inter.devices[1].color = (0.3, 0.55, 1.0)
vis = SofaPygame(inter, display_size=(600, 860))
inter.reset(0, 0)
inter.reset_devices()
vis.reset(0)

ogls = []


def walk(n):
    for o in n.objects:
        if "OglModel" in o.getClassName():
            ogls.append(o)
    for c in n.children:
        walk(c)


walk(inter.simulation.root)
for o in ogls:
    if o.getName() != "Visual":
        o.isEnabled = False

cam = inter.simulation.camera
look = np.asarray(cam.lookAt.value, float)
pos = np.asarray(cam.position.value, float)
view = look - pos
view = view / max(np.linalg.norm(view), 1e-9)
DIST = 75.0

st = L.read_state(inter, with_internals=False)
tip, _, _, _ = L.tip_frame(st["dof"])
goal = path[-1]
frames = 0
for step in range(40):
    act, tag = ctrl.act(tip, st["ins"])
    inter.step(act)
    st = L.read_state(inter, with_internals=False)
    tip, _, _, _ = L.tip_frame(st["dof"])
    cam.lookAt.value = tip.tolist()
    cam.position.value = (tip - view * DIST).tolist()
    cam.distance.value = DIST
    cam.zNear.value = 1.0
    cam.zFar.value = 400.0
    img = vis.render()
    bgr = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    d = float(np.linalg.norm(tip - goal))
    cv2.putText(bgr, "aorta  step %d  tip->tgt %.1fmm" % (step, d),
                (12, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1, cv2.LINE_AA)

    cv2.imwrite(os.path.join(OUT, "frame_%04d.png" % step), bgr)
    frames += 1
    if step % 5 == 0:
        print("step", step, "ins", np.round(st["ins"], 1), "dist %.1f" % d, flush=True)

print("frames", frames)

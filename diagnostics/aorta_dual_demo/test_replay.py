import os,sys
import numpy as np, cv2
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import scene_aorta
from eve.visualisation import SofaPygame
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
inter.devices[0].color=(1.0,0.5,0.0); inter.devices[1].color=(0.3,0.55,1.0)
vis=SofaPygame(inter,display_size=(600,860))
inter.reset(0,0); inter.reset_devices(); vis.reset(0)
# 隐藏血管，保留器械
ogls=[]
def walk(n):
    for o in n.objects:
        if 'OglModel' in o.getClassName(): ogls.append(o)
    for c in n.children: walk(c)
walk(inter.simulation.root)
hid=0
for o in ogls:
    if o.getName()!='Visual':
        o.isEnabled=False; hid+=1
print('hidden',hid,'of',len(ogls))
z=np.load(os.path.join(HERE,'run_full/full.npz')); dof=z['dof'][-1]
sim=inter.simulation
sim._instruments_combined.DOFs.position.value=dof[::-1].tolist()
try: sim._instruments_combined.DOFs.velocity.value=[[0.0]*len(dof[0])]*len(dof)
except Exception as e: print('vel',e)
img=vis.render()
print('frame',img.shape,img.mean())
cv2.imwrite(os.path.join(HERE,'replay_test.png'),cv2.cvtColor(img,cv2.COLOR_RGB2BGR))

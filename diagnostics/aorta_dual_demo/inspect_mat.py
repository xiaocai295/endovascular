import os,sys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import scene_aorta
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
root=inter.simulation.root; mats=[]
def walk(n):
    for o in n.objects:
        if o.getClassName()=='Material': mats.append((n.getName(),o))
    for c in n.children: walk(c)
walk(root)
print('N materials',len(mats))
for nm,o in mats[:4]:
    print('node',nm,[ (f.getName(), f.value) for f in o.getDataFields() if f.getName() in ('diffuse','alpha','useAlpha','emissive')])

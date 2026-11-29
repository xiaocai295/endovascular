import os,sys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import scene_aorta
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
root=inter.simulation.root; found=[]
def walk(n):
    for o in n.objects:
        if 'OglModel' in o.getClassName(): found.append(o)
    for c in n.children: walk(c)
walk(root)
for o in found:
    if o.getName()!='Visu': continue
    print('data',[f.getName() for f in o.getDataFields()])
    print('links',[l.getName() for l in o.getLinks()])
    m=o.getLink('material')
    print('material obj',m, type(m))
    if m is not None:
        print('mat data',[f.getName() for f in m.getDataFields()])
        for f in m.getDataFields():
            if f.getName() in ('useAlpha','alpha','diffuse'):
                print(f.getName(),f.value)

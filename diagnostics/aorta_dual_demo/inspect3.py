import os,sys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import scene_aorta
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
root=inter.simulation.root
found=[]
def walk(n):
    for o in n.objects:
        if 'OglModel' in o.getClassName():
            found.append(o)
    for c in n.children: walk(c)
walk(root)
print('N ogl',len(found))
for o in found:
    nm=o.getName()
    if nm not in ('Visu','Visual'): continue
    fields=o.getDataFields()
    print('NAME',nm,'fields',[f for f in fields if 'color' in f.lower() or 'alpha' in f.lower() or 'material' in f.lower() or 'visible' in f.lower()])
    for f in fields:
        if f in ('color','useAlpha','alpha','material','enable','visible'):
            try: print('  ',f,o.findData(f).value if hasattr(o.findData(f),'value') else o.findData(f))
            except Exception as e: print('  ',f,'ERR',e)

import os,sys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import scene_aorta
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
root=inter.simulation.root
for o in root.objects:
    if 'OglModel' in o.getClassName():
        print('OBJ',o.getName(),'class',o.getClassName())
        print(' attrs',[a for a in dir(o) if 'color' in a.lower() or 'alpha' in a.lower() or 'material' in a.lower() or 'visible' in a.lower()])
        for f in ['color','useAlpha','alpha','material','enable']:
            try:
                d=o.findData(f); print('  data',f,'->',d)
            except Exception as e: print('  data',f,'err',e)
        break

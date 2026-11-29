import os, sys
import numpy as np
HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import scene_aorta
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
root=inter.simulation.root
def walk(n,d=0):
    for o in n.objects:
        tn=o.getClassName()
        if 'OglModel' in tn or 'Visual' in tn or 'Material' in tn:
            nm=o.getName()
            extra=''
            if 'OglModel' in tn:
                try: extra=' color=%s alpha=%s useAlpha=%s'%(o.material.color.value, o.material.alpha.value, o.material.useAlpha.value)
                except Exception as e: extra=' mat?'
            print('  '*d+tn+' '+nm+extra)
    for c in n.children:
        walk(c,d+1)
walk(root)

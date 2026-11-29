import os,sys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import scene_aorta
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
root=inter.simulation.root
def walk(n,pre=''):
    for c in n.children:
        nm=c.getName()
        if any(k in nm for k in ('Visu','micro','vessel','Wire','wire','cath','Catheter','guide')):
            print('NODE',pre+nm,'objs',[o.getName()+':'+o.getClassName() for o in c.objects])
        walk(c,pre+nm+'/')
walk(root)

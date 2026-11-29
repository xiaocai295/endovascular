import os,sys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import numpy as np, scene_aorta
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
sim=inter.simulation
pos=sim._instruments_combined.DOFs.position.value
z=np.load(os.path.join(HERE,'run_full/full.npz'))['dof']
print('scene dofs',len(pos),'rec',z.shape)
print('ins scene',sim.inserted_lengths,'rec',np.load(os.path.join(HERE,'run_full/full.npz'))['ins'][-1])

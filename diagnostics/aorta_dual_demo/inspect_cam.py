import os,sys; HERE=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,HERE)
import scene_aorta
inter=scene_aorta.make_scene(os.path.join(HERE,'aorta_path.npy'),seed=0,visual=True)
cam=inter.simulation.camera
print('fields',[f.getName() for f in cam.getDataFields()])
for f in cam.getDataFields():
    if f.getName() in ('position','orientation','fieldOfView','zNear','zFar','widthViewport','heightViewport','minDistance','maxDistance'):
        print(f.getName(),f.value)

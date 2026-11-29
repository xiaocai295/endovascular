import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scene_aorta
from eve.visualisation import SofaPygame

inter = scene_aorta.make_scene(os.path.join(HERE, "aorta_path.npy"), seed=0, visual=True)
inter.devices[0].color = (1.0, 0.5, 0.0)
inter.devices[1].color = (0.3, 0.55, 1.0)


vis = SofaPygame(inter, display_size=(600, 860))
inter.reset(0, 0)
inter.reset_devices()
vis.reset(0)
img = vis.render()
print("frame", img.shape, img.mean())
cv2.imwrite(os.path.join(HERE, "smoke_visual.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
print("saved")

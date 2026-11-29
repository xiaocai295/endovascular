# pylint: disable=no-member

from time import perf_counter
import argparse
import numpy as np
import pygame

from eve_bench import DualDeviceNav, MechanicalThrombectomy
from eve.visualisation import SofaPygame
from eve.util.userinput.instrumentaction import KeyboardTwoDevice
from eve.util.userinput.visumanipulator import VisuManipulator
from eve.intervention.vesseltree import at_tree_end

parser = argparse.ArgumentParser()
parser.add_argument("--path-file", default=None, help="Optional LTTO/centerline .npy path for MT validation")
args = parser.parse_args()

intervention = (
    MechanicalThrombectomy(reference_path_file=args.path_file)
    if args.path_file
    else DualDeviceNav()
)
visu = SofaPygame(intervention)

instrumentaction = KeyboardTwoDevice()
visumanipulator = VisuManipulator(visu)

n_steps = 0
r_cum = 0.0

intervention.reset()
visu.reset()

while True:
    start = perf_counter()

    pygame.event.get()
    keys_pressed = pygame.key.get_pressed()
    action = instrumentaction.get_action()
    visumanipulator.step()
    intervention.step(action=action)
    image = visu.render()
    # plt.imshow(image)
    # plt.show()
    n_steps += 1

    if hasattr(intervention.target, "path_s"):
        tip = intervention.fluoroscopy.device_trackings3d[0][0]
        arc = float(
            intervention.target.path_s[int(intervention.target.closest_index(tip))]
            / intervention.target.path_s[-1]
        )
        distance = float(np.linalg.norm(tip - intervention.target.coordinates3d))
        open_end = at_tree_end(intervention.simulation.dof_positions[0], intervention.vessel_tree)
        print(f"{n_steps=} {arc=:.3f} {distance=:.2f} {open_end=}")
    else:
        print(f"{n_steps=}")

    if keys_pressed[pygame.K_RETURN]:
        intervention.reset()
        intervention.reset_devices()
        visu.reset()
        n_steps = 0

    print(f"FPS: {1/(perf_counter()-start)}")

    if keys_pressed[pygame.K_ESCAPE]:
        break
intervention.close()
visu.close()

from abc import ABC, abstractmethod
from copy import deepcopy
from typing import Any, Dict, Optional
import numpy as np

from ...util import EveObject
from ..fluoroscopy import Fluoroscopy


class Target(EveObject, ABC):
    # Needs to be set by implementing classes in step() or reset().
    # Coordinates are in the tracking coordinate space
    coordinates3d: np.ndarray
    coordinates2d: np.ndarray
    reached: bool
    threshold: float
    fluoroscopy: Fluoroscopy
    # False = legacy behavior: distal-most DOF of the combined instrument.
    # True = guidewire tip (device_trackings3d[0][0]).
    use_wire_tip: bool = False

    @abstractmethod
    def reset(self, episode_nr: int = 0, seed: Optional[int] = None) -> None:
        ...

    def step(self) -> None:
        if self.use_wire_tip:
            position = self.fluoroscopy.device_trackings3d[0][0]
        else:
            position = self.fluoroscopy.tracking3d[0]
        position_to_target = self.coordinates3d - position

        self.reached = (
            True if np.linalg.norm(position_to_target) < self.threshold else False
        )

    def get_reset_state(self) -> Dict[str, Any]:
        state = {
            "coordinates3d": self.coordinates3d,
            "coordinates2d": self.coordinates2d,
            "reached": self.reached,
            "threshold": self.threshold,
        }
        return deepcopy(state)

    def get_step_state(self) -> Dict[str, Any]:
        state = {
            "reached": self.reached,
        }
        return deepcopy(state)

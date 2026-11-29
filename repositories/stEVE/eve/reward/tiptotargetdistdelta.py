from typing import Optional
import logging
import numpy as np

from .reward import Reward
from ..intervention import Intervention
from ..interimtarget import InterimTarget


logger = logging.getLogger(__name__)


class TipToTargetDistDelta(Reward):
    def __init__(
        self,
        factor: float,
        intervention: Intervention,
        interim_target: Optional[InterimTarget],
        max_distance_step_mm: Optional[float] = None,
    ) -> None:
        self.factor = factor
        self.intervention = intervention
        self.interim_target = interim_target
        self.max_distance_step_mm = max_distance_step_mm
        self._last_dist = None
        self._last_target = None

    def step(self) -> None:
        tip = self.intervention.fluoroscopy.tracking3d[0]
        if self.interim_target.coordinates3d is not None:
            target = self.interim_target.coordinates3d
        else:
            target = self.intervention.target.coordinates3d

        dist = np.linalg.norm(tip - target)
        dist_delta = dist - self._last_dist
        target_changed = not np.all(target == self._last_target)

        invalid_reason = None
        if self.max_distance_step_mm is not None:
            if not np.all(np.isfinite(tip)) or not np.all(np.isfinite(target)):
                invalid_reason = "non_finite_geometry"
            elif not np.isfinite(dist_delta):
                invalid_reason = "non_finite_distance"
            elif not target_changed and abs(dist_delta) > self.max_distance_step_mm:
                invalid_reason = "distance_jump"

        if invalid_reason is not None:
            self.reward = 0.0
            self.intervention.simulation.simulation_error = True
            logger.warning(
                "R1 geometry_invalid reason=%s d_t=%.6f distance_delta=%.6f",
                invalid_reason,
                dist,
                dist_delta,
            )
        elif not target_changed:
            self.reward = -dist_delta * self.factor
        else:
            self.reward = 0.0

        if np.isfinite(dist):
            self._last_dist = dist
        if target_changed and np.all(np.isfinite(target)):
            self._last_target = target

    def reset(self, episode_nr: int = 0) -> None:
        self.reward = 0.0
        tip = self.intervention.fluoroscopy.tracking3d[0]
        target = self.intervention.target.coordinates3d
        dist = np.linalg.norm(tip - target)
        self._last_dist = dist
        self._last_target = target

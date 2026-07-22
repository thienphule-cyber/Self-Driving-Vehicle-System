import random
from typing import Dict, Any, Optional

from core.state import Pose
from core.config import GPS_NOISE_STDDEV, GPS_UPDATE_INTERVAL_STEPS

class Gps:
    def __init__(
        self,
        noise_stddev: float = GPS_NOISE_STDDEV,
        update_interval_steps: int = GPS_UPDATE_INTERVAL_STEPS,
    ) -> None:
        self.noise_stddev = noise_stddev
        self.update_interval_steps = update_interval_steps
        self._step_counter = 0
        self._latest_reading: Optional[Dict[str, float]] = None

    def read(self, true_pose: Pose) -> Optional[Dict[str, Any]]:
        self._step_counter += 1

        if self._step_counter < self.update_interval_steps:
            return None

        self._step_counter = 0

        noisy_x = true_pose.x + random.gauss(0, self.noise_stddev)
        noisy_y = true_pose.y + random.gauss(0, self.noise_stddev)

        self._latest_reading = {"x": noisy_x, "y": noisy_y}
        return self._latest_reading
    
    def get_latest_reading(self) -> Optional[Dict[str, float]]:
        """Returns the most recent reading produced, even if read() just
        returned None on this particular step."""
        return self._latest_reading
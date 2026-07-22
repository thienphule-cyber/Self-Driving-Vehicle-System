from typing import Dict, Any, Optional

from core.config import KALMAN_PROCESS_NOISE_VARIANCE, KALMAN_MEASUREMENT_NOISE_VARIANCE


class KalmanFilter2D:
    def __init__(
        self,
        initial_x: float = 0.0,
        initial_y: float = 0.0,
        process_noise_variance: float = KALMAN_PROCESS_NOISE_VARIANCE,
        measurement_noise_variance: float = KALMAN_MEASUREMENT_NOISE_VARIANCE,
    ) -> None:
        # State estimate: [x, y]
        self.x = initial_x
        self.y = initial_y

        # Covariance matrix (2x2), initialized with moderate uncertainty
        self.covariance = [[1.0, 0.0], [0.0, 1.0]]

        # Process noise added to the covariance every predict step
        self.q = process_noise_variance

        # Measurement noise assumed for GPS readings
        self.r = measurement_noise_variance

    def predict(self, dx: float, dy: float) -> None:
        self.x += dx
        self.y += dy

        self.covariance[0][0] += self.q
        self.covariance[1][1] += self.q

    def update(self, measured_x: float, measured_y: float) -> None:
        # Kalman gain per axis (diagonal covariance assumption keeps this
        # a simple scalar computation per axis instead of full 2x2 matrix
        # inversion).
        gain_x = self.covariance[0][0] / (self.covariance[0][0] + self.r)
        gain_y = self.covariance[1][1] / (self.covariance[1][1] + self.r)

        self.x += gain_x * (measured_x - self.x)
        self.y += gain_y * (measured_y - self.y)

        self.covariance[0][0] *= (1 - gain_x)
        self.covariance[1][1] *= (1 - gain_y)

    def get_estimate(self) -> Dict[str, float]:
        return {
            "x": self.x,
            "y": self.y,
            "covariance_x": self.covariance[0][0],
            "covariance_y": self.covariance[1][1],
        }
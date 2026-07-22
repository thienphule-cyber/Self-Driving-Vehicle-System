# test_kalman_filter.py
# Unit tests for the basic 2D Kalman Filter (core/localization/kalman_filter.py)
# fusing odometry-derived displacement (predict) with simulated GPS
# measurements (update).

import pytest

from core.localization.kalman_filter import KalmanFilter2D


class TestInitialState:
    def test_starts_at_given_initial_position(self):
        kf = KalmanFilter2D(initial_x=1.0, initial_y=2.0)

        estimate = kf.get_estimate()
        assert estimate["x"] == pytest.approx(1.0)
        assert estimate["y"] == pytest.approx(2.0)

    def test_initial_covariance_is_positive(self):
        kf = KalmanFilter2D(initial_x=0.0, initial_y=0.0)

        estimate = kf.get_estimate()
        assert estimate["covariance_x"] > 0
        assert estimate["covariance_y"] > 0


class TestPredict:
    def test_predict_moves_estimate_by_displacement(self):
        kf = KalmanFilter2D(initial_x=0.0, initial_y=0.0, process_noise_variance=0.0)

        kf.predict(dx=0.5, dy=0.3)

        estimate = kf.get_estimate()
        assert estimate["x"] == pytest.approx(0.5)
        assert estimate["y"] == pytest.approx(0.3)

    def test_predict_increases_covariance(self):
        kf = KalmanFilter2D(initial_x=0.0, initial_y=0.0, process_noise_variance=0.01)

        initial_estimate = kf.get_estimate()
        kf.predict(dx=0.1, dy=0.1)
        after_predict = kf.get_estimate()

        assert after_predict["covariance_x"] > initial_estimate["covariance_x"]
        assert after_predict["covariance_y"] > initial_estimate["covariance_y"]

    def test_multiple_predicts_accumulate_displacement(self):
        kf = KalmanFilter2D(initial_x=0.0, initial_y=0.0, process_noise_variance=0.0)

        for _ in range(5):
            kf.predict(dx=0.2, dy=0.0)

        estimate = kf.get_estimate()
        assert estimate["x"] == pytest.approx(1.0, abs=1e-9)


class TestUpdate:
    def test_update_pulls_estimate_toward_measurement(self):
        kf = KalmanFilter2D(
            initial_x=0.0, initial_y=0.0,
            process_noise_variance=0.01,
            measurement_noise_variance=0.1,
        )

        kf.predict(dx=0.0, dy=0.0)  # Grow covariance slightly first
        kf.update(measured_x=1.0, measured_y=1.0)

        estimate = kf.get_estimate()
        # Estimate should move toward the measurement but not necessarily
        # land exactly on it (depends on the Kalman gain).
        assert 0.0 < estimate["x"] <= 1.0
        assert 0.0 < estimate["y"] <= 1.0

    def test_update_decreases_covariance(self):
        kf = KalmanFilter2D(
            initial_x=0.0, initial_y=0.0,
            process_noise_variance=0.01,
            measurement_noise_variance=0.1,
        )

        kf.predict(dx=0.0, dy=0.0)
        before_update = kf.get_estimate()
        kf.update(measured_x=0.0, measured_y=0.0)
        after_update = kf.get_estimate()

        assert after_update["covariance_x"] < before_update["covariance_x"]
        assert after_update["covariance_y"] < before_update["covariance_y"]

    def test_repeated_updates_converge_toward_measurement(self):
        kf = KalmanFilter2D(
            initial_x=0.0, initial_y=0.0,
            process_noise_variance=0.001,
            measurement_noise_variance=0.1,
        )

        for _ in range(50):
            kf.predict(dx=0.0, dy=0.0)
            kf.update(measured_x=5.0, measured_y=5.0)

        estimate = kf.get_estimate()
        assert estimate["x"] == pytest.approx(5.0, abs=0.1)
        assert estimate["y"] == pytest.approx(5.0, abs=0.1)


class TestPredictUpdateCycle:
    def test_low_measurement_noise_trusts_gps_more(self):
        # With very low measurement noise (highly trusted GPS), the
        # estimate should snap close to the measurement quickly.
        kf = KalmanFilter2D(
            initial_x=0.0, initial_y=0.0,
            process_noise_variance=0.01,
            measurement_noise_variance=0.001,
        )

        kf.predict(dx=0.1, dy=0.0)
        kf.update(measured_x=10.0, measured_y=0.0)

        estimate = kf.get_estimate()
        # High trust in GPS means the estimate should move substantially
        # toward 10.0, not stay near the predicted 0.1.
        assert estimate["x"] > 5.0

    def test_high_measurement_noise_trusts_prediction_more(self):
        # With very high measurement noise (untrusted GPS), the estimate
        # should barely move toward the measurement.
        kf = KalmanFilter2D(
            initial_x=0.0, initial_y=0.0,
            process_noise_variance=0.001,
            measurement_noise_variance=1000.0,
        )

        kf.predict(dx=0.1, dy=0.0)
        kf.update(measured_x=10.0, measured_y=0.0)

        estimate = kf.get_estimate()
        # Low trust in GPS means the estimate should stay close to the
        # predicted value (0.1), not jump toward 10.0.
        assert estimate["x"] < 1.0
# test_gps.py
# Unit tests for the simulated GPS sensor (core/localization/gps.py).
# Verifies the update-rate throttling behavior and noise application.

import random
import pytest

from core.localization.gps import Gps
from core.state import Pose


class TestUpdateRateThrottling:
    def test_returns_none_before_update_interval_reached(self):
        gps = Gps(noise_stddev=0.0, update_interval_steps=5)
        true_pose = Pose(x=1.0, y=1.0, theta=0.0)

        for _ in range(4):
            result = gps.read(true_pose)
            assert result is None

    def test_returns_reading_on_update_interval(self):
        gps = Gps(noise_stddev=0.0, update_interval_steps=5)
        true_pose = Pose(x=1.0, y=1.0, theta=0.0)

        result = None
        for _ in range(5):
            result = gps.read(true_pose)

        assert result is not None
        assert result["x"] == pytest.approx(1.0)
        assert result["y"] == pytest.approx(1.0)

    def test_counter_resets_after_producing_a_reading(self):
        gps = Gps(noise_stddev=0.0, update_interval_steps=3)
        true_pose = Pose(x=2.0, y=0.0, theta=0.0)

        # First reading at step 3
        readings = [gps.read(true_pose) for _ in range(3)]
        assert readings[-1] is not None

        # None again until step 3 of the new cycle
        readings_after_reset = [gps.read(true_pose) for _ in range(2)]
        assert all(r is None for r in readings_after_reset)

        # Third call in the new cycle produces a reading again
        result = gps.read(true_pose)
        assert result is not None


class TestNoiseAndAccuracy:
    def test_zero_noise_matches_true_position_exactly(self):
        gps = Gps(noise_stddev=0.0, update_interval_steps=1)
        true_pose = Pose(x=3.5, y=-2.0, theta=0.0)

        result = gps.read(true_pose)

        assert result["x"] == pytest.approx(3.5)
        assert result["y"] == pytest.approx(-2.0)

    def test_noise_changes_reading_from_exact_value(self):
        random.seed(42)
        gps = Gps(noise_stddev=0.5, update_interval_steps=1)
        true_pose = Pose(x=0.0, y=0.0, theta=0.0)

        result = gps.read(true_pose)

        assert result["x"] != pytest.approx(0.0, abs=1e-9) or result["y"] != pytest.approx(0.0, abs=1e-9)


class TestLatestReading:
    def test_get_latest_reading_is_none_before_first_reading(self):
        gps = Gps(noise_stddev=0.0, update_interval_steps=5)

        assert gps.get_latest_reading() is None

    def test_get_latest_reading_persists_between_updates(self):
        gps = Gps(noise_stddev=0.0, update_interval_steps=3)
        true_pose = Pose(x=1.0, y=1.0, theta=0.0)

        for _ in range(3):
            gps.read(true_pose)  # Produces a reading on the 3rd call

        first_latest = gps.get_latest_reading()
        assert first_latest is not None

        # Calling read() again without reaching the interval should not
        # produce a new reading, but get_latest_reading() should still
        # return the previous one.
        gps.read(true_pose)
        second_latest = gps.get_latest_reading()

        assert second_latest == first_latest
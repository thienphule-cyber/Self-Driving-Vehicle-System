# test_simulation.py
# Unit tests for the top-level Simulation class (core/simulation.py).
# Verifies that step/get_state/set_control work correctly together,
# since this is the exact interface the API layer depends on.

import time
import pytest

from core.simulation import Simulation
from core.config import SIMULATION_TIMESTEP_SECONDS


@pytest.fixture
def simulation():
    return Simulation()


class TestGetState:
    def test_state_has_expected_top_level_keys(self, simulation):
        state = simulation.get_state()

        assert "pose" in state
        assert "velocity" in state
        assert "timestamp" in state
        assert "world" in state

    def test_pose_has_expected_fields(self, simulation):
        state = simulation.get_state()

        assert set(state["pose"].keys()) == {"x", "y", "theta"}

    def test_velocity_has_expected_fields(self, simulation):
        state = simulation.get_state()

        assert set(state["velocity"].keys()) == {"linear", "angular"}

    def test_world_has_bounds_and_obstacles(self, simulation):
        state = simulation.get_state()

        assert "bounds" in state["world"]
        assert "obstacles" in state["world"]
        assert isinstance(state["world"]["obstacles"], list)

    def test_initial_state_is_at_origin_with_zero_velocity(self, simulation):
        state = simulation.get_state()

        assert state["pose"]["x"] == 0.0
        assert state["pose"]["y"] == 0.0
        assert state["velocity"]["linear"] == 0.0
        assert state["velocity"]["angular"] == 0.0


class TestSetControl:
    def test_set_control_updates_velocity_in_state(self, simulation):
        simulation.set_control(linear=0.5, angular=0.2)
        state = simulation.get_state()

        assert state["velocity"]["linear"] == 0.5
        assert state["velocity"]["angular"] == 0.2


class TestStep:
    def test_step_advances_pose_when_moving_forward(self, simulation):
        simulation.set_control(linear=1.0, angular=0.0)
        simulation.step(dt=1.0)

        state = simulation.get_state()
        assert state["pose"]["x"] == pytest.approx(1.0)

    def test_step_does_not_change_pose_with_zero_control(self, simulation):
        simulation.step(dt=1.0)

        state = simulation.get_state()
        assert state["pose"]["x"] == 0.0
        assert state["pose"]["y"] == 0.0

    def test_multiple_steps_accumulate_motion(self, simulation):
        simulation.set_control(linear=1.0, angular=0.0)

        for _ in range(5):
            simulation.step(dt=SIMULATION_TIMESTEP_SECONDS)

        state = simulation.get_state()
        expected_x = 1.0 * SIMULATION_TIMESTEP_SECONDS * 5
        assert state["pose"]["x"] == pytest.approx(expected_x)


class TestTimestamp:
    def test_timestamp_increases_over_time(self, simulation):
        state_1 = simulation.get_state()
        time.sleep(0.05)
        state_2 = simulation.get_state()

        assert state_2["timestamp"] > state_1["timestamp"]
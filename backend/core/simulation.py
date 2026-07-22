# simulation.py
# Owns the main simulation update loop and ties together the vehicle model,
# the world, the virtual sensors, the localization pipeline, dynamic
# obstacles, and trajectory-following/avoidance control. This is the
# primary entry point used by the API layer (see api/routes.py and
# api/server.py).
#
# Thread-safety note: `step()` is called repeatedly from a background
# thread (see api/server.py:run_simulation_loop), while `get_state()`,
# `set_control()`, and the autonomous-drive start/stop methods are called
# from Flask request-handling threads. A lock is used to avoid
# reading/writing state mid-update.

import threading
import time
from typing import List, Tuple, Optional
import math

from core.vehicle import DifferentialDriveVehicle
from core.world import World
from core.state import SimulationState, Pose
from core.sensors.lidar import Lidar
from core.sensors.encoder import Encoder
from core.sensors.imu import Imu
from core.localization.odometry import Odometry
from core.localization.gps import Gps
from core.localization.kalman_filter import KalmanFilter2D
from core.planning.grid_map import GridMap
from core.control.pure_pursuit import PurePursuit
from core.avoidance.dynamic_obstacles import DynamicObstacleManager
from core.avoidance.potential_field import compute_adjusted_control
from core.mapping.occupancy_grid import OccupancyGrid
from core.mapping.scan_matching import match_scan_to_map, should_apply_correction
from core.config import SCAN_MATCH_INTERVAL_STEPS
from core.analytics.metrics_recorder import MetricsRecorder


class Simulation:
    """
    Top-level simulation object. Exposes a small, stable interface
    (`step`, `get_state`, `set_control`, plus Stage 4's autonomous-drive
    methods) that the API layer depends on.
    """

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.vehicle = DifferentialDriveVehicle()
        self.world = World()
        self.grid_map = GridMap(self.world)

        # Stage 1: virtual sensors
        self.lidar = Lidar()
        self.encoder = Encoder()
        self.imu = Imu()
        self._latest_sensor_data = {"lidar": None, "encoder": None, "imu": None}

        # Stage 2: localization
        self.odometry = Odometry(initial_pose=Pose(x=0.0, y=0.0, theta=0.0))
        self.gps = Gps()
        self.kalman_filter = KalmanFilter2D(initial_x=0.0, initial_y=0.0)
        self._latest_gps_reading = None
        self._latest_localization_data = {
            "ground_truth": None, "odometry": None, "gps": None, "estimate": None,
        }

        # Stage 4: dynamic obstacles (always active, regardless of drive mode)
        self.dynamic_obstacles = DynamicObstacleManager()

        # Stage 4: drive mode ("manual" or "autonomous")
        self._mode = "manual"
        self._pure_pursuit: Optional[PurePursuit] = None
        self._autonomous_path: List[Tuple[float, float]] = []

        self._start_time = time.time()

        # Stage 5a: occupancy grid mapping, built from LiDAR + ground-truth
        # pose. Uses the same world bounds as the static World, but starts
        # with zero knowledge of what's inside them.
        self.occupancy_grid = OccupancyGrid(self.world.bounds)

        # Stage 5b (stretch goal): a SEPARATE, independent SLAM pipeline.
        # slam_pose starts identical to the vehicle's true starting pose
        # (a real robot would typically start at a known origin too), but
        # is NEVER given access to ground truth afterward - it is
        # propagated purely from odometry and corrected purely by scan
        # matching against slam_occupancy_grid, which is itself built
        # only from slam_pose (not ground truth). This closes the loop:
        # map and pose estimate refine each other independently of the
        # Stage 2 localization pipeline and independently of Stage 5a's
        # ground-truth-based map.
        self.slam_pose = Pose(x=0.0, y=0.0, theta=0.0)
        self.slam_occupancy_grid = OccupancyGrid(self.world.bounds)
        self._slam_step_counter = 0
        self._latest_slam_match_score = 0.0

        # Stage 7: live-session metrics, tracked for the entire lifetime
        # of this Simulation instance (a live web session), separate from
        # batch_runner.py's per-trial MetricsRecorder instances.
        self.metrics_recorder = MetricsRecorder()

    def step(self, dt: float) -> None:
        """
        Advances the simulation by one fixed timestep. In "manual" mode,
        the vehicle uses whatever control was last set via set_control().
        In "autonomous" mode, the control command is instead computed each
        step from Pure Pursuit (path following) adjusted by the Potential
        Field local avoidance layer (reacting to dynamic obstacles).
        """
        with self._lock:
            # --- Dynamic obstacles always update, in both modes ---
            self.dynamic_obstacles.update(dt)

            # --- Determine control command for this step ---
            if self._mode == "autonomous" and self._pure_pursuit is not None:
                self._apply_autonomous_control()

            # --- Ground truth vehicle motion ---
            self.vehicle.update(dt)

            # --- Sensors (Stage 1) ---
            self._latest_sensor_data = {
                "lidar": self.lidar.scan(self.vehicle.pose, self.world),
                "encoder": self.encoder.read(self.vehicle.velocity),
                "imu": self.imu.read(self.vehicle.velocity, dt),
            }

            # --- Mapping (Stage 5a): update the occupancy grid using the
            # LiDAR scan just taken, at the vehicle's TRUE pose (ground
            # truth, not the Stage 2 estimate) - this stage assumes
            # localization is solved, focusing purely on map-building.
            self.occupancy_grid.update_from_scan(self.vehicle.pose, self._latest_sensor_data["lidar"])

            # --- Localization (Stage 2) ---
            previous_odometry_pose = Pose(
                x=self.odometry.pose.x, y=self.odometry.pose.y, theta=self.odometry.pose.theta,
            )
            odometry_pose = self.odometry.update(self._latest_sensor_data["encoder"], dt)

            dx = odometry_pose.x - previous_odometry_pose.x
            dy = odometry_pose.y - previous_odometry_pose.y
            self.kalman_filter.predict(dx, dy)

            gps_reading = self.gps.read(self.vehicle.pose)
            if gps_reading is not None:
                self._latest_gps_reading = gps_reading
                self.kalman_filter.update(gps_reading["x"], gps_reading["y"])

            estimate = self.kalman_filter.get_estimate()
            self._latest_localization_data = {
                "ground_truth": {"x": self.vehicle.pose.x, "y": self.vehicle.pose.y, "theta": self.vehicle.pose.theta},
                "odometry": odometry_pose.to_dict(),
                "gps": self._latest_gps_reading,
                "estimate": {
                    "x": estimate["x"], "y": estimate["y"], "theta": odometry_pose.theta,
                    "covariance_x": estimate["covariance_x"], "covariance_y": estimate["covariance_y"],
                },
            }

            # --- SLAM (Stage 5b): propagate slam_pose from the same
            # odometry increment used for the Kalman filter's predict
            # step (dx, dy), plus the odometry's heading change - this is
            # dead-reckoning, exactly like Stage 2, but tracked completely
            # independently from the Stage 2 estimate above.
            dtheta = odometry_pose.theta - previous_odometry_pose.theta
            # Re-normalize in case of wraparound (mirrors Odometry's own
            # normalization, applied here since we're differencing thetas)
            dtheta = math.atan2(math.sin(dtheta), math.cos(dtheta))

            self.slam_pose.x += dx
            self.slam_pose.y += dy
            self.slam_pose.theta += dtheta
            self.slam_pose.theta = math.atan2(math.sin(self.slam_pose.theta), math.cos(self.slam_pose.theta))

            self._slam_step_counter += 1
            if self._slam_step_counter >= SCAN_MATCH_INTERVAL_STEPS:
                self._slam_step_counter = 0

                corrected_pose, corrected_score, baseline_score = match_scan_to_map(
                    self.slam_pose, self._latest_sensor_data["lidar"], self.slam_occupancy_grid,
                )

                if should_apply_correction(baseline_score, corrected_score):
                    self.slam_pose = corrected_pose

                self._latest_slam_match_score = corrected_score

            # The map is built using slam_pose (our own belief), NEVER
            # ground truth - this is what makes it genuine SLAM rather
            # than a second copy of Stage 5a's mapping.
            self.slam_occupancy_grid.update_from_scan(self.slam_pose, self._latest_sensor_data["lidar"])

            # --- Analytics (Stage 7): update live-session metrics using
            # data already computed above this step - no new sensing or
            # computation, just aggregation.
            all_obstacles = self.world.to_dict()["obstacles"] + self.dynamic_obstacles.to_dict()
            localization_drift = None
            if self._latest_localization_data.get("ground_truth") and self._latest_localization_data.get("estimate"):
                gt = self._latest_localization_data["ground_truth"]
                est = self._latest_localization_data["estimate"]
                localization_drift = ((gt["x"] - est["x"]) ** 2 + (gt["y"] - est["y"]) ** 2) ** 0.5

            slam_drift = ((self.vehicle.pose.x - self.slam_pose.x) ** 2 + (self.vehicle.pose.y - self.slam_pose.y) ** 2) ** 0.5

            self.metrics_recorder.update(
                self.vehicle.pose, dt, all_obstacles,
                localization_drift=localization_drift, slam_drift=slam_drift,
            )

    def _apply_autonomous_control(self) -> None:
        """
        Computes the control command for this step while in autonomous
        mode: Pure Pursuit proposes a heading toward the path, then
        Potential Field adjusts it based on nearby dynamic obstacles.
        Automatically stops (returns to manual, zero velocity) once the
        path is finished.
        """
        if self._pure_pursuit.is_finished(self.vehicle.pose):
            self.vehicle.set_control(0.0, 0.0)
            self._mode = "manual"
            self._pure_pursuit = None
            return

        proposed_linear, proposed_angular = self._pure_pursuit.compute_control(self.vehicle.pose)

        obstacle_positions = self.dynamic_obstacles.get_positions()
        adjusted_linear, adjusted_angular = compute_adjusted_control(
            self.vehicle.pose, proposed_linear, proposed_angular, obstacle_positions,
        )

        self.vehicle.set_control(adjusted_linear, adjusted_angular)

    def start_autonomous_drive(self, path: List[Tuple[float, float]]) -> bool:
        """
        Switches the simulation into autonomous mode, following the given
        path (typically the output of a Stage 3 planner). Returns False
        (and does not switch modes) if the path is empty.
        """
        with self._lock:
            if not path:
                return False

            self._autonomous_path = path
            self._pure_pursuit = PurePursuit(path)
            self._mode = "autonomous"
            return True

    def stop_autonomous_drive(self) -> None:
        """Switches back to manual mode and stops the vehicle immediately."""
        with self._lock:
            self._mode = "manual"
            self._pure_pursuit = None
            self.vehicle.set_control(0.0, 0.0)

    def set_control(self, linear: float, angular: float) -> None:
        """
        Applies a manual control command. Has no effect while in
        autonomous mode - the frontend should call stop_autonomous_drive()
        first to regain manual control (mirrors how a real AV disengages
        autopilot before accepting manual steering input).
        """
        with self._lock:
            if self._mode == "autonomous":
                return
            self.vehicle.set_control(linear, angular)

    def get_state(self) -> dict:
        """
        Returns a snapshot of the current simulation state as a plain dict,
        ready to be serialized to JSON by the API layer.
        """
        with self._lock:
            state = SimulationState(
                pose=self.vehicle.pose,
                velocity=self.vehicle.velocity,
                timestamp=time.time() - self._start_time,
                world=self.world.to_dict(),
                sensors=self._latest_sensor_data,
                localization=self._latest_localization_data,
                autonomous={
                    "mode": self._mode,
                    "path": [{"x": x, "y": y} for x, y in self._autonomous_path],
                    "dynamic_obstacles": self.dynamic_obstacles.to_dict(),
                },
                mapping=self.occupancy_grid.to_dict(),
                slam={
                    "pose_estimate": self.slam_pose.to_dict(),
                    "match_score": self._latest_slam_match_score,
                    "map": self.slam_occupancy_grid.to_dict(),
                },
            )
            return state.to_dict()

    def get_world(self) -> World:
        return self.world

    def get_grid_map(self) -> GridMap:
        return self.grid_map
    
    def get_metrics(self) -> dict:
        """Returns the current live-session metrics summary (Stage 7)."""
        with self._lock:
            return self.metrics_recorder.get_summary()

    def reset_metrics(self) -> None:
        """Resets live-session metrics tracking, e.g. when the user wants
        to start measuring a fresh run without restarting the whole
        simulation."""
        with self._lock:
            self.metrics_recorder.reset()
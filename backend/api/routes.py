# routes.py
# Defines the HTTP API endpoints exposed to the frontend.
# Responsible only for request/response handling and validation -
# all simulation logic lives in core/simulation.py, planning logic lives
# in core/planning/, autonomous-drive control logic lives in core/control/
# and core/avoidance/, and synthetic object detection lives in
# core/perception/.

from flask import Flask, jsonify, request

from core.simulation import Simulation
from core.planning import dijkstra, a_star, rrt
from core.planning.metrics import compare_results
from core.perception.object_detection import detect_obstacles


VALID_ALGORITHMS = {"dijkstra", "a_star", "rrt", "all"}


def register_routes(app: Flask, simulation: Simulation) -> None:
    """
    Registers all API routes on the given Flask app, binding them to the
    shared Simulation instance.
    """

    @app.route("/api/health", methods=["GET"])
    def health_check():
        """Simple endpoint used by the frontend to check backend connectivity."""
        return jsonify({"status": "ok"}), 200

    @app.route("/api/state", methods=["GET"])
    def get_state():
        """
        Returns the current simulation state.
        Expected shape (must match frontend api-client.js expectations):
        {
            "pose": {"x": float, "y": float, "theta": float},
            "velocity": {"linear": float, "angular": float},
            "timestamp": float,
            "world": {"obstacles": [...], "bounds": {...}},
            "sensors": {
                "lidar": {"num_rays": int, "max_range": float, "angles": [...], "distances": [...]},
                "encoder": {"left_wheel_velocity": float, "right_wheel_velocity": float},
                "imu": {"angular_velocity": float, "linear_acceleration": float}
            },
            "localization": {
                "ground_truth": {"x": float, "y": float, "theta": float},
                "odometry": {"x": float, "y": float, "theta": float},
                "gps": {"x": float, "y": float} | None,
                "estimate": {
                    "x": float, "y": float, "theta": float,
                    "covariance_x": float, "covariance_y": float
                }
            },
            "autonomous": {
                "mode": "manual" | "autonomous",
                "path": [{"x": float, "y": float}, ...],
                "dynamic_obstacles": [{"x": float, "y": float, "radius": float, "extrusion_height": float}, ...]
            },
            "mapping": {
                "cell_size": float,
                "bounds": {...},
                "cells": [{"x": float, "y": float, "state": "free" | "occupied"}, ...]
            },
            "slam": {
                "pose_estimate": {"x": float, "y": float, "theta": float},
                "match_score": float,
                "map": {"cell_size": float, "bounds": {...}, "cells": [...]}
            }
        }
        """
        state = simulation.get_state()
        return jsonify(state), 200

    @app.route("/api/control", methods=["POST"])
    def post_control():
        """
        Accepts a manual control command from the frontend and applies it
        to the vehicle model. Has no effect while the simulation is in
        autonomous mode - call POST /api/autonomous-drive/stop first to
        regain manual control.
        Expected request body:
        {
            "linear": float,
            "angular": float
        }
        """
        data = request.get_json(silent=True)

        if data is None:
            return jsonify({"error": "Request body must be valid JSON"}), 400

        linear = data.get("linear")
        angular = data.get("angular")

        if not isinstance(linear, (int, float)) or not isinstance(angular, (int, float)):
            return jsonify({"error": "'linear' and 'angular' must be numbers"}), 400

        simulation.set_control(linear=float(linear), angular=float(angular))

        return jsonify({"status": "control command applied"}), 200

    @app.route("/api/plan", methods=["POST"])
    def post_plan():
        """
        Runs a path planning request from a start point to a goal point.
        Expected request body:
        {
            "start": {"x": float, "y": float},
            "goal": {"x": float, "y": float},
            "algorithm": "dijkstra" | "a_star" | "rrt" | "all"
        }

        Response shape depends on `algorithm`:
        - Single algorithm ("dijkstra" | "a_star" | "rrt"):
          the PlanningResult dict directly, e.g.
          {
              "success": bool,
              "path": [{"x": float, "y": float}, ...],
              "planning_time_seconds": float,
              "nodes_explored": int,
              "path_length_meters": float,
              "algorithm": str
          }
        - "all": a comparison summary, e.g.
          {
              "results": {"dijkstra": {...}, "a_star": {...}, "rrt": {...}},
              "fastest_algorithm": str | None,
              "shortest_path_algorithm": str | None
          }
        """
        data = request.get_json(silent=True)

        if data is None:
            return jsonify({"error": "Request body must be valid JSON"}), 400

        start_data = data.get("start")
        goal_data = data.get("goal")
        algorithm = data.get("algorithm", "a_star")

        if not _is_valid_point(start_data) or not _is_valid_point(goal_data):
            return jsonify({"error": "'start' and 'goal' must be objects with numeric 'x' and 'y'"}), 400

        if algorithm not in VALID_ALGORITHMS:
            return jsonify({
                "error": f"'algorithm' must be one of {sorted(VALID_ALGORITHMS)}"
            }), 400

        start = (float(start_data["x"]), float(start_data["y"]))
        goal = (float(goal_data["x"]), float(goal_data["y"]))

        world = simulation.get_world()
        grid_map = simulation.get_grid_map()

        if algorithm == "all":
            results = [
                dijkstra.plan(grid_map, start, goal),
                a_star.plan(grid_map, start, goal),
                rrt.plan(world, start, goal),
            ]
            summary = compare_results(results)
            return jsonify(summary), 200

        result = _run_single_algorithm(algorithm, world, grid_map, start, goal)
        return jsonify(result.to_dict()), 200

    @app.route("/api/autonomous-drive/start", methods=["POST"])
    def post_autonomous_drive_start():
        """
        Switches the simulation into autonomous mode, following the given
        path (typically the output of POST /api/plan). Once started, the
        vehicle's velocity is computed automatically each step by Pure
        Pursuit + Potential Field avoidance, and POST /api/control is
        ignored until autonomous mode is stopped.

        Expected request body:
        {
            "path": [{"x": float, "y": float}, ...]
        }

        Response:
        {
            "status": "autonomous drive started",
            "mode": "autonomous"
        }
        On failure (e.g. empty path), returns 400.
        """
        data = request.get_json(silent=True)

        if data is None:
            return jsonify({"error": "Request body must be valid JSON"}), 400

        path_data = data.get("path")

        if not isinstance(path_data, list) or len(path_data) == 0:
            return jsonify({"error": "'path' must be a non-empty list of {x, y} points"}), 400

        for point in path_data:
            if not _is_valid_point(point):
                return jsonify({"error": "Every path point must be an object with numeric 'x' and 'y'"}), 400

        path = [(float(point["x"]), float(point["y"])) for point in path_data]

        started = simulation.start_autonomous_drive(path)

        if not started:
            return jsonify({"error": "Failed to start autonomous drive"}), 400

        return jsonify({"status": "autonomous drive started", "mode": "autonomous"}), 200

    @app.route("/api/autonomous-drive/stop", methods=["POST"])
    def post_autonomous_drive_stop():
        """
        Stops autonomous mode and returns the simulation to manual control.
        The vehicle is brought to an immediate stop (zero velocity).
        Safe to call even if the simulation is already in manual mode.

        Response:
        {
            "status": "autonomous drive stopped",
            "mode": "manual"
        }
        """
        simulation.stop_autonomous_drive()
        return jsonify({"status": "autonomous drive stopped", "mode": "manual"}), 200
    
    @app.route("/api/metrics", methods=["GET"])
    def get_metrics():
        """
        Returns live-session metrics accumulated since the simulation
        started (or since the last POST /api/metrics/reset).

        Response:
        {
            "elapsed_time_seconds": float,
            "path_length_meters": float,
            "collision_count": int,
            "average_localization_drift": float | None,
            "average_slam_drift": float | None
        }
        """
        metrics = simulation.get_metrics()
        return jsonify(metrics), 200

    @app.route("/api/metrics/reset", methods=["POST"])
    def post_metrics_reset():
        """Resets live-session metrics tracking to zero."""
        simulation.reset_metrics()
        return jsonify({"status": "metrics reset"}), 200

    @app.route("/api/detections", methods=["GET"])
    def get_detections():
        """
        Returns synthetic object detections (Stage 6) for the vehicle's
        current pose: known obstacles (both static and dynamic) projected
        into the virtual camera's field of view, expressed as pixel-space
        bounding boxes. This is NOT real computer vision - see
        core/perception/object_detection.py for details on the geometric
        projection approach used.

        Response:
        [
            {
                "distance": float,
                "bbox": {"x_min": float, "x_max": float, "y_min": float, "y_max": float}
            },
            ...
        ]
        """
        state = simulation.get_state()

        pose_data = state["pose"]
        vehicle_pose = _pose_from_dict(pose_data)

        all_obstacles = list(state["world"]["obstacles"])
        all_obstacles.extend(state["autonomous"]["dynamic_obstacles"])

        detections = detect_obstacles(vehicle_pose, all_obstacles)

        return jsonify(detections), 200

    def _run_single_algorithm(algorithm, world, grid_map, start, goal):
        if algorithm == "dijkstra":
            return dijkstra.plan(grid_map, start, goal)
        elif algorithm == "a_star":
            return a_star.plan(grid_map, start, goal)
        elif algorithm == "rrt":
            return rrt.plan(world, start, goal)
        raise ValueError(f"Unhandled algorithm: {algorithm}")  # Should be unreachable due to validation above


def _is_valid_point(point_data) -> bool:
    if not isinstance(point_data, dict):
        return False
    x = point_data.get("x")
    y = point_data.get("y")
    return isinstance(x, (int, float)) and isinstance(y, (int, float))


def _pose_from_dict(pose_data: dict):
    """
    Reconstructs a Pose object from the plain dict shape returned by
    SimulationState.to_dict() - needed because get_detections() reads
    pose data back out of simulation.get_state()'s JSON-ready output
    rather than accessing simulation internals directly, keeping this
    route consistent with how it treats the Simulation as returning
    already-serialized state.
    """
    from core.state import Pose
    return Pose(x=pose_data["x"], y=pose_data["y"], theta=pose_data["theta"])
# config.py
# Centralized simulation constants and parameters.
# Keeping these in one place avoids magic numbers scattered across modules
# and makes it easy to tune the simulation without touching logic.

# ---------- Simulation loop ----------

SIMULATION_TIMESTEP_SECONDS = 0.02  # 50 Hz fixed-timestep update

# ---------- Vehicle (Differential Drive) ----------

# Note: PIXELS_PER_METER on the frontend (renderer.js) must stay conceptually
# consistent with these units. This backend works entirely in meters/radians;
# the frontend is responsible for converting to pixels for display.

VEHICLE_MAX_LINEAR_VELOCITY = 1.0    # m/s, matches MAX_LINEAR_VELOCITY in controls.js
VEHICLE_MAX_ANGULAR_VELOCITY = 1.5   # rad/s, matches MAX_ANGULAR_VELOCITY in controls.js
VEHICLE_RADIUS = 0.25                 # meters, matches VEHICLE_RADIUS_METERS in renderer.js

VEHICLE_INITIAL_X = 0.0
VEHICLE_INITIAL_Y = 0.0
VEHICLE_INITIAL_THETA = 0.0  # radians

# ---------- World ----------

WORLD_BOUNDS = {
    "min_x": -5.0,
    "max_x": 5.0,
    "min_y": -5.0,
    "max_y": 5.0,
}

# ---------- Sensors (Stage 1) ----------

# LiDAR: full 360-degree scan, relative to vehicle heading (angle 0 = front)
LIDAR_NUM_RAYS = 360
LIDAR_MAX_RANGE = 5.0            # meters
LIDAR_NOISE_STDDEV = 0.02        # meters, Gaussian noise added to each ray distance

# Encoder: simulated wheel velocities derived from Differential Drive kinematics
VEHICLE_WHEEL_BASE = 0.3         # meters, distance between left and right wheels
ENCODER_NOISE_STDDEV = 0.02      # m/s, Gaussian noise added to each wheel velocity

# IMU: gyroscope (angular velocity) and accelerometer (linear acceleration)
IMU_GYRO_NOISE_STDDEV = 0.01     # rad/s
IMU_ACCEL_NOISE_STDDEV = 0.05    # m/s^2

# ---------- Localization (Stage 2) ----------

# Simulated GPS: noisy absolute position reading, updated less frequently
# than every simulation step to mimic a real GPS receiver's lower update rate.
GPS_NOISE_STDDEV = 0.3          # meters, much noisier than odometry
GPS_UPDATE_INTERVAL_STEPS = 5   # GPS produces a new reading every N simulation steps

# Kalman Filter: basic 2D position fusion (odometry prediction + GPS correction).
# Process noise represents uncertainty growth from odometry drift each step.
# Measurement noise should match GPS_NOISE_STDDEV (as variance = stddev^2).
KALMAN_PROCESS_NOISE_VARIANCE = 0.001
KALMAN_MEASUREMENT_NOISE_VARIANCE = GPS_NOISE_STDDEV ** 2

# ---------- Path Planning (Stage 3) ----------

# Grid discretization used by Dijkstra and A*. Smaller cells give more
# accurate paths but slower planning.
GRID_CELL_SIZE = 0.2  # meters per grid cell

# Extra clearance added around obstacles when checking collisions, so
# planned paths don't hug obstacle edges exactly (accounts for vehicle size).
PLANNING_SAFETY_MARGIN = VEHICLE_RADIUS  # reuse vehicle radius from Stage 0

# RRT parameters
RRT_MAX_ITERATIONS = 5000
RRT_STEP_SIZE = 0.3           # meters, max distance to extend the tree per iteration
RRT_GOAL_SAMPLE_RATE = 0.1    # probability of sampling the goal directly instead of randomly
RRT_GOAL_TOLERANCE = 0.25     # meters, distance at which the goal is considered reached

# ---------- Trajectory Following & Avoidance (Stage 4) ----------

# Pure Pursuit
PURE_PURSUIT_LOOKAHEAD_DISTANCE = 0.5   # meters
PURE_PURSUIT_MAX_LINEAR_VELOCITY = VEHICLE_MAX_LINEAR_VELOCITY
PURE_PURSUIT_GOAL_TOLERANCE = 0.15      # meters, distance at which the path is considered complete

# Dynamic obstacles
DYNAMIC_OBSTACLE_RADIUS = 0.3
DYNAMIC_OBSTACLE_SPEED = 0.5            # meters/second

# Potential Field (local avoidance)
POTENTIAL_FIELD_INFLUENCE_RADIUS = 1.2  # meters, obstacles beyond this are ignored
POTENTIAL_FIELD_REPULSIVE_GAIN = 1.5
POTENTIAL_FIELD_ATTRACTIVE_GAIN = 1.0

# ---------- Mapping (Stage 5a) ----------

# Occupancy grid resolution. Can differ from GRID_CELL_SIZE (Stage 3's
# planning grid) since mapping and planning serve different purposes -
# mapping benefits from finer resolution to capture obstacle shape detail,
# while planning grid size is a speed/accuracy tradeoff for search.
OCCUPANCY_GRID_CELL_SIZE = 0.1  # meters per cell

# Log-odds update increments (standard occupancy grid mapping approach).
# A cell hit by a LiDAR ray endpoint becomes more likely occupied; cells
# the ray passes through before that become more likely free.
OCCUPANCY_LOG_ODDS_OCCUPIED = 0.85   # Added to a cell when a ray ends there (hit)
OCCUPANCY_LOG_ODDS_FREE = -0.85       # Added to cells a ray passes through (miss)
OCCUPANCY_LOG_ODDS_MIN = -10.0       # Clamp to prevent unbounded confidence
OCCUPANCY_LOG_ODDS_MAX = 10.0

# Probability thresholds for classifying a cell (derived from log-odds via
# sigmoid) when exporting the map for visualization.
OCCUPANCY_FREE_THRESHOLD = 0.3    # probability below this = considered free
OCCUPANCY_OCCUPIED_THRESHOLD = 0.7  # probability above this = considered occupied
# Between the two thresholds = considered unknown/uncertain

# ---------- Scan Matching / Simplified SLAM (Stage 5b) ----------

# Local search window for correlative scan matching: candidate poses are
# small perturbations around the current pose estimate, NOT a global
# search - this assumes the prior estimate (from odometry) is already
# roughly correct, which is reasonable given Stage 2's dead-reckoning.
SCAN_MATCH_POSITION_SEARCH_RANGE = 0.15  # meters, +/- around current estimate
SCAN_MATCH_POSITION_STEP = 0.05          # meters, search grid resolution
SCAN_MATCH_ANGLE_SEARCH_RANGE = 0.1      # radians, +/- around current estimate
SCAN_MATCH_ANGLE_STEP = 0.05             # radians, search grid resolution

# A correction is only applied if it improves the match score by at least
# this much - guards against early exploration (when the map barely has
# any occupied cells) where nearly every candidate pose scores close to
# zero and "improvement" would just be noise.
SCAN_MATCH_MIN_SCORE_IMPROVEMENT = 0.5

# Scan matching is computationally heavier than a single sensor read (it
# scores many candidate poses, each against every LiDAR ray), so it runs
# at a reduced rate rather than every simulation step.
SCAN_MATCH_INTERVAL_STEPS = 10

# ---------- Camera / Perception (Stage 6) ----------

# Default extrusion height for obstacles that don't specify one - used
# only for 3D rendering (frontend Three.js scene), has no effect on 2D
# physics/collision logic anywhere else in the simulation.
DEFAULT_OBSTACLE_HEIGHT = 0.5  # meters

# Simulated camera intrinsics, used by object_detection.py to project
# known 3D obstacle positions into 2D image-space bounding boxes. These
# should match whatever the frontend's Three.js PerspectiveCamera uses,
# so the synthetic detections line up with what's actually rendered.
CAMERA_HORIZONTAL_FOV_DEGREES = 90.0
CAMERA_IMAGE_WIDTH = 640
CAMERA_IMAGE_HEIGHT = 480
CAMERA_MAX_DETECTION_RANGE = 8.0  # meters, obstacles beyond this are not "seen"

# Mounting offset: the camera is assumed to sit at the front of the
# vehicle, at this height above the ground and this far forward of the
# vehicle's center (pose.x, pose.y).
CAMERA_MOUNT_HEIGHT = 0.3      # meters above ground
CAMERA_MOUNT_FORWARD_OFFSET = 0.2  # meters forward of vehicle center

# ---------- Analytics & Benchmarking (Stage 7) ----------

# A "collision" is defined as the vehicle's body circle overlapping an
# obstacle's footprint, using a small tolerance so it triggers right at
# contact rather than requiring deep penetration.
COLLISION_CHECK_MARGIN = 0.0  # meters, extra clearance before counting as a collision

# Batch benchmarking (headless, no API/frontend involved)
BENCHMARK_MAX_STEPS = 3000        # Safety cap per trial (at SIMULATION_TIMESTEP_SECONDS, ~60s of sim time)
BENCHMARK_DEFAULT_TRIALS = 10     # Default number of repeated trials per algorithm
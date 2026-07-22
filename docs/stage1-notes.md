# Stage 1 — Virtual Sensors

## Goal

Add simulated sensing capability on top of the Stage 0 foundation: a
360-degree LiDAR, a wheel encoder pair, and an IMU. By the end of this
stage, the vehicle should broadcast realistic (noisy) sensor readings on
every simulation step, and the frontend should visualize LiDAR rays on the
canvas and display Encoder/IMU readings in the side panel.

This stage does not implement any sensor *fusion*, localization, or
mapping — it only produces raw sensor data. Those come in later stages.

## Scope

In scope for Stage 1:

- LiDAR: full 360-degree 2D raycasting against static obstacles and world
  boundaries, with Gaussian noise applied to each ray's distance.
- Encoder: simulated left/right wheel velocities derived from the vehicle's
  Differential Drive body-frame velocity, with Gaussian noise.
- IMU: simulated gyroscope (angular velocity) and accelerometer (linear
  acceleration, derived via finite difference of velocity), with Gaussian
  noise.
- Sensor data delivery via REST polling, reusing the existing `/api/state`
  endpoint (same pattern as Stage 0) rather than introducing WebSocket
  streaming at this stage.
- Frontend visualization: LiDAR rays drawn on the simulation canvas, and a
  new "Sensors" panel showing Encoder/IMU numeric readouts.

Out of scope for Stage 1 (deferred to later stages):

- Virtual Camera — deferred entirely; requires either a limited 2D
  approximation or a move to 3D rendering, both of which are non-trivial
  and better handled as their own stage (Stage 6).
- Sensor fusion / localization using this sensor data → Stage 2.
- Occupancy grid mapping using LiDAR data → Stage 5.
- Switching the data delivery mechanism to WebSocket — noted as a decision
  to revisit if REST polling proves too slow for LiDAR-resolution data
  (see "Open Questions" below).

## Architecture Decisions

### LiDAR design

- **Full 360-degree scan** was chosen over a limited front-facing
  field-of-view, to match how a real LiDAR sensor behaves and to keep the
  simulation general enough to support obstacle avoidance from any
  direction in later stages.
- Ray angles are stored **relative to the vehicle's heading** (angle 0 =
  directly in front of the vehicle), not as absolute world-frame angles.
  This keeps the sensor model correctly decoupled from the vehicle's pose
  — the frontend is responsible for converting to world-frame angles
  (`pose.theta + relative_angle`) when rendering.
- Implemented via analytic ray intersection:
  - Ray-circle intersection (quadratic formula) for circular obstacles.
  - Ray-AABB (slab method) intersection for rectangular obstacles.
  - Ray-AABB intersection against the world bounds themselves, to
    simulate the ray hitting an outer wall when no obstacle is in the way.
- Distances are clamped to `[0, max_range]` and perturbed with Gaussian
  noise (`LIDAR_NOISE_STDDEV`), consistent with real sensor imprecision.

### Encoder design

- Wheel velocities are derived analytically from the Differential Drive
  kinematic equations:
  `v_left = v - (ω · wheel_base / 2)`, `v_right = v + (ω · wheel_base / 2)`.
- This does not simulate a physical wheel with slip or inertia — it is a
  direct (noisy) readout of the commanded body-frame velocity. Considered
  sufficient for Stage 1; more realistic wheel dynamics are not currently
  planned.

### IMU design

- Angular velocity is read directly from the vehicle's current angular
  velocity, plus Gaussian noise.
- Linear acceleration is **not** directly available from the kinematic
  model (which sets velocity directly, with no inertia), so it is
  approximated via finite difference between consecutive linear velocity
  readings: `(v_t - v_{t-1}) / dt`. This means IMU acceleration values
  depend on a consistent `dt` between reads — currently safe since the
  simulation loop runs at a fixed timestep (see Stage 0 notes).

### Data delivery: REST polling (not WebSocket)

- Decision: keep using the existing REST polling pattern (`GET
  /api/state`) rather than introducing WebSocket streaming in this stage.
- Rationale: simplicity and code reuse — the existing `SimulationState` →
  JSON → frontend polling loop already works, and adding sensor data is a
  matter of extending the same payload (`sensors` field) rather than
  building new infrastructure.
- Trade-off: LiDAR adds 360 floats (angles) + 360 floats (distances) to
  every state response, sent every ~50ms. This is likely fine for local
  development, but should be watched if payload size or polling frequency
  ever become a bottleneck (see "Open Questions").

### No new API route

- `/api/state` already returns the full `SimulationState` as JSON, so
  extending `SimulationState` with a `sensors` field was enough — no new
  endpoint was needed for this stage. `api/routes.py` only required a
  docstring update describing the new response shape.

## Definition of Done

Stage 1 is considered complete when:

- [x] `Lidar` performs a full 360-degree scan and correctly reports
      distances to circular obstacles, rectangular obstacles, and world
      boundaries.
- [x] `Encoder` correctly derives left/right wheel velocities from the
      vehicle's body-frame velocity.
- [x] `Imu` reports angular velocity and an approximated linear
      acceleration.
- [x] `Simulation.step()` re-computes all sensor readings on every
      timestep and stores them for retrieval.
- [x] `/api/state` includes a `sensors` field with `lidar`, `encoder`, and
      `imu` data.
- [x] The frontend renders LiDAR rays on the canvas, aligned correctly
      with the vehicle's heading.
- [x] The frontend "Sensors" panel displays live Encoder and IMU readings.
- [x] Unit tests cover `Lidar`, `Encoder`, and `Imu` in isolation
      (`test_lidar.py`, `test_encoder.py`, `test_imu.py`) — **pending**,
      test files were scaffolded by `setup_stage1.sh` but not yet written.

## Open Questions / Decisions to Revisit

- **REST polling vs. WebSocket**: if LiDAR ray count increases (e.g. for
  higher angular resolution) or polling frequency increases, REST polling
  may become a bandwidth/latency bottleneck. Revisit if noticeable lag
  appears between vehicle motion and LiDAR ray rendering.
- **LiDAR performance at scale**: raycasting currently checks every
  obstacle for every ray, every timestep (360 rays × N obstacles × 50Hz).
  Fine for a handful of obstacles, but should be revisited (e.g. spatial
  partitioning, reduced scan rate) before Stage 3+ introduces more complex
  maps with many obstacles.
- **IMU acceleration realism**: finite-difference acceleration is a rough
  approximation since the kinematic model has no real inertia. If a more
  physically realistic vehicle model is introduced later, this should be
  revisited.
- **Camera**: still deferred. Needs a decision on whether to stay in 2D
  (limited synthetic camera) or move to 3D rendering (Three.js) before
  Stage 6 can start.

## Next Stage

→ Stage 2: Localization with a known map (odometry + sensor fusion using
Encoder/IMU data produced in this stage). See `stage2-notes.md` (to be
created).
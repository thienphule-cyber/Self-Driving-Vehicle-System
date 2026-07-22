# Stage 2 — Localization with a Known Map

## Goal

Add a localization pipeline on top of the Stage 1 sensor suite: dead-reckoning
odometry from Encoder/IMU data, a simulated noisy GPS as an independent
absolute-position reference, and a basic Kalman Filter fusing the two. By the
end of this stage, the platform should visibly demonstrate that fusing a
noisy absolute sensor with drifting dead-reckoning produces a better pose
estimate than dead-reckoning alone.

This stage does not implement SLAM (simultaneous localization and mapping)
— the map is assumed known and static (already defined in `core/world.py`
since Stage 0). Mapping from sensor data comes in Stage 5.

## Scope

In scope for Stage 2:

- Odometry: dead-reckoning pose estimate integrated purely from Encoder
  readings, independent of the ground-truth vehicle pose.
- Simulated GPS: a noisy absolute-position sensor, updated at a lower rate
  than the main simulation loop, used only as a correction input.
- Sensor fusion: a basic 2D Kalman Filter (position-only state) fusing
  odometry's incremental displacement (predict step) with GPS measurements
  (update step).
- Ground-truth vs. odometry vs. fused-estimate comparison, exposed via
  `/api/state` and visualized as three overlaid trajectories on the canvas.
- Drift metrics (odometry-only drift and fused drift) displayed in a new
  "Localization" panel.

Out of scope for Stage 2 (deferred to later stages):

- SLAM / occupancy grid mapping using LiDAR data → Stage 5.
- Heading (theta) fusion — the Kalman Filter here only fuses (x, y); theta
  is taken directly from odometry, since the simulated GPS provides no
  heading information.
- Switching to WebSocket streaming — REST polling (same pattern as Stage 0/1)
  was kept for consistency and simplicity.

## Architecture Decisions

### Odometry design

- Implemented as its own class (`core/localization/odometry.py`),
  deliberately **not** given access to the ground-truth vehicle pose. It
  only integrates whatever the (noisy) Encoder reports, using the same
  unicycle kinematics as `DifferentialDriveVehicle`. This is what allows
  it to drift realistically over time — the entire point of this stage.

### Simulated GPS design

- Reads the vehicle's true position directly (`core/localization/gps.py`),
  unlike odometry, since GPS is modeled as an independent absolute sensor.
- Deliberately noisier (`GPS_NOISE_STDDEV`) and updates less frequently
  (`GPS_UPDATE_INTERVAL_STEPS`) than Encoder/IMU, mimicking a real GPS
  receiver's lower update rate and larger absolute error.
- Not intended to be a realistic GPS model (no satellite geometry, no
  multipath) — it exists purely to give the Kalman Filter a second,
  independent position source to fuse against.

### Kalman Filter design

- Implemented as `core/localization/kalman_filter.py`, fusing only
  position (x, y) — not heading. State and covariance kept as simple
  diagonal 2x2 structures (no off-diagonal correlation terms), avoiding
  the need for a numerical library like numpy for such a small state.
- Predict step advances the estimate using the incremental displacement
  (dx, dy) computed from consecutive odometry poses, and grows the
  covariance (process noise) each step.
- Update step only runs when a new GPS reading is available (every
  `GPS_UPDATE_INTERVAL_STEPS` simulation steps), pulling the estimate
  toward the measurement proportionally to the current Kalman gain.
- Verified via unit tests that measurement noise vs. process noise ratio
  correctly controls how much the filter "trusts" GPS vs. odometry
  (see `test_kalman_filter.py::TestPredictUpdateCycle`).

### Data flow through `Simulation.step()`

Each simulation step now runs, in order:
1. Update ground-truth vehicle pose.
2. Re-read all sensors (LiDAR, Encoder, IMU).
3. Advance odometry using the new Encoder reading; compute incremental
   displacement (dx, dy) from the previous odometry pose.
4. Run the Kalman Filter predict step using that displacement.
5. Read GPS (ground-truth pose as input); if a new reading was produced
   this step, run the Kalman Filter update step.
6. Package ground truth, odometry, GPS, and fused estimate into
   `SimulationState.localization`, exposed via `/api/state`.

### No new API route

Same approach as Stage 1: `/api/state` already returns the full
`SimulationState`, so adding a `localization` field was enough — no new
endpoint was needed.

## Definition of Done

Stage 2 is considered complete when:

- [x] `Odometry` correctly integrates Encoder readings using unicycle
      kinematics, independent of ground truth.
- [x] `Gps` produces noisy absolute-position readings at a throttled
      update rate, returning `None` on steps where no new reading is
      produced.
- [x] `KalmanFilter2D` correctly implements predict/update steps, verified
      to weight GPS vs. odometry trust according to their relative noise
      variances.
- [x] `Simulation.step()` integrates odometry, GPS, and the Kalman Filter
      every timestep and stores the result for retrieval.
- [x] `/api/state` includes a `localization` field with `ground_truth`,
      `odometry`, `gps`, and `estimate`.
- [x] The frontend renders three overlaid trajectories (ground-truth,
      odometry, fused estimate) plus GPS reading markers on the canvas.
- [x] The frontend "Localization" panel displays live estimated position
      and both drift metrics.
- [x] Unit tests cover `Odometry`, `Gps`, and `KalmanFilter2D` in
      isolation (`test_odometry.py`, `test_gps.py`,
      `test_kalman_filter.py`) — all passing (79/79 total tests).
- [x] Manually verified in-browser: fused (Kalman) drift stays
      consistently lower than odometry-only drift as the vehicle moves,
      confirming the fusion pipeline behaves as intended.

## Bugs Encountered and Fixes

- **Test assertion bug (not a code bug)**: `test_opposite_wheel_velocities_rotate_in_place`
  in `test_odometry.py` initially used wheel velocities that produced a
  raw angular change greater than π radians in one step. Since
  `Odometry.update()` correctly normalizes `theta` to `[-pi, pi]`, the
  raw (un-normalized) expected value in the test didn't match. Fixed by
  choosing wheel velocities that keep the resulting angle within
  `[-pi, pi]`, since angle-wrapping behavior is already covered separately
  by `test_theta_normalizes_beyond_pi`.

- **`500 Internal Server Error` on `/api/state`**: after updating the
  `get_state()` route's docstring to describe the new `localization`
  response shape, the closing `"""` and the following `return
  jsonify(state), 200` statement were accidentally left inside (or
  disconnected from) the docstring during editing, causing the function
  to fall through without a `return`. Flask raised `TypeError: The view
  function for 'get_state' did not return a valid response`. This
  surfaced in the browser as a misleading CORS error (494 failed
  requests), since the browser reports some failed/malformed responses
  as CORS issues rather than server errors. Root cause was found via the
  backend terminal traceback, not the browser console. Fixed by ensuring
  the docstring is properly closed and the `state = simulation.get_state()`
  / `return jsonify(state), 200` lines execute as real code, not as part
  of the docstring text.
  - **Takeaway**: when the browser reports CORS failures on a
    previously-working endpoint, check the backend terminal for tracebacks
    first — a 500 error is frequently misreported as a CORS issue.

## Open Questions / Decisions to Revisit

- **Covariance model simplicity**: the Kalman Filter currently assumes no
  correlation between x and y uncertainty (diagonal covariance only). This
  is sufficient for this stage's fusion demo, but a full 2x2 (or larger)
  covariance matrix would be more accurate and may be worth revisiting if
  Stage 5 (SLAM) builds directly on this filter.
- **Heading is not fused**: theta currently comes straight from odometry
  with no correction. If a heading-providing sensor (e.g. a simulated
  compass) is added later, this filter should be extended to a 3-state
  (x, y, theta) formulation.
- **GPS realism**: still a simplistic noisy-position model with no
  satellite geometry or dropout simulation. Acceptable for this stage's
  purpose (giving the filter a second position source), but not something
  to rely on if more realistic sensor behavior is needed later.
- **Tuning `KALMAN_PROCESS_NOISE_VARIANCE` vs. `GPS_NOISE_STDDEV`**: the
  current values were chosen to produce a visibly convincing drift
  correction in the browser demo, not derived from any real sensor
  datasheet. Worth revisiting if a more quantitatively rigorous comparison
  is needed later (e.g. for a report or evaluation write-up).

## Next Stage

→ Stage 3: Path Planning (Dijkstra, A*, RRT), operating on the known map
already available in `core/world.py`. See `stage3-notes.md` (to be
created).
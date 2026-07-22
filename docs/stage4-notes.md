# Stage 4 — Trajectory Following & Dynamic Obstacle Avoidance

## Goal

Make the vehicle actually drive itself: follow a path produced by a
Stage 3 planner using a Pure Pursuit controller, and react to moving
obstacles the global planner never accounted for using a Potential Field
local avoidance layer. By the end of this stage, a user should be able to
plan a path, press "Start," and watch the vehicle autonomously drive to
the destination while steering around dynamic obstacles, with manual
keyboard control automatically disabled and re-enabled around the
autonomous session.

This stage does not change the static map or the global planners from
Stage 3 - dynamic obstacles are handled entirely by the local avoidance
layer, not by re-planning the global path.

## Scope

In scope for Stage 4:

- Pure Pursuit controller (`core/control/pure_pursuit.py`): converts a
  planned path into `(linear, angular)` commands using lookahead-point
  steering geometry.
- Dynamic obstacles (`core/avoidance/dynamic_obstacles.py`): obstacles
  that patrol back and forth between two fixed points, independent of the
  static `World` obstacles from Stage 0.
- Potential Field local avoidance (`core/avoidance/potential_field.py`):
  adjusts Pure Pursuit's proposed control based on repulsive forces from
  nearby dynamic obstacles, blended with an attractive force toward the
  intended heading.
- A manual/autonomous mode switch in `Simulation`, with two new API routes
  (`POST /api/autonomous-drive/start` and `/stop`) to control it.
- Frontend: "Autonomous Drive" panel (mode indicator, Start/Stop buttons),
  automatic disabling of keyboard input while autonomous, visualization of
  dynamic obstacles and the currently-driven path.

Out of scope for Stage 4 (deferred to later stages):

- Re-planning the global path when dynamic obstacles block it entirely
  (the local avoidance layer can only nudge around obstacles near the
  path, not route around large blockages).
- Occupancy grid mapping / SLAM using sensor data → Stage 5.
- Velocity reduction near obstacles (Potential Field here only adjusts
  angular velocity, not linear velocity).

## Architecture Decisions

### Manual/autonomous mode switch

`Simulation` holds a `_mode` flag (`"manual"` or `"autonomous"`).
`set_control()` (used by manual keyboard input) silently no-ops while in
autonomous mode, mirroring how a real autonomous vehicle disengages
autopilot before accepting manual steering input - the frontend must call
`stop_autonomous_drive()` (or let the path finish) before manual control
has any effect again.

### Two-step plan-then-drive flow

`start_autonomous_drive(path)` takes a path directly rather than invoking
a planner itself. This keeps Stage 3's planning UI (preview path, compare
algorithms) fully reusable: the user plans and previews a path first
(unchanged from Stage 3), then a separate action ("Start") commits to
actually driving it. When "Compare all" mode was used for planning, the
frontend currently defaults to the A* result for driving, since the
backend only accepts a single path.

### Dynamic obstacles always update, in both modes

`DynamicObstacleManager.update()` is called every simulation step
regardless of `_mode`, so obstacles keep patrolling and rendering even
while the vehicle is under manual control. This was a deliberate choice
to make the environment feel continuously "alive" rather than only
active during autonomous sessions.

### Potential Field only adjusts angular velocity

The current implementation leaves `proposed_linear` unchanged and only
overrides `proposed_angular` based on the combined attractive/repulsive
force direction. Slowing down near obstacles (adjusting linear velocity
too) was considered but left out of this stage's scope - see Open
Questions.

### New API routes, not an extension of `/api/state`

Unlike Stage 1/2 (which extended `/api/state`), starting/stopping
autonomous mode are discrete actions with side effects (changing how
control commands are generated), so they got dedicated routes rather than
being folded into the continuously-polled state payload. `/api/state`
still gained a new `autonomous` field (mode, active path, dynamic
obstacle positions) so the frontend can render current status without a
separate polling loop.

## Definition of Done

Stage 4 is considered complete when:

- [x] `PurePursuit` correctly steers toward a lookahead point on the path,
      with heading correction sign verified for paths curving left vs.
      right, and progresses monotonically along the path (no backward
      jumps).
- [x] `DynamicObstacleManager` obstacles patrol correctly between their
      endpoints, including edge cases (zero-length segment, diagonal
      movement, direction reversal).
- [x] `compute_adjusted_control()` leaves control unchanged when no
      obstacle is in range, produces a correctly-signed steering
      correction when an obstacle is nearby, produces a larger correction
      for closer obstacles, and never exceeds `VEHICLE_MAX_ANGULAR_VELOCITY`.
- [x] `Simulation` correctly switches between manual and autonomous mode,
      ignores manual control commands while autonomous, and automatically
      returns to manual mode (stopping the vehicle) once the path is
      completed.
- [x] `POST /api/autonomous-drive/start` and `/stop` validate input and
      correctly report the resulting mode.
- [x] The frontend's Autonomous Drive panel accurately reflects backend
      mode at all times (including when the backend ends autonomous mode
      on its own), disables manual input while autonomous, and visualizes
      dynamic obstacles and the active path distinctly from the Stage 3
      preview path.
- [x] Unit tests cover Pure Pursuit, dynamic obstacles, and Potential
      Field in isolation (`test_pure_pursuit.py`, `test_dynamic_obstacles.py`,
      `test_potential_field.py`) - all passing (151/151 total tests).
- [x] Manually verified in-browser: full plan → start → autonomous drive
      → obstacle avoidance → automatic completion → manual control
      restored cycle behaves as expected, with no console errors.

## Bugs Encountered and Fixes

- **Missing angular velocity clamp in `potential_field.py`**: the initial
  implementation computed `adjusted_angular = heading_error * 2.0` with
  no upper bound. When an obstacle was close enough to push
  `heading_error` near π (e.g. blocking the path almost head-on), this
  produced physically unrealistic angular velocities (observed:
  `6.28 rad/s`, over 4x `VEHICLE_MAX_ANGULAR_VELOCITY`). While
  `DifferentialDriveVehicle.set_control()` already clamps velocity at the
  vehicle level, relying on that as a silent safety net elsewhere in the
  pipeline is not good design. Fixed by explicitly clamping
  `adjusted_angular` to `[-VEHICLE_MAX_ANGULAR_VELOCITY,
  VEHICLE_MAX_ANGULAR_VELOCITY]` inside `compute_adjusted_control()`
  itself, with a dedicated regression test
  (`TestAngularVelocityClamping::test_angular_velocity_never_exceeds_vehicle_max`)
  added to prevent this from silently regressing.

- **Test assertion saturation bug (not a code bug)**: after adding the
  clamp above, two existing tests
  (`test_closer_obstacle_produces_larger_correction_than_farther_one` and
  `test_symmetric_obstacles_on_both_sides_roughly_cancel`) started
  failing, because their chosen obstacle distances produced forces strong
  enough that *both* compared scenarios saturated at the same
  `VEHICLE_MAX_ANGULAR_VELOCITY` ceiling - making the comparison
  meaningless (`1.5 > 1.5` is false, `1.5 ≈ 0.0` is false). Root cause:
  reducing `repulsive_gain` alone does not necessarily fix this - `atan2`
  only depends on the *angle* of the combined force vector, not its
  magnitude, so a repulsive force that dominates the attractive force in
  direction (not just magnitude) still flips the resulting heading
  regardless of gain. Fixed by choosing obstacle distances and gains such
  that the repulsive force's *magnitude* stays meaningfully smaller than
  the attractive force's magnitude, not just reducing gain in isolation.
  - **Takeaway**: when a test compares two scenarios that both involve a
    clamped/bounded quantity, verify neither scenario is actually hitting
    the clamp ceiling - both hitting the same bound makes any `>`, `<`,
    or `≈` comparison between them vacuously true or false regardless of
    the underlying logic being tested.

- **`window.Controls.resetControls is not a function`**: the Stage 4
  version of `main.js` calls `window.Controls.resetControls()` when the
  "Start" button is pressed, but the deployed `controls.js` had not been
  updated to include that function (only `initControls` and
  `getCurrentControl` were exported). This caused the Start button's
  click handler to throw and be silently caught, so the
  `/api/autonomous-drive/start` request was never sent - curl testing the
  endpoint directly worked fine, which correctly narrowed the problem down
  to the frontend rather than the backend.
  - **Takeaway**: when a backend endpoint works via curl but not through
    the UI, the bug is almost certainly in the button's event handler
    chain (missing function, thrown exception before the fetch call, or a
    stale/out-of-sync frontend file) rather than in request/response
    handling - check the browser console for the exact error first.

## Open Questions / Decisions to Revisit

- **Linear velocity not adjusted by avoidance**: the vehicle currently
  maintains full speed even when steering around a close obstacle. Adding
  proportional slowdown (e.g. reducing `proposed_linear` as obstacles get
  closer) would look more natural and is a reasonable follow-up
  refinement, though not required for this stage's goal of demonstrating
  the avoidance concept.
- **LiDAR does not perceive dynamic obstacles**: `Lidar.scan()` (Stage 1)
  only raycasts against static `World` obstacles. Dynamic obstacles are
  currently only visible to the Potential Field layer via direct position
  access (`DynamicObstacleManager.get_positions()`), not through the
  sensor pipeline. This is architecturally inconsistent with how a real
  AV would perceive obstacles (through sensors, not privileged access to
  ground truth) - worth revisiting if sensor realism becomes a priority,
  though it was an intentional simplification to keep this stage focused
  on the control/avoidance logic itself.
- **"Compare all" planning mode defaults to A\* for driving**: since
  `start_autonomous_drive()` accepts only one path, the frontend silently
  picks the A* result when the user was in comparison mode. No UI
  currently lets the user choose which algorithm's path to actually
  drive when comparing - a minor UX gap.
- **No re-planning on major obstruction**: if a dynamic obstacle
  effectively blocks the entire path (not just grazes it), Potential
  Field can only nudge the vehicle so far before it either stalls near
  the obstacle or drifts far from the original path. True robustness
  here would require triggering a re-plan, which is out of scope until
  Stage 5+.

## Next Stage

→ Stage 5: Mapping (occupancy grid built from LiDAR data, using
ground-truth pose first, then potentially combined with Stage 2's
localization for a simplified SLAM approach). See `stage5-notes.md` (to be
created).
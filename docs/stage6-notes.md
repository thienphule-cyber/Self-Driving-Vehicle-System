# Stage 6 — Virtual Camera (3D Rendering)

## Goal

Add a virtual camera view to the platform, giving the vehicle a
first-person perspective of its environment - something the 2D top-down
simulation core (unchanged since Stage 0) cannot provide on its own.
Per the architecture decision made when Stage 1 first deferred this
feature, the 3D route was chosen over a limited 2D synthetic camera, to
produce an actual rendered RGB-like view rather than an abstract
depth-strip approximation.

As a stretch add-on within this stretch stage, synthetic object detection
was also implemented: known obstacle geometry projected into the
camera's image plane as bounding boxes, illustrating what a detection
overlay would look like without building or integrating a real computer
vision model.

## Scope

In scope for Stage 6:

- A parallel 3D scene, built and rendered entirely in the browser via
  Three.js (r128), reconstructed from the same `/api/state` data the 2D
  canvas already uses - no backend rendering pipeline was needed.
- Extrusion of existing 2D obstacles (circles, rectangles) into 3D
  meshes (cylinders, boxes) using a new `extrusion_height` field.
- A `PerspectiveCamera` mounted at the vehicle's pose (with a small
  forward/height offset, matching a plausible real camera mount point),
  updated every frame to track the vehicle.
- `core/perception/object_detection.py`: projects known obstacle
  positions into the camera's field of view, producing pixel-space
  bounding boxes and distances - explicitly a geometric simulation, not
  real computer vision (in the same spirit as `core/sensors/lidar.py`'s
  raycasting against known geometry since Stage 1).
- `GET /api/detections`: exposes the synthetic detections, polled
  separately from `/api/state` at a lower rate.
- Frontend: a toggleable camera panel (off by default), a WebGL canvas
  for the 3D feed, and a separate 2D overlay canvas for bounding boxes.

Out of scope for Stage 6:

- Real image-based object detection (no ML model, no image processing -
  detections are purely geometric projections of ground-truth obstacle
  data).
- Photorealistic rendering, textures, or materials beyond flat-colored
  Lambert-shaded meshes.
- Any change to 2D physics, collision, sensor (LiDAR/Encoder/IMU), or
  planning logic - all of that remains exactly as it was through Stage 5,
  completely unaffected by this stage.

## Architecture Decisions

### Rendering happens client-side, not on the backend

The core insight that made this stage tractable: since the frontend
already receives full world/obstacle/pose state via the existing
`/api/state` polling loop (unchanged since Stage 0), a parallel Three.js
scene can be reconstructed directly in the browser. This avoided needing
a Python 3D rendering pipeline, image encoding/streaming infrastructure,
or any change to how the simulation core represents the world - the 2D
`core/world.py`/`core/vehicle.py`/etc. remain the single source of truth,
and the 3D view is just another way of visualizing the same state, like
the 2D canvas already is.

### `extrusion_height`, not a rename of the existing `height` field

`Obstacle` (since Stage 0) already used `height` to mean a rectangle's 2D
footprint extent (paired with `width`). Renaming it would have required
touching every module that reads `obstacle.height` with that 2D meaning
(LiDAR, grid_map, RRT, and more, across Stages 1-5). Instead, a distinct
`extrusion_height` field was added specifically for 3D visualization and
perception, leaving all existing 2D logic completely untouched. This is
the kind of naming decision worth documenting explicitly, since the two
fields sound related but mean entirely different things.

### Synthetic detection reuses the LiDAR precedent

`object_detection.py` "cheats" using privileged access to exact obstacle
geometry, the same way `lidar.py` has since Stage 1 (raycasting against
known shapes rather than processing sensor data). This was a deliberate,
consistent choice across the project rather than a new compromise
specific to this stage - real perception (image-based or point-cloud-
based) was never in scope for any sensor in this simulation.

### Camera feed rendered at reduced framerate, and only when visible

The 3D WebGL render loop runs independently of the 2D canvas's
`requestAnimationFrame` loop, throttled to ~20fps (`TARGET_FPS` in
`camera-view.js`) rather than full framerate, and only while the camera
panel's toggle is checked (`CameraView.setActive`). This keeps the
(comparatively expensive) 3D rendering from competing with the primary
2D view, which remains the main interface.

### Detections polled separately from `/api/state`

`GET /api/detections` is its own endpoint, polled on its own interval
(200ms) rather than folded into `/api/state`. This mirrors the Stage 3
pattern (planning got its own route) rather than the Stage 1/2/4/5
pattern (extending `/api/state`) - the distinction being that detections
are a derived, on-demand computation over the current pose and obstacle
set, not part of the simulation's own persistent state.

## Definition of Done

Stage 6 is considered complete when:

- [x] Static and dynamic obstacles are correctly extruded into 3D meshes
      from their 2D footprint (circle -> cylinder, rectangle -> box)
      using `extrusion_height`, with existing 2D `height`/`width` fields
      completely unaffected.
- [x] The Three.js camera tracks the vehicle's pose every frame,
      including heading (camera rotates to face the vehicle's facing
      direction).
- [x] `object_detection.py` correctly filters obstacles by field of view
      and detection range, and produces bounding boxes whose horizontal
      position and size behave correctly (left/right side matches the
      obstacle's true bearing; closer obstacles produce larger boxes).
- [x] `GET /api/detections` returns the expected shape and is correctly
      wired to the frontend's detection overlay.
- [x] The frontend camera panel is off by default, toggles the 3D view
      and its render loop on/off correctly, and overlays bounding boxes
      that visually align with the obstacles actually rendered in the
      3D scene.
- [x] Unit tests cover `object_detection.py`'s projection geometry
      (`test_object_detection.py`) - all passing (203/203 total tests).
- [x] Manually verified in-browser: camera view rotates correctly with
      vehicle heading, obstacles scale correctly with distance, and
      bounding box positions visually match rendered obstacle positions
      (left obstacle -> left bounding box, and so on) - confirming the
      left/right mirroring bug (see below) was fully fixed, not just
      passing tests in isolation from the visual result.

## Bugs Encountered and Fixes

- **Left/right mirroring bug in `_bearing_to_pixel_x`**: the initial
  implementation mapped positive bearing (an obstacle to the vehicle's
  left, per this project's counter-clockwise-positive angle convention)
  to a *larger* pixel X coordinate - the opposite of correct behavior for
  a forward-facing, non-mirrored camera, which should show left-side
  objects on the left of the image (smaller pixel X). This is a
  meaningful bug, not just a cosmetic one: a real system built this way
  would have detections at the wrong image location relative to what a
  human (or a real vision pipeline) would report, which could propagate
  into incorrect downstream decisions if a detection-based avoidance
  layer were ever built on top of it. Caught by
  `test_obstacle_to_the_left_has_bbox_left_of_center` and
  `test_obstacle_to_the_right_has_bbox_right_of_center`, both of which
  initially failed with the bearing/pixel relationship inverted. Fixed by
  flipping the normalization formula in `_bearing_to_pixel_x` from
  `(bearing + half_fov) / (2 * half_fov)` to
  `(half_fov - bearing) / (2 * half_fov)`.

- **Several test expectations were invalidated by the camera's mount
  offset (not code bugs)**: `CAMERA_MOUNT_FORWARD_OFFSET` shifts the
  effective camera position slightly ahead of the vehicle's pose origin,
  which shifts measured bearings compared to bearings computed from the
  vehicle's raw (x, y). This broke two things:
  - A "just inside the FOV edge" test using only a 2-degree margin was
    pushed outside the FOV by the offset - fixed by widening the margin
    to 10 degrees.
  - A distance-reporting test placed an obstacle at (3, 4) assuming it
    would be visible, but its ~53-degree bearing actually falls outside
    the 90-degree FOV (±45 degrees) entirely, causing an `IndexError` on
    an empty detections list - fixed by repositioning to (4, 3), same
    3-4-5 distance but a ~37-degree bearing that stays within the FOV.
  - **Takeaway**: once a "camera" or "sensor" has any mounting offset
    from the vehicle's raw pose (as is physically realistic), test
    scenarios computed purely from the vehicle's (x, y, theta) can silently
    fall outside expected ranges (FOV edges, thresholds) that would have
    held true if measured from the vehicle's exact origin. Tests probing
    edge cases near a boundary need enough margin to account for this, or
    should explicitly account for the offset in their setup.

- **Stale test after a Stage 6 field addition (not a Stage 6 bug per
  se)**: `test_dynamic_obstacles.py::test_to_dict_returns_serializable_list`,
  written in Stage 4, asserted an exact key set (`{"x", "y", "radius"}`)
  for `DynamicObstacle.to_dict()`. Adding `extrusion_height` in this
  stage broke that exact-match assertion, even though the change was an
  intentional, backward-compatible addition. Fixed by updating the
  expected key set to include `"extrusion_height"`.
  - **Takeaway**: tests asserting an *exact* set of dict keys are more
    brittle than tests asserting *specific keys are present* - the
    latter tolerates additive changes gracefully, which are common as a
    project grows across stages. Worth considering for future dict-shape
    assertions in this codebase.

## Open Questions / Decisions to Revisit

- **Vertical projection is a simplified approximation**: `_vertical_extent_px`
  in `object_detection.py` uses a simplified perspective approximation
  rather than a full pinhole camera projection matrix (as Three.js itself
  uses internally for the actual 3D rendering). This is acceptable for an
  illustrative bounding box overlay, but means the overlay's vertical
  extent won't perfectly match the true rendered silhouette's vertical
  bounds pixel-for-pixel - only horizontal position/width were verified
  precisely enough to catch and fix the mirroring bug above.
- **Camera intrinsics duplicated between frontend and backend**: FOV,
  image dimensions, and mount offset constants are defined once in
  `core/config.py` (backend) and manually mirrored as constants in
  `camera-view.js` (frontend) with comments noting they "must match."
  There's no single source of truth enforcing this - if one side is
  tuned without updating the other, the 3D render and the detection
  overlay would silently drift out of alignment. A follow-up could have
  the frontend fetch these values from a small config endpoint instead
  of hardcoding them twice.
- **No occlusion handling in detection**: `object_detection.py` doesn't
  check whether an obstacle is hidden behind another closer obstacle -
  every obstacle within FOV and range gets a bounding box, even if it
  would be fully occluded in the actual 3D render. A real vision system
  (or even a more careful geometric simulation) would need depth-based
  occlusion culling; this was left out as it wasn't essential to the
  stage's illustrative goal.
- **Detections computed from ground-truth pose, not `slam_pose` or the
  Stage 2 fused estimate**: `GET /api/detections` uses `state["pose"]`
  (ground truth) rather than either Stage 2's Kalman estimate or Stage
  5b's SLAM pose. This is consistent with LiDAR/Encoder/IMU also being
  computed from ground truth in earlier stages (the sensors themselves
  are "real," even though localization built on top of them is
  estimated) - worth keeping in mind if this is ever extended to feed
  into a localization or avoidance pipeline downstream, where using an
  estimated pose instead might be more representative of a real system.

## Project Status

With Stage 6 complete, all stages from the original roadmap (Stage
0 through the explicitly-optional Stage 6) have been implemented and
verified, both via automated tests (203/203 passing) and manual
in-browser verification. The platform now covers: simulation core,
virtual sensors, localization with sensor fusion, path planning with
algorithm comparison, trajectory following with dynamic obstacle
avoidance, occupancy grid mapping and simplified SLAM, and a 3D virtual
camera with synthetic object detection - the full breadth of robotics,
simulation, and software engineering concepts originally scoped in
`stage0-notes.md`'s "Value of the Project" section.

Remaining possibilities not pursued (loop closure for SLAM, photorealistic
rendering, a dedicated benchmarking/evaluation dashboard) remain
documented as optional future extensions across the individual stage
notes, rather than as unfinished required work.
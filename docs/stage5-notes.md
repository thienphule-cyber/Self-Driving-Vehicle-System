# Stage 5 — Mapping (5a: Occupancy Grid, 5b: Simplified SLAM)

## Goal

Give the vehicle the ability to build a map of its environment from
LiDAR data, split into two sub-phases as planned in the project roadmap:

- **Stage 5a**: occupancy grid mapping using the vehicle's ground-truth
  pose - the localization problem is assumed solved, focusing purely on
  "what does the world look like."
- **Stage 5b (stretch goal)**: simplified SLAM - combining mapping with
  pose estimation, where neither is given ground truth, and the two
  correct each other via scan matching.

Both sub-phases were completed. Per the roadmap, 5b was treated as an
explicit stretch goal from the start - 5a alone was considered a complete,
presentable milestone, and 5b was only attempted because time allowed.

## Scope

In scope for Stage 5:

- **5a**: `OccupancyGrid` (`core/mapping/occupancy_grid.py`) - a log-odds
  occupancy grid updated from LiDAR scans taken at the vehicle's true
  pose, including free-space carving along each ray, not just marking hit
  points.
- **5a**: Frontend visualization of the grid as filled cells (occupied /
  free), with a toggle to hide free cells for clarity, and live stats
  (occupied/free/total known cell counts).
- **5b**: `match_scan_to_map()` (`core/mapping/scan_matching.py`) -
  correlative scan matching that scores candidate poses by how well the
  current LiDAR scan aligns with already-mapped occupied cells, used to
  correct a dead-reckoning pose estimate (`slam_pose`).
- **5b**: A second, fully independent occupancy grid (`slam_occupancy_grid`)
  built using only `slam_pose` - never ground truth - closing the
  map/pose feedback loop that defines SLAM.
- **5b**: Frontend visualization of the SLAM-built map (distinct color
  scheme) and pose estimate, toggled separately from the 5a map, plus a
  drift metric comparing `slam_pose` against ground truth.

Out of scope:

- Global relocalization / the "kidnapped robot" problem - scan matching
  only searches a small local neighborhood around the current estimate,
  assuming it's already roughly correct.
- Loop closure detection - no mechanism to recognize revisiting a
  previously-mapped area and correct accumulated drift across a large
  loop.
- Full covariance-based SLAM (e.g. EKF-SLAM, particle filter/FastSLAM) -
  the scan-matching approach here is a simplified, educational
  approximation, not a production-grade SLAM algorithm.

## Architecture Decisions

### 5a and 5b run as two fully independent pipelines

`Simulation` holds two separate occupancy grids (`occupancy_grid` for 5a,
`slam_occupancy_grid` for 5b) and two separate pose sources (`vehicle.pose`
ground truth for 5a, `slam_pose` for 5b). This was a deliberate choice
over building 5b "on top of" 5a: it means 5a remains a complete, correct,
independently-demoable stage regardless of whether 5b works well, and the
two maps can be visually compared side by side on the same canvas as
direct evidence of how much SLAM's self-estimated pose diverges from
ground truth.

### Correlative scan matching over point-to-point ICP

Classic ICP (finding point correspondences between two scans and solving
for the rigid transform between them) is fragile without a good initial
guess and needs careful handling of outliers/mismatches. Correlative scan
matching - scoring candidate poses by how well scan hit points land on
already-occupied cells in the existing map - was chosen instead because
it works directly with the occupancy grid representation already built in
5a, requires no explicit point correspondence step, and degrades
gracefully (a poor candidate pose just scores low, rather than causing a
matching failure).

### Local search only, not global

Candidate poses are small perturbations (position ± `SCAN_MATCH_POSITION_SEARCH_RANGE`,
heading ± `SCAN_MATCH_ANGLE_SEARCH_RANGE`) around the current `slam_pose`
estimate, not a search over the entire map. This assumes the dead-reckoning
propagation (from odometry, same as Stage 2) already gives a roughly
correct starting point each cycle - a reasonable assumption given the
vehicle isn't teleporting between scan-matching cycles.

### Correction guard (`should_apply_correction`)

Early in exploration, `slam_occupancy_grid` has very few occupied cells,
so nearly every candidate pose scores close to zero - picking the
"highest-scoring" pose among near-equal low scores would inject noise
rather than a meaningful correction. `should_apply_correction()` requires
the improvement over the baseline (current pose's own score) to exceed
`SCAN_MATCH_MIN_SCORE_IMPROVEMENT` before accepting a correction. This was
verified directly in `test_scan_matching.py::TestShouldApplyCorrection::test_guards_against_early_exploration_noise`.

### Scan matching runs at a reduced rate

Scoring ~245 candidate poses (default search grid) against every LiDAR
ray (360 rays) every single simulation step (50Hz) would be prohibitively
expensive. `SCAN_MATCH_INTERVAL_STEPS = 10` throttles matching to run
roughly every 200ms instead, striking a balance between responsiveness
and performance - see Open Questions for further tuning notes.

## Definition of Done

Stage 5 is considered complete when:

- [x] **5a**: `OccupancyGrid` correctly performs log-odds updates from
      LiDAR scans, including free-space carving (not just marking hit
      points), respects the vehicle's heading when projecting rays, and
      classifies cells as free/occupied/unknown based on probability
      thresholds.
- [x] **5a**: `/api/state` exposes the built map (`mapping` field), and
      the frontend renders it as an incrementally-revealed grid of cells,
      visually distinct from ground-truth static/dynamic obstacles.
- [x] **5b**: `match_scan_to_map()` correctly scores pose candidates
      (verified: true-position poses score higher than clearly-wrong
      poses, best score is never below baseline, empty/unmapped areas
      score neutrally rather than as "confidently free").
- [x] **5b**: `should_apply_correction()` correctly gates corrections,
      rejecting negligible or negative score improvements.
- [x] **5b**: `Simulation` maintains `slam_pose` and `slam_occupancy_grid`
      fully independently of ground truth, propagated via odometry
      increments and corrected via scan matching on a throttled interval.
- [x] **5b**: `/api/state` exposes SLAM data (`slam` field: pose estimate,
      match score, built map), and the frontend renders it with a
      distinct color scheme, toggleable independently from the 5a map,
      alongside a live drift metric vs. ground truth.
- [x] Unit tests cover `OccupancyGrid` and scan matching in isolation
      (`test_occupancy_grid.py`, `test_scan_matching.py`) - all passing
      (181/181 total tests).
- [x] Manually verified in-browser: the 5a map incrementally reveals
      itself and aligns with true obstacle shapes as the vehicle explores;
      the 5b SLAM map and pose track ground truth with visibly bounded
      drift (not unbounded growth) over extended driving, confirmed by
      comparing against a temporarily-disabled-correction baseline.

## Bugs Encountered and Fixes

- **Free-cell log-odds too weak to cross the classification threshold**:
  `OCCUPANCY_LOG_ODDS_FREE` was initially set to `-0.4`, which converts to
  probability ≈ 0.40 via the sigmoid - still above
  `OCCUPANCY_FREE_THRESHOLD = 0.3`, so a single ray pass wasn't enough to
  classify a cell as "free" (it stayed "unknown"). This was inconsistent
  with the occupied side, where `OCCUPANCY_LOG_ODDS_OCCUPIED = 0.85`
  converts to ≈ 0.70, just crossing `OCCUPANCY_OCCUPIED_THRESHOLD = 0.7`.
  Fixed by making `OCCUPANCY_LOG_ODDS_FREE = -0.85`, symmetric with the
  occupied value, so a single ray pass is sufficient on both sides -
  caught by `test_ray_that_hits_marks_path_free` and
  `test_ray_that_reaches_max_range_still_marks_path_free`.

- **Test assertion conflated "unmapped" with "confidently free" (not a
  code bug)**: `test_empty_map_gives_zero_score_everywhere` expected a
  completely unmapped grid to score `0.0`, but an unknown cell's
  log-odds (0.0) converts to probability 0.5 (neutral), not 0.0
  (confidently free) - `0.0` and "unknown" are different concepts in
  log-odds occupancy mapping. Fixed by correcting the test's expectation
  to `0.5` and renaming it to
  `test_empty_map_gives_neutral_score_everywhere` to reflect the correct
  semantics.
  - **Takeaway**: in log-odds occupancy grids, "no information" (log-odds
    0, probability 0.5) is a distinct state from "confidently free"
    (very negative log-odds, probability near 0) - conflating the two is
    an easy conceptual mistake, and this project made it twice (once in
    `occupancy_grid.py`'s free-threshold tuning, once in a scan-matching
    test's expectations) before the distinction was made explicit here.

## Open Questions / Decisions to Revisit

- **Payload growth over time**: both `mapping` and `slam.map` grow as
  more cells become known, and `/api/state` is polled continuously (same
  REST-polling pattern since Stage 0). For this project's small map this
  hasn't caused noticeable issues, but a larger environment would likely
  need either delta updates (only send newly-changed cells) or a switch
  to WebSocket streaming - the same open question first raised in
  `stage1-notes.md` for LiDAR data, now compounded by two more
  growing payloads.
- **Scan matching performance headroom**: `SCAN_MATCH_INTERVAL_STEPS`,
  the search range/step parameters, and the 360-ray LiDAR resolution were
  tuned empirically to stay responsive on this project's small map. A
  larger or more obstacle-dense environment would likely need either a
  coarser search grid, a reduced ray count for matching purposes
  specifically (independent of the full LiDAR resolution used elsewhere),
  or a smarter search strategy (e.g. coarse-to-fine, as real correlative
  scan matchers typically use) instead of the current flat grid search.
- **No loop closure**: if the vehicle were to drive a large loop and
  return to a previously-mapped area, nothing here would detect that and
  correct accumulated drift across the loop - `slam_pose` could
  plausibly drift into a systematic offset that repeated local scan
  matching alone cannot fully correct, since each correction is only ever
  evaluated against the local search window, not against the possibility
  of a large one-time correction from recognizing "I've been here before."
  This is a well-known limitation of purely local scan-matching SLAM and
  a natural next step if pursued further.
- **5b's map quality is inherently bounded by 5a's**: since `slam_pose`
  has some residual drift even with correction, `slam_occupancy_grid`'s
  cell classifications are visibly "noisier" (a given obstacle's occupied
  cells are more spread out / less crisply shaped) than 5a's ground-truth
  map. This is expected and worth explicitly calling out if this stage is
  presented or written up, as it's a natural and honest illustration of
  why SLAM is harder than mapping-with-known-pose.

## Next Stage

Stage 5b was the last planned stretch goal in the original roadmap. With
Stage 5 complete, the core progression (Stages 0-5) covers: simulation
core, sensors, localization, path planning, trajectory following with
avoidance, and mapping/SLAM - the full breadth originally scoped for the
project. Remaining possibilities (camera simulation via 3D rendering,
loop closure, a more rigorous evaluation/benchmarking dashboard) were
explicitly framed as optional future extensions rather than required
next stages from the start of the project (see `stage0-notes.md`'s
original roadmap).
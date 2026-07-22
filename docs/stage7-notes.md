# Stage 7 — Analytics Dashboard & Algorithm Benchmarking

## Goal

Close out the project's original roadmap by building the evaluation
layer promised from the very beginning (see `stage0-notes.md`'s "Value
of the Project" section): collect the metrics already being produced
across Stages 0-6 - completion time, path length, collision count, and
localization/SLAM drift - into a live dashboard for interactive sessions,
and a headless batch-runner for statistically comparing planning
algorithms across many repeated trials, far faster than driving through
the browser would allow.

This is the final planned stage. With it complete, the platform now
covers the full breadth originally scoped: simulation core, sensors,
localization, path planning, trajectory following with avoidance,
mapping/SLAM, a 3D virtual camera, and now evaluation/comparison tooling.

## Scope

In scope for Stage 7:

- `MetricsRecorder` (`core/analytics/metrics_recorder.py`): tracks
  elapsed time, path length (integrated from actual pose deltas, not
  straight-line distance), collision count (edge-detected, not counted
  per step), and average localization/SLAM drift for a single run -
  whether that run is a live web session or one trial in a batch.
- `check_collision()`: a simple circle/rectangle overlap test between
  the vehicle's body and any obstacle (static or dynamic), reused by
  both the live recorder and the batch runner.
- `run_single_trial()` / `run_benchmark()` (`core/analytics/batch_runner.py`):
  headless, no-Flask, no-frontend repeated simulation runs - plans a
  path with a given algorithm, drives it autonomously, and records
  metrics, run many times per algorithm for statistical comparison
  (mean/stdev across trials).
- `run_benchmark.py`: a standalone CLI entry point (separate from
  `main.py`) for running benchmarks and printing/saving a comparison
  table, entirely independent of the web server.
- `GET /api/metrics` / `POST /api/metrics/reset`: exposes live-session
  metrics to the frontend, tracked continuously by the running
  `Simulation` instance since Stage 0's `Simulation.step()` loop.
- Frontend: an "Analytics" panel (placed near the top of the side panel,
  given its summary importance) showing live metrics with a reset button,
  plus a pointer to `run_benchmark.py` for batch comparisons rather than
  building batch-run triggering into the web UI itself.

Out of scope for Stage 7:

- Triggering batch benchmarks from the web UI - this remains a CLI-only
  workflow (`python run_benchmark.py`), since batch runs are fundamentally
  incompatible with the real-time, single-`Simulation`-instance
  architecture the web server uses; running many trials as fast as
  possible requires bypassing the 20Hz polling loop and wall-clock
  synchronization entirely.
- Historical metrics persistence across server restarts - live-session
  metrics reset whenever `python main.py` restarts, matching the
  in-memory, non-persistent nature of `Simulation` since Stage 0.
- Advanced statistical analysis (confidence intervals, significance
  testing) beyond mean/standard deviation - `run_benchmark.py` reports
  simple descriptive statistics, sufficient for the project's evaluation
  goals without requiring a dependency like numpy/scipy.

## Architecture Decisions

### Live metrics and batch metrics share `MetricsRecorder`, but never share instances

`Simulation` owns one `MetricsRecorder` for the lifetime of a live web
session, updated every `step()` call. `batch_runner.py` creates a fresh
`MetricsRecorder` (and a fresh `Simulation`) per trial. Using the same
class in both places avoids duplicating the (already fairly involved)
collision-edge-detection and drift-averaging logic, while keeping the two
usage contexts - "one long continuous session" vs. "many short isolated
trials" - fully independent of each other, verified by
`test_metrics_recorder.py::TestReset` and the batch runner's per-trial
fresh `Simulation()` construction.

### Batch runs bypass the Flask/API layer entirely

`run_single_trial()` constructs and drives a `Simulation` object
directly, calling `.step()` in a tight loop with no `time.sleep()` and no
HTTP round-trips - the same way `tests/test_simulation.py` already does.
This was necessary for the stage's actual goal (statistical comparison
across many trials, quickly) to be practical: driving even a handful of
trials through the browser at real-time speed would take minutes, not
seconds. `run_benchmark.py` is a separate CLI entry point rather than a
new Flask route, since triggering a long-running, blocking computation
from an HTTP request handler would stall the live simulation loop
running in the same process.

### Collision counting uses edge detection

`MetricsRecorder.update()` only increments `collision_count` on the
transition from not-colliding to colliding, not on every step spent
overlapping an obstacle. Counting per-step would make a single sustained
contact (which could last many simulation steps at 50Hz) register as
dozens or hundreds of "collisions," making the metric meaningless for
comparison purposes. Verified directly by
`test_metrics_recorder.py::TestCollisionCounting::test_single_sustained_collision_counts_once`.

### `run_benchmark.py` prints a table and can optionally save full JSON

The console output focuses on the aggregated comparison table (what a
user actually wants to see quickly), while `--output results.json` saves
the complete per-trial data for anyone wanting to do further analysis
outside this project (e.g. importing into a spreadsheet or notebook) -
following the same "give a readable summary, but don't throw away the
underlying data" principle used elsewhere in the project (e.g. Stage 3's
comparison panel showing summary stats while still exposing full
per-algorithm results in the API response).

## Definition of Done

Stage 7 is considered complete when:

- [x] `check_collision()` correctly detects overlap for both circle and
      rectangle obstacles, with no false positives when clearly separated.
- [x] `MetricsRecorder` correctly accumulates elapsed time and path
      length, counts collisions by event (not by step), and computes
      average drift only from samples actually provided (returning
      `None`, not `0`, when no drift data was given).
- [x] `run_single_trial()` correctly plans, drives, and records metrics
      for a single trial, handling planning failure, autonomous-drive
      start failure, and the `max_steps` safety cap gracefully.
- [x] `run_benchmark()` correctly aggregates multiple trials per
      algorithm into mean/stdev summaries, handling the all-trials-failed
      case without crashing.
- [x] `run_benchmark.py` runs from the command line independently of the
      Flask server, prints a readable comparison table, and can save full
      results to JSON.
- [x] `GET /api/metrics` and `POST /api/metrics/reset` correctly expose
      and reset live-session metrics tracked by the running `Simulation`.
- [x] The frontend Analytics panel displays live metrics, updates
      correctly on reset, and does not interfere with (or get interfered
      with by) `run_benchmark.py` runs, which operate on entirely separate
      `Simulation` instances.
- [x] Unit tests cover `MetricsRecorder`, collision detection, and the
      batch runner (`test_metrics_recorder.py`, `test_batch_runner.py`).
- [x] Manually verified in-browser: elapsed time and path length
      accumulate correctly during driving, collision count increments
      exactly once per contact event, and reset correctly zeroes all
      metrics immediately.
- [x] Manually verified via CLI: `run_benchmark.py` completes in seconds
      (not minutes) for multiple trials across all three algorithms,
      Dijkstra and A* report matching path lengths with A* generally
      planning faster, and RRT's results vary between runs as expected
      for a randomized algorithm.

## Bugs Encountered and Fixes

- **Vehicle pose never matched the requested benchmark `start` point**:
  `run_single_trial()` planned a path from an arbitrary `start` point but
  never actually moved the vehicle there - `Simulation()` always
  initializes the vehicle at `(0, 0, 0)` regardless of what `start` was
  passed to the planner. This caused Pure Pursuit to spend the entire
  trial driving from the origin toward a path that began somewhere else
  entirely, frequently never converging within `max_steps` (observed:
  `path_length_meters ≈ 9.98` for a planned path of only `0.4` meters,
  with the trial exhausting all 500 steps without completing).
  - **Why it never surfaced through the browser**: the web frontend
    (`planning-client.js`, since Stage 3) always uses the vehicle's
    *current* pose as the planning start point - there is no UI path that
    requests a plan from an arbitrary point disconnected from where the
    vehicle actually is. The mismatch only became visible once
    `batch_runner.py` allowed specifying an arbitrary `start` independent
    of vehicle state, which is a legitimate and necessary capability for
    benchmarking (comparing algorithms from various start/goal pairs) but
    exposed an implicit assumption ("planning start == vehicle's current
    position") that had been implicitly true everywhere else in the
    project up to this point.
  - **Debugging approach**: rather than waiting on the full (slower)
    `pytest tests/test_batch_runner.py` run, the issue was isolated via
    direct Python REPL calls to `run_single_trial()` with a small
    `max_steps`, then a manual step-by-step pose printout every N steps -
    which immediately showed the vehicle's actual position diverging
    wildly from the planned path's coordinates from step 0 onward.
  - **Fix**: explicitly set `simulation.vehicle.pose.x/y` to `start`
    immediately after constructing the `Simulation`, before planning or
    driving begins.
  - **Takeaway**: "planning start" and "vehicle's actual position" are
    two independent concepts that happened to always coincide in every
    prior stage's usage pattern, which silently hid the fact that nothing
    enforced them being the same. Any new code path that decouples
    assumptions like this (as a benchmarking/testing tool naturally does,
    by exercising cases a live UI never would) is a good place to expect
    - and specifically test for - this class of bug.

## Open Questions / Decisions to Revisit

- **No persistence across restarts**: both live-session metrics and
  batch benchmark results (unless explicitly saved via `--output`) are
  lost when the relevant process ends. For a longer-running project or a
  more formal evaluation writeup, saving live-session metrics
  periodically (or on-demand from the dashboard, not just via the CLI's
  `--output` flag) would be a natural extension.
- **RRT's variability is real, not a bug, but affects `run_benchmark.py`
  interpretation**: because RRT is unseeded (deliberately, to reflect its
  true randomized nature rather than test-style reproducibility), running
  the same benchmark command twice will generally *not* reproduce
  identical RRT numbers, even though Dijkstra/A* will. This is
  intentional and matches `test_rrt.py`'s established precedent (Stage
  3), but is worth calling out explicitly in any write-up presenting
  benchmark results, so RRT's run-to-run variation isn't mistaken for
  measurement noise or a bug.
- **`check_collision()` duplicates geometry already present elsewhere**:
  the circle/rectangle overlap logic here is conceptually similar to (but
  independently implemented from) collision-adjacent geometry in
  `core/planning/grid_map.py` (Stage 3, obstacle inflation for planning)
  and `core/avoidance/potential_field.py` (Stage 4, distance-based
  repulsion). They serve different purposes (binary collision detection
  vs. grid occupancy vs. continuous repulsive force) and were kept
  separate rather than unified behind a shared geometry utility module -
  a reasonable simplification for this project's scope, but a candidate
  for consolidation if the codebase were to grow further.
- **Benchmark trial count vs. runtime tradeoff**: `BENCHMARK_MAX_STEPS`
  and `BENCHMARK_DEFAULT_TRIALS` were chosen empirically to keep
  `run_benchmark.py` fast on this project's small map. A larger or more
  obstacle-dense map (as might result from extending Stage 5's mapping
  work) would need these reconsidered to avoid either excessively long
  benchmark runs or trials timing out via `max_steps` before genuinely
  failing to reach the goal.

## Project Status

With Stage 7 complete, all eight stages (0 through 7) of the originally
planned roadmap - laid out in full at the very start of the project in
`stage0-notes.md` - have been implemented, tested (automated unit tests
across every stage, plus manual in-browser and CLI verification for
each), and documented. The platform delivers on its original goal stated
in `README.md`: not just a visual simulation, but a development and
evaluation platform for autonomous vehicle navigation algorithms, built
entirely from scratch without relying on existing frameworks like ROS2,
Gazebo, or RViz, while running directly in a modern web browser.

No further stages are planned. Possibilities noted as optional future
work across individual stage notes (SLAM loop closure, photorealistic
camera rendering, historical metrics persistence, a more rigorous
statistical evaluation suite) remain available as natural next steps
should the project be extended further, but are not required to consider
the platform complete relative to its original scope.
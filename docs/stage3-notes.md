# Stage 3 — Path Planning

## Goal

Add path planning capability on top of the known, static map already
defined in `core/world.py` (unchanged since Stage 0): Dijkstra, A*, and
RRT, operating through a shared interface so results can be compared
side by side. By the end of this stage, a user should be able to click
anywhere on the canvas to set a destination, see a computed path drawn
from the vehicle's current position, and compare the three algorithms'
performance (planning time, path length, nodes explored) in a dedicated
panel.

This stage does not implement trajectory following or dynamic obstacle
avoidance - the vehicle does not actually drive along the planned path
yet. That comes in Stage 4.

## Scope

In scope for Stage 3:

- Grid discretization of the static world (`core/planning/grid_map.py`),
  used by Dijkstra and A*.
- Dijkstra's algorithm on the grid.
- A* on the grid, using an admissible Euclidean-distance heuristic.
- RRT operating directly on continuous space (no grid), used as the
  contrast case: a randomized, non-optimal, sampling-based planner.
- A shared `PlanningResult` type so all three algorithms are
  interchangeable from the API/frontend's perspective.
- A new API route (`POST /api/plan`), since planning is a discrete
  request/response action, not continuous polled state like Stage 0-2.
- Frontend: click-to-set-destination, path visualization (color-coded per
  algorithm), and a comparison table (time, path length, nodes explored,
  fastest/shortest-path summary).

Out of scope for Stage 3 (deferred to later stages):

- Actually driving the vehicle along the planned path (trajectory
  following via a controller) → Stage 4.
- Dynamic obstacles / local obstacle avoidance layered on top of the
  global plan → Stage 4.
- Re-planning when the map changes (the world is still static, unchanged
  since Stage 0).

## Architecture Decisions

### Grid discretization strategy

- `GridMap` precomputes the full occupancy grid once at `Simulation`
  startup (`core/planning/grid_map.py`), not on every planning request,
  since the world's obstacles are static. This keeps `/api/plan` requests
  fast even though building the occupancy grid itself has a one-time cost.
- Occupancy is inflated by `PLANNING_SAFETY_MARGIN` (reusing
  `VEHICLE_RADIUS` from Stage 0), so planned paths leave clearance for the
  vehicle's physical size rather than hugging obstacle edges exactly.
- 8-connected neighbors with diagonal step cost `sqrt(2)` (not `1`), so
  path lengths reflect true Euclidean distance rather than an inflated
  grid-step count.

### Why RRT does not use the grid

RRT samples and collision-checks directly against the World's continuous
obstacle geometry (`core/planning/rrt.py`), rather than the discretized
grid used by Dijkstra/A*. This was a deliberate choice to keep RRT
representative of how it's used in practice (continuous configuration
spaces), and to make the algorithm comparison meaningful: RRT's behavior
(non-optimal, randomized, no discretization error) is a genuinely
different approach, not just "Dijkstra with extra steps."

### Shared result interface

All three planners return a `PlanningResult` (`core/planning/planner_base.py`)
with the same fields (`success`, `path`, `planning_time_seconds`,
`nodes_explored`, `path_length_meters`, `algorithm`), even though:
- Dijkstra/A*'s `nodes_explored` counts grid cells popped from the priority
  queue.
- RRT's `nodes_explored` counts total sampling iterations (including
  rejected samples that hit obstacles or went out of bounds).

These are not perfectly equivalent measures of "work done," but both
represent a reasonable proxy for computational effort within each
algorithm's own paradigm, and are documented as such rather than treated
as directly comparable ground truth.

### New API route

Unlike Stage 1/2 (which extended the existing `/api/state` payload),
Stage 3 introduces `POST /api/plan`. Rationale: planning is a discrete,
on-demand action triggered by a specific request (start, goal, algorithm),
not continuous state that should be recomputed and broadcast every
simulation timestep. A `"all"` algorithm option lets the frontend request
all three planners in a single request/response cycle for the comparison
table, rather than firing three separate HTTP requests.

### No locking needed for planning requests

`/api/plan` does not use the `Simulation` instance's `threading.Lock`
(unlike `/api/state` and `/api/control`), since it only reads `world` and
`grid_map`, both immutable after `Simulation.__init__()`. This keeps
planning requests from blocking or being blocked by the background
simulation loop.

## Definition of Done

Stage 3 is considered complete when:

- [x] `GridMap` correctly discretizes the world, converts between world
      and grid coordinates, and computes occupancy (including safety
      margin inflation) from circle and rectangle obstacles.
- [x] `dijkstra.plan()` finds a path when one exists, fails gracefully
      when start/goal are blocked or unreachable, and correctly avoids
      obstacles.
- [x] `a_star.plan()` matches Dijkstra's path length on the same grid
      (both are optimal), while exploring no more nodes than Dijkstra
      thanks to its heuristic.
- [x] `rrt.plan()` finds a valid, collision-free path in continuous space,
      fails gracefully with too few iterations or a blocked start/goal,
      and produces reproducible results given a fixed random seed.
- [x] `POST /api/plan` correctly validates input, dispatches to the
      requested algorithm (or all three for `"all"`), and returns the
      expected response shape.
- [x] The frontend allows click-to-set-destination, draws the resulting
      path(s) color-coded by algorithm, and displays start/goal markers.
- [x] The "Path Planning" panel shows a live comparison table (found,
      time, length, nodes) and a fastest/shortest-path summary when in
      "Compare all" mode.
- [x] Unit tests cover `GridMap`, Dijkstra, A*, and RRT, including a
      direct A*-vs-Dijkstra comparison test verifying equal path length
      and A*'s reduced node exploration.
- [x] Manually verified in-browser: all interactions (click, algorithm
      switch, clear, compare-all, blocked-destination handling) behave
      as expected.

## Open Questions / Decisions to Revisit

- **Trajectory following not yet implemented**: the planned path is
  currently just visualized, not driven. Stage 4 will need a controller
  (e.g. Pure Pursuit) to actually follow it, plus local obstacle avoidance
  for dynamic obstacles not present in the static map.
- **Start point selection is implicit**: `start` always defaults to the
  vehicle's current position at the moment of the click; there is no UI
  to set a custom start point independent of the vehicle. Acceptable for
  this stage's purpose (comparing algorithms from "where the vehicle is
  now"), but may be worth adding if the comparison panel needs to test
  arbitrary start/goal pairs later.
- **RRT parameter sensitivity**: `RRT_STEP_SIZE`, `RRT_GOAL_SAMPLE_RATE`,
  and `RRT_MAX_ITERATIONS` were tuned empirically to reliably succeed on
  the current small map (10x10m, few obstacles). These may need retuning
  if the map grows significantly in later stages (e.g. Stage 5's mapping
  work introduces more complex environments).
- **`nodes_explored` is not directly comparable between grid-based and
  sampling-based planners** (see Architecture Decisions above) - worth
  keeping in mind if this metric is used in a written report or
  evaluation, to avoid implying a false apples-to-apples comparison.
- **Static map only**: planning currently assumes the world never changes
  after `Simulation` startup (the grid map is built once). If Stage 4's
  dynamic obstacles are meant to also affect *global* planning (not just
  local avoidance), the grid map would need to become rebuildable at
  runtime.

## Next Stage

→ Stage 4: Trajectory following (e.g. Pure Pursuit controller) along a
planned path, plus dynamic obstacle avoidance layered on top of the
global plan (e.g. Potential Field or VFH). See `stage4-notes.md` (to be
created).
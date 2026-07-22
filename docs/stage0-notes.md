# Stage 0 — Simulation Core Foundation

## Goal

Build the minimal but complete foundation of the simulation platform before
adding any "intelligence" (sensors, planning, control). By the end of this
stage, a vehicle should be movable on a 2D map via keyboard input, rendered
in real time in the browser, with the simulation loop decoupled from the
render loop.

This stage establishes the architecture that every later stage will build on
top of, without requiring structural changes.

## Scope

In scope for Stage 0:

- Fixed-timestep simulation loop (decoupled from browser's render loop)
- 2D world representation (map boundaries, static obstacles)
- Differential Drive kinematic model
- Manual vehicle control via keyboard input (linear velocity `v`, angular
  velocity `ω`)
- Basic API layer exposing simulation state to the frontend
- 2D Canvas rendering of the vehicle and the world

Out of scope for Stage 0 (deferred to later stages):

- Ackermann Steering model (Stage 0 uses Differential Drive only)
- Any virtual sensors (LiDAR, Camera, IMU, Encoder) → Stage 1
- Localization / mapping → Stage 2 / Stage 5
- Path planning algorithms → Stage 3
- Obstacle avoidance → Stage 4
- Metrics collection and analytics dashboard → Stage 7

## Architecture Decisions

### Backend (Python)

- **`backend/core/`** contains the simulation engine, fully independent from
  the web/API layer. It must be runnable and testable without a frontend.
- **`simulation.py`** owns the fixed-timestep update loop. Timestep is
  decoupled from wall-clock render rate to keep physics deterministic.
- **`vehicle.py`** implements the kinematic model. Differential Drive is
  implemented first because it is simpler than Ackermann Steering and is
  sufficient to validate the simulation loop end-to-end.
- **`world.py`** holds the map: boundaries and static obstacles, represented
  as simple geometric shapes (rectangles/circles) for now.
- **`state.py`** is the single source of truth for simulation state (vehicle
  pose, velocity, timestamp) that the API layer reads from.
- **`config.py`** centralizes constants (timestep duration, map size, vehicle
  dimensions) to avoid magic numbers scattered across modules.

### API Layer

- Kept separate from `core/` so the communication method (REST polling now,
  WebSocket streaming later for real-time sensor data in Stage 1) can change
  without touching simulation logic.
- Initial version: simple HTTP endpoints — one to fetch current state, one to
  send control commands (`v`, `ω`).

### Frontend (Vanilla HTML/CSS/JS)

- No build tooling, no framework — plain HTML/CSS/JS, copy-paste friendly.
- **`renderer.js`** is responsible only for drawing (vehicle, world) on the
  Canvas element.
- **`api-client.js`** is responsible only for network communication with the
  backend.
- **`controls.js`** captures keyboard input and forwards control commands to
  the API client.
- **`main.js`** wires everything together and drives the render loop via
  `requestAnimationFrame`.
- This separation of concerns means later stages (e.g., drawing LiDAR rays,
  trajectories) only require extending `renderer.js`.

## Definition of Done

Stage 0 is considered complete when:

- [x] The simulation loop runs at a fixed timestep independent of frame rate.
- [x] The Differential Drive model correctly updates vehicle pose `(x, y, θ)`
      given `(v, ω)` inputs.
- [x] The API layer serves the current simulation state and accepts control
      commands.
- [x] The frontend renders the vehicle and world on a Canvas element.
- [x] Keyboard input (e.g., arrow keys / WASD) controls the vehicle in real
      time through the full loop: input → API → core update → state → render.
- [x] Unit tests cover the kinematic model (`test_vehicle.py`) and the
      simulation loop (`test_simulation.py`).

## Open Questions / Decisions to Revisit

- Communication method for Stage 1 (LiDAR data volume may require WebSocket
  instead of REST polling).
- Whether world/map data should be static (hardcoded) or loaded from a
  config/JSON file — likely worth moving to a JSON map definition before
  Stage 3 (path planning) needs more complex maps.
- Coordinate system convention (origin position, units) should be finalized
  now and documented here, since every later module (sensors, planners,
  mapping) depends on it.

## Next Stage

→ Stage 1: Virtual Sensors (LiDAR, Encoder, IMU). See `stage1-notes.md`
(to be created).
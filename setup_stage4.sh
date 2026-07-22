#!/bin/bash
# setup_stage4.sh
# Adds the folder/file structure for Stage 4 (Trajectory Following +
# Dynamic Obstacle Avoidance) on top of the existing Stage 0-3 structure.
# Run this from the project root: ./setup_stage4.sh
#
# Scope for this stage (see docs/stage4-notes.md once written):
# - Pure Pursuit controller: drives the vehicle along a planned path
#   (output of Stage 3) by converting it into (linear, angular) commands
# - Dynamic obstacles: obstacles that move over time, separate from the
#   static obstacles already in core/world.py
# - Local avoidance: Potential Field (or VFH) running alongside the
#   global planner, reacting to dynamic obstacles the global plan didn't
#   account for
# - Frontend: "autonomous drive" mode toggle, visualization of dynamic
#   obstacles and the local avoidance influence

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="${PROJECT_ROOT}/backend"
FRONTEND_DIR="${PROJECT_ROOT}/frontend"

echo "Adding Stage 4 structure..."

# ---------- Backend: control module (trajectory following) ----------

mkdir -p "${BACKEND_DIR}/core/control"

touch "${BACKEND_DIR}/core/control/__init__.py"
touch "${BACKEND_DIR}/core/control/pure_pursuit.py"   # Path-following controller

# ---------- Backend: avoidance module (local/dynamic) ----------

mkdir -p "${BACKEND_DIR}/core/avoidance"

touch "${BACKEND_DIR}/core/avoidance/__init__.py"
touch "${BACKEND_DIR}/core/avoidance/dynamic_obstacles.py"  # Moving obstacles, separate from static World
touch "${BACKEND_DIR}/core/avoidance/potential_field.py"    # Local avoidance algorithm

# ---------- Backend: tests ----------

touch "${BACKEND_DIR}/tests/test_pure_pursuit.py"
touch "${BACKEND_DIR}/tests/test_dynamic_obstacles.py"
touch "${BACKEND_DIR}/tests/test_potential_field.py"

# ---------- Frontend: autonomous drive UI ----------

# renderer.js, main.js already exist - they will be extended.
# New file: logic for toggling autonomous drive mode and tracking its state.
touch "${FRONTEND_DIR}/js/autonomous-drive.js"

# ---------- Docs ----------

touch "${PROJECT_ROOT}/docs/stage4-notes.md"

echo "Stage 4 structure created successfully."
echo ""
echo "New backend files:"
echo "  backend/core/control/__init__.py"
echo "  backend/core/control/pure_pursuit.py"
echo "  backend/core/avoidance/__init__.py"
echo "  backend/core/avoidance/dynamic_obstacles.py"
echo "  backend/core/avoidance/potential_field.py"
echo "  backend/tests/test_pure_pursuit.py"
echo "  backend/tests/test_dynamic_obstacles.py"
echo "  backend/tests/test_potential_field.py"
echo ""
echo "New frontend files:"
echo "  frontend/js/autonomous-drive.js"
echo ""
echo "New docs:"
echo "  docs/stage4-notes.md"
echo ""
echo "Note: core/simulation.py, core/state.py, api/routes.py, renderer.js,"
echo "controls.js, main.js, index.html, and style.css will be EXTENDED in"
echo "this stage, not replaced. This stage likely needs a new API route"
echo "(e.g. POST /api/autonomous-drive/start|stop) to toggle autonomous"
echo "mode, since it changes how control commands are generated (planner +"
echo "controller instead of keyboard input)."
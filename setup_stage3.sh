#!/bin/bash
# setup_stage3.sh
# Adds the folder/file structure for Stage 3 (Path Planning) on top of the
# existing Stage 0 + Stage 1 + Stage 2 structure. Run this from the
# project root: ./setup_stage3.sh
#
# Scope for this stage (see docs/stage3-notes.md once written):
# - Dijkstra and A* on a discretized grid representation of the world
# - RRT (Rapid-exploring Random Tree) on continuous space
# - A shared "planner" interface so algorithms are interchangeable
# - Frontend: click-to-set destination, path visualization, and
#   side-by-side algorithm comparison (time, path length, nodes explored)

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="${PROJECT_ROOT}/backend"
FRONTEND_DIR="${PROJECT_ROOT}/frontend"

echo "Adding Stage 3 structure..."

# ---------- Backend: planning module ----------

mkdir -p "${BACKEND_DIR}/core/planning"

touch "${BACKEND_DIR}/core/planning/__init__.py"
touch "${BACKEND_DIR}/core/planning/grid_map.py"     # Discretizes the World into a grid for Dijkstra/A*
touch "${BACKEND_DIR}/core/planning/dijkstra.py"     # Dijkstra's algorithm on the grid
touch "${BACKEND_DIR}/core/planning/a_star.py"       # A* algorithm on the grid
touch "${BACKEND_DIR}/core/planning/rrt.py"          # RRT on continuous space
touch "${BACKEND_DIR}/core/planning/planner_base.py" # Shared interface/result type for all planners
touch "${BACKEND_DIR}/core/planning/metrics.py"      # Path length, planning time, nodes explored, etc.

# ---------- Backend: tests for planning ----------

touch "${BACKEND_DIR}/tests/test_grid_map.py"
touch "${BACKEND_DIR}/tests/test_dijkstra.py"
touch "${BACKEND_DIR}/tests/test_a_star.py"
touch "${BACKEND_DIR}/tests/test_rrt.py"

# ---------- Frontend: planning UI ----------

# renderer.js, main.js, controls.js already exist - they will be extended.
# New files: dedicated logic for destination selection and path rendering,
# plus a comparison panel for running multiple algorithms side by side.
touch "${FRONTEND_DIR}/js/planning-client.js"   # Sends planning requests to the backend, holds results
touch "${FRONTEND_DIR}/js/planning-panel.js"    # Renders the algorithm comparison panel (time, length, nodes)

# ---------- Docs ----------

touch "${PROJECT_ROOT}/docs/stage3-notes.md"

echo "Stage 3 structure created successfully."
echo ""
echo "New backend files:"
echo "  backend/core/planning/__init__.py"
echo "  backend/core/planning/grid_map.py"
echo "  backend/core/planning/dijkstra.py"
echo "  backend/core/planning/a_star.py"
echo "  backend/core/planning/rrt.py"
echo "  backend/core/planning/planner_base.py"
echo "  backend/core/planning/metrics.py"
echo "  backend/tests/test_grid_map.py"
echo "  backend/tests/test_dijkstra.py"
echo "  backend/tests/test_a_star.py"
echo "  backend/tests/test_rrt.py"
echo ""
echo "New frontend files:"
echo "  frontend/js/planning-client.js"
echo "  frontend/js/planning-panel.js"
echo ""
echo "New docs:"
echo "  docs/stage3-notes.md"
echo ""
echo "Note: core/simulation.py, api/routes.py, renderer.js, controls.js,"
echo "main.js, index.html, and style.css will be EXTENDED in this stage,"
echo "not replaced. This stage also introduces a NEW API route"
echo "(e.g. POST /api/plan) since planning is a request/response action,"
echo "not continuous state like Stage 0-2."
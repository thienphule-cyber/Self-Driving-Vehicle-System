#!/bin/bash
# setup_stage5.sh
# Adds the folder/file structure for Stage 5 (Mapping) on top of the
# existing Stage 0-4 structure. Run this from the project root:
# ./setup_stage5.sh
#
# Scope for this stage (see docs/stage5-notes.md once written), split
# into two sub-phases as originally planned:
# - Stage 5a: Occupancy grid mapping using ground-truth pose (known
#   position, only the map is being built from LiDAR data)
# - Stage 5b (stretch goal, may remain unfinished): combine mapping with
#   Stage 2's localization for a simplified SLAM approach (e.g. scan
#   matching / ICP-based pose correction using the map being built)

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="${PROJECT_ROOT}/backend"
FRONTEND_DIR="${PROJECT_ROOT}/frontend"

echo "Adding Stage 5 structure..."

# ---------- Backend: mapping module ----------

mkdir -p "${BACKEND_DIR}/core/mapping"

touch "${BACKEND_DIR}/core/mapping/__init__.py"
touch "${BACKEND_DIR}/core/mapping/occupancy_grid.py"   # Stage 5a: log-odds occupancy grid, updated from LiDAR + ground-truth pose
touch "${BACKEND_DIR}/core/mapping/scan_matching.py"    # Stage 5b (stretch): ICP-style pose correction using the built map

# ---------- Backend: tests ----------

touch "${BACKEND_DIR}/tests/test_occupancy_grid.py"
touch "${BACKEND_DIR}/tests/test_scan_matching.py"

# ---------- Frontend: map visualization ----------

# renderer.js, main.js already exist - they will be extended.
# New file: dedicated logic for rendering the occupancy grid as it's built.
touch "${FRONTEND_DIR}/js/map-renderer.js"

# ---------- Docs ----------

touch "${PROJECT_ROOT}/docs/stage5-notes.md"

echo "Stage 5 structure created successfully."
echo ""
echo "New backend files:"
echo "  backend/core/mapping/__init__.py"
echo "  backend/core/mapping/occupancy_grid.py"
echo "  backend/core/mapping/scan_matching.py"
echo "  backend/tests/test_occupancy_grid.py"
echo "  backend/tests/test_scan_matching.py"
echo ""
echo "New frontend files:"
echo "  frontend/js/map-renderer.js"
echo ""
echo "New docs:"
echo "  docs/stage5-notes.md"
echo ""
echo "Note: core/simulation.py, core/state.py, api/routes.py, renderer.js,"
echo "main.js, index.html, and style.css will be EXTENDED in this stage,"
echo "not replaced."
echo ""
echo "Recommended order:"
echo "  1. Implement occupancy_grid.py first (Stage 5a - ground-truth"
echo "     pose known, only the map is being estimated). This alone is a"
echo "     complete, demoable milestone."
echo "  2. Only attempt scan_matching.py (Stage 5b - true SLAM) if Stage 5a"
echo "     is solid and there is time remaining. It is explicitly a"
echo "     stretch goal per the project roadmap - stopping after 5a still"
echo "     produces a complete, presentable stage."
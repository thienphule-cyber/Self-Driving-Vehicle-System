#!/bin/bash
# setup_stage6.sh
# Adds the folder/file structure for Stage 6 (Virtual Camera via 3D
# rendering) on top of the existing Stage 0-5 structure. Run this from
# the project root: ./setup_stage6.sh
#
# Architecture decision (see docs/stage6-notes.md once written):
# Camera rendering happens ENTIRELY IN THE BROWSER via Three.js, not on
# the backend. The frontend already receives full world/obstacle/pose
# data from /api/state (unchanged since Stage 0-5), so a parallel 3D
# scene can be reconstructed client-side and a camera positioned at the
# vehicle's pose - no backend rendering pipeline needed. This keeps the
# 2D simulation core completely untouched; only obstacles gain a "height"
# attribute (needed to extrude 2D shapes into 3D boxes/cylinders) and a
# small stretch-goal module projects known obstacles into the camera's
# view frustum to simulate object detection bounding boxes.

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="${PROJECT_ROOT}/backend"
FRONTEND_DIR="${PROJECT_ROOT}/frontend"

echo "Adding Stage 6 structure..."

# ---------- Backend: perception module (stretch goal) ----------

mkdir -p "${BACKEND_DIR}/core/perception"

touch "${BACKEND_DIR}/core/perception/__init__.py"
touch "${BACKEND_DIR}/core/perception/object_detection.py"  # Projects known obstacles into the camera frustum -> synthetic bounding boxes

# ---------- Backend: tests ----------

touch "${BACKEND_DIR}/tests/test_object_detection.py"

# ---------- Frontend: 3D camera scene (Three.js) ----------

mkdir -p "${FRONTEND_DIR}/js/camera"

touch "${FRONTEND_DIR}/js/camera/camera-scene.js"    # Builds/updates the Three.js scene from world + dynamic obstacle state
touch "${FRONTEND_DIR}/js/camera/camera-view.js"      # Owns the camera, renderer, and render loop for the camera feed
touch "${FRONTEND_DIR}/js/camera/detection-overlay.js" # Draws synthetic bounding boxes (from object_detection.py) on top of the camera feed

# ---------- Docs ----------

touch "${PROJECT_ROOT}/docs/stage6-notes.md"

echo "Stage 6 structure created successfully."
echo ""
echo "New backend files:"
echo "  backend/core/perception/__init__.py"
echo "  backend/core/perception/object_detection.py"
echo "  backend/tests/test_object_detection.py"
echo ""
echo "New frontend files:"
echo "  frontend/js/camera/camera-scene.js"
echo "  frontend/js/camera/camera-view.js"
echo "  frontend/js/camera/detection-overlay.js"
echo ""
echo "New docs:"
echo "  docs/stage6-notes.md"
echo ""
echo "Note: core/world.py (Obstacle needs a 'height' field for 3D"
echo "extrusion), core/avoidance/dynamic_obstacles.py (same), index.html,"
echo "style.css, and main.js will be EXTENDED in this stage, not replaced."
echo ""
echo "IMPORTANT: this stage requires loading the Three.js library in"
echo "index.html via CDN, e.g.:"
echo '  <script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>'
echo "Use r128 specifically - later versions changed APIs used by some"
echo "OrbitControls-style helpers, and r128 is the version this project"
echo "has been tested against (see frontend-design constraints)."
#!/bin/bash
# setup_stage2.sh
# Adds the folder/file structure for Stage 2 (Localization with a Known
# Map) on top of the existing Stage 0 + Stage 1 structure. Run this from
# the project root: ./setup_stage2.sh
#
# Scope for this stage (see docs/stage2-notes.md once written):
# - Odometry: dead-reckoning pose estimate from Encoder + IMU data
# - Simulated GPS: a noisy absolute-position sensor, used only as a
#   comparison/fusion input (not meant to be realistic)
# - Sensor fusion: a basic Kalman Filter fusing odometry + simulated GPS
# - Ground-truth vs estimated pose comparison (for evaluating drift)
# - Frontend: visualize estimated trajectory vs ground-truth trajectory

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="${PROJECT_ROOT}/backend"
FRONTEND_DIR="${PROJECT_ROOT}/frontend"

echo "Adding Stage 2 structure..."

# ---------- Backend: localization module ----------

mkdir -p "${BACKEND_DIR}/core/localization"

touch "${BACKEND_DIR}/core/localization/__init__.py"
touch "${BACKEND_DIR}/core/localization/odometry.py"       # Dead-reckoning pose estimate from Encoder + IMU
touch "${BACKEND_DIR}/core/localization/gps.py"            # Simulated noisy absolute-position sensor
touch "${BACKEND_DIR}/core/localization/kalman_filter.py"  # Basic Kalman Filter fusing odometry + GPS

# ---------- Backend: tests for localization ----------

touch "${BACKEND_DIR}/tests/test_odometry.py"
touch "${BACKEND_DIR}/tests/test_gps.py"
touch "${BACKEND_DIR}/tests/test_kalman_filter.py"

# ---------- Frontend: trajectory visualization ----------

# renderer.js and sensor-panel.js already exist - they will be extended.
# New file: dedicated logic for tracking and rendering trajectory history
# (ground-truth path vs. estimated path).
touch "${FRONTEND_DIR}/js/trajectory-tracker.js"

# ---------- Docs ----------

touch "${PROJECT_ROOT}/docs/stage2-notes.md"

echo "Stage 2 structure created successfully."
echo ""
echo "New backend files:"
echo "  backend/core/localization/__init__.py"
echo "  backend/core/localization/odometry.py"
echo "  backend/core/localization/gps.py"
echo "  backend/core/localization/kalman_filter.py"
echo "  backend/tests/test_odometry.py"
echo "  backend/tests/test_gps.py"
echo "  backend/tests/test_kalman_filter.py"
echo ""
echo "New frontend files:"
echo "  frontend/js/trajectory-tracker.js"
echo ""
echo "New docs:"
echo "  docs/stage2-notes.md"
echo ""
echo "Note: core/simulation.py, core/state.py, api/routes.py, renderer.js,"
echo "main.js, index.html, and style.css will be EXTENDED in this stage,"
echo "not replaced."
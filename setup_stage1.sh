#!/bin/bash
# setup_stage1.sh
# Adds the folder/file structure for Stage 1 (Virtual Sensors) on top of
# the existing Stage 0 structure. Run this from the project root:
# ./setup_stage1.sh
#
# Decisions locked in for this stage (see docs/stage1-notes.md):
# - LiDAR: full 360-degree scan around the vehicle
# - Sensor data delivery: REST polling (same pattern as Stage 0)
# - Camera: deferred, not implemented in this stage

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="${PROJECT_ROOT}/backend"
FRONTEND_DIR="${PROJECT_ROOT}/frontend"

echo "Adding Stage 1 structure..."

# ---------- Backend: sensors module ----------

mkdir -p "${BACKEND_DIR}/core/sensors"

touch "${BACKEND_DIR}/core/sensors/__init__.py"
touch "${BACKEND_DIR}/core/sensors/lidar.py"       # 360-degree raycasting LiDAR
touch "${BACKEND_DIR}/core/sensors/encoder.py"     # Wheel encoder simulation (from vehicle velocity)
touch "${BACKEND_DIR}/core/sensors/imu.py"         # IMU simulation (angular velocity, acceleration)

# ---------- Backend: tests for sensors ----------

touch "${BACKEND_DIR}/tests/test_lidar.py"
touch "${BACKEND_DIR}/tests/test_encoder.py"
touch "${BACKEND_DIR}/tests/test_imu.py"

# ---------- Frontend: sensor visualization + display ----------

# renderer.js already exists (Stage 0) - it will be extended, not replaced.
# New file: dedicated panel logic for sensor readouts.
touch "${FRONTEND_DIR}/js/sensor-panel.js"   # Renders IMU/Encoder readouts in the side panel

# ---------- Docs ----------

touch "${PROJECT_ROOT}/docs/stage1-notes.md"

echo "Stage 1 structure created successfully."
echo ""
echo "New backend files:"
echo "  backend/core/sensors/__init__.py"
echo "  backend/core/sensors/lidar.py"
echo "  backend/core/sensors/encoder.py"
echo "  backend/core/sensors/imu.py"
echo "  backend/tests/test_lidar.py"
echo "  backend/tests/test_encoder.py"
echo "  backend/tests/test_imu.py"
echo ""
echo "New frontend files:"
echo "  frontend/js/sensor-panel.js"
echo ""
echo "New docs:"
echo "  docs/stage1-notes.md"
echo ""
echo "Note: core/world.py, core/simulation.py, api/routes.py, renderer.js,"
echo "index.html, and style.css will be EXTENDED in this stage, not replaced."
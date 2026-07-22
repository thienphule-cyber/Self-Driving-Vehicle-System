#!/bin/bash
# setup_stage7.sh
# Adds the folder/file structure for Stage 7 (Analytics Dashboard &
# Algorithm Benchmarking) on top of the existing Stage 0-6 structure.
# Run this from the project root: ./setup_stage7.sh
#
# This is the FINAL stage per the original project roadmap
# (see docs/stage0-notes.md). Scope:
# - A run-metrics recorder: aggregates completion time, path length,
#   collision count, and localization/SLAM drift across a session -
#   pulling together data already produced by Stages 2-5, not computing
#   anything fundamentally new.
# - A headless batch-runner: runs the simulation WITHOUT the Flask API or
#   frontend, many times in a row, to statistically compare planners
#   (Dijkstra/A*/RRT) and drive modes across many trials quickly.
# - A frontend analytics dashboard: visualizes accumulated metrics from
#   live sessions and/or batch runs (tables, simple charts).

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="${PROJECT_ROOT}/backend"
FRONTEND_DIR="${PROJECT_ROOT}/frontend"

echo "Adding Stage 7 structure..."

# ---------- Backend: analytics module ----------

mkdir -p "${BACKEND_DIR}/core/analytics"

touch "${BACKEND_DIR}/core/analytics/__init__.py"
touch "${BACKEND_DIR}/core/analytics/metrics_recorder.py"  # Aggregates per-run metrics (time, path length, collisions, drift)
touch "${BACKEND_DIR}/core/analytics/batch_runner.py"      # Headless, no-API repeated simulation runs for statistical comparison

# ---------- Backend: tests ----------

touch "${BACKEND_DIR}/tests/test_metrics_recorder.py"
touch "${BACKEND_DIR}/tests/test_batch_runner.py"

# ---------- Backend: standalone CLI entry point for batch runs ----------

# Separate from main.py (the Flask server entry point) since batch runs
# are a completely different mode of using the simulation core - no API,
# no frontend, just running Simulation.step() in a tight loop many times.
touch "${BACKEND_DIR}/run_benchmark.py"

# ---------- Frontend: analytics dashboard ----------

# renderer.js, main.js already exist and remain focused on the live
# simulation view - the dashboard is a distinct panel/view, not woven
# into the existing canvas rendering.
touch "${FRONTEND_DIR}/js/analytics-dashboard.js"

# ---------- Docs ----------

touch "${PROJECT_ROOT}/docs/stage7-notes.md"

echo "Stage 7 structure created successfully."
echo ""
echo "New backend files:"
echo "  backend/core/analytics/__init__.py"
echo "  backend/core/analytics/metrics_recorder.py"
echo "  backend/core/analytics/batch_runner.py"
echo "  backend/tests/test_metrics_recorder.py"
echo "  backend/tests/test_batch_runner.py"
echo "  backend/run_benchmark.py"
echo ""
echo "New frontend files:"
echo "  frontend/js/analytics-dashboard.js"
echo ""
echo "New docs:"
echo "  docs/stage7-notes.md"
echo ""
echo "Note: core/simulation.py, api/routes.py, index.html, style.css, and"
echo "main.js will be EXTENDED in this stage, not replaced. This stage"
echo "likely needs a new API route (e.g. GET /api/metrics) to expose"
echo "live-session metrics to the dashboard, separate from run_benchmark.py"
echo "which operates completely outside the Flask app/API layer."
echo ""
echo "This is the FINAL planned stage. See docs/stage0-notes.md's original"
echo "roadmap for the full picture of what Stages 0-7 were meant to cover."
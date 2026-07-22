#!/bin/bash
# start.sh
# Starts the backend (Flask API) and frontend (static file server) in the
# background, then opens the simulation in the default web browser.
# Run this from the project root: ./start.sh

set -e

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="${PROJECT_ROOT}/backend"
FRONTEND_DIR="${PROJECT_ROOT}/frontend"
PID_DIR="${PROJECT_ROOT}/.run"

BACKEND_PORT=5050
FRONTEND_PORT=8000

mkdir -p "${PID_DIR}"

# ---------- Safety check: don't start if already running ----------

if [ -f "${PID_DIR}/backend.pid" ] || [ -f "${PID_DIR}/frontend.pid" ]; then
  echo "It looks like the servers may already be running."
  echo "Run ./stop.sh first if you want to restart cleanly."
  exit 1
fi

# ---------- Start backend ----------

echo "Starting backend on port ${BACKEND_PORT}..."

cd "${BACKEND_DIR}"

# Activate the virtual environment if it exists
if [ -d "venv" ]; then
  source venv/bin/activate
else
  echo "Warning: no virtual environment found at backend/venv."
  echo "Run: python3 -m venv venv && source venv/bin/activate && pip install -r requirements.txt"
fi

# Run Flask app in the background, redirect logs to a file
nohup python main.py > "${PID_DIR}/backend.log" 2>&1 &
BACKEND_PID=$!
echo "${BACKEND_PID}" > "${PID_DIR}/backend.pid"

echo "Backend started (PID ${BACKEND_PID}). Logs: ${PID_DIR}/backend.log"

# ---------- Start frontend ----------

echo "Starting frontend on port ${FRONTEND_PORT}..."

cd "${FRONTEND_DIR}"

nohup python3 -m http.server "${FRONTEND_PORT}" > "${PID_DIR}/frontend.log" 2>&1 &
FRONTEND_PID=$!
echo "${FRONTEND_PID}" > "${PID_DIR}/frontend.pid"

echo "Frontend started (PID ${FRONTEND_PID}). Logs: ${PID_DIR}/frontend.log"

# ---------- Wait briefly for servers to be ready ----------

sleep 1

# ---------- Open browser ----------

FRONTEND_URL="http://localhost:${FRONTEND_PORT}"

echo "Opening ${FRONTEND_URL} in the default browser..."

if command -v open > /dev/null; then
  # macOS
  open "${FRONTEND_URL}"
elif command -v xdg-open > /dev/null; then
  # Linux
  xdg-open "${FRONTEND_URL}"
else
  echo "Could not detect a command to open the browser automatically."
  echo "Please open this URL manually: ${FRONTEND_URL}"
fi

echo ""
echo "Simulation is running."
echo "  Backend:  http://localhost:${BACKEND_PORT}"
echo "  Frontend: ${FRONTEND_URL}"
echo ""
echo "Run ./stop.sh to shut everything down."
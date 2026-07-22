#!/bin/bash
# stop.sh
# Stops the backend and frontend servers started by start.sh.
# Run this from the project root: ./stop.sh

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PID_DIR="${PROJECT_ROOT}/.run"

stop_process() {
  local name="$1"
  local pid_file="$2"

  if [ ! -f "${pid_file}" ]; then
    echo "${name} does not appear to be running (no PID file found)."
    return
  fi

  local pid
  pid=$(cat "${pid_file}")

  if kill -0 "${pid}" 2>/dev/null; then
    kill "${pid}"
    echo "${name} stopped (PID ${pid})."
  else
    echo "${name} process (PID ${pid}) was not found. It may have already stopped."
  fi

  rm -f "${pid_file}"
}

stop_process "Backend" "${PID_DIR}/backend.pid"
stop_process "Frontend" "${PID_DIR}/frontend.pid"

echo "Done."
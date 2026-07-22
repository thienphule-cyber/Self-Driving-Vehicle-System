// autonomous-drive.js
// Responsible ONLY for managing autonomous-drive mode: requesting a plan,
// starting/stopping autonomous drive via the API, and tracking whether
// manual keyboard control should currently be accepted.

const AUTONOMOUS_START_URL = "http://localhost:5050/api/autonomous-drive/start";
const AUTONOMOUS_STOP_URL = "http://localhost:5050/api/autonomous-drive/stop";

let isAutonomousActive = false;

function isActive() {
  return isAutonomousActive;
}

/**
 * Starts autonomous drive using the given path (world-frame waypoints,
 * typically the result of a successful /api/plan request).
 */
async function startAutonomousDrive(path) {
  if (!path || path.length === 0) {
    throw new Error("Cannot start autonomous drive: no path available.");
  }

  const response = await fetch(AUTONOMOUS_START_URL, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ path }),
  });

  if (!response.ok) {
    const errorBody = await response.json().catch(() => ({}));
    throw new Error(errorBody.error || `Failed to start autonomous drive: ${response.status}`);
  }

  isAutonomousActive = true;
  return response.json();
}

async function stopAutonomousDrive() {
  const response = await fetch(AUTONOMOUS_STOP_URL, {
    method: "POST",
  });

  isAutonomousActive = false;

  if (!response.ok) {
    throw new Error(`Failed to stop autonomous drive: ${response.status}`);
  }

  return response.json();
}

/**
 * Syncs local state with the backend's reported mode (called from the
 * regular state poll in main.js), so the UI stays correct even if
 * autonomous mode ends on its own (e.g. path completed).
 */
function syncModeFromState(autonomousState) {
  if (!autonomousState) return;
  isAutonomousActive = autonomousState.mode === "autonomous";
}

window.AutonomousDrive = {
  isActive,
  startAutonomousDrive,
  stopAutonomousDrive,
  syncModeFromState,
};
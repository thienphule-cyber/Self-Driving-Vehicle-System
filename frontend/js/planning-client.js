// planning-client.js
// Responsible ONLY for sending planning requests to the backend and
// holding the latest planning result(s) in memory. Does not draw
// anything and does not handle click events directly - main.js wires
// click events to this module's functions.

const PLANNING_API_URL = "http://localhost:5050/api/plan"; // Must match api-client.js's backend port

let selectedStart = null; // { x, y } in world coordinates, or null (defaults to vehicle pose)
let selectedGoal = null;  // { x, y } in world coordinates
let latestPlanningResults = null; // Shape depends on last request's "algorithm" value
let latestAlgorithmMode = "a_star";

/**
 * Sets the goal point (world coordinates). Start defaults to the
 * vehicle's current position unless explicitly overridden.
 */
function setGoal(x, y) {
  selectedGoal = { x, y };
}

function setStart(x, y) {
  selectedStart = { x, y };
}

function clearSelection() {
  selectedStart = null;
  selectedGoal = null;
  latestPlanningResults = null;
}

function getSelection() {
  return { start: selectedStart, goal: selectedGoal };
}

function getLatestResults() {
  return latestPlanningResults;
}

/**
 * Sends a planning request. `currentVehiclePosition` is used as the
 * start point if the user hasn't explicitly clicked one.
 * `algorithm` is one of "dijkstra" | "a_star" | "rrt" | "all".
 */
async function requestPlan(currentVehiclePosition, algorithm = "a_star") {
  if (!selectedGoal) {
    throw new Error("No goal selected. Click on the canvas to set a destination.");
  }

  const start = selectedStart || currentVehiclePosition;
  latestAlgorithmMode = algorithm;

  const response = await fetch(PLANNING_API_URL, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({
      start: { x: start.x, y: start.y },
      goal: { x: selectedGoal.x, y: selectedGoal.y },
      algorithm,
    }),
  });

  if (!response.ok) {
    const errorBody = await response.json().catch(() => ({}));
    throw new Error(errorBody.error || `Planning request failed: ${response.status}`);
  }

  const result = await response.json();
  latestPlanningResults = result;
  return result;
}

window.PlanningClient = {
  setGoal,
  setStart,
  clearSelection,
  getSelection,
  getLatestResults,
  requestPlan,
};
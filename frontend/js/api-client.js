// api-client.js
// Responsible ONLY for network communication with the backend API.
// No rendering logic and no DOM manipulation should live here.

const API_BASE_URL = "http://localhost:5050/api"; // Adjust to match backend/api/server.py

/**
 * Fetch the current simulation state from the backend.
 * Expected response shape:
 * {
 *   pose: { x: number, y: number, theta: number },
 *   velocity: { linear: number, angular: number },
 *   timestamp: number,
 *   world: { obstacles: [...], bounds: {...} }
 * }
 */
async function fetchState() {
  const response = await fetch(`${API_BASE_URL}/state`, {
    method: "GET",
  });

  if (!response.ok) {
    throw new Error(`Failed to fetch state: ${response.status}`);
  }

  return response.json();
}

/**
 * Send a control command (linear velocity, angular velocity) to the backend.
 * @param {number} linear - Linear velocity (v)
 * @param {number} angular - Angular velocity (omega)
 */
async function sendControl(linear, angular) {
  const response = await fetch(`${API_BASE_URL}/control`, {
    method: "POST",
    headers: {
      "Content-Type": "application/json",
    },
    body: JSON.stringify({ linear, angular }),
  });

  if (!response.ok) {
    throw new Error(`Failed to send control command: ${response.status}`);
  }

  return response.json();
}

/**
 * Simple health check, used to update the connection status indicator.
 */
async function checkConnection() {
  try {
    const response = await fetch(`${API_BASE_URL}/health`, { method: "GET" });
    return response.ok;
  } catch (error) {
    return false;
  }
}

/**
 * Fetch synthetic object detections for the camera view (Stage 6).
 * Expected response: array of { distance, bbox: {x_min, x_max, y_min, y_max} }
 */
async function fetchDetections() {
  const response = await fetch(`${API_BASE_URL}/detections`, {
    method: "GET",
  });

  if (!response.ok) {
    throw new Error(`Failed to fetch detections: ${response.status}`);
  }

  return response.json();
}

// Expose as a plain object (no bundler/module system in Stage 0)
window.ApiClient = {
  fetchState,
  sendControl,
  checkConnection,
  fetchDetections,
};
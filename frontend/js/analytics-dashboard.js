// analytics-dashboard.js
// Responsible ONLY for fetching and rendering live-session metrics
// (Stage 7) from GET /api/metrics. Does not touch the main simulation
// canvas or any other panel - this is a self-contained readout, matching
// the project's original goal of "collecting metrics... to evaluate and
// compare algorithms."

const METRICS_API_URL = "http://localhost:5050/api/metrics"; // Must match api-client.js's backend port
const METRICS_RESET_URL = "http://localhost:5050/api/metrics/reset";

async function fetchMetrics() {
  const response = await fetch(METRICS_API_URL, { method: "GET" });

  if (!response.ok) {
    throw new Error(`Failed to fetch metrics: ${response.status}`);
  }

  return response.json();
}

async function resetMetrics() {
  const response = await fetch(METRICS_RESET_URL, { method: "POST" });

  if (!response.ok) {
    throw new Error(`Failed to reset metrics: ${response.status}`);
  }

  return response.json();
}

function formatMetricValue(value, decimals = 2, suffix = "") {
  return typeof value === "number" ? `${value.toFixed(decimals)}${suffix}` : "—";
}

/**
 * Updates the analytics dashboard panel with the latest metrics.
 * Expects `metrics` to match the shape returned by GET /api/metrics:
 * {
 *   elapsed_time_seconds, path_length_meters, collision_count,
 *   average_localization_drift, average_slam_drift
 * }
 */
function updateDashboard(metrics) {
  const setText = (id, value) => {
    const el = document.getElementById(id);
    if (el) el.textContent = value;
  };

  setText("metrics-elapsed-time", formatMetricValue(metrics.elapsed_time_seconds, 1, " s"));
  setText("metrics-path-length", formatMetricValue(metrics.path_length_meters, 2, " m"));
  setText("metrics-collision-count", metrics.collision_count ?? 0);
  setText("metrics-avg-localization-drift", formatMetricValue(metrics.average_localization_drift, 3, " m"));
  setText("metrics-avg-slam-drift", formatMetricValue(metrics.average_slam_drift, 3, " m"));
}

window.AnalyticsDashboard = {
  fetchMetrics,
  resetMetrics,
  updateDashboard,
};
// planning-panel.js
// Responsible ONLY for updating the algorithm comparison panel in the DOM.
// Reads whatever the backend returned from /api/plan (single-algorithm
// result or "all" comparison summary) and renders it as a table.

function formatMetric(value, decimals) {
  return typeof value === "number" ? value.toFixed(decimals) : "—";
}

/**
 * Renders a single PlanningResult into one row of the comparison table.
 */
function buildResultRow(algorithmName, result) {
  const row = document.createElement("tr");

  const statusText = result.success ? "✓" : "✗ no path";
  const timeMs = formatMetric(result.planning_time_seconds * 1000, 2);
  const length = result.success ? formatMetric(result.path_length_meters, 2) : "—";
  const nodes = result.nodes_explored ?? "—";

  row.innerHTML = `
    <td>${algorithmName}</td>
    <td>${statusText}</td>
    <td>${timeMs} ms</td>
    <td>${length} m</td>
    <td>${nodes}</td>
  `;

  return row;
}

/**
 * Updates the planning panel with the latest result(s).
 * Handles both shapes returned by /api/plan:
 * - Single algorithm: the PlanningResult dict directly.
 * - "all": { results: { dijkstra: {...}, a_star: {...}, rrt: {...} },
 *            fastest_algorithm, shortest_path_algorithm }
 */
function updatePlanningPanel(planningResult) {
  const tableBody = document.getElementById("planning-results-body");
  const summaryEl = document.getElementById("planning-summary");
  const statusEl = document.getElementById("planning-status");

  if (!tableBody) return;

  tableBody.innerHTML = "";

  if (!planningResult) {
    if (statusEl) statusEl.textContent = "Click on the map to set a destination.";
    return;
  }

  const isComparison = planningResult.results !== undefined;

  if (isComparison) {
    const displayNames = { dijkstra: "Dijkstra", a_star: "A*", rrt: "RRT" };

    Object.entries(planningResult.results).forEach(([algorithmKey, result]) => {
      tableBody.appendChild(buildResultRow(displayNames[algorithmKey] || algorithmKey, result));
    });

    if (summaryEl) {
      const fastest = planningResult.fastest_algorithm
        ? displayNames[planningResult.fastest_algorithm] || planningResult.fastest_algorithm
        : "—";
      const shortest = planningResult.shortest_path_algorithm
        ? displayNames[planningResult.shortest_path_algorithm] || planningResult.shortest_path_algorithm
        : "—";
      summaryEl.textContent = `Fastest: ${fastest}  •  Shortest path: ${shortest}`;
    }
  } else {
    const displayNames = { dijkstra: "Dijkstra", a_star: "A*", rrt: "RRT" };
    const name = displayNames[planningResult.algorithm] || planningResult.algorithm;
    tableBody.appendChild(buildResultRow(name, planningResult));

    if (summaryEl) summaryEl.textContent = "";
  }

  if (statusEl) {
    statusEl.textContent = planningResult.success === false
      ? "No path found for one or more algorithms."
      : "";
  }
}

window.PlanningPanel = {
  updatePlanningPanel,
};
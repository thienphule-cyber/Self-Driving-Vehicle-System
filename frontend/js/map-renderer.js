// map-renderer.js
// Responsible ONLY for drawing the occupancy grid map being built in
// Stage 5a. Reads the `mapping` field from simulation state (a sparse
// list of classified cells - free/occupied) and renders it as filled
// squares on the canvas, distinct from the static obstacles (Stage 0)
// and dynamic obstacles (Stage 4).
//
// This is deliberately a separate module from renderer.js's obstacle
// drawing functions, since the occupancy grid represents the vehicle's
// LEARNED belief about the world (built incrementally, can be wrong),
// which is conceptually different from the ground-truth static/dynamic
// obstacles the simulation actually uses for physics.

const OCCUPIED_CELL_COLOR = "rgba(224, 82, 82, 0.55)";  // Semi-transparent red
const FREE_CELL_COLOR = "rgba(77, 163, 255, 0.12)";     // Very faint blue

let showFreeCells = true; // Toggleable - free cells can visually clutter the map

// Stage 5b: SLAM map uses a distinct color scheme (purple/violet tones)
// from the ground-truth map (red/blue), so the two are never confused
// when shown overlaid or side by side.
const SLAM_OCCUPIED_CELL_COLOR = "rgba(192, 132, 252, 0.55)"; // Semi-transparent purple
const SLAM_FREE_CELL_COLOR = "rgba(192, 132, 252, 0.10)";
const SLAM_POSE_COLOR = "#c084fc";

let showSlamMap = false; // Off by default - toggled explicitly, since overlaying both maps is visually dense
/**
 * Draws the occupancy grid. Expects `mapping` to match the shape returned
 * by the backend:
 * {
 *   cell_size: number,
 *   bounds: { min_x, max_x, min_y, max_y },
 *   cells: [{ x, y, state: "free" | "occupied" }, ...]
 * }
 * `worldToCanvas` and `PIXELS_PER_METER` are passed in from renderer.js
 * so this module doesn't need to duplicate coordinate conversion logic.
 */
function drawOccupancyGrid(ctx, mapping, worldToCanvas, pixelsPerMeter, canvasWidth, canvasHeight) {
  if (!mapping || !mapping.cells || mapping.cells.length === 0) return;

  const cellSizePx = mapping.cell_size * pixelsPerMeter;

  ctx.save();

  mapping.cells.forEach((cell) => {
    if (cell.state === "free" && !showFreeCells) return;

    const color = cell.state === "occupied" ? OCCUPIED_CELL_COLOR : FREE_CELL_COLOR;
    const canvasPoint = worldToCanvas(cell.x, cell.y, canvasWidth, canvasHeight);

    ctx.fillStyle = color;
    ctx.fillRect(
      canvasPoint.x - cellSizePx / 2,
      canvasPoint.y - cellSizePx / 2,
      cellSizePx,
      cellSizePx
    );
  });

  ctx.restore();
}

/**
 * Draws the Stage 5b SLAM-built map, using the same cell format as
 * drawOccupancyGrid but a distinct color scheme. Expects `slam.map` to
 * match the same shape as the Stage 5a `mapping` field.
 */
function drawSlamMap(ctx, slam, worldToCanvas, pixelsPerMeter, canvasWidth, canvasHeight) {
  if (!slam || !slam.map || !slam.map.cells || slam.map.cells.length === 0) return;

  const cellSizePx = slam.map.cell_size * pixelsPerMeter;

  ctx.save();

  slam.map.cells.forEach((cell) => {
    if (cell.state === "free" && !showFreeCells) return;

    const color = cell.state === "occupied" ? SLAM_OCCUPIED_CELL_COLOR : SLAM_FREE_CELL_COLOR;
    const canvasPoint = worldToCanvas(cell.x, cell.y, canvasWidth, canvasHeight);

    ctx.fillStyle = color;
    ctx.fillRect(
      canvasPoint.x - cellSizePx / 2,
      canvasPoint.y - cellSizePx / 2,
      cellSizePx,
      cellSizePx
    );
  });

  ctx.restore();
}

/**
 * Draws a marker for the SLAM pipeline's estimated pose - distinct from
 * the vehicle's ground-truth pose marker (drawn separately in renderer.js)
 * so the two can be visually compared, similar to how Stage 2 compares
 * ground-truth/odometry/estimate trajectories.
 */
function drawSlamPose(ctx, slam, worldToCanvas, canvasWidth, canvasHeight) {
  if (!slam || !slam.pose_estimate) return;

  const pos = worldToCanvas(slam.pose_estimate.x, slam.pose_estimate.y, canvasWidth, canvasHeight);
  const radiusPx = 6;

  ctx.save();
  ctx.strokeStyle = SLAM_POSE_COLOR;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(pos.x, pos.y, radiusPx, 0, Math.PI * 2);
  ctx.stroke();

  // Heading tick
  ctx.beginPath();
  ctx.moveTo(pos.x, pos.y);
  ctx.lineTo(
    pos.x + Math.cos(slam.pose_estimate.theta) * radiusPx * 1.8,
    pos.y - Math.sin(slam.pose_estimate.theta) * radiusPx * 1.8
  );
  ctx.stroke();
  ctx.restore();
}

function setShowSlamMap(value) {
  showSlamMap = value;
}

function getShowSlamMap() {
  return showSlamMap;
}

/**
 * Straight-line distance between the SLAM pose estimate and the
 * vehicle's ground-truth pose - the key metric demonstrating whether
 * SLAM is tracking correctly or drifting.
 */
function computeSlamDrift(slamPoseEstimate, groundTruthPose) {
  if (!slamPoseEstimate || !groundTruthPose) return null;

  const dx = groundTruthPose.x - slamPoseEstimate.x;
  const dy = groundTruthPose.y - slamPoseEstimate.y;
  return Math.sqrt(dx * dx + dy * dy);
}

function setShowFreeCells(value) {
  showFreeCells = value;
}

function getShowFreeCells() {
  return showFreeCells;
}

/**
 * Computes simple coverage stats from the mapping data, useful for a
 * "% of map explored" readout in the UI.
 */
function computeMapStats(mapping) {
  if (!mapping || !mapping.cells) {
    return { occupiedCount: 0, freeCount: 0, totalKnownCells: 0 };
  }

  let occupiedCount = 0;
  let freeCount = 0;

  mapping.cells.forEach((cell) => {
    if (cell.state === "occupied") occupiedCount += 1;
    else if (cell.state === "free") freeCount += 1;
  });

  return {
    occupiedCount,
    freeCount,
    totalKnownCells: occupiedCount + freeCount,
  };
}

window.MapRenderer = {
  drawOccupancyGrid,
  drawSlamMap,
  drawSlamPose,
  setShowFreeCells,
  getShowFreeCells,
  setShowSlamMap,
  getShowSlamMap,
  computeMapStats,
  computeSlamDrift,
};
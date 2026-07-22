// trajectory-tracker.js
// Responsible ONLY for maintaining trajectory history (ground-truth,
// odometry, and Kalman-filtered estimate paths) over time, and computing
// simple drift metrics. Does not draw anything itself - renderer.js reads
// this history to draw the paths on the canvas.

const MAX_TRAJECTORY_POINTS = 500; // Cap history length to avoid unbounded memory growth

const trajectoryHistory = {
  groundTruth: [],
  odometry: [],
  estimate: [],
};

function pushPoint(historyArray, x, y) {
  historyArray.push({ x, y });
  if (historyArray.length > MAX_TRAJECTORY_POINTS) {
    historyArray.shift();
  }
}

/**
 * Records a new set of trajectory points from the latest localization data.
 * Expects `localization` to match the shape returned by the backend:
 * {
 *   ground_truth: { x, y, theta },
 *   odometry: { x, y, theta },
 *   gps: { x, y } | null,
 *   estimate: { x, y, theta, covariance_x, covariance_y }
 * }
 */
function recordLocalization(localization) {
  if (!localization) return;

  if (localization.ground_truth) {
    pushPoint(trajectoryHistory.groundTruth, localization.ground_truth.x, localization.ground_truth.y);
  }

  if (localization.odometry) {
    pushPoint(trajectoryHistory.odometry, localization.odometry.x, localization.odometry.y);
  }

  if (localization.estimate) {
    pushPoint(trajectoryHistory.estimate, localization.estimate.x, localization.estimate.y);
  }
}

function getTrajectoryHistory() {
  return trajectoryHistory;
}

/**
 * Computes the current drift: straight-line distance between the true
 * position and the Kalman-filtered estimate. This is the key metric
 * Stage 2 is meant to demonstrate.
 */
function computeDrift(localization) {
  if (!localization || !localization.ground_truth || !localization.estimate) {
    return null;
  }

  const dx = localization.ground_truth.x - localization.estimate.x;
  const dy = localization.ground_truth.y - localization.estimate.y;

  return Math.sqrt(dx * dx + dy * dy);
}

/**
 * Computes raw odometry drift (before Kalman correction), useful for
 * showing how much GPS fusion actually helps.
 */
function computeOdometryDrift(localization) {
  if (!localization || !localization.ground_truth || !localization.odometry) {
    return null;
  }

  const dx = localization.ground_truth.x - localization.odometry.x;
  const dy = localization.ground_truth.y - localization.odometry.y;

  return Math.sqrt(dx * dx + dy * dy);
}

function resetTrajectoryHistory() {
  trajectoryHistory.groundTruth = [];
  trajectoryHistory.odometry = [];
  trajectoryHistory.estimate = [];
}

window.TrajectoryTracker = {
  recordLocalization,
  getTrajectoryHistory,
  computeDrift,
  computeOdometryDrift,
  resetTrajectoryHistory,
};
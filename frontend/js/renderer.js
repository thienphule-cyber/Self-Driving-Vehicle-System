// renderer.js
// Responsible ONLY for drawing the simulation state onto the Canvas.
// Does not fetch data and does not handle input - it only renders
// whatever state it is given.

const PIXELS_PER_METER = 40;

const VEHICLE_RADIUS_METERS = 0.25;
const VEHICLE_COLOR = "#4da3ff";
const VEHICLE_HEADING_COLOR = "#ffffff";
const OBSTACLE_COLOR = "#e05252";
const GRID_COLOR = "#20242c";

const LIDAR_RAY_COLOR = "rgba(77, 163, 255, 0.25)";
const LIDAR_HIT_COLOR = "rgba(255, 200, 80, 0.6)";
const LIDAR_DRAW_EVERY_NTH_RAY = 4;

const TRAJECTORY_COLORS = {
  groundTruth: "#4caf50",
  odometry: "#e0a852",
  estimate: "#4da3ff",
};
const GPS_MARKER_COLOR = "#e05252";

const PLANNING_COLORS = {
  dijkstra: "#e0a852",
  a_star: "#4da3ff",
  rrt: "#c084fc",
};
const START_MARKER_COLOR = "#4caf50";
const GOAL_MARKER_COLOR = "#e05252";

// Stage 4
const DYNAMIC_OBSTACLE_COLOR = "#f0883e";
const AUTONOMOUS_PATH_COLOR = "#4caf50";

function worldToCanvas(x, y, canvasWidth, canvasHeight) {
  return {
    x: canvasWidth / 2 + x * PIXELS_PER_METER,
    y: canvasHeight / 2 - y * PIXELS_PER_METER,
  };
}

function canvasToWorld(canvasX, canvasY, canvasWidth, canvasHeight) {
  return {
    x: (canvasX - canvasWidth / 2) / PIXELS_PER_METER,
    y: -(canvasY - canvasHeight / 2) / PIXELS_PER_METER,
  };
}

function drawGrid(ctx, canvasWidth, canvasHeight, spacingMeters = 1) {
  ctx.save();
  ctx.strokeStyle = GRID_COLOR;
  ctx.lineWidth = 1;

  const spacingPx = spacingMeters * PIXELS_PER_METER;

  for (let x = 0; x < canvasWidth; x += spacingPx) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, canvasHeight);
    ctx.stroke();
  }

  for (let y = 0; y < canvasHeight; y += spacingPx) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(canvasWidth, y);
    ctx.stroke();
  }

  ctx.restore();
}

function drawObstacles(ctx, obstacles, canvasWidth, canvasHeight) {
  if (!obstacles || obstacles.length === 0) return;

  ctx.save();
  ctx.fillStyle = OBSTACLE_COLOR;

  obstacles.forEach((obstacle) => {
    const pos = worldToCanvas(obstacle.x, obstacle.y, canvasWidth, canvasHeight);

    if (obstacle.type === "circle") {
      ctx.beginPath();
      ctx.arc(pos.x, pos.y, obstacle.radius * PIXELS_PER_METER, 0, Math.PI * 2);
      ctx.fill();
    } else if (obstacle.type === "rectangle") {
      const w = obstacle.width * PIXELS_PER_METER;
      const h = obstacle.height * PIXELS_PER_METER;
      ctx.fillRect(pos.x - w / 2, pos.y - h / 2, w, h);
    }
  });

  ctx.restore();
}

/**
 * Draws dynamic (moving) obstacles - visually distinct from static
 * obstacles (different color + outline) so the two are never confused.
 */
function drawDynamicObstacles(ctx, dynamicObstacles, canvasWidth, canvasHeight) {
  if (!dynamicObstacles || dynamicObstacles.length === 0) return;

  ctx.save();
  ctx.fillStyle = DYNAMIC_OBSTACLE_COLOR;
  ctx.strokeStyle = "#ffffff";
  ctx.lineWidth = 1.5;

  dynamicObstacles.forEach((obstacle) => {
    const pos = worldToCanvas(obstacle.x, obstacle.y, canvasWidth, canvasHeight);
    ctx.beginPath();
    ctx.arc(pos.x, pos.y, obstacle.radius * PIXELS_PER_METER, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  });

  ctx.restore();
}

function drawVehicle(ctx, pose, canvasWidth, canvasHeight) {
  if (!pose) return;

  const pos = worldToCanvas(pose.x, pose.y, canvasWidth, canvasHeight);
  const radiusPx = VEHICLE_RADIUS_METERS * PIXELS_PER_METER;

  ctx.save();

  ctx.fillStyle = VEHICLE_COLOR;
  ctx.beginPath();
  ctx.arc(pos.x, pos.y, radiusPx, 0, Math.PI * 2);
  ctx.fill();

  ctx.strokeStyle = VEHICLE_HEADING_COLOR;
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(pos.x, pos.y);
  ctx.lineTo(
    pos.x + Math.cos(pose.theta) * radiusPx * 1.5,
    pos.y - Math.sin(pose.theta) * radiusPx * 1.5
  );
  ctx.stroke();

  ctx.restore();
}

function drawLidar(ctx, pose, lidar, canvasWidth, canvasHeight) {
  if (!lidar || !lidar.angles || !lidar.distances) return;

  const origin = worldToCanvas(pose.x, pose.y, canvasWidth, canvasHeight);

  ctx.save();
  ctx.lineWidth = 1;

  for (let i = 0; i < lidar.angles.length; i += LIDAR_DRAW_EVERY_NTH_RAY) {
    const worldAngle = pose.theta + lidar.angles[i];
    const distance = lidar.distances[i];

    const hitX = pose.x + Math.cos(worldAngle) * distance;
    const hitY = pose.y + Math.sin(worldAngle) * distance;
    const hitPoint = worldToCanvas(hitX, hitY, canvasWidth, canvasHeight);

    ctx.strokeStyle = LIDAR_RAY_COLOR;
    ctx.beginPath();
    ctx.moveTo(origin.x, origin.y);
    ctx.lineTo(hitPoint.x, hitPoint.y);
    ctx.stroke();

    if (distance < lidar.max_range - 0.05) {
      ctx.fillStyle = LIDAR_HIT_COLOR;
      ctx.beginPath();
      ctx.arc(hitPoint.x, hitPoint.y, 2, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  ctx.restore();
}

function drawTrajectoryPath(ctx, points, color, canvasWidth, canvasHeight) {
  if (!points || points.length < 2) return;

  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = 1.5;
  ctx.globalAlpha = 0.8;

  ctx.beginPath();
  points.forEach((point, index) => {
    const canvasPoint = worldToCanvas(point.x, point.y, canvasWidth, canvasHeight);
    if (index === 0) {
      ctx.moveTo(canvasPoint.x, canvasPoint.y);
    } else {
      ctx.lineTo(canvasPoint.x, canvasPoint.y);
    }
  });
  ctx.stroke();
  ctx.restore();
}

function drawLocalization(ctx, trajectoryHistory, gpsReading, canvasWidth, canvasHeight) {
  drawTrajectoryPath(ctx, trajectoryHistory.groundTruth, TRAJECTORY_COLORS.groundTruth, canvasWidth, canvasHeight);
  drawTrajectoryPath(ctx, trajectoryHistory.odometry, TRAJECTORY_COLORS.odometry, canvasWidth, canvasHeight);
  drawTrajectoryPath(ctx, trajectoryHistory.estimate, TRAJECTORY_COLORS.estimate, canvasWidth, canvasHeight);

  if (gpsReading) {
    const gpsPoint = worldToCanvas(gpsReading.x, gpsReading.y, canvasWidth, canvasHeight);

    ctx.save();
    ctx.strokeStyle = GPS_MARKER_COLOR;
    ctx.lineWidth = 2;
    const crossSize = 5;
    ctx.beginPath();
    ctx.moveTo(gpsPoint.x - crossSize, gpsPoint.y);
    ctx.lineTo(gpsPoint.x + crossSize, gpsPoint.y);
    ctx.moveTo(gpsPoint.x, gpsPoint.y - crossSize);
    ctx.lineTo(gpsPoint.x, gpsPoint.y + crossSize);
    ctx.stroke();
    ctx.restore();
  }
}

function drawPlanningPath(ctx, path, color, canvasWidth, canvasHeight) {
  if (!path || path.length < 2) return;

  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = 2.5;
  ctx.globalAlpha = 0.85;

  ctx.beginPath();
  path.forEach((point, index) => {
    const canvasPoint = worldToCanvas(point.x, point.y, canvasWidth, canvasHeight);
    if (index === 0) {
      ctx.moveTo(canvasPoint.x, canvasPoint.y);
    } else {
      ctx.lineTo(canvasPoint.x, canvasPoint.y);
    }
  });
  ctx.stroke();
  ctx.restore();
}

function drawMarker(ctx, worldX, worldY, color, canvasWidth, canvasHeight) {
  const point = worldToCanvas(worldX, worldY, canvasWidth, canvasHeight);

  ctx.save();
  ctx.fillStyle = color;
  ctx.beginPath();
  ctx.arc(point.x, point.y, 6, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = "#ffffff";
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.restore();
}

function drawPlanning(ctx, planningResult, selection, canvasWidth, canvasHeight) {
  if (planningResult) {
    const isComparison = planningResult.results !== undefined;

    if (isComparison) {
      Object.entries(planningResult.results).forEach(([algorithmKey, result]) => {
        if (result.success) {
          drawPlanningPath(ctx, result.path, PLANNING_COLORS[algorithmKey], canvasWidth, canvasHeight);
        }
      });
    } else if (planningResult.success) {
      drawPlanningPath(ctx, planningResult.path, PLANNING_COLORS[planningResult.algorithm], canvasWidth, canvasHeight);
    }
  }

  if (selection.start) {
    drawMarker(ctx, selection.start.x, selection.start.y, START_MARKER_COLOR, canvasWidth, canvasHeight);
  }
  if (selection.goal) {
    drawMarker(ctx, selection.goal.x, selection.goal.y, GOAL_MARKER_COLOR, canvasWidth, canvasHeight);
  }
}

/**
 * Draws the path the vehicle is currently following in autonomous mode
 * (as reported by the backend, state.autonomous.path), distinct from the
 * Stage 3 preview path (which may differ once autonomous drive starts
 * and the preview selection is cleared).
 */
function drawAutonomousPath(ctx, autonomousState, canvasWidth, canvasHeight) {
  if (!autonomousState || autonomousState.mode !== "autonomous") return;
  drawPlanningPath(ctx, autonomousState.path, AUTONOMOUS_PATH_COLOR, canvasWidth, canvasHeight);
}

function renderScene(ctx, state, trajectoryHistory, planningResult, planningSelection) {
  const canvasWidth = ctx.canvas.width;
  const canvasHeight = ctx.canvas.height;

  ctx.clearRect(0, 0, canvasWidth, canvasHeight);

  drawGrid(ctx, canvasWidth, canvasHeight);

  // Stage 5a: draw the occupancy grid map first, underneath the
  // ground-truth static obstacles - this way the built map (which may be
  // incomplete or slightly imprecise) never visually hides the actual
  // world, making it easy to compare "what's really there" vs. "what the
  // vehicle has learned so far."
  if (state && state.mapping && window.MapRenderer) {
    window.MapRenderer.drawOccupancyGrid(
      ctx, state.mapping, worldToCanvas, PIXELS_PER_METER, canvasWidth, canvasHeight
    );
  }

  // Stage 5b: optionally overlay the SLAM-built map and pose estimate,
  // toggled separately since showing both maps at once is visually dense
  if (state && state.slam && window.MapRenderer && window.MapRenderer.getShowSlamMap()) {
    window.MapRenderer.drawSlamMap(
      ctx, state.slam, worldToCanvas, PIXELS_PER_METER, canvasWidth, canvasHeight
    );
    window.MapRenderer.drawSlamPose(ctx, state.slam, worldToCanvas, canvasWidth, canvasHeight);
  }

  if (state && state.world) {
    drawObstacles(ctx, state.world.obstacles, canvasWidth, canvasHeight);
  }

  // Stage 4: dynamic obstacles, drawn above static ones but below paths
  if (state && state.autonomous && state.autonomous.dynamic_obstacles) {
    drawDynamicObstacles(ctx, state.autonomous.dynamic_obstacles, canvasWidth, canvasHeight);
  }

  // Stage 3: draw planning preview path and start/goal markers
  if (planningSelection) {
    drawPlanning(ctx, planningResult, planningSelection, canvasWidth, canvasHeight);
  }

  // Stage 4: draw the path currently being driven (autonomous mode only)
  if (state && state.autonomous) {
    drawAutonomousPath(ctx, state.autonomous, canvasWidth, canvasHeight);
  }

  // Stage 2: trajectory paths
  if (trajectoryHistory && state && state.localization) {
    drawLocalization(ctx, trajectoryHistory, state.localization.gps, canvasWidth, canvasHeight);
  }

  // Stage 1: LiDAR rays before the vehicle so the vehicle renders on top
  if (state && state.pose && state.sensors && state.sensors.lidar) {
    drawLidar(ctx, state.pose, state.sensors.lidar, canvasWidth, canvasHeight);
  }

  if (state && state.pose) {
    drawVehicle(ctx, state.pose, canvasWidth, canvasHeight);
  }
}

window.Renderer = {
  renderScene,
  canvasToWorld,
  worldToCanvas,
};
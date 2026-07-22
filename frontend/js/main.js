// main.js
// Application entry point. Wires together ApiClient, Controls, Renderer,
// SensorPanel, TrajectoryTracker, PlanningClient/Panel, AutonomousDrive,
// MapRenderer, and the Stage 6 camera modules (CameraScene, CameraView,
// DetectionOverlay). Drives the render loop and periodic state polling.
// Does not contain rendering or networking logic itself - only orchestration.

const ELEMENT_IDS = {
  canvas: "sim-canvas",
  statusDot: "connection-status-dot",
  statusText: "connection-status-text",
  statePoseX: "state-pose-x",
  statePoseY: "state-pose-y",
  statePoseTheta: "state-pose-theta",
  stateLinear: "state-linear-velocity",
  stateAngular: "state-angular-velocity",
};

const STATE_POLL_INTERVAL_MS = 50;
const CONNECTION_CHECK_INTERVAL_MS = 3000;
const CONTROL_SEND_INTERVAL_MS = 100;
const DETECTIONS_POLL_INTERVAL_MS = 200;

let canvas = null;
let ctx = null;
let latestState = null;
let latestControl = { linear: 0, angular: 0 };

// Stage 6: camera view state
let cameraCanvas = null;
let overlayCanvas = null;
let overlayCtx = null;
let cameraInitialized = false;
let staticObstaclesLoaded = false;

// ---------- Canvas setup ----------

function initCanvas() {
  canvas = document.getElementById(ELEMENT_IDS.canvas);

  if (!canvas) {
    console.error(`Canvas element with id "${ELEMENT_IDS.canvas}" not found.`);
    return;
  }

  ctx = canvas.getContext("2d");

  resizeCanvasToDisplaySize();
  window.addEventListener("resize", resizeCanvasToDisplaySize);

  canvas.addEventListener("click", handleCanvasClick);
}

function resizeCanvasToDisplaySize() {
  if (!canvas) return;

  const displayWidth = canvas.clientWidth;
  const displayHeight = canvas.clientHeight || 480;

  if (canvas.width !== displayWidth || canvas.height !== displayHeight) {
    canvas.width = displayWidth;
    canvas.height = displayHeight;
  }
}

// ---------- Stage 3: Planning ----------

function handleCanvasClick(event) {
  // Stage 4: ignore destination clicks while autonomous drive is active,
  // to avoid confusing in-progress driving with a new plan request.
  if (window.AutonomousDrive && window.AutonomousDrive.isActive()) return;

  const rect = canvas.getBoundingClientRect();
  const clickX = event.clientX - rect.left;
  const clickY = event.clientY - rect.top;

  const worldPoint = window.Renderer.canvasToWorld(clickX, clickY, canvas.width, canvas.height);
  window.PlanningClient.setGoal(worldPoint.x, worldPoint.y);

  runPlanning();
}

async function runPlanning() {
  if (!latestState || !latestState.pose) return;

  const algorithmSelect = document.getElementById("planning-algorithm-select");
  const algorithm = algorithmSelect ? algorithmSelect.value : "a_star";

  try {
    const result = await window.PlanningClient.requestPlan(latestState.pose, algorithm);
    window.PlanningPanel.updatePlanningPanel(result);
  } catch (error) {
    console.error("Planning request failed:", error);
    const statusEl = document.getElementById("planning-status");
    if (statusEl) statusEl.textContent = error.message;
  }
}

function initPlanningControls() {
  const algorithmSelect = document.getElementById("planning-algorithm-select");
  const clearButton = document.getElementById("planning-clear-button");

  if (algorithmSelect) {
    algorithmSelect.addEventListener("change", () => {
      const selection = window.PlanningClient.getSelection();
      if (selection.goal) {
        runPlanning();
      }
    });
  }

  if (clearButton) {
    clearButton.addEventListener("click", () => {
      window.PlanningClient.clearSelection();
      window.PlanningPanel.updatePlanningPanel(null);
    });
  }
}

// ---------- Stage 4: Autonomous drive ----------

function initAutonomousControls() {
  const startButton = document.getElementById("autonomous-start-button");
  const stopButton = document.getElementById("autonomous-stop-button");
  const statusEl = document.getElementById("autonomous-status");

  if (startButton) {
    startButton.addEventListener("click", async () => {
      const latestPlan = window.PlanningClient.getLatestResults();

      if (!latestPlan) {
        if (statusEl) statusEl.textContent = "Plan a path first (click the map).";
        return;
      }

      const planToUse = latestPlan.results ? latestPlan.results.a_star : latestPlan;

      if (!planToUse || !planToUse.success) {
        if (statusEl) statusEl.textContent = "No valid path to drive.";
        return;
      }

      try {
        window.Controls.resetControls();
        await window.AutonomousDrive.startAutonomousDrive(planToUse.path);
        if (statusEl) statusEl.textContent = "";
      } catch (error) {
        console.error("Failed to start autonomous drive:", error);
        if (statusEl) statusEl.textContent = error.message;
      }
    });
  }

  if (stopButton) {
    stopButton.addEventListener("click", async () => {
      try {
        await window.AutonomousDrive.stopAutonomousDrive();
      } catch (error) {
        console.error("Failed to stop autonomous drive:", error);
        if (statusEl) statusEl.textContent = error.message;
      }
    });
  }
}

// ---------- Stage 5a/5b: Mapping ----------

function initMappingControls() {
  const toggleFreeCheckbox = document.getElementById("mapping-show-free-toggle");
  const toggleSlamCheckbox = document.getElementById("mapping-show-slam-toggle");

  if (toggleFreeCheckbox) {
    toggleFreeCheckbox.addEventListener("change", () => {
      window.MapRenderer.setShowFreeCells(toggleFreeCheckbox.checked);
    });
  }

  if (toggleSlamCheckbox) {
    toggleSlamCheckbox.addEventListener("change", () => {
      window.MapRenderer.setShowSlamMap(toggleSlamCheckbox.checked);
    });
  }
}

// ---------- Stage 6: Camera ----------

function initCameraView() {
  cameraCanvas = document.getElementById("camera-canvas");
  overlayCanvas = document.getElementById("camera-overlay-canvas");

  if (!cameraCanvas || !overlayCanvas) return;

  overlayCtx = overlayCanvas.getContext("2d");

  const toggleCheckbox = document.getElementById("camera-view-toggle");
  if (toggleCheckbox) {
    toggleCheckbox.addEventListener("change", () => {
      const isVisible = toggleCheckbox.checked;
      const content = document.getElementById("camera-panel-content");
      if (content) content.style.display = isVisible ? "block" : "none";
      if (window.CameraView) window.CameraView.setActive(isVisible);
    });
  }

  window.addEventListener("resize", () => {
    if (window.CameraView) window.CameraView.handleResize();
  });
}

function ensureCameraSceneReady(state) {
  if (!cameraCanvas || cameraInitialized) return;
  if (!state || !state.world) return;

  window.CameraScene.initScene(state.world.bounds);
  window.CameraView.initCameraView(cameraCanvas);
  cameraInitialized = true;
}

function updateCameraFeed(state) {
  if (!cameraInitialized) return;

  if (!staticObstaclesLoaded && state.world && state.world.obstacles) {
    window.CameraScene.setStaticObstacles(state.world.obstacles);
    staticObstaclesLoaded = true;
  }

  if (state.autonomous && state.autonomous.dynamic_obstacles) {
    window.CameraScene.updateDynamicObstacles(state.autonomous.dynamic_obstacles);
  }

  window.CameraView.updateCameraPose(state.pose);
}

async function pollDetections() {
  if (!overlayCtx || !window.ApiClient.fetchDetections) return;

  try {
    const detections = await window.ApiClient.fetchDetections();
    window.DetectionOverlay.drawDetections(overlayCtx, detections, 640, 480);
  } catch (error) {
    console.error("Error fetching detections:", error);
  }
}

async function pollMetrics() {
  if (!window.AnalyticsDashboard) return;

  try {
    const metrics = await window.AnalyticsDashboard.fetchMetrics();
    window.AnalyticsDashboard.updateDashboard(metrics);
  } catch (error) {
    console.error("Error fetching metrics:", error);
  }
}

function initAnalyticsControls() {
  const resetButton = document.getElementById("metrics-reset-button");

  if (resetButton) {
    resetButton.addEventListener("click", async () => {
      try {
        await window.AnalyticsDashboard.resetMetrics();
        await pollMetrics(); // Immediately reflect the reset, without waiting for the next poll interval
      } catch (error) {
        console.error("Failed to reset metrics:", error);
      }
    });
  }
}

// ---------- Panel updates ----------

function updateStatePanel(state) {
  if (!state || !state.pose) return;

  const setText = (id, value) => {
    const el = document.getElementById(id);
    if (el) el.textContent = value;
  };

  setText(ELEMENT_IDS.statePoseX, state.pose.x.toFixed(2));
  setText(ELEMENT_IDS.statePoseY, state.pose.y.toFixed(2));
  setText(ELEMENT_IDS.statePoseTheta, state.pose.theta.toFixed(2));

  if (state.velocity) {
    setText(ELEMENT_IDS.stateLinear, state.velocity.linear.toFixed(2));
    setText(ELEMENT_IDS.stateAngular, state.velocity.angular.toFixed(2));
  }
}

function updateLocalizationPanel(localization) {
  const setText = (id, value) => {
    const el = document.getElementById(id);
    if (el) el.textContent = value;
  };

  if (localization.estimate) {
    setText("loc-estimate-x", localization.estimate.x.toFixed(2));
    setText("loc-estimate-y", localization.estimate.y.toFixed(2));
  }

  const drift = window.TrajectoryTracker.computeDrift(localization);
  const odometryDrift = window.TrajectoryTracker.computeOdometryDrift(localization);

  if (drift !== null) {
    setText("loc-fused-drift", drift.toFixed(3));
  }
  if (odometryDrift !== null) {
    setText("loc-odometry-drift", odometryDrift.toFixed(3));
  }
}

function updateAutonomousPanel(autonomousState) {
  if (!autonomousState) return;

  window.AutonomousDrive.syncModeFromState(autonomousState);

  const modeText = document.getElementById("autonomous-mode-text");
  const startButton = document.getElementById("autonomous-start-button");
  const stopButton = document.getElementById("autonomous-stop-button");

  const isActive = autonomousState.mode === "autonomous";

  if (modeText) {
    modeText.textContent = isActive ? "Autonomous" : "Manual";
    modeText.classList.toggle("mode-autonomous", isActive);
    modeText.classList.toggle("mode-manual", !isActive);
  }

  if (startButton) startButton.disabled = isActive;
  if (stopButton) stopButton.disabled = !isActive;
}

function updateMappingPanel(mapping) {
  const stats = window.MapRenderer.computeMapStats(mapping);

  const setText = (id, value) => {
    const el = document.getElementById(id);
    if (el) el.textContent = value;
  };

  setText("mapping-occupied-count", stats.occupiedCount);
  setText("mapping-free-count", stats.freeCount);
  setText("mapping-known-count", stats.totalKnownCells);
}

function updateSlamPanel(slam, groundTruthPose) {
  const setText = (id, value) => {
    const el = document.getElementById(id);
    if (el) el.textContent = value;
  };

  if (slam.pose_estimate) {
    setText("slam-estimate-x", slam.pose_estimate.x.toFixed(2));
    setText("slam-estimate-y", slam.pose_estimate.y.toFixed(2));
  }

  setText("slam-match-score", slam.match_score.toFixed(2));

  const drift = window.MapRenderer.computeSlamDrift(slam.pose_estimate, groundTruthPose);
  if (drift !== null) {
    setText("slam-drift", drift.toFixed(3));
  }

  const stats = window.MapRenderer.computeMapStats(slam.map);
  setText("slam-known-count", stats.totalKnownCells);
}

function updateConnectionIndicator(isConnected) {
  const dot = document.getElementById(ELEMENT_IDS.statusDot);
  const text = document.getElementById(ELEMENT_IDS.statusText);

  if (dot) {
    dot.classList.toggle("connected", isConnected);
    dot.classList.toggle("disconnected", !isConnected);
  }

  if (text) {
    text.textContent = isConnected ? "Connected" : "Disconnected";
  }
}

// ---------- Polling loops ----------

async function pollState() {
  try {
    const state = await window.ApiClient.fetchState();
    latestState = state;
    updateStatePanel(state);

    if (state.sensors) {
      window.SensorPanel.updateSensorPanel(state.sensors);
    }

    if (state.localization) {
      window.TrajectoryTracker.recordLocalization(state.localization);
      updateLocalizationPanel(state.localization);
    }

    if (state.autonomous) {
      updateAutonomousPanel(state.autonomous);
    }

    if (state.mapping) {
      updateMappingPanel(state.mapping);
    }

    if (state.slam) {
      updateSlamPanel(state.slam, state.pose);
    }

    ensureCameraSceneReady(state);
    updateCameraFeed(state);
  } catch (error) {
    console.error("Error fetching simulation state:", error);
  }
}

async function pollConnection() {
  const isConnected = await window.ApiClient.checkConnection();
  updateConnectionIndicator(isConnected);
}

async function sendCurrentControl() {
  if (window.AutonomousDrive && window.AutonomousDrive.isActive()) return;

  try {
    await window.ApiClient.sendControl(latestControl.linear, latestControl.angular);
  } catch (error) {
    console.error("Error sending control command:", error);
  }
}

// ---------- Render loop ----------

function renderLoop(timestampMs) {
  try {
    if (ctx) {
      const trajectoryHistory = window.TrajectoryTracker
        ? window.TrajectoryTracker.getTrajectoryHistory()
        : null;
      const planningResult = window.PlanningClient
        ? window.PlanningClient.getLatestResults()
        : null;
      const planningSelection = window.PlanningClient
        ? window.PlanningClient.getSelection()
        : null;

      window.Renderer.renderScene(ctx, latestState, trajectoryHistory, planningResult, planningSelection);
    }

    if (window.CameraView) {
      window.CameraView.renderFrame(timestampMs || 0);
    }
  } catch (error) {
    console.error("Render loop error:", error);
  }
  requestAnimationFrame(renderLoop);
}

// ---------- Init ----------

function init() {
  initCanvas();
  initPlanningControls();
  initAutonomousControls();
  initMappingControls();
  initCameraView();
  initAnalyticsControls();

  window.Controls.initControls((control) => {
    latestControl = control;
  });

  setInterval(pollState, STATE_POLL_INTERVAL_MS);
  setInterval(pollConnection, CONNECTION_CHECK_INTERVAL_MS);
  setInterval(sendCurrentControl, CONTROL_SEND_INTERVAL_MS);
  setInterval(pollDetections, DETECTIONS_POLL_INTERVAL_MS);
  setInterval(pollMetrics, 500); // Metrics don't need to update as frequently as pose/sensors

  pollConnection();

  requestAnimationFrame(renderLoop);
}

document.addEventListener("DOMContentLoaded", init);
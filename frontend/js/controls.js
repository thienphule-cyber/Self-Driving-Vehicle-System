// controls.js
// Responsible ONLY for capturing keyboard input and translating it
// into control commands (linear velocity, angular velocity).
// Does not talk to the API directly - it reports state via a callback,
// so main.js decides when/how often to send commands to the backend.
//
// Stage 4: keyboard input is ignored entirely while autonomous drive is
// active, since the backend already ignores manual control commands in
// that mode - this just avoids sending pointless requests and keeps the
// UI from suggesting manual control is possible.

const MAX_LINEAR_VELOCITY = 1.0;   // m/s (adjust to match backend config.py)
const MAX_ANGULAR_VELOCITY = 1.5;  // rad/s

const pressedKeys = new Set();

let currentLinear = 0;
let currentAngular = 0;

let onControlChange = null;

const KEY_BINDINGS = {
  ArrowUp: "forward",
  KeyW: "forward",
  ArrowDown: "backward",
  KeyS: "backward",
  ArrowLeft: "left",
  KeyA: "left",
  ArrowRight: "right",
  KeyD: "right",
};

function computeControlOutput() {
  let linear = 0;
  let angular = 0;

  if (pressedKeys.has("forward")) linear += MAX_LINEAR_VELOCITY;
  if (pressedKeys.has("backward")) linear -= MAX_LINEAR_VELOCITY;
  if (pressedKeys.has("left")) angular += MAX_ANGULAR_VELOCITY;
  if (pressedKeys.has("right")) angular -= MAX_ANGULAR_VELOCITY;

  return { linear, angular };
}

function handleKeyDown(event) {
  if (window.AutonomousDrive && window.AutonomousDrive.isActive()) return;

  const action = KEY_BINDINGS[event.code];
  if (!action) return;

  pressedKeys.add(action);
  updateControlOutput();
}

function handleKeyUp(event) {
  const action = KEY_BINDINGS[event.code];
  if (!action) return;

  pressedKeys.delete(action);
  updateControlOutput();
}

function updateControlOutput() {
  const { linear, angular } = computeControlOutput();

  if (linear !== currentLinear || angular !== currentAngular) {
    currentLinear = linear;
    currentAngular = angular;

    if (typeof onControlChange === "function") {
      onControlChange({ linear: currentLinear, angular: currentAngular });
    }
  }
}

function initControls(callback) {
  onControlChange = callback;
  window.addEventListener("keydown", handleKeyDown);
  window.addEventListener("keyup", handleKeyUp);
}

function getCurrentControl() {
  return { linear: currentLinear, angular: currentAngular };
}

/**
 * Clears any currently-pressed keys and zeroes the control output.
 * Called when autonomous drive starts, so a key held down before
 * switching modes doesn't leave stale manual control state around.
 */
function resetControls() {
  pressedKeys.clear();
  currentLinear = 0;
  currentAngular = 0;
}

window.Controls = {
  initControls,
  getCurrentControl,
  resetControls,
};
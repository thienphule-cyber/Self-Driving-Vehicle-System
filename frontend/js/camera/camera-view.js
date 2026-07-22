// camera-view.js
// Responsible ONLY for the Three.js camera, WebGL renderer, and the
// camera feed's own render loop. Positions the camera at the vehicle's
// pose each frame. Does not build scene content (see camera-scene.js)
// and does not draw detection overlays (see detection-overlay.js).
//
// Runs its own throttled render loop, separate from the main 2D canvas's
// requestAnimationFrame loop in main.js - full 3D rendering at 60fps
// alongside the 2D top-down view would be wasteful, since the camera
// feed is a secondary/inset view, not the primary display.

const CAMERA_MOUNT_HEIGHT = 0.3;         // Must match backend core/config.py CAMERA_MOUNT_HEIGHT
const CAMERA_MOUNT_FORWARD_OFFSET = 0.2; // Must match backend core/config.py CAMERA_MOUNT_FORWARD_OFFSET
const CAMERA_FOV_DEGREES = 90;           // Must match backend core/config.py CAMERA_HORIZONTAL_FOV_DEGREES (horizontal) -
                                          // Three.js PerspectiveCamera fov is vertical, converted below.

const TARGET_FPS = 20; // Camera feed renders at a reduced rate vs. the main 60fps canvas loop
const FRAME_INTERVAL_MS = 1000 / TARGET_FPS;

let camera = null;
let renderer = null;
let canvasElement = null;
let lastRenderTime = 0;
let isActive = false;

/**
 * Creates the Three.js PerspectiveCamera and WebGLRenderer, attached to
 * the given canvas element. Call once after the canvas exists in the DOM.
 */
function initCameraView(canvas) {
  canvasElement = canvas;

  const aspect = canvas.clientWidth / canvas.clientHeight;

  // Three.js PerspectiveCamera.fov is the VERTICAL field of view;
  // convert from this project's horizontal FOV convention (matching the
  // backend's object_detection.py) using the standard aspect-ratio formula.
  const horizontalFovRadians = (CAMERA_FOV_DEGREES * Math.PI) / 180;
  const verticalFovRadians = 2 * Math.atan(Math.tan(horizontalFovRadians / 2) / aspect);
  const verticalFovDegrees = (verticalFovRadians * 180) / Math.PI;

  camera = new THREE.PerspectiveCamera(verticalFovDegrees, aspect, 0.05, 20);

  renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setSize(canvas.clientWidth, canvas.clientHeight, false);
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
}

/**
 * Positions and orients the camera at the vehicle's current pose, using
 * the same mount offset (forward + height) as the backend's
 * object_detection.py, so the rendered view and any synthetic detection
 * overlay stay consistent with each other.
 */
function updateCameraPose(pose) {
  if (!camera) return;

  const cameraX = pose.x + Math.cos(pose.theta) * CAMERA_MOUNT_FORWARD_OFFSET;
  const cameraY = pose.y + Math.sin(pose.theta) * CAMERA_MOUNT_FORWARD_OFFSET;

  // World (x, y) -> Three.js (x, y_up, z) : see camera-scene.js for the
  // same convention (world Y maps to Three.js -Z).
  camera.position.set(cameraX, CAMERA_MOUNT_HEIGHT, -cameraY);

  // Look toward a point straight ahead of the vehicle's heading.
  const lookAtX = cameraX + Math.cos(pose.theta);
  const lookAtY = cameraY + Math.sin(pose.theta);
  camera.lookAt(lookAtX, CAMERA_MOUNT_HEIGHT, -lookAtY);
}

/**
 * Renders one frame if enough time has passed since the last render
 * (throttled to TARGET_FPS) and the camera view is currently active
 * (see setActive). Safe to call every animation frame from main.js -
 * internally no-ops most of the time.
 */
function renderFrame(timestampMs) {
  if (!isActive || !renderer || !camera) return;

  if (timestampMs - lastRenderTime < FRAME_INTERVAL_MS) return;
  lastRenderTime = timestampMs;

  const scene = window.CameraScene.getScene();
  if (!scene) return;

  renderer.render(scene, camera);
}

/**
 * Enables/disables rendering - used so the (relatively expensive) 3D
 * camera feed only renders while its panel is actually visible to the
 * user, rather than continuously in the background.
 */
function setActive(value) {
  isActive = value;
}

function handleResize() {
  if (!camera || !renderer || !canvasElement) return;

  const width = canvasElement.clientWidth;
  const height = canvasElement.clientHeight;

  camera.aspect = width / height;
  camera.updateProjectionMatrix();
  renderer.setSize(width, height, false);
}

window.CameraView = {
  initCameraView,
  updateCameraPose,
  renderFrame,
  setActive,
  handleResize,
};
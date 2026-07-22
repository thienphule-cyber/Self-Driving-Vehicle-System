// camera-scene.js
// Responsible ONLY for building and updating the Three.js SCENE (meshes
// for obstacles, ground plane, lighting) from simulation state. Does not
// own the camera, renderer, or render loop - see camera-view.js for that.
// Keeping scene construction separate from camera/rendering mirrors the
// existing renderer.js / main.js separation of concerns used since Stage 0.

const GROUND_COLOR = 0x14161a;
const STATIC_OBSTACLE_COLOR = 0xe05252;
const DYNAMIC_OBSTACLE_COLOR = 0xf0883e;

let scene = null;
let groundMesh = null;
let staticObstacleMeshes = []; // Rebuilt only when the obstacle count changes (static obstacles never move)
let dynamicObstacleMeshes = []; // Positions updated every frame

/**
 * Creates the Three.js scene, ground plane, and lighting. Call once
 * before the first render.
 */
function initScene(worldBounds) {
  scene = new THREE.Scene();
  scene.background = new THREE.Color(0x0d0f13);
  scene.fog = new THREE.Fog(0x0d0f13, 3, 10);

  const ambientLight = new THREE.AmbientLight(0xffffff, 0.5);
  scene.add(ambientLight);

  const directionalLight = new THREE.DirectionalLight(0xffffff, 0.6);
  directionalLight.position.set(3, 5, 2);
  scene.add(directionalLight);

  const groundWidth = worldBounds.max_x - worldBounds.min_x;
  const groundDepth = worldBounds.max_y - worldBounds.min_y;
  const groundGeometry = new THREE.PlaneGeometry(groundWidth, groundDepth);
  const groundMaterial = new THREE.MeshLambertMaterial({ color: GROUND_COLOR });
  groundMesh = new THREE.Mesh(groundGeometry, groundMaterial);
  groundMesh.rotation.x = -Math.PI / 2; // Lay flat on the XZ plane
  groundMesh.position.set(
    (worldBounds.min_x + worldBounds.max_x) / 2,
    0,
    -(worldBounds.min_y + worldBounds.max_y) / 2
  );
  scene.add(groundMesh);

  return scene;
}

/**
 * Converts a 2D world obstacle (circle or rectangle, as returned by
 * world.to_dict()) into a 3D mesh extruded by its extrusion_height.
 * World (x, y) maps to Three.js (x, -y, z=0..height) - Y is negated
 * because Three.js uses a right-handed coordinate system with Y up,
 * while this project's 2D world uses Y as a ground-plane axis.
 */
function buildObstacleMesh(obstacle, color) {
  const height = obstacle.extrusion_height || 0.5;
  let geometry;

  if (obstacle.type === "circle") {
    geometry = new THREE.CylinderGeometry(obstacle.radius, obstacle.radius, height, 16);
  } else {
    geometry = new THREE.BoxGeometry(obstacle.width, height, obstacle.height);
  }

  const material = new THREE.MeshLambertMaterial({ color });
  const mesh = new THREE.Mesh(geometry, material);

  mesh.position.set(obstacle.x, height / 2, -obstacle.y);

  return mesh;
}

/**
 * Rebuilds static obstacle meshes. Since static obstacles never change
 * (unchanged since Stage 0), this only needs to run once - call it the
 * first time world data is available, not every frame.
 */
function setStaticObstacles(obstacles) {
  if (!scene) return;

  staticObstacleMeshes.forEach((mesh) => scene.remove(mesh));
  staticObstacleMeshes = [];

  obstacles.forEach((obstacle) => {
    const mesh = buildObstacleMesh(obstacle, STATIC_OBSTACLE_COLOR);
    scene.add(mesh);
    staticObstacleMeshes.push(mesh);
  });
}

/**
 * Updates dynamic obstacle meshes every frame. Rebuilds meshes only when
 * the count changes (rare); otherwise just updates positions, which is
 * far cheaper than recreating geometry every frame.
 */
function updateDynamicObstacles(obstacles) {
  if (!scene) return;

  if (dynamicObstacleMeshes.length !== obstacles.length) {
    dynamicObstacleMeshes.forEach((mesh) => scene.remove(mesh));
    dynamicObstacleMeshes = obstacles.map((obstacle) => {
      const mesh = buildObstacleMesh(obstacle, DYNAMIC_OBSTACLE_COLOR);
      scene.add(mesh);
      return mesh;
    });
    return;
  }

  obstacles.forEach((obstacle, index) => {
    const mesh = dynamicObstacleMeshes[index];
    const height = obstacle.extrusion_height || 0.5;
    mesh.position.set(obstacle.x, height / 2, -obstacle.y);
  });
}

function getScene() {
  return scene;
}

window.CameraScene = {
  initScene,
  setStaticObstacles,
  updateDynamicObstacles,
  getScene,
};
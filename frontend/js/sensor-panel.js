// sensor-panel.js
// Responsible ONLY for updating the Encoder/IMU readout panel in the DOM.
// LiDAR is visualized directly on the canvas (see renderer.js), not here,
// since raw per-ray distances aren't meaningful to show as numbers.

const SENSOR_ELEMENT_IDS = {
  encoderLeft: "sensor-encoder-left",
  encoderRight: "sensor-encoder-right",
  imuAngularVelocity: "sensor-imu-angular",
  imuLinearAcceleration: "sensor-imu-accel",
  lidarRayCount: "sensor-lidar-ray-count",
  lidarMinDistance: "sensor-lidar-min-distance",
};

function setText(id, value) {
  const el = document.getElementById(id);
  if (el) el.textContent = value;
}

/**
 * Updates the sensor panel with the latest readings from the simulation
 * state. Expects `sensors` to match the shape returned by the backend:
 * {
 *   lidar: { num_rays, max_range, angles: [...], distances: [...] },
 *   encoder: { left_wheel_velocity, right_wheel_velocity },
 *   imu: { angular_velocity, linear_acceleration }
 * }
 */
function updateSensorPanel(sensors) {
  if (!sensors) return;

  if (sensors.encoder) {
    setText(SENSOR_ELEMENT_IDS.encoderLeft, sensors.encoder.left_wheel_velocity.toFixed(3));
    setText(SENSOR_ELEMENT_IDS.encoderRight, sensors.encoder.right_wheel_velocity.toFixed(3));
  }

  if (sensors.imu) {
    setText(SENSOR_ELEMENT_IDS.imuAngularVelocity, sensors.imu.angular_velocity.toFixed(3));
    setText(SENSOR_ELEMENT_IDS.imuLinearAcceleration, sensors.imu.linear_acceleration.toFixed(3));
  }

  if (sensors.lidar && sensors.lidar.distances && sensors.lidar.distances.length > 0) {
    const minDistance = Math.min(...sensors.lidar.distances);
    setText(SENSOR_ELEMENT_IDS.lidarRayCount, sensors.lidar.num_rays);
    setText(SENSOR_ELEMENT_IDS.lidarMinDistance, minDistance.toFixed(2));
  }
}

window.SensorPanel = {
  updateSensorPanel,
};
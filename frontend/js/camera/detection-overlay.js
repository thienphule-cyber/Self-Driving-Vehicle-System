// detection-overlay.js
// Responsible ONLY for drawing synthetic detection bounding boxes (from
// the backend's core/perception/object_detection.py) on top of the
// camera feed. Uses a separate 2D canvas overlaid on the WebGL camera
// canvas via CSS, rather than drawing into the 3D scene itself - keeps
// bounding-box drawing (a 2D concern) decoupled from 3D rendering.

const BBOX_COLOR = "#4caf50";
const BBOX_LABEL_COLOR = "#4caf50";
const BBOX_LINE_WIDTH = 2;

/**
 * Draws all detection bounding boxes onto the given 2D canvas context.
 * `detections` matches the shape returned by GET /api/detections:
 * [{ distance: number, bbox: { x_min, x_max, y_min, y_max } }, ...]
 * Bounding box coordinates are in the backend's CAMERA_IMAGE_WIDTH /
 * CAMERA_IMAGE_HEIGHT pixel space - scaled here to the overlay canvas's
 * actual rendered size, which may differ.
 */
function drawDetections(ctx, detections, sourceImageWidth, sourceImageHeight) {
  const canvasWidth = ctx.canvas.width;
  const canvasHeight = ctx.canvas.height;

  ctx.clearRect(0, 0, canvasWidth, canvasHeight);

  if (!detections || detections.length === 0) return;

  const scaleX = canvasWidth / sourceImageWidth;
  const scaleY = canvasHeight / sourceImageHeight;

  ctx.save();
  ctx.strokeStyle = BBOX_COLOR;
  ctx.lineWidth = BBOX_LINE_WIDTH;
  ctx.font = "12px monospace";
  ctx.fillStyle = BBOX_LABEL_COLOR;

  detections.forEach((detection) => {
    const { x_min, y_min, x_max, y_max } = detection.bbox;

    const boxX = x_min * scaleX;
    const boxY = y_min * scaleY;
    const boxWidth = (x_max - x_min) * scaleX;
    const boxHeight = (y_max - y_min) * scaleY;

    ctx.strokeRect(boxX, boxY, boxWidth, boxHeight);

    const label = `${detection.distance.toFixed(1)}m`;
    ctx.fillText(label, boxX + 2, boxY - 4 >= 10 ? boxY - 4 : boxY + 12);
  });

  ctx.restore();
}

window.DetectionOverlay = {
  drawDetections,
};
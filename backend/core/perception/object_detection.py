import math
from typing import Dict, Any, List, Optional, Tuple

from core.state import Pose
from core.config import (
    CAMERA_HORIZONTAL_FOV_DEGREES,
    CAMERA_IMAGE_WIDTH,
    CAMERA_IMAGE_HEIGHT,
    CAMERA_MAX_DETECTION_RANGE,
    CAMERA_MOUNT_HEIGHT,
    CAMERA_MOUNT_FORWARD_OFFSET,
)

def detect_obstacles(
    vehicle_pose: Pose,
    obstacles: List[Dict[str, Any]],
) -> List[Dict[str, Any]]:
    camera_x, camera_y, camera_z = _camera_world_position(vehicle_pose)
    detections = []

    for obstacle in obstacles:
        detection = _project_obstacle(obstacle, camera_x, camera_y, camera_z, vehicle_pose.theta)
        if detection is not None:
            detections.append(detection)

    return detections

def _camera_world_position(vehicle_pose: Pose) -> Tuple[float, float, float]:
    camera_x = vehicle_pose.x + math.cos(vehicle_pose.theta) * CAMERA_MOUNT_FORWARD_OFFSET
    camera_y = vehicle_pose.y + math.sin(vehicle_pose.theta) * CAMERA_MOUNT_FORWARD_OFFSET
    camera_z = CAMERA_MOUNT_HEIGHT
    return camera_x, camera_y, camera_z

def _project_obstacle(
    obstacle: Dict[str, Any], camera_x: float, camera_y: float, camera_z: float, camera_heading: float
) -> Optional[Dict[str, Any]]:
    obstacle_x = obstacle["x"]
    obstacle_y = obstacle["y"]
    obstacle_height = obstacle.get("extrusion_height", 0.5)

    # Approximate horizontal "radius" for bounding-box width purposes,
    # regardless of whether the obstacle is a circle or rectangle.
    if "radius" in obstacle:
        obstacle_half_width = obstacle["radius"]
    else:
        obstacle_half_width = max(obstacle.get("width", 0.3), obstacle.get("height", 0.3)) / 2

    dx = obstacle_x - camera_x
    dy = obstacle_y - camera_y
    distance = math.hypot(dx, dy)

    if distance > CAMERA_MAX_DETECTION_RANGE or distance < 1e-6:
        return None

    # Bearing of the obstacle relative to the camera's forward direction
    bearing_to_obstacle = math.atan2(dy, dx) - camera_heading
    bearing_to_obstacle = math.atan2(math.sin(bearing_to_obstacle), math.cos(bearing_to_obstacle))

    half_fov_radians = math.radians(CAMERA_HORIZONTAL_FOV_DEGREES) / 2
    if abs(bearing_to_obstacle) > half_fov_radians:
        return None  # Outside the camera's field of view

    # Angular half-width the obstacle subtends at this distance
    angular_half_width = math.atan2(obstacle_half_width, distance)

    left_bearing = bearing_to_obstacle - angular_half_width
    right_bearing = bearing_to_obstacle + angular_half_width

    box_left_px = _bearing_to_pixel_x(left_bearing, half_fov_radians)
    box_right_px = _bearing_to_pixel_x(right_bearing, half_fov_radians)

    # Vertical extent: approximate using the obstacle's height and the
    # camera's vertical position, projected the same way horizontally is
    # (a simplification - a full pinhole camera model would use a
    # separate vertical FOV, but horizontal-only is sufficient for a
    # illustrative bounding box).
    top_px, bottom_px = _vertical_extent_px(obstacle_height, camera_z, distance)

    return {
        "distance": distance,
        "bbox": {
            "x_min": max(0, min(box_left_px, box_right_px)),
            "x_max": min(CAMERA_IMAGE_WIDTH, max(box_left_px, box_right_px)),
            "y_min": top_px,
            "y_max": bottom_px,
        },
    }

def _bearing_to_pixel_x(bearing: float, half_fov_radians: float) -> float:
    """
    Maps a bearing angle (relative to camera forward) to a pixel X
    coordinate. Positive bearing = obstacle to the vehicle's left (per
    this project's angle convention, theta increases counter-clockwise,
    +y is left - see core/vehicle.py). A forward-facing, non-mirrored
    camera shows left-side objects on the LEFT of the image, so positive
    bearing must map to a SMALLER pixel X, not larger.
    """
    normalized = (half_fov_radians - bearing) / (2 * half_fov_radians)  # 0.0 (left edge) to 1.0 (right edge)
    return normalized * CAMERA_IMAGE_WIDTH

def _vertical_extent_px(obstacle_height: float, camera_z: float, distance: float) -> Tuple[float, float]:
    vertical_fov_radians = math.radians(CAMERA_HORIZONTAL_FOV_DEGREES) * (
        CAMERA_IMAGE_HEIGHT / CAMERA_IMAGE_WIDTH
    )
    half_vertical_fov = vertical_fov_radians / 2

    base_angle = math.atan2(-camera_z, distance)  # Obstacle base is at ground level (z=0)
    top_angle = math.atan2(obstacle_height - camera_z, distance)

    base_px = ((base_angle + half_vertical_fov) / vertical_fov_radians) * CAMERA_IMAGE_HEIGHT
    top_px = ((top_angle + half_vertical_fov) / vertical_fov_radians) * CAMERA_IMAGE_HEIGHT

    # Image Y grows downward - flip so "top" is numerically smaller
    y_top = CAMERA_IMAGE_HEIGHT - max(base_px, top_px)
    y_bottom = CAMERA_IMAGE_HEIGHT - min(base_px, top_px)

    return max(0.0, y_top), min(float(CAMERA_IMAGE_HEIGHT), y_bottom)
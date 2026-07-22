import math
import random
from typing import Dict, Any, List, Optional, Tuple

from core.state import Pose
from core.world import World, Obstacle
from core.config import LIDAR_NUM_RAYS, LIDAR_MAX_RANGE, LIDAR_NOISE_STDDEV

class Lidar:
    def __init__(
        self,
        num_rays: int = LIDAR_NUM_RAYS,
        max_range: float = LIDAR_MAX_RANGE,
        noise_stddev: float = LIDAR_NOISE_STDDEV,
    ) -> None:
        self.num_rays = num_rays
        self.max_range = max_range
        self.noise_stddev = noise_stddev

    def scan(self, pose: Pose, world: World) -> Dict[str, Any]:
        angles: List[float] = []
        distances: List[float] = []

        for i in range(self.num_rays):
            relative_angle = (2 * math.pi * i) / self.num_rays
            world_angle = pose.theta + relative_angle

            distance = self._cast_ray(pose.x, pose.y, world_angle, world)

            angles.append(relative_angle)
            distances.append(distance)

        return {
            "num_rays": self.num_rays,
            "max_range": self.max_range,
            "angles": angles,
            "distances": distances,
        }
    
    def _cast_ray(self, origin_x: float, origin_y: float, angle: float, world: World) -> float:
        direction_x = math.cos(angle)
        direction_y = math.sin(angle)

        closest_distance = self.max_range

        for obstacle in world.obstacles:
            hit_distance = self._intersect_obstacle(
                origin_x, origin_y, direction_x, direction_y, obstacle
            )
            if hit_distance is not None and hit_distance < closest_distance:
                closest_distance = hit_distance

        wall_distance = self._intersect_bounds(
            origin_x, origin_y, direction_x, direction_y, world.bounds
        )
        if wall_distance is not None and wall_distance < closest_distance:
            closest_distance = wall_distance

        noisy_distance = closest_distance + random.gauss(0, self.noise_stddev)
        return max(0.0, min(self.max_range, noisy_distance))
    
    def _intersect_obstacle(
        self, ox: float, oy: float, dx: float, dy: float, obstacle: Obstacle
    ) -> Optional[float]:
        if obstacle.type == "circle":
            return self._intersect_circle(ox, oy, dx, dy, obstacle)
        elif obstacle.type == "rectangle":
            return self._intersect_rectangle(ox, oy, dx, dy, obstacle)
        return None
    
    def _intersect_circle(
        self, ox: float, oy: float, dx: float, dy: float, obstacle: Obstacle
    ) -> Optional[float]:
        """Analytic ray-circle intersection. Returns the nearest positive hit distance."""
        oc_x = ox - obstacle.x
        oc_y = oy - obstacle.y

        b = 2 * (dx * oc_x + dy * oc_y)
        c = oc_x ** 2 + oc_y ** 2 - obstacle.radius ** 2
        discriminant = b ** 2 - 4 * c

        if discriminant < 0:
            return None

        sqrt_disc = math.sqrt(discriminant)
        t1 = (-b - sqrt_disc) / 2
        t2 = (-b + sqrt_disc) / 2

        for t in sorted((t1, t2)):
            if t > 1e-6:  # Ignore hits behind or exactly at the ray origin
                return t

        return None
    
    def _intersect_rectangle(
        self, ox: float, oy: float, dx: float, dy: float, obstacle: Obstacle
    ) -> Optional[float]:
        """Ray-AABB intersection, treating the rectangle as axis-aligned."""
        half_w = obstacle.width / 2
        half_h = obstacle.height / 2

        min_x = obstacle.x - half_w
        max_x = obstacle.x + half_w
        min_y = obstacle.y - half_h
        max_y = obstacle.y + half_h

        result = self._ray_aabb(ox, oy, dx, dy, min_x, min_y, max_x, max_y)
        if result is None:
            return None

        t_near, t_far = result
        if t_far < 0:
            return None  # Box is entirely behind the ray

        # If origin is outside the box, t_near is the entry point.
        # If origin is somehow inside, fall back to the exit point.
        if t_near > 1e-6:
            return t_near
        if t_far > 1e-6:
            return t_far
        return None
    
    def _intersect_bounds(
        self, ox: float, oy: float, dx: float, dy: float, bounds: Dict[str, float]
    ) -> Optional[float]:
        result = self._ray_aabb(
            ox, oy, dx, dy,
            bounds["min_x"], bounds["min_y"],
            bounds["max_x"], bounds["max_y"],
        )
        if result is None:
            return None

        _, t_far = result
        return t_far if t_far > 0 else None
    
    @staticmethod
    def _ray_aabb(
        ox: float, oy: float, dx: float, dy: float,
        min_x: float, min_y: float, max_x: float, max_y: float,
    ) -> Optional[Tuple[float, float]]:
        t_min = -math.inf
        t_max = math.inf

        for origin, direction, lo, hi in ((ox, dx, min_x, max_x), (oy, dy, min_y, max_y)):
            if abs(direction) < 1e-12:
                if origin < lo or origin > hi:
                    return None  # Ray is parallel to this axis and outside the slab
                continue

            t1 = (lo - origin) / direction
            t2 = (hi - origin) / direction
            if t1 > t2:
                t1, t2 = t2, t1

            t_min = max(t_min, t1)
            t_max = min(t_max, t2)

        if t_min > t_max:
            return None

        return t_min, t_max
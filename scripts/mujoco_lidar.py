"""Organized VLP-16-style ray scans from an MJCF site (no ROS dependency)."""
from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass(frozen=True)
class LidarScan:
    ranges_m: np.ndarray
    points_local: np.ndarray
    geom_ids: np.ndarray
    valid: np.ndarray
    origin_world: np.ndarray
    rotation_world_lidar: np.ndarray


class MujocoLidar:
    def __init__(self, model, site_name="front_lidar", geometry="auto", width=720, height=16,
                 min_range=0.15, max_range=20.0):
        if width < 2 or height < 2 or not 0 < min_range < max_range:
            raise ValueError("Invalid scan dimensions or range limits")
        self.model = model
        self.site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
        if self.site_id < 0:
            raise ValueError(f"Missing LiDAR site: {site_name}")
        self.width, self.height = width, height
        self.min_range, self.max_range = min_range, max_range
        if geometry == "auto":
            geometry = "visual" if np.any(model.geom_group == 1) else "collision"
        if geometry not in ("visual", "collision"):
            raise ValueError("geometry must be auto, visual or collision")
        group = 1 if geometry == "visual" else 0
        if not np.any(model.geom_group == group):
            raise ValueError(f"No {geometry} geometries found")
        self.geometry = geometry
        self.geomgroup = np.zeros(6, dtype=np.uint8)
        self.geomgroup[[group, 2]] = 1  # robot geometry + environment
        az, el = np.meshgrid(np.linspace(-np.pi, np.pi, width), np.deg2rad(np.linspace(-15, 15, height)))
        self.directions = np.stack((np.cos(el)*np.cos(az), np.cos(el)*np.sin(az), np.sin(el)), axis=-1)
        self.directions = np.ascontiguousarray(self.directions, dtype=np.float64)
        # Recent bindings add an optional surface-normal output to mj_ray.
        self._normal_arg = None

    def _ray(self, data, origin, direction, geomid):
        args = (self.model, data, origin, direction, self.geomgroup, True, -1, geomid)
        if self._normal_arg is None:
            try:
                value = mujoco.mj_ray(*args)
                self._normal_arg = False
                return value
            except TypeError:
                value = mujoco.mj_ray(*args, None)
                self._normal_arg = True
                return value
        return mujoco.mj_ray(*args, None) if self._normal_arg else mujoco.mj_ray(*args)

    def scan(self, data):
        """Call after mj_forward (or equivalent position update). Does not step physics.

        Starts rays at min_range to avoid the enclosing sensor housing. This is
        near clipping, not a physical model of sub-minimum-range occlusion.
        All robot bodies remain eligible for intersection, including the fused base.
        """
        p = data.site_xpos[self.site_id].copy()
        R = data.site_xmat[self.site_id].reshape(3, 3).copy()
        directions = np.ascontiguousarray(self.directions.reshape(-1, 3) @ R.T)
        ranges = np.full(len(directions), np.nan)
        ids = np.full(len(directions), -1, dtype=np.int32)
        hit_id = np.empty(1, dtype=np.int32)
        for i, d in enumerate(directions):
            hit_id[0] = -1
            distance = self._ray(data, p + self.min_range*d, d, hit_id)
            total = self.min_range + distance
            if hit_id[0] >= 0 and np.isfinite(distance) and distance >= 0 and total <= self.max_range:
                ranges[i], ids[i] = total, hit_id[0]
        shape = (self.height, self.width)
        ranges = ranges.reshape(shape)
        return LidarScan(ranges, ranges[..., None]*self.directions, ids.reshape(shape), np.isfinite(ranges), p, R)

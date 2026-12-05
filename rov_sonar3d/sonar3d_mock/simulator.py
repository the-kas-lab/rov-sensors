"""Synthetic Water Linked Sonar 3D-15 shots.

Every pixel of the 256 x 64 image is a ray from the transducer, using the sonar's own
pixel -> angle convention (Water Linked integration API docs):
    yaw   = col / (width - 1) * fov_h - fov_h / 2      positive = starboard
    pitch = row / (height - 1) * fov_v - fov_v / 2     positive = up
    direction (sonar axes: x forward, y right, z down) =
        (cos(pitch) cos(yaw), cos(pitch) sin(yaw), -sin(pitch))
Each ray is traced against a small scene (seabed, a wall, a pole, rocks); the nearest
hit gives the pixel's distance, and its echo strength falls with incidence angle and
distance. Weak echoes, misses and anything beyond the range become 0 = "no data", as on
the real sonar.
"""

import math
import time

import numpy as np
from pydantic import BaseModel, Field

WIDTH, HEIGHT = 256, 64
FOV_V_DEG = 40.0
MODES = {  # from Water Linked's spec table
    'low-frequency': {'fov_h_deg': 90.0, 'rate_hz': 5.0},
    'high-frequency': {'fov_h_deg': 40.0, 'rate_hz': 20.0},
}
PIXEL_SCALE_M = 0.001        # metres per range-image unit (the mock's choice; the real one is in each message)
MIN_STRENGTH = 30            # echoes weaker than this report "no data"


class Sphere(BaseModel):
    x: float = Field(..., description="metres forward")
    y: float = Field(..., description="metres to starboard")
    z: float = Field(..., description="metres down")
    radius: float = Field(0.5, gt=0)
    reflectivity: float = Field(0.8, ge=0, le=1)


class Pole(BaseModel):
    x: float
    y: float
    radius: float = Field(0.15, gt=0)
    top_z: float = Field(-1.0, description="top of the pole, metres down (negative = above the sonar)")
    reflectivity: float = Field(0.95, ge=0, le=1)


class Scene(BaseModel):
    """Positions are metres from the sonar in a level frame: x forward, y starboard, z down.
    The sonar itself is pitched down by sonar_tilt_deg (approximated as a pitch offset).
    """
    seabed_depth_m: float = Field(2.5, gt=0, description="seabed this far below the sonar")
    seabed_reflectivity: float = Field(0.55, ge=0, le=1)
    sonar_tilt_deg: float = Field(10.0, description="how far the sonar points down")
    wall_distance_m: float | None = Field(11.0, gt=0, description="wall ahead, square to the sonar; null = none")
    wall_half_width_m: float = Field(5.0, gt=0)
    wall_reflectivity: float = 0.9
    poles: list[Pole] = Field(default_factory=lambda: [Pole(x=5.0, y=-1.2), Pole(x=7.5, y=2.0, radius=0.25)])
    rocks: list[Sphere] = Field(default_factory=lambda: [
        Sphere(x=4.0, y=1.0, z=2.2, radius=0.45),
        Sphere(x=8.5, y=-2.5, z=2.0, radius=0.8),
    ])
    sway_deg: float = Field(3.0, ge=0, description="slow yaw wobble of the ROV, so the image moves")
    range_noise_m: float = Field(0.02, ge=0)
    strength_noise: float = Field(12.0, ge=0)
    dropout: float = Field(0.02, ge=0, le=1, description="fraction of pixels randomly missing")
    seed: int | None = None


class Simulator:
    def __init__(self, scene=None):
        self.scene = scene or Scene()
        self._rng = np.random.default_rng(self.scene.seed)
        self._boot = time.monotonic()

    def set_scene(self, scene):
        self.scene = scene
        self._rng = np.random.default_rng(scene.seed)

    def shoot(self, mode, range_min_m, range_max_m):
        """One shot: (distance_m, strength) arrays of shape (HEIGHT, WIDTH); distance 0 = no data."""
        s, rng = self.scene, self._rng
        now = time.monotonic() - self._boot
        fov_h = math.radians(MODES[mode]['fov_h_deg'])
        fov_v = math.radians(FOV_V_DEG)

        yaw = np.arange(WIDTH) / (WIDTH - 1) * fov_h - fov_h / 2
        yaw = yaw + math.radians(s.sway_deg) * math.sin(2 * math.pi * now / 8.0)
        pitch = np.arange(HEIGHT) / (HEIGHT - 1) * fov_v - fov_v / 2 - math.radians(s.sonar_tilt_deg)
        yaw, pitch = np.meshgrid(yaw, pitch)                     # (HEIGHT, WIDTH)
        d = np.stack([np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw), -np.sin(pitch)], axis=-1)

        best_t = np.full(yaw.shape, np.inf)
        best_cos = np.zeros(yaw.shape)          # |cos| of the incidence angle at the hit
        best_refl = np.zeros(yaw.shape)

        def keep(t, cos, refl):
            closer = (t > 0) & (t < best_t)
            best_t[closer] = t[closer]
            best_cos[closer] = cos[closer]
            best_refl[closer] = refl

        dx, dy, dz = d[..., 0], d[..., 1], d[..., 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            # Seabed: plane z = depth, facing up.
            t = np.where(dz > 1e-6, s.seabed_depth_m / dz, np.inf)
            keep(t, np.abs(dz), s.seabed_reflectivity)

            # Wall: plane x = wall_distance, facing the sonar, from the seabed up.
            if s.wall_distance_m is not None:
                t = np.where(dx > 1e-6, s.wall_distance_m / dx, np.inf)
                hit = (np.abs(t * dy) <= s.wall_half_width_m) & (t * dz <= s.seabed_depth_m)
                keep(np.where(hit, t, np.inf), np.abs(dx), s.wall_reflectivity)

            # Poles: vertical cylinders from the seabed up to top_z.
            for p in s.poles:
                a = dx * dx + dy * dy
                b = -2 * (dx * p.x + dy * p.y)
                c = p.x * p.x + p.y * p.y - p.radius * p.radius
                disc = b * b - 4 * a * c
                t = np.where(disc >= 0, (-b - np.sqrt(np.maximum(disc, 0))) / (2 * a), np.inf)
                z = t * dz
                t = np.where((z >= p.top_z) & (z <= s.seabed_depth_m), t, np.inf)
                nx, ny = (t * dx - p.x) / p.radius, (t * dy - p.y) / p.radius
                keep(t, np.abs(nx * dx + ny * dy), p.reflectivity)

            # Rocks: spheres.
            for r in s.rocks:
                c = np.array([r.x, r.y, r.z])
                proj = d @ c
                disc = proj * proj - (c @ c - r.radius * r.radius)
                t = np.where(disc >= 0, proj - np.sqrt(np.maximum(disc, 0)), np.inf)
                hit_pt = d * t[..., None]
                n = (hit_pt - c) / r.radius
                keep(t, np.abs(np.sum(n * d, axis=-1)), r.reflectivity)

        found = np.isfinite(best_t) & (best_t >= range_min_m) & (best_t <= range_max_m)
        strength = best_refl * (0.35 + 0.65 * best_cos) / (1.0 + 0.04 * best_t) * 255.0
        strength = np.where(found, strength, 8.0) + rng.normal(0.0, s.strength_noise, yaw.shape)
        strength = np.clip(strength, 0, 255).astype(np.uint8)

        distance = np.where(found, best_t + rng.normal(0.0, s.range_noise_m, yaw.shape), 0.0)
        valid = found & (strength >= MIN_STRENGTH) & (rng.random(yaw.shape) >= s.dropout)
        distance = np.where(valid, np.clip(distance, range_min_m, range_max_m), 0.0)
        return distance.astype(np.float32), strength

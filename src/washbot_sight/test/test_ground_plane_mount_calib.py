"""Unit tests for ground-plane mount z/pitch estimation helpers."""

from __future__ import annotations

import math

import numpy as np

from washbot_sight.geometry.ground_plane_mount_calib import (
    _orient_ground_normal,
    _ransac_plane_numpy,
    plane_angles,
)


def _make_plane_points(
    *,
    pitch_down_deg: float,
    z_m: float,
    roll_deg: float = 0.0,
    n: int = 800,
    noise: float = 0.0,
    seed: int = 0,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Build points on a plane with known pitch/roll/height in optical frame.

    Ground normal (after +Y-down orient) has:
      pitch = atan2(nz, ny), roll = atan2(nx, ny), |d| = z_m
    Plane: n·x + d = 0 with d = -z_m * sign so origin is above ground when
    looking down (ny>0).
    """
    pitch = math.radians(pitch_down_deg)
    roll = math.radians(roll_deg)
    # Construct normal with given pitch/roll relative to +Y.
    # ny = cos(tilt-ish); use pitch/roll definitions directly:
    # pitch = atan2(nz, ny), roll = atan2(nx, ny)
    # Choose ny > 0, then nz = ny * tan(pitch), nx = ny * tan(roll)
    ny = 1.0
    nz = math.tan(pitch)
    nx = math.tan(roll)
    normal = np.array([nx, ny, nz], dtype=np.float64)
    normal /= np.linalg.norm(normal)
    d = -float(z_m)  # origin distance |d| when |n|=1 and plane below/at +Y
    # If n points roughly +Y and camera is above ground, points have positive
    # n·p when below? For n·x + d = 0 with d=-z and n≈(0,1,0), y = z_m.
    # Better: place centroid at point p0 = -d * normal (on plane), distance |d|.
    # With d = -z_m and n unit, origin_distance = |d| = z_m, and plane is
    # n·x = z_m. Point on plane along normal: p = z_m * n.
    d = -z_m
    p0 = z_m * normal

    # Orthonormal basis on plane.
    tmp = np.array([1.0, 0.0, 0.0]) if abs(normal[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(normal, tmp)
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)

    rng = np.random.default_rng(seed)
    a = rng.uniform(-1.5, 1.5, size=n)
    b = rng.uniform(-1.5, 1.5, size=n)
    points = p0[None, :] + a[:, None] * u[None, :] + b[:, None] * v[None, :]
    if noise > 0.0:
        points = points + rng.normal(0.0, noise, size=points.shape)
    return points.astype(np.float64), normal, d


def test_plane_angles_pitch_45():
    # n with pitch 45°, roll 0: ny = nz, nx = 0
    normal = np.array([0.0, 1.0, 1.0], dtype=np.float64)
    normal /= np.linalg.norm(normal)
    angles = plane_angles(normal)
    assert abs(angles['pitch_down_from_horizontal_deg'] - 45.0) < 1e-6
    assert abs(angles['roll_from_horizontal_deg']) < 1e-6


def test_orient_flips_upward_normal():
    normal = np.array([0.0, -1.0, 0.0], dtype=np.float64)
    d = 1.5
    n2, d2 = _orient_ground_normal(normal, d)
    assert float(n2[1]) > 0.0
    assert abs(d2 + 1.5) < 1e-9


def test_ransac_recovers_pitch_and_z():
    points, true_n, true_d = _make_plane_points(
        pitch_down_deg=45.0, z_m=1.0, roll_deg=0.0, n=1200, noise=0.002, seed=1)
    rng = np.random.default_rng(0)
    normal, d, mask = _ransac_plane_numpy(
        points, distance_threshold=0.02, iterations=400, rng=rng)
    normal, d = _orient_ground_normal(normal, d)
    angles = plane_angles(normal)
    z_m = abs(float(d))
    assert abs(angles['pitch_down_from_horizontal_deg'] - 45.0) < 1.0
    assert abs(z_m - 1.0) < 0.05
    assert int(np.count_nonzero(mask)) > 900


def test_ransac_recovers_pitch_30_z_2():
    points, _, _ = _make_plane_points(
        pitch_down_deg=30.0, z_m=2.0, roll_deg=-3.0, n=1500, noise=0.003, seed=2)
    rng = np.random.default_rng(3)
    normal, d, mask = _ransac_plane_numpy(
        points, distance_threshold=0.025, iterations=500, rng=rng)
    normal, d = _orient_ground_normal(normal, d)
    angles = plane_angles(normal)
    assert abs(angles['pitch_down_from_horizontal_deg'] - 30.0) < 1.5
    assert abs(abs(float(d)) - 2.0) < 0.08
    assert abs(angles['roll_from_horizontal_deg'] - (-3.0)) < 1.5
    assert int(np.count_nonzero(mask)) > 1000

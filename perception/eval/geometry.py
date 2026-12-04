"""Plane geometry shared by the scorer. Frames as in campus-delivery-robot/cart_perception/core.py:
base_link is x forward, y left, z up, origin on the ground under the middle of the drive axle."""
from __future__ import annotations

import math


def yaw_of(q) -> float:
    """Yaw of a quaternion with fields x, y, z, w."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pitch_of(q) -> float:
    return math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))


def roll_of(q) -> float:
    return math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))


def to_base(x: float, y: float, pose: tuple[float, float, float]) -> tuple[float, float]:
    """Fixed-frame point -> base_link, pose = (px, py, yaw) of base_link in the fixed frame."""
    px, py, yaw = pose
    dx, dy = x - px, y - py
    return dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)


def to_fixed(x: float, y: float, pose: tuple[float, float, float]) -> tuple[float, float]:
    """base_link point -> fixed frame."""
    px, py, yaw = pose
    return px + x * math.cos(yaw) - y * math.sin(yaw), py + x * math.sin(yaw) + y * math.cos(yaw)


def seg_dist(p, a, b) -> float:
    """Distance from point p to the segment a-b."""
    l2 = (b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 or 1e-9
    t = max(0, min(1, ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / l2))
    return math.hypot(p[0] - a[0] - t * (b[0] - a[0]), p[1] - a[1] - t * (b[1] - a[1]))

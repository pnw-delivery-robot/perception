"""The cart geometry the scorer needs, read from the core repo's params/cart.yaml (the single source of truth).

Never hard-code these: the live scorer once read the LiDAR position from constants of the old cart
(campus-delivery-robot log, 2026-12-02)."""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import yaml


@dataclass(frozen=True)
class CartConfig:
    x_min: float           # footprint rear edge in base_link
    x_max: float           # footprint front edge
    half_width: float
    lidar_x: float         # 2D LiDAR position along x in base_link
    lidar_half_fov: float  # radians, half of the clear arc

    @classmethod
    def from_yaml(cls, path: str | Path) -> "CartConfig":
        p = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
        fp, lid = p["footprint"], p["sensors"]["lidar"]
        return cls(fp["x_min"], fp["x_max"], fp["half_width"], lid["pose"][0], math.radians(lid["fov_deg"] / 2))

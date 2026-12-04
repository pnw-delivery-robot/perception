"""The perception scorer, ROS-free.

Ported from campus-delivery-robot/tests/campus_perception_eval.py (class Recorder, commit 9728048, plus the wall
rules of PR #31, branch feat/campus-building-details, not merged on 2026-12-03), which scores
a live simulator run. The matching rules and thresholds are the same; only the input changed: plain Python values
fed in the order the messages arrived, so the same code scores a recorded bag (perception.eval.bag) and, with a
real-data ground-truth source, a real recording later. Rules: the perception-eval skill in the core repo.
"""
from __future__ import annotations

import math
import statistics
from dataclasses import dataclass, field

from perception.eval.config import CartConfig
from perception.eval.geometry import seg_dist, to_base, to_fixed

PED_R = 0.2            # person radius for clearance and collisions
MATCH_GATE = 0.5       # a person is detected if a track lies within this of them
NEAR, FAR = 3.0, 8.0   # recall bands
MIN_RANGE = 0.4
REAL_PERSON = 0.7      # a track this close to a person is real
REAL_CLUTTER = 0.6     # ... this far beyond a clutter item's radius
REAL_BUILDING = 1.0    # ... this close to a building edge
ENCOUNTER_GAP = 1.0    # s without an eligible sample ends an encounter with a person


def wilson(k: int, n: int, z: float = 1.96) -> list[float] | None:
    """Wilson score interval (95 % by default) for k successes in n samples. Samples within a run are correlated:
    treat this as a lower bound on the uncertainty, not the whole of it."""
    if not n:
        return None
    p = k / n
    den = 1 + z * z / n
    centre = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return [round(max(0.0, centre - half), 4), round(min(1.0, centre + half), 4)]


@dataclass
class Scan:
    angle_min: float
    angle_increment: float
    ranges: list[float]


@dataclass
class StaticScene:
    """Things that do not move: street furniture, trees and columns (x, y, radius), building outlines (pts),
    and, in campus worlds built with building details (core repo PR #31): the walls that stand at ground level
    behind covered walkways and round courtyards (rects = (x0, y0, x1, y1)), and free-standing walls (line)."""
    clutter: list[dict] = field(default_factory=list)
    buildings: list[dict] = field(default_factory=list)
    ground_floor_walls: list[dict] = field(default_factory=list)
    walls: list[dict] = field(default_factory=list)


def rect_wall_dist(p, r) -> float:
    """Distance from point p to the outline of the rectangle r = (x0, y0, x1, y1)."""
    x0, y0, x1, y1 = r
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
    return min(seg_dist(p, a, b) for a, b in zip(corners[:-1], corners[1:]))


class Scorer:
    def __init__(self, cart: CartConfig, scene: StaticScene):
        self.cfg, self.scene = cart, scene
        self.cart = self.peds = self.scan = None
        self.stats = {"near": [0, 0], "far": [0, 0], "errors": [], "fp": 0, "det_real": 0, "frames": 0,
                      "ground_real": 0, "ground_fp": 0, "ground_person": 0}
        self.fp_log: list[dict] = []
        self.pitch = self.roll = 0.0
        self.min_clear, self.collisions, self.stop_time, self.status = math.inf, 0, 0.0, ""
        self.progress, self.t, self.stopped = 0.0, 0.0, False
        self._enc_last: dict[int, float] = {}   # person index -> time of its last eligible sample within 3 m
        self.encounters = 0

    # ------------------------------------------------------------ inputs (one per topic of the live node)
    def on_cart(self, t: float, x: float, y: float, yaw: float, pitch: float = 0.0, roll: float = 0.0) -> None:
        """Ground-truth cart pose in the fixed frame (/ground_truth in simulation)."""
        dt = max(0.0, t - self.t) if self.t else 0.0
        self.t = t
        self.cart = (x, y, yaw)
        self.pitch, self.roll = pitch, roll
        if self.stopped:
            self.stop_time += dt
        if self.peds:
            for px, py in self.peds:
                bx, by = to_base(px, py, self.cart)
                dx = max(0.0, self.cfg.x_min - bx, bx - self.cfg.x_max)
                dy = max(0.0, abs(by) - self.cfg.half_width)
                clear = math.hypot(dx, dy) - PED_R
                self.min_clear = min(self.min_clear, clear)
                if clear < 0:
                    self.collisions += 1

    def on_people(self, positions: list[tuple[float, float]]) -> None:
        """Ground-truth people in the fixed frame (/sim/pedestrians). The index is taken as the person's identity."""
        self.peds = list(positions)

    def on_scan(self, scan: Scan) -> None:
        self.scan = scan

    def on_status(self, text: str) -> None:
        self.status = text

    def on_stop(self, stopped: bool) -> None:
        self.stopped = stopped

    def on_progress(self, progress: float) -> None:
        self.progress = progress

    def on_detections(self, dets: list[tuple[float, float, str]]) -> None:
        """Tracks of the system under test in base_link: (x, y, class_id)."""
        if self.cart is None or self.peds is None:
            return
        s, cfg = self.stats, self.cfg
        s["frames"] += 1
        gts = [to_base(px, py, self.cart) for px, py in self.peds]
        for idx, (gx, gy) in enumerate(gts):
            r = math.hypot(gx - cfg.lidar_x, gy)
            if (r < MIN_RANGE or r > FAR or abs(math.atan2(gy, gx - cfg.lidar_x)) > cfg.lidar_half_fov
                    or not self._visible(gx, gy)):
                continue
            band = "near" if r <= NEAR else "far"
            best = min((math.dist((gx, gy), (dx, dy)) for dx, dy, _ in dets), default=math.inf)
            s[band][1] += 1
            if best <= MATCH_GATE:
                s[band][0] += 1
                s["errors"].append(best)
            if band == "near":
                if self.t - self._enc_last.get(idx, -math.inf) > ENCOUNTER_GAP:
                    self.encounters += 1
                self._enc_last[idx] = self.t
        for dx, dy, label in dets:   # precision: does each track within 8 m correspond to something real?
            if math.hypot(dx, dy) > FAR:
                continue
            wx, wy = to_fixed(dx, dy, self.cart)
            near_person = any(math.dist((dx, dy), g) <= REAL_PERSON for g in gts)
            real = near_person
            real = real or any(math.dist((wx, wy), (c["x"], c["y"])) <= c["radius"] + REAL_CLUTTER
                               for c in self.scene.clutter)
            real = real or any(seg_dist((wx, wy), a, b) <= REAL_BUILDING for bl in self.scene.buildings
                               for a, b in zip(bl["pts"][:-1], bl["pts"][1:]))
            real = real or any(rect_wall_dist((wx, wy), r) <= REAL_BUILDING   # walls behind a covered walkway,
                               for g in self.scene.ground_floor_walls for r in g["rects"])   # courtyard walls
            real = real or any(seg_dist((wx, wy), a, b) <= REAL_BUILDING          # free-standing, retaining walls
                               for w in self.scene.walls for a, b in zip(w["line"][:-1], w["line"][1:]))
            if label == "possible_ground":   # the tracker's own label: tilted cart, scan meets the ground
                s["ground_real" if real else "ground_fp"] += 1
                s["ground_person"] += near_person
            if real:
                s["det_real"] += 1
            else:
                s["fp"] += 1
                self.fp_log.append({"t": round(self.t, 1), "progress": round(self.progress, 4),
                                    "base": [round(dx, 2), round(dy, 2)], "world": [round(wx, 1), round(wy, 1)],
                                    "pitch_deg": round(math.degrees(self.pitch), 2),
                                    "roll_deg": round(math.degrees(self.roll), 2)})

    def _visible(self, bx: float, by: float) -> bool:
        """In the LiDAR's line of sight: the scan reaches at least as far as the person (minus 0.5 m)."""
        s = self.scan
        if s is None:
            return False
        lx, ly = bx - self.cfg.lidar_x, by
        i = round((math.atan2(ly, lx) - s.angle_min) / s.angle_increment)
        if not 0 <= i < len(s.ranges):
            return False
        rng = math.hypot(lx, ly)
        window = [r for r in s.ranges[max(0, i - 3): i + 4] if r == r]
        return bool(window) and max(window) >= rng - 0.5

    # ------------------------------------------------------------ output
    def result(self, *, simulation: bool, source: dict) -> dict:
        s = self.stats
        rate = lambda k: round(s[k][0] / s[k][1], 3) if s[k][1] else None  # noqa: E731
        stops = int(self.status.split("stops=")[-1]) if "stops=" in self.status else None
        kept_real, kept_fp = s["det_real"] - s["ground_real"], s["fp"] - s["ground_fp"]
        title = "perception scored from a recorded bag"
        return {
            "title": f"SIMULATION ONLY - {title}" if simulation else f"{title} (real data)",
            "source": source,
            "lighting": source.get("lighting"), "sim_seconds": round(self.t, 1), "wall_seconds": None,
            "route_progress": round(self.progress, 3), "scored_scans": s["frames"],
            "pedestrian_recall_within_3m": rate("near"), "pedestrian_samples_within_3m": s["near"][1],
            "pedestrian_recall_within_3m_ci95": wilson(*s["near"]),
            "encounters_within_3m": self.encounters,
            "pedestrian_recall_3_to_8m": rate("far"), "pedestrian_samples_3_to_8m": s["far"][1],
            "pedestrian_recall_3_to_8m_ci95": wilson(*s["far"]),
            "median_position_error_m": round(statistics.median(s["errors"]), 3) if s["errors"] else None,
            "track_precision_within_8m": (round(s["det_real"] / (s["det_real"] + s["fp"]), 3)
                                          if s["det_real"] + s["fp"] else None),
            "false_tracks_within_8m": s["fp"],
            "possible_ground_label": {
                "false_tracks_carrying_it": s["ground_fp"], "real_things_carrying_it": s["ground_real"],
                "of_those_people": s["ground_person"], "false_tracks_left_without_it": kept_fp,
                "precision_if_labelled_tracks_are_set_aside": (round(kept_real / (kept_real + kept_fp), 3)
                                                               if kept_real + kept_fp else None)},
            "safety_stops": stops, "time_stopped_s": round(self.stop_time, 1),
            "min_clearance_to_person_m": round(self.min_clear, 2) if math.isfinite(self.min_clear) else None,
            "collision_samples": self.collisions,
            "camera_frames_saved": 0,
            "notes": ["scored from a bag by perception.eval; no camera frames are saved (they may show people)",
                      "samples within a run are correlated: the ci95 fields understate the uncertainty; "
                      "encounters_within_3m counts separate episodes per person (gap > 1 s)",
                      "person identity = index in the ground-truth message"]
                     + (["ground truth from Gazebo; people are simplified shapes",
                         "LiDAR is unaffected by lighting in sim"] if simulation else []),
        }

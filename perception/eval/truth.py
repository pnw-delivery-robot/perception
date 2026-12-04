"""Ground-truth sources. The scorer never takes truth from the system under test (perception-eval skill).

- SimTruth: Gazebo, recorded in the bag (/ground_truth, /sim/pedestrians) plus the campus world's truth.json
  (street furniture, trees, building outlines) written by campus-delivery-robot/tools/gen_campus.py.
- RealTruth: not built. How real recordings get ground truth is a team decision (docs/perception-plan.md, A3):
  staged trials on tape-measured marks, hand-labelled frames, surveyed curb positions, RTK for drift.
"""
from __future__ import annotations

import json
from abc import ABC, abstractmethod
from pathlib import Path

from perception.eval.geometry import pitch_of, roll_of, yaw_of
from perception.eval.metrics import Scorer, StaticScene


def stamp_s(header) -> float:
    return header.stamp.sec + header.stamp.nanosec * 1e-9


class GroundTruth(ABC):
    simulation: bool
    topics: tuple[str, ...]
    scene: StaticScene

    @abstractmethod
    def feed(self, topic: str, msg, scorer: Scorer) -> None:
        """Pass one ground-truth message to the scorer."""


class SimTruth(GroundTruth):
    simulation = True
    topics = ("/ground_truth", "/sim/pedestrians")

    def __init__(self, truth_json: str | Path | None):
        if truth_json:
            t = json.loads(Path(truth_json).read_text(encoding="utf-8"))
            # ground_floor_walls and walls exist in worlds generated with building details (core repo PR #31);
            # older truth files lack them and score as before.
            self.scene = StaticScene(t.get("clutter", []), t.get("buildings", []),
                                     t.get("ground_floor_walls", []), t.get("walls", []))
        else:   # without it, every track on furniture or a wall counts as false
            self.scene = StaticScene()

    def feed(self, topic: str, msg, scorer: Scorer) -> None:
        if topic == "/ground_truth":            # nav_msgs/Odometry
            q = msg.pose.pose.orientation
            p = msg.pose.pose.position
            scorer.on_cart(stamp_s(msg.header), p.x, p.y, yaw_of(q), pitch_of(q), roll_of(q))
        elif topic == "/sim/pedestrians":       # geometry_msgs/PoseArray
            scorer.on_people([(p.position.x, p.position.y) for p in msg.poses])


class RealTruth(GroundTruth):
    simulation = False
    topics = ()

    def __init__(self, *_, **__):
        raise NotImplementedError("ground truth for real recordings is not decided yet: see docs/perception-plan.md, "
                                  "workstream A3 (a needs-human decision)")

    def feed(self, topic, msg, scorer):  # pragma: no cover
        raise NotImplementedError

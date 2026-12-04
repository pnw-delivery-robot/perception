"""Replay a recorded rosbag (sqlite3 or mcap) into the scorer, in the order the messages were recorded.

No ROS installation needed: rosbags (Apache-2.0) reads and deserialises the bag in pure Python.
"""
from __future__ import annotations

from pathlib import Path

from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

from perception.eval.metrics import Scan, Scorer
from perception.eval.truth import GroundTruth

# The system under test, as the live scorer subscribed to it.
SUT_TOPICS = ("/scan", "/perception/obstacles", "/perception/safety", "/perception/stop", "/route_follower/progress")
MSGS = Path(__file__).parent / "msgs"


def typestore():
    """ROS 2 Jazzy types plus vision_msgs (not in rosbags' built-in store). Bags that carry their own message
    definitions (mcap, recent sqlite3) use those; this store is the fallback."""
    ts = get_typestore(Stores.ROS2_JAZZY)
    types = {}
    for f in sorted(MSGS.glob("*.msg")):
        types.update(get_types_from_msg(f.read_text(encoding="utf-8"), f"vision_msgs/msg/{f.stem}"))
    ts.register(types)
    return ts


def feed_sut(topic: str, msg, scorer: Scorer) -> None:
    if topic == "/scan":
        scorer.on_scan(Scan(msg.angle_min, msg.angle_increment, [float(r) for r in msg.ranges]))
    elif topic == "/perception/obstacles":
        scorer.on_detections([(d.bbox.center.position.x, d.bbox.center.position.y,
                               d.results[0].hypothesis.class_id if len(d.results) else "")
                              for d in msg.detections])
    elif topic == "/perception/safety":
        scorer.on_status(msg.data)
    elif topic == "/perception/stop":
        scorer.on_stop(bool(msg.data))
    elif topic == "/route_follower/progress":
        scorer.on_progress(float(msg.data))


def score_bag(bag: str | Path, scorer: Scorer, truth: GroundTruth, *, max_seconds: float | None = None,
              stop_at_progress: float = 0.995) -> dict[str, int]:
    """Feed every relevant message to the scorer. Stops, like the live script, when the run reaches
    max_seconds of ground-truth time or the route is finished. Returns message counts per topic."""
    wanted = set(SUT_TOPICS) | set(truth.topics)
    counts: dict[str, int] = {}
    with AnyReader([Path(bag)], default_typestore=typestore()) as reader:
        conns = [c for c in reader.connections if c.topic in wanted]
        missing = wanted - {c.topic for c in conns}
        if "/perception/obstacles" in missing or (truth.topics and set(truth.topics) <= missing):
            raise ValueError(f"bag {bag} lacks topics the scorer needs: {sorted(missing)}")
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic in truth.topics:
                truth.feed(conn.topic, msg, scorer)
            else:
                feed_sut(conn.topic, msg, scorer)
            counts[conn.topic] = counts.get(conn.topic, 0) + 1
            if (max_seconds is not None and scorer.t >= max_seconds) or scorer.progress >= stop_at_progress:
                break
    return counts

"""Scoring a synthetic bag gives the same numbers as feeding the scorer directly."""
import json
import math

import pytest
from rosbags.rosbag2 import StoragePlugin

from perception.eval.__main__ import main
from perception.eval.bag import score_bag
from perception.eval.config import CartConfig
from perception.eval.metrics import Scan, Scorer, StaticScene
from perception.eval.truth import RealTruth, SimTruth
from conftest import write_bag

CFG = CartConfig(-0.505, 0.130, 0.270, 0.09, math.radians(115))
INC, AMIN, N = math.radians(0.72), -math.radians(115), 320


def run(msgs):
    """A 2 s drive: one person ahead at 2 m, a bench (clutter), one stray track, a stop."""
    items = []
    for k in range(20):
        t = 1.0 + 0.1 * k
        x = 0.05 * k
        items += [("/ground_truth", t, msgs.odom(t, x, 0.0)),
                  ("/sim/pedestrians", t, msgs.people(t, [(2.09 + x, 0.0), (x - 3.0, 0.0)])),
                  ("/scan", t, msgs.scan(t, [12.0] * N, AMIN, INC))]
        dets = [(2.0 + (0.3 if k % 4 == 0 else 0.0), 0.0, "moving")]   # every 4th frame 0.21 m off: still matched
        if k == 5:
            dets.append((3.0, -3.0, "obstacle"))                          # stray
        dets.append((4.0 - x, 1.0, "obstacle"))                           # the bench at world (4, 1)
        items.append(("/perception/obstacles", t, msgs.detections(t, dets)))
        items.append(("/perception/stop", t, msgs.boolean(10 <= k < 15)))
        items.append(("/perception/safety", t, msgs.string(f"scale=1.00 stops={1 if k >= 10 else 0}")))
        items.append(("/route_follower/progress", t, msgs.float32(k / 100)))
    return items


def direct(items):
    s = Scorer(CFG, StaticScene(clutter=[{"x": 4.0, "y": 1.0, "radius": 0.3}]))
    for topic, t, m in items:
        if topic == "/ground_truth":
            s.on_cart(t, m.pose.pose.position.x, m.pose.pose.position.y, 0.0)
        elif topic == "/sim/pedestrians":
            s.on_people([(p.position.x, p.position.y) for p in m.poses])
        elif topic == "/scan":
            s.on_scan(Scan(m.angle_min, m.angle_increment, [float(r) for r in m.ranges]))
        elif topic == "/perception/obstacles":
            s.on_detections([(d.bbox.center.position.x, d.bbox.center.position.y, d.results[0].hypothesis.class_id)
                             for d in m.detections])
        elif topic == "/perception/stop":
            s.on_stop(m.data)
        elif topic == "/perception/safety":
            s.on_status(m.data)
        elif topic == "/route_follower/progress":
            s.on_progress(m.data)
    return s


def truth_file(tmp_path):
    p = tmp_path / "truth.json"
    p.write_text(json.dumps({"clutter": [{"kind": "bench", "x": 4.0, "y": 1.0, "radius": 0.3}], "buildings": []}))
    return p


@pytest.mark.parametrize("storage", [StoragePlugin.MCAP, StoragePlugin.SQLITE3])
def test_bag_equals_direct(tmp_path, msgs, storage):
    items = run(msgs)
    bag = write_bag(tmp_path / "bag", msgs, items, storage=storage)
    truth = SimTruth(truth_file(tmp_path))
    s = Scorer(CFG, truth.scene)
    counts = score_bag(bag, s, truth)
    assert counts["/perception/obstacles"] == 20
    got = s.result(simulation=True, source={})
    want = direct(items).result(simulation=True, source={})
    assert got == want
    assert got["pedestrian_samples_within_3m"] == 20 and got["pedestrian_recall_within_3m"] == 1.0
    assert got["median_position_error_m"] == pytest.approx(0.09, abs=1e-3)
    assert got["false_tracks_within_8m"] == 1
    assert got["time_stopped_s"] == pytest.approx(0.5, abs=0.01)
    assert got["safety_stops"] == 1
    assert got["encounters_within_3m"] == 1


def test_max_seconds(tmp_path, msgs):
    bag = write_bag(tmp_path / "bag", msgs, run(msgs))
    truth = SimTruth(None)
    s = Scorer(CFG, truth.scene)
    score_bag(bag, s, truth, max_seconds=1.5)
    assert s.t == pytest.approx(1.5)


def test_missing_topics_refused(tmp_path, msgs):
    items = [i for i in run(msgs) if i[0] != "/perception/obstacles"]
    bag = write_bag(tmp_path / "bag", msgs, items)
    truth = SimTruth(None)
    with pytest.raises(ValueError, match="lacks topics"):
        score_bag(bag, Scorer(CFG, truth.scene), truth)


def test_cli_writes_outputs(tmp_path, msgs):
    bag = write_bag(tmp_path / "bag", msgs, run(msgs))
    cart = tmp_path / "cart.yaml"
    cart.write_text("footprint: {x_min: -0.505, x_max: 0.130, half_width: 0.270}\n"
                    "sensors: {lidar: {pose: [0.09, 0, 0.3, 0, 0, 0], fov_deg: 230}}\n")
    out = tmp_path / "out"
    res = main([str(bag), "--cart-params", str(cart), "--truth-json", str(truth_file(tmp_path)),
                "--lighting", "night", "--commit", "abc123", "--out", str(out)])
    saved = json.loads((out / "metrics.json").read_text())
    assert saved == res
    assert saved["title"].startswith("SIMULATION ONLY") and saved["lighting"] == "night"
    assert saved["source"]["commit"] == "abc123"
    assert len(json.loads((out / "false_tracks.json").read_text())) == 1


def test_sim_truth_reads_building_details(tmp_path):
    p = tmp_path / "truth.json"
    p.write_text(json.dumps({"clutter": [], "buildings": [],
                             "ground_floor_walls": [{"building": "Gyte", "rects": [[0, 0, 1, 1]]}],
                             "walls": [{"line": [[0, 0], [1, 0]]}], "roofed_areas": []}))
    scene = SimTruth(p).scene
    assert scene.ground_floor_walls[0]["building"] == "Gyte" and len(scene.walls) == 1
    old = SimTruth(truth_file(tmp_path)).scene       # a truth file from before PR #31
    assert old.ground_floor_walls == [] and old.walls == []


def test_real_truth_not_decided():
    with pytest.raises(NotImplementedError, match="A3"):
        RealTruth()

"""The scorer on hand-built scenes. Cart at the origin facing +x unless stated; LiDAR 0.09 m ahead of base_link,
230 deg arc, as in params/cart.yaml at 9728048."""
import math

import pytest

from perception.eval.config import CartConfig
from perception.eval.metrics import Scan, Scorer, StaticScene, rect_wall_dist, wilson

CFG = CartConfig(x_min=-0.505, x_max=0.130, half_width=0.270, lidar_x=0.09, lidar_half_fov=math.radians(115))
INC = math.radians(0.72)
AMIN = -math.radians(115)
N = 320


def clear_scan(r=12.0):
    return Scan(AMIN, INC, [r] * N)


def scorer(scene=None, t=1.0, people=((2.09, 0.0),), scan=None):
    s = Scorer(CFG, scene or StaticScene())
    s.on_scan(scan or clear_scan())
    s.on_people(list(people))
    s.on_cart(t, 0.0, 0.0, 0.0)
    return s


def test_person_at_2m_matched():
    s = scorer()
    s.on_detections([(2.19, 0.0, "moving")])
    r = s.result(simulation=True, source={"lighting": "day"})
    assert r["pedestrian_recall_within_3m"] == 1.0
    assert r["pedestrian_samples_within_3m"] == 1
    assert r["median_position_error_m"] == pytest.approx(0.1, abs=1e-3)
    assert r["track_precision_within_8m"] == 1.0
    assert r["title"].startswith("SIMULATION ONLY")


def test_track_outside_gate_is_a_miss_but_still_real():
    s = scorer()
    s.on_detections([(2.69, 0.0, "obstacle")])   # 0.6 m from the person: no match, but within 0.7 m: real
    r = s.result(simulation=True, source={})
    assert r["pedestrian_recall_within_3m"] == 0.0
    assert r["false_tracks_within_8m"] == 0


def test_far_band():
    s = scorer(people=[(5.09, 0.0)])
    s.on_detections([(5.09, 0.1, "moving")])
    r = s.result(simulation=True, source={})
    assert r["pedestrian_samples_within_3m"] == 0
    assert r["pedestrian_recall_3_to_8m"] == 1.0


def test_hidden_person_not_counted():
    ranges = [12.0] * N
    i = round((0.0 - AMIN) / INC)
    for k in range(i - 5, i + 6):   # a wall 1 m ahead hides the person at 2 m
        ranges[k] = 1.0
    s = scorer(scan=Scan(AMIN, INC, ranges))
    s.on_detections([])
    assert s.result(simulation=True, source={})["pedestrian_samples_within_3m"] == 0


def test_person_behind_the_arc_not_counted():
    s = scorer(people=[(-2.0, 0.0)])
    s.on_detections([])
    assert s.result(simulation=True, source={})["pedestrian_samples_within_3m"] == 0


def test_precision_clutter_building_and_stray():
    scene = StaticScene(clutter=[{"x": 4.0, "y": 1.0, "radius": 0.3}],
                        buildings=[{"pts": [[6.0, -5.0], [6.0, 5.0]]}])
    s = scorer(scene=scene, people=[])
    s.on_detections([(4.0, 1.5, "obstacle"), (5.5, 3.0, "obstacle"), (3.0, -3.0, "obstacle")])
    r = s.result(simulation=True, source={})
    assert r["false_tracks_within_8m"] == 1
    assert r["track_precision_within_8m"] == pytest.approx(2 / 3, abs=1e-3)
    assert s.fp_log[0]["base"] == [3.0, -3.0]


def test_walls_of_building_details_count_as_real():
    """PR #31's wall rules: a ground-floor wall rectangle's outline and a free-standing wall line, both 1.0 m."""
    scene = StaticScene(ground_floor_walls=[{"building": "SULB", "rects": [[3.0, 2.0, 7.0, 4.0]]}],
                        walls=[{"line": [[2.0, -4.0], [6.0, -4.0]], "thickness_m": 0.2, "height_m": 1.3}])
    s = scorer(scene=scene, people=[])
    s.on_detections([(5.0, 1.2, "obstacle"),     # 0.8 m from the rectangle's lower edge: real
                     (5.0, 3.0, "obstacle"),     # inside the rectangle, 1.0 m from its outline: real
                     (4.0, -3.3, "obstacle"),    # 0.7 m from the wall line: real
                     (1.0, -6.0, "obstacle")])   # near nothing: false
    r = s.result(simulation=True, source={})
    assert r["false_tracks_within_8m"] == 1
    assert s.fp_log[0]["base"] == [1.0, -6.0]
    assert rect_wall_dist((5.0, 3.0), (3.0, 2.0, 7.0, 4.0)) == pytest.approx(1.0)


def test_scene_without_walls_counts_them_false():
    s = scorer(people=[])
    s.on_detections([(5.0, 1.2, "obstacle"), (4.0, -3.3, "obstacle")])
    assert s.result(simulation=True, source={})["false_tracks_within_8m"] == 2


def test_tracks_beyond_8m_ignored():
    s = scorer(people=[])
    s.on_detections([(9.0, 0.0, "obstacle")])
    assert s.result(simulation=True, source={})["track_precision_within_8m"] is None


def test_possible_ground_counts():
    s = scorer()
    s.on_detections([(2.09, 0.1, "possible_ground"), (4.0, -2.0, "possible_ground")])
    g = s.result(simulation=True, source={})["possible_ground_label"]
    assert g == {"false_tracks_carrying_it": 1, "real_things_carrying_it": 1, "of_those_people": 1,
                 "false_tracks_left_without_it": 0, "precision_if_labelled_tracks_are_set_aside": None}


def test_collision_and_clearance():
    s = scorer(people=[(0.2, 0.0)])          # 7 cm in front of the frame front: inside the 0.2 m person radius
    r = s.result(simulation=True, source={})
    assert r["collision_samples"] == 1
    assert r["min_clearance_to_person_m"] < 0


def test_stop_time_status_progress():
    s = Scorer(CFG, StaticScene())
    s.on_stop(True)
    s.on_cart(1.0, 0, 0, 0)
    s.on_cart(2.5, 0, 0, 0)
    s.on_stop(False)
    s.on_cart(4.0, 0, 0, 0)
    s.on_status("clear scale=1.00 stops=3")
    s.on_progress(0.42)
    r = s.result(simulation=True, source={})
    assert r["time_stopped_s"] == 1.5
    assert r["safety_stops"] == 3
    assert r["route_progress"] == 0.42
    assert r["sim_seconds"] == 4.0


def test_encounters():
    s = scorer(t=1.0)
    s.on_detections([])
    s.on_cart(1.1, 0, 0, 0)
    s.on_detections([])
    s.on_cart(3.0, 0, 0, 0)        # more than 1 s later: a new encounter
    s.on_detections([])
    r = s.result(simulation=True, source={})
    assert r["pedestrian_samples_within_3m"] == 3
    assert r["encounters_within_3m"] == 2


def test_nothing_scored_before_truth():
    s = Scorer(CFG, StaticScene())
    s.on_detections([(1.0, 0.0, "obstacle")])
    assert s.stats["frames"] == 0


def test_wilson():
    assert wilson(0, 0) is None
    lo, hi = wilson(97, 100)
    assert lo == pytest.approx(0.9155, abs=2e-4) and hi == pytest.approx(0.9897, abs=2e-4)
    assert wilson(10, 10)[1] == 1.0


def test_real_data_title():
    s = scorer()
    assert "SIMULATION" not in s.result(simulation=False, source={})["title"]


def test_cart_config_from_yaml(tmp_path):
    p = tmp_path / "cart.yaml"
    p.write_text("footprint: {x_min: -0.5, x_max: 0.13, half_width: 0.27}\n"
                 "sensors: {lidar: {pose: [0.09, 0, 0.3, 0, 0, 0], fov_deg: 230}}\n")
    c = CartConfig.from_yaml(p)
    assert c.lidar_x == 0.09 and c.lidar_half_fov == pytest.approx(math.radians(115))

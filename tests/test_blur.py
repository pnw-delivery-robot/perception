"""Blurring with fake detectors on synthetic noise images: no faces, no real data."""
import json
import shutil
import subprocess

import cv2
import numpy as np
import pytest
from rosbags.highlevel import AnyReader

from perception.blur import bag_blur
from perception.blur.bag_blur import blur_bag, inside_git_tree
from perception.blur.blur import blur_image, expand
from perception.eval.bag import typestore
from conftest import write_bag


class Fake:
    name = "fake"

    def __init__(self, box=(20, 10, 40, 30, "face")):
        self.box = box

    def __call__(self, bgr):
        return [self.box]


class Broken:
    name = "broken"

    def __call__(self, bgr):
        raise RuntimeError("model crashed")


def noise(h=48, w=64, ch=3, seed=0):
    rng = np.random.default_rng(seed)
    shape = (h, w, ch) if ch > 1 else (h, w)
    return rng.integers(0, 256, shape, dtype=np.uint8)


def changed_mask(a, b):
    d = a != b
    return d.any(axis=2) if d.ndim == 3 else d


def test_expand_clips():
    assert expand((10, 10, 20, 20), 64, 48) == (8, 8, 22, 22)
    assert expand((0, 0, 64, 48), 64, 48) == (0, 0, 64, 48)


def test_only_the_expanded_box_changes():
    img = noise()
    orig = img.copy()
    res = blur_image(img, img.copy(), [Fake()])
    x0, y0, x1, y1, _ = res.boxes[0]
    assert (x0, y0, x1, y1) == (16, 6, 44, 34)
    mask = changed_mask(orig, img)
    assert mask[y0:y1, x0:x1].mean() > 0.9
    outside = mask.copy()
    outside[y0:y1, x0:x1] = False
    assert not outside.any()
    assert not res.full_frame


def test_detector_error_blurs_whole_frame():
    img = noise()
    orig = img.copy()
    res = blur_image(img, img.copy(), [Fake(), Broken()])
    assert res.full_frame and "model crashed" in res.error
    assert changed_mask(orig, img).mean() > 0.9


def test_no_detector_refused():
    with pytest.raises(ValueError):
        blur_image(noise(), noise(), [])


@pytest.fixture
def outside_git(monkeypatch):
    """pytest's tmp folder may itself sit inside a git working tree (a home folder under git, for example):
    the round-trip tests are about blurring, so they treat tmp as outside any repository."""
    monkeypatch.setattr(bag_blur, "inside_git_tree", lambda p: None)


def test_refuses_output_inside_git_tree(tmp_path, msgs):
    repo = tmp_path / "repo"
    (repo / ".git").mkdir(parents=True)
    assert inside_git_tree(repo / "data") == repo
    bag = write_bag(tmp_path / "in", msgs, [("/perception/safety", 1.0, msgs.string("x"))])
    with pytest.raises(ValueError, match="git working tree"):
        blur_bag(bag, repo / "data" / "out", [Fake()])


@pytest.mark.skipif(shutil.which("git") is None, reason="needs git")
def test_git_ignored_folder_allowed(tmp_path):
    repo = tmp_path / "repo"
    repo.mkdir()
    subprocess.run(["git", "init", "-q", str(repo)], check=True)
    (repo / ".gitignore").write_text("data/raw/\n")
    bag_blur.check_output_location(repo / "data" / "raw" / "out")          # ignored: allowed
    with pytest.raises(ValueError):
        bag_blur.check_output_location(repo / "docs" / "out")            # tracked-able: refused


def read_all(bag):
    out = {}
    with AnyReader([bag], default_typestore=typestore()) as r:
        for c, t, raw in r.messages():
            out.setdefault(c.topic, []).append((bytes(raw), r.deserialize(raw, c.msgtype)))
    return out


def test_bag_round_trip(tmp_path, msgs, outside_git):
    rgb, mono = noise(seed=1), noise(ch=1, seed=2)
    ok, png = cv2.imencode(".png", noise(seed=3))
    depth = np.full((48, 64), 1.5, np.float32)
    types = {"/camera/color": "sensor_msgs/msg/Image", "/camera/left": "sensor_msgs/msg/Image",
             "/camera/compressed": "sensor_msgs/msg/CompressedImage", "/camera/depth": "sensor_msgs/msg/Image",
             "/camera/depth_kept": "sensor_msgs/msg/Image"}
    items = [("/camera/color", 1.0, msgs.image(1.0, rgb, "rgb8")),
             ("/camera/left", 1.0, msgs.image(1.0, mono, "mono8")),
             ("/camera/compressed", 1.0, msgs.compressed(1.0, png.tobytes(), "png")),
             ("/camera/depth", 1.0, msgs.image(1.0, depth, "32FC1")),
             ("/camera/depth_kept", 1.0, msgs.image(1.0, depth, "32FC1")),
             ("/perception/safety", 1.0, msgs.string("scale=1.00 stops=0"))]
    src = write_bag(tmp_path / "in", msgs, items, types=types)
    out = tmp_path / "blurred"
    manifest = blur_bag(src, out, [Fake()], keep_topics=["/camera/depth_kept"])

    before, after = read_all(src), read_all(out)
    assert after["/perception/safety"][0][0] == before["/perception/safety"][0][0]       # byte-identical
    assert after["/camera/depth_kept"][0][0] == before["/camera/depth_kept"][0][0]       # operator's choice

    color = after["/camera/color"][0][1]
    arr = np.asarray(color.data).reshape(48, 64, 3)
    m = changed_mask(rgb, arr)
    assert m[6:34, 16:44].mean() > 0.9 and m.sum() == m[6:34, 16:44].sum()
    left = np.asarray(after["/camera/left"][0][1].data).reshape(48, 64)
    assert changed_mask(mono, left)[6:34, 16:44].mean() > 0.9

    dec = cv2.imdecode(np.asarray(after["/camera/compressed"][0][1].data), cv2.IMREAD_COLOR)
    m = changed_mask(noise(seed=3), dec)
    assert m[6:34, 16:44].mean() > 0.9 and m.sum() == m[6:34, 16:44].sum()

    assert not np.asarray(after["/camera/depth"][0][1].data).any()                      # unknown encoding: blanked
    t = manifest["topics"]
    assert t["/camera/color"]["boxes"] == 1 and t["/camera/depth"]["frames_blanked"] == 1
    assert "/camera/depth_kept" not in t and manifest["kept_unblurred_by_operator"] == ["/camera/depth_kept"]
    review = tmp_path / "blurred_review"
    assert json.loads((review / "manifest.json").read_text())["contact_sheets"] == 4
    assert len(list(review.glob("*.jpg"))) == 4


def test_broken_detector_in_bag(tmp_path, msgs, outside_git):
    rgb = noise(seed=4)
    src = write_bag(tmp_path / "in", msgs, [("/camera/color", 1.0, msgs.image(1.0, rgb, "bgr8"))],
                    types={"/camera/color": "sensor_msgs/msg/Image"})
    manifest = blur_bag(src, tmp_path / "out", [Broken()])
    assert manifest["topics"]["/camera/color"]["frames_blurred_whole"] == 1
    arr = np.asarray(read_all(tmp_path / "out")["/camera/color"][0][1].data).reshape(48, 64, 3)
    assert changed_mask(rgb, arr).mean() > 0.9

"""Blur every image topic of a rosbag into a new bag; copy every other topic byte for byte.

Image topics are found by type (sensor_msgs/Image and sensor_msgs/CompressedImage), so the OAK-D's left and right
mono streams are blurred too, not only the colour stream. Writes, beside the output bag, a review folder with a
manifest and contact sheets of every blurred frame, for the frame-by-frame check by a person.
"""
from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import StoragePlugin, Writer

from perception.blur.blur import blur_full, blur_image
from perception.eval.bag import typestore

IMAGE = "sensor_msgs/msg/Image"
COMPRESSED = "sensor_msgs/msg/CompressedImage"
# encoding -> (channels, dtype, how to make a BGR uint8 view for the detectors)
ENCODINGS = {
    "bgr8": (3, np.uint8, lambda a: a), "rgb8": (3, np.uint8, lambda a: a[:, :, ::-1]),
    "bgra8": (4, np.uint8, lambda a: a[:, :, :3]), "rgba8": (4, np.uint8, lambda a: a[:, :, 2::-1]),
    "mono8": (1, np.uint8, None), "8UC1": (1, np.uint8, None), "8UC3": (3, np.uint8, lambda a: a),
    "mono16": (1, np.uint16, None),
}


def inside_git_tree(path: Path) -> Path | None:
    """The nearest git working tree that contains `path`, if any."""
    for parent in [path, *path.parents]:
        if (parent / ".git").exists():
            return parent
    return None


def git_ignored(repo: Path, path: Path) -> bool:
    """True when git in `repo` ignores `path` (for example this repo's data/raw/ or runs/). Without git: False."""
    import subprocess
    try:
        r = subprocess.run(["git", "-C", str(repo), "check-ignore", "-q", "--", str(path)],
                           capture_output=True, timeout=10)
    except (OSError, subprocess.SubprocessError):
        return False
    return r.returncode == 0


def check_output_location(out: Path) -> None:
    """Refuse an output that `git add` could pick up: inside a working tree and not ignored by it."""
    repo = inside_git_tree(out.parent)
    if repo is not None and not git_ignored(repo, out):
        raise ValueError(f"refusing to write {out} inside the git working tree {repo} where git does not ignore it: "
                         "recordings never go in git. Write it outside any repository, or to a git-ignored folder "
                         "such as this repo's data/raw/.")


def _bgr_view(arr: np.ndarray, enc: str) -> np.ndarray:
    import cv2
    conv = ENCODINGS[enc][2]
    if conv is not None:
        return np.ascontiguousarray(conv(arr))
    a = arr if arr.dtype == np.uint8 else (arr >> 8).astype(np.uint8)
    return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)


def blur_raw_image(msg, detectors) -> tuple[object, dict, np.ndarray | None]:
    """sensor_msgs/Image -> (blurred msg, record, BGR view for review). Unknown encodings are blanked."""
    rec = {"boxes": 0, "full_frame": False, "blanked": False}
    if msg.encoding not in ENCODINGS:
        rec["blanked"], rec["error"] = True, f"unsupported encoding {msg.encoding}"
        return dataclasses.replace(msg, data=np.zeros_like(msg.data)), rec, None
    ch, dtype, _ = ENCODINGS[msg.encoding]
    try:
        rows = np.asarray(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        arr = rows[:, : msg.width * ch * np.dtype(dtype).itemsize].copy().view(dtype)
        if dtype != np.uint8 and bool(msg.is_bigendian) != (np.little_endian is False):
            arr = arr.byteswap()
        arr = arr.reshape(msg.height, msg.width, ch) if ch > 1 else arr.reshape(msg.height, msg.width)
    except ValueError as e:
        rec["blanked"], rec["error"] = True, f"cannot decode: {e}"
        return dataclasses.replace(msg, data=np.zeros_like(msg.data)), rec, None
    res = blur_image(arr, _bgr_view(arr, msg.encoding), detectors)
    rec["boxes"], rec["full_frame"] = len(res.boxes), res.full_frame
    if res.error:
        rec["error"] = res.error
    if dtype != np.uint8 and bool(msg.is_bigendian) != (np.little_endian is False):
        arr = arr.byteswap()
    out = np.zeros((msg.height, msg.step), dtype=np.uint8)
    out[:, : msg.width * ch * np.dtype(dtype).itemsize] = arr.reshape(msg.height, -1).view(np.uint8)
    return dataclasses.replace(msg, data=out.reshape(-1)), rec, _bgr_view(arr, msg.encoding)


def blur_compressed(msg, detectors) -> tuple[object, dict, np.ndarray | None]:
    """sensor_msgs/CompressedImage. An image that cannot be decoded becomes a small black frame."""
    import cv2
    rec = {"boxes": 0, "full_frame": False, "blanked": False}
    png = "png" in msg.format.lower()
    img = cv2.imdecode(np.asarray(msg.data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        rec["blanked"], rec["error"] = True, "cannot decode"
        ok, enc = cv2.imencode(".png" if png else ".jpg", np.zeros((8, 8, 3), np.uint8))
        return dataclasses.replace(msg, data=enc.reshape(-1)), rec, None
    res = blur_image(img, img, detectors)
    rec["boxes"], rec["full_frame"] = len(res.boxes), res.full_frame
    if res.error:
        rec["error"] = res.error
    ok, enc = cv2.imencode(".png" if png else ".jpg", img)
    if not ok:   # never write the original back
        blur_full(img)
        rec["blanked"] = True
        ok, enc = cv2.imencode(".jpg", np.zeros((8, 8, 3), np.uint8))
    return dataclasses.replace(msg, data=enc.reshape(-1)), rec, img


class ContactSheets:
    """Pages of thumbnails (8 x 6) per topic, every frame, numbered, for a person to check."""
    COLS, ROWS, W = 8, 6, 160

    def __init__(self, folder: Path):
        self.folder, self.thumbs, self.pages = folder, {}, 0

    def add(self, topic: str, index: int, bgr: np.ndarray | None) -> None:
        import cv2
        h = int(self.W * 9 / 16)
        if bgr is None:
            t = np.zeros((h, self.W, 3), np.uint8)
        else:
            t = cv2.resize(bgr, (self.W, max(1, int(bgr.shape[0] * self.W / bgr.shape[1]))))
            t = cv2.resize(t, (self.W, h)) if t.shape[0] != h else t
        cv2.putText(t, str(index), (3, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)
        self.thumbs.setdefault(topic, []).append(t)
        if len(self.thumbs[topic]) == self.COLS * self.ROWS:
            self._flush(topic)

    def _flush(self, topic: str) -> None:
        import cv2
        thumbs = self.thumbs.pop(topic, [])
        if not thumbs:
            return
        blank = np.zeros_like(thumbs[0])
        thumbs += [blank] * (self.COLS * self.ROWS - len(thumbs))
        rows = [np.hstack(thumbs[r * self.COLS:(r + 1) * self.COLS]) for r in range(self.ROWS)]
        name = topic.strip("/").replace("/", "_")
        self.pages += 1
        cv2.imwrite(str(self.folder / f"{name}_{self.pages:04d}.jpg"), np.vstack(rows))

    def close(self) -> None:
        for topic in list(self.thumbs):
            self._flush(topic)


def blur_bag(in_bag: str | Path, out_bag: str | Path, detectors, *, keep_topics=()) -> dict:
    """Blur `in_bag` into `out_bag` (written as mcap). `keep_topics`: image topics a person has declared hold
    nothing identifying (for example a depth image); they are copied unblurred and listed in the manifest."""
    out = Path(out_bag).resolve()
    check_output_location(out)
    if not detectors:
        raise ValueError("no detector given: refusing to pass frames through unblurred")
    review = out.parent / f"{out.name}_review"
    check_output_location(review)   # the contact sheets show the blurred frames: they stay out of git too
    review.mkdir(parents=True, exist_ok=False)
    sheets = ContactSheets(review)
    manifest = {"input": str(in_bag), "output": str(out), "detectors": [d.name for d in detectors],
                "kept_unblurred_by_operator": sorted(keep_topics), "topics": {},
                "check": "a person looks at every contact sheet before this bag leaves the capture machine"}
    with AnyReader([Path(in_bag)], default_typestore=typestore()) as reader, \
            Writer(out, version=9, storage_plugin=StoragePlugin.MCAP) as writer:
        ts = getattr(reader, "typestore", None) or typestore()
        conns = {c.id: writer.add_connection(c.topic, c.msgtype, typestore=ts) for c in reader.connections}
        for conn, stamp, raw in reader.messages():
            image = conn.msgtype in (IMAGE, COMPRESSED) and conn.topic not in keep_topics
            if not image:
                writer.write(conns[conn.id], stamp, raw)
                continue
            msg = reader.deserialize(raw, conn.msgtype)
            fn = blur_raw_image if conn.msgtype == IMAGE else blur_compressed
            new, rec, view = fn(msg, detectors)
            t = manifest["topics"].setdefault(conn.topic, {"frames": 0, "frames_with_boxes": 0, "boxes": 0,
                                                            "frames_blurred_whole": 0, "frames_blanked": 0,
                                                            "errors": []})
            sheets.add(conn.topic, t["frames"], view)
            t["frames"] += 1
            t["boxes"] += rec["boxes"]
            t["frames_with_boxes"] += rec["boxes"] > 0
            t["frames_blurred_whole"] += rec["full_frame"]
            t["frames_blanked"] += rec["blanked"]
            if rec.get("error") and len(t["errors"]) < 20:
                t["errors"].append({"frame": t["frames"] - 1, "error": rec["error"]})
            writer.write(conns[conn.id], stamp, ts.serialize_cdr(new, conn.msgtype))
    sheets.close()
    manifest["contact_sheets"] = sheets.pages
    (review / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n", encoding="utf-8")
    return manifest

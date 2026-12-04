# Perception

Detector training, evaluation and LiDAR-camera fusion for the PNW campus delivery robot
(AI / Perception team: Jih, Justin; funded by a PNW Undergraduate Research grant).

Hardware (D-015, D-017 in campus-delivery-robot): two computers. A Raspberry Pi 5 runs the parts that must
stop the cart with the Jetson off: Slamtec RPLIDAR C1, Unitree L2 3D LiDAR (approved, not bought),
2 × VL53L1X curb ToF sensors read as two zones each. A Jetson Orin Nano Super runs the Luxonis OAK-D Lite,
the detector and the fusion.
Detector: RF-DETR (Nano/Small/Medium/Large detection are Apache-2.0; do **not** install `rfdetr[plus]`,
its extra sizes are under a different licence).

## Rules that matter here

- **No footage of real people in git.** Campus data needs faces and plates blurred before it leaves the
  capture machine (IRB). Raw data stays in `data/raw/` (git-ignored) or the lab drive.
- Never discard a LiDAR detection just because the camera sees nothing.
- Simulation data is for development, never for performance claims. Report results per lighting preset.
- Evaluation method and targets: the `perception-eval` skill in campus-delivery-robot.

## Layout

```
perception/eval/      score a recorded rosbag against a ground-truth source (no ROS needed): python -m perception.eval
perception/blur/      blur faces and plates in every image topic of a bag, fail-closed: python -m perception.blur
eval/                 how to record and score a simulator bag (eval/README.md), per-lighting reports
tests/                pytest, synthetic messages and images only
configs/              RF-DETR training configs (not started)
synthetic/            images rendered from the Gazebo campus world (not started)
```

```bash
py -3.13 -m venv .venv                      # Windows; python3 -m venv .venv elsewhere
.venv/Scripts/pip install -e ".[dev,blur]"  # .venv/bin/pip on Linux/macOS; add "detector" for RF-DETR
.venv/Scripts/python -m pytest -q
```

The ROS 2 nodes that run on the robot live in campus-delivery-robot (one robot workspace); this repo is
for training and evaluation, which need heavy GPU dependencies.

## Status (2026-12-02)

The perception **MVP runs in simulation** in
[campus-delivery-robot/cart_perception](https://github.com/pnw-delivery-robot/campus-delivery-robot/tree/main/cart_perception):
LiDAR obstacle detection and tracking, ToF curb/drop-off detection, a camera overlay that projects LiDAR
tracks into the image, and a safety monitor that stops the cart. It is scored against Gazebo ground truth
on the PNW campus world with walking people (`tests/campus_perception_eval.py`, simulation only).

Here (in progress): the bag-based evaluation (ported from the live simulator scorer, not yet checked
against a live run; ground truth for real data not decided) and the blurring pipeline (tested on synthetic
images only; not to be run on real footage until the IRB question is settled). Next: RF-DETR on real
(blurred) campus images. Plan: `docs/perception-plan.md`.

License: Apache-2.0.

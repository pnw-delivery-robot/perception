# Perception

Detector training, evaluation and LiDAR-camera fusion for the PNW campus delivery robot
(AI / Perception team: Jih, Justin; funded by a PNW Undergraduate Research grant).

Hardware: Jetson Orin Nano Super, Luxonis OAK-D Lite, Slamtec RPLIDAR C1, 2 × TF-Luna (curb ToF).
Detector: RF-DETR (Nano/Small/Medium/Large detection are Apache-2.0; do **not** install `rfdetr[plus]`,
its extra sizes are under a different licence).

## Rules that matter here

- **No footage of real people in git.** Campus data needs faces and plates blurred before it leaves the
  capture machine (IRB). Raw data stays in `data/raw/` (git-ignored) or the lab drive.
- Never discard a LiDAR detection just because the camera sees nothing.
- Simulation data is for development, never for performance claims. Report results per lighting preset.
- Evaluation method and targets: the `perception-eval` skill in campus-delivery-robot.

## Layout (suggested)

```
perception/           Python package: dataset tools, blur, training configs, fusion
configs/              RF-DETR training configs
eval/                 evaluation harness, per-lighting reports
synthetic/            images rendered from the Gazebo campus world (domain randomized lighting/clutter)
```

The ROS 2 nodes that run on the robot live in campus-delivery-robot (one robot workspace); this repo is
for training and evaluation, which need heavy GPU dependencies.

## Status (2026-12-02)

The perception **MVP runs in simulation** in
[campus-delivery-robot/cart_perception](https://github.com/pnw-delivery-robot/campus-delivery-robot/tree/main/cart_perception):
LiDAR obstacle detection and tracking, ToF curb/drop-off detection, a camera overlay that projects LiDAR
tracks into the image, and a safety monitor that stops the cart. It is scored against Gazebo ground truth
on the PNW campus world with walking people (`tests/campus_perception_eval.py`, simulation only).

Next here: RF-DETR on real (blurred) campus images, the rosbag-based evaluation for real data, and
synthetic images from the campus world for pre-training.

License: Apache-2.0.

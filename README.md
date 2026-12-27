# Perception

Detector training, evaluation and LiDAR-camera fusion for the PNW campus delivery robot
(AI / Perception team: Jih, Justin; funded by a PNW Undergraduate Research grant).

The cart: two driven wheels, two casters at the back and two small wheels in front that keep it from tipping. Its
[design](https://github.com/pnw-delivery-robot/campus-delivery-robot/blob/main/docs/cart-explained.md) is current but not ready to build, and no
cart exists yet. Sensor positions live only in `params/cart.yaml` in campus-delivery-robot.

| Computer | What it runs | Sensors |
| --- | --- | --- |
| Raspberry Pi 5 | everything that must stop the cart, also with the Jetson off | Slamtec RPLIDAR C1 (flat laser scan), Unitree L2 (3D laser scan, not bought yet), 2 × VL53L1X (curbs and drop-offs) |
| Jetson Orin Nano Super | camera detection and fusion | one Luxonis OAK-D Lite camera, facing forward |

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
synthetic/            images rendered from the Unity campus (varied lighting and clutter)
```

The ROS 2 nodes that run on the robot live in campus-delivery-robot (one robot workspace); this repo is
for training and evaluation, which need heavy GPU dependencies.

> ⚠️ **Don't use the blur tool on real recordings yet.** On the branch `feat/eval-and-blur`, it copies compressed video
> through without blurring it and gives no warning. With the face model alone, it doesn't blur licence plates either.

## Status (2026-12-26)

The first version of perception ran in the old Gazebo simulator, simulation only. Its code is in
[campus-delivery-robot/cart_perception](https://github.com/pnw-delivery-robot/campus-delivery-robot/tree/main/cart_perception):
LiDAR obstacle detection and tracking, ToF curb/drop-off detection, a camera overlay that projects LiDAR
tracks into the image, and a safety monitor that stops the cart. The project moved to Unity on 10 December, where these
sensors don't exist yet, so today only the code tests run. The Gazebo version and its scoring script are kept at the tag
`gazebo-final`. Nothing has been tried on hardware.

Next here: RF-DETR on real (blurred) campus images, the rosbag-based evaluation for real data, and
synthetic images from the Unity campus for pre-training.

License: Apache-2.0.

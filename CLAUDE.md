# Rules for people and agents

- The robot's project log is `campus-delivery-robot/log/`: read `STATUS.md` before working; add a `LOG.md`
  entry there (or in this repo's PR description) when you change something that affects the robot.
- Never commit `.env` files, keys, tokens, webhook URLs, PUIDs, emails or footage of real people.
- Simulation results are labelled "simulation only".
- Stop and open a `needs-human` issue when a decision belongs to the team.

---

# Perception context (read from the pnw-delivery-robot org)

Snapshot of what the org says about perception, read 2026-12-02 from `main` of campus-delivery-robot
(`9728048`), rerouting, firmware, .github and this repo, plus every issue and PR. **The core repo is the
source of truth**: when this section and `campus-delivery-robot/log/` disagree, the log wins; refresh this
section instead of arguing with it. "D-0xx" = `campus-delivery-robot/log/DECISIONS.md`.

## The project

- Last-mile delivery cart at Purdue University Northwest, Hammond. First route: **SULB (Student Union and
  Library) → Calumet Hall**, about 276–364 m of walkway (graph/sim figures differ), no street crossing in the
  graph. MVP by **May 2027**: autonomous driving on that route plus adaptive rerouting.
- Perception is funded by a PNW Undergraduate Research grant; the proposal's targets are below. Perception
  and Andre's rerouting are the two things the team actually researches (papers).
- Team: **AI / Perception: Jih, Justin (also co-leads, integration, sim, repo, comms/security)**; Routing:
  Andre (senior design); Mechanical: Adrian (approves kinematics and mass); Mechatronics: Ian, Hunter;
  Electrical: Samudra, JacJac. Agents (Claude Code) work under the same rules and open PRs.

## Repos and where perception code lives

| Repo | Perception's part |
| --- | --- |
| `campus-delivery-robot` | **the ROS 2 nodes that run on the robot**: `cart_perception/` (MVP), `params/cart.yaml` (sensor poses, single source of truth), the Gazebo campus world, the tests and eval scripts, `log/`, the `perception-eval` skill (`.claude/skills/perception-eval/SKILL.md`), reports in `docs/reports/` |
| `perception` (this repo) | training and evaluation with heavy GPU deps: RF-DETR configs, dataset tools + face/plate blurring, rosbag eval harness, synthetic images from the Gazebo campus. **Still empty except README/LICENSE/rules.** Suggested layout: `perception/`, `configs/`, `eval/`, `synthetic/` |
| `rerouting` | consumes our localisation + map; contract: route graph GeoJSON, `/route_server/DynamicEdgesScorer/adjust_edges`, traversal log |
| `firmware` | motor side; README still describes six 37D motors + Teensy (out of date since D-013) |

Stack (D-003, D-013): ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04, JetPack 7.2 on the Jetson. Stock drivers:
`sllidar_ros2` (RPLIDAR), `depthai-ros` (OAK-D, Jazzy support not checked), Unitree L2 driver (verified on
Foxy only; community Jazzy node exists).

## Hardware and the two-computer rule (D-015)

**The cart must drive, steer and stop with the Jetson switched off.** One Ethernet cable between them.

| Raspberry Pi 5 (4 GB): robot computer | Jetson Orin Nano Super: AI computer |
| --- | --- |
| RPLIDAR C1 (USB), Unitree L2 3D LiDAR (Ethernet via USB adapter), 2 × VL53L1X + BNO085 IMU on the Pi's own I2C pins, ZED-F9P GPS, RoboClaw, gamepad | OAK-D Lite FF (USB 3) |
| `lidar_obstacles`, `curb_detector`, `front_clearance`, `safety_monitor`, `robot_localization`, Nav2, logging | camera driver, **RF-DETR Nano**, `camera_fusion`, rerouting AI, any training/eval |

Sensors (`params/cart.yaml` → `sensors`; datasheet sources in `docs/sensors.md`, several rows still "not yet"):

- **2D LiDAR**, Slamtec RPLIDAR C1: scan plane **0.30 m** up at the deck front (0.26 m saw the cart's own
  brackets), **230° arc**, 10 Hz, 0.72°, 0.05–12 m, ±30 mm; 40 klux ambient limit (outdoor sun test needed).
- **3D LiDAR**, Unitree 4D L2: **approved (D-017), not bought or bench-checked**. 0.80 m up on the camera post,
  axis 15° below level; cloud every 0.18 s; 15 m on dark surfaces; ~10 W (driving time 5.0 h → 3.9 h).
  Fallback if it fails bench checks: Orbbec Gemini 336L ($379).
- **Camera**, Luxonis OAK-D Lite: 0.445 m on the front top rail; sim 640×360 @ 15 Hz, 69° HFOV (placeholders).
  **Passive stereo: no depth in the dark**; 75 mm baseline, ideal 0.4–8 m. Depth image reaches the ground from
  ~0.8 m ahead. Stereo depth not modelled in sim yet.
- **Curb ToF**, 2 × Pololu VL53L1X (D-011, replaced the TF-Luna): front corners, 0.25 m up, 28° down, each read
  as **two zones** (ROI ±6°) → slope between two ground points; short-distance mode, 1.3 m max.
- **IMU** BNO085 100 Hz; **GPS** ZED-F9P RTK at 5 Hz in sim (ideal; nothing uses it yet); **2 × 3 W headlights**
  aimed 5° down.
- **Nothing looks behind the cart** (rear camera and ultrasonics removed by D-013).

## `cart_perception` today (MVP, simulation only)

```
/scan ─► lidar_obstacles ─► /perception/obstacles (Detection3DArray, tracked), /perception/markers
/camera/image ─► camera_fusion ─► /perception/image_annotated, /perception/detections_2d
/tof/left,right ─► curb_detector ─► /perception/curb, /perception/drop_ahead
/lidar3d/points ─► front_clearance (sweep3d.py) ─► 3D clearance
/scan + drop_ahead + 3D clearance + /cmd_vel_in ─► safety_monitor ─► /cmd_vel, /perception/stop, /perception/safety
```

- `lidar_obstacles`: split at 0.35 m gaps; clusters ≤ 1.8 m wide are obstacles; nearest-neighbour alpha-beta
  tracks in the odom frame; "moving" > 0.4 m/s; drops returns inside the cart footprint; tags tracks
  `possible_ground` while the cart is tilted (label only, **never dropped**).
- `curb_detector`: up to 1:12 either way is `ok`, steeper falling or no reading is `drop`, steeper rising `rise`;
  median of 3; walking-pace limit while the ground slopes. Drops under ~6 cm are not flagged by design.
- `front_clearance`/`sweep3d.py`: follows the ground outward in 10 cm steps (max rise 0.12 m/m); > 8 cm above
  ground = obstacle; nothing under 8 cm reported unless it is a full-width step ≥ 4 cm (a 5 cm plank is missed).
- `safety_monitor`: corridor = cart width + 15 cm; stop distance v²/2a + 0.3 s·v + 0.6 m (min 0.8 m), a = 0.8 m/s² (assumed, not measured);
  takes `min(2D, 3D)` clearance; with the L2 fitted, no fresh cloud (> 1 s) = no driving. Can add stops, never
  remove one.
- `camera_fusion`: projects LiDAR tracks into the image; `detector:=rfdetr` loads `RFDETRNano` (COCO
  pretrained, threshold 0.5, every 5th frame) and labels overlapping tracks. **Never run yet.**
- Launch: `perception.launch.py ai:=false` (Pi half only), `lidar3d:=false` (cart without the L2),
  `detector:=none|rfdetr`. Logic tests: `python -m pytest cart_perception/test` (18 pass).
- Eval: `tests/campus_perception_eval.py --lighting day|dusk|night` (live sim vs Gazebo ground truth),
  `tests/curb_eval.py`, `tests/campus_drop_test.py [--ai false]`, `tests/furniture_detection_test.py
  [--lidar3d false]`, `tests/night_lights_test.py`. Core repo CLAUDE.md lists which test to run after which change.

## Targets (research proposal, `perception-eval` skill)

| Metric | Target |
| --- | --- |
| Obstacles/pedestrians detected within 3 m | ≥ 95 % in day, dusk and dark |
| Curbs/drop-offs detected within 2 m | ≥ 90 % |
| Median distance error | < 10 cm |
| Sensor reading → detection | < 150 ms, measured on the Jetson only (= publish time − header stamp) |
| Localisation drift | < 1 % of distance; slam_toolbox vs RTAB-Map |
| Baselines | every result vs camera-only and LiDAR-only |

## Fixed rules for perception work

- **Never discard a LiDAR detection because the camera sees nothing.** Night detection relies on LiDAR.
- Sim is for development, never for performance claims; reports titled "SIMULATION ONLY"; report per
  lighting preset (day/dusk/night). Gazebo has no glare, rain, snow, sun in the lens, or LiDAR lighting effects.
- Sim ground truth = Gazebo poses (`/ground_truth`, actor poses), never the system under test.
- The eval harness takes a **rosbag + ground-truth source**, so the same code scores real bags later.
- Detector: RF-DETR **Nano/Small/Medium/Large only** (Apache-2.0, `pip install rfdetr`). Never `rfdetr[plus]`
  (PML licence). **No YOLO/Ultralytics (AGPL-3.0).**
- Real campus data: faces and plates **blurred on the capture machine** before it leaves (IRB). Raw data in
  `data/raw/` (git-ignored) or the lab drive. No bags/videos of people in git (Jih's campus night videos stay out).
- Report format: `docs/reports/<date>-<what>/README.md`: setup (world, preset, commit), per-preset table with all
  metrics and both baselines, plots, failure frames, what changed; every number traces to a run file.
- `params/cart.yaml` is the only place for sensor poses; kinematics/mass changes need Adrian's review.
- Branches `feat/ fix/ docs/ spike/`; PRs need one human review + green CI (gitleaks runs on every PR).

## Where perception stands (all SIMULATION ONLY)

- Latest campus run on the current cart (first 240 s of the route, day): people within 3 m tracked 98.7–100 %,
  no collisions, closest pass ~0.54–0.57 m; 107 false-track samples (precision 0.92), all on curb ramps where
  the tilted scan plane meets the ground, 83 of them labelled `possible_ground`.
- **Median position error 0.15 m vs 0.10 m target — cause not established** (was 0.09–0.125 m on the old
  six-wheel cart; suspected: leg-centroid vs person centre + 10 Hz motion; fix ideas: leg-pair model or camera depth).
- Curbs: stops 4/4 before curbs, drives down ramps, also with `ai:=false`; campus curbs 6/6.
- Furniture: 2D LiDAR alone stops for 10 of 14 kinds but **drives under a bench / picnic-table seat**; with the
  modelled L2, 14/14 at 1.27–1.39 m. Open PR campus-delivery-robot#30 adds slab bench and round table (estimated sizes).
- Not done: full route, dusk and night runs on the current cart; any camera detector; stereo depth; baselines;
  rosbag input; anything on hardware; localisation (every sim drive uses Gazebo's true position).

## Open problems and blockers owned by perception (Jih, Justin)

- Position error 0.15 m (above). Cost of the `possible_ground` label with people on ramps not measured.
- VL53L1X two-zone read on the Pi's I2C pins: untested on hardware (sun, wet ground); needs a driver that
  publishes near and far ranges. **The whole curb design depends on it.** Braking at 2.2 m/s² (`max_decel`) also untested.
- Unitree L2 bench checks before the cart may rely on it (D-017): driver at full rate on Pi 5 under Jazzy with
  sane timestamps; a plank at 0.40–0.46 m approached at 0.60 m/s (top speed) at noon and at night; wheel stop, scooter deck,
  dark wet asphalt; low sun; cold start; no false stops on a curb ramp; measure range noise (the 8 cm floor
  assumes 2 cm); check the unit's size before the bracket.
- Nothing looks behind the cart; decide after first drives (slow on-the-spot turns or the $30 rear camera back).
- Nothing localises the cart: `robot_localization` on `/gps/fix` + `/imu` + `/odom`, then Nav2's GPS tutorial
  (Perception + Routing). Whether a Pi 5 carries Nav2 at 0.55 m/s is unmeasured (fallback: planner on the Jetson).
  Routing is blocked on us for localisation and a map. GPS may be lost under covered walkways near SULB.
- Route survey (campus-delivery-robot#14, Jih, Justin, Andre) planned Friday 2026-12-04: curbs, ramps, lips,
  doors; blurred before commit. Sim campus lacks covered walkways, real facades, pavers, real furniture positions.
- Perception + Comms order lines still need product picks (SSD, fan, cables, filament, USB-Ethernet adapter).

## Perception budget (plan v4, $3,650.05 total approved, D-017; school buys, nothing ordered yet)

Jetson Orin Nano Super $399 · OAK-D Lite FF $269 (was $169 before July 2026) · NVMe SSD 500 GB ~$70 · fan ~$15 ·
USB cables ~$20 · ASA filament for brackets ~$30 · consumables ~$25 · Unitree L2 $477.80 + USB-Ethernet ~$15
(booked on the Cybersecurity/Comms grant). RPLIDAR C1 ($79.99) and 2 × VL53L1X ($45.90) are on the Mechanical grant.
The Perception tab of the team workbook shows $94 over its grant with its 8 % shipping line.

## Roadmap (campus-delivery-robot#18; perception list: perception#1)

- Gate 0, Dec (done except localisation in sim). Gate 1, end Dec: every part chosen, route surveyed.
- **Gate 2, Jan:** Pi 5 on Jazzy with the LiDAR; Jetson (JetPack, Jazzy, `cart_perception` on a recorded bag) with
  the camera; the two over Ethernet; VL53L1X two-zone test; L2 driver on the Pi + plank test; RF-DETR Nano on the
  Jetson with the fusion rule; LiDAR tried outdoors at noon.
- Gate 3, Feb: it rolls. **Gate 4, Mar:** sensors mounted, real poses back into `params/cart.yaml`; route recorded
  by joystick (bags out of git, blurred); slam_toolbox vs RTAB-Map, map of the route; second curb detector from the
  depth image (~0.8 m); latency on the Jetson; curbs and people detected on the real route, supervised.
- Gate 5, Apr: SULB → Calumet Hall autonomously, 10 runs without a touch. **Gate 6, May:** the proposal's numbers on
  real data per lighting with both baselines; sim-vs-reality comparison; report and paper figures.
- Also in perception#1 for winter break: eye-level campus realism, dusk/night eval runs, datasheet pass
  (OAK-D FOV/min depth, RPLIDAR keep-out and sun limit, VL53L1X window and sunlight range).
- This repo's own next steps (README): RF-DETR on real blurred campus images, the rosbag-based eval, synthetic
  images from the campus world (domain-randomised lighting/clutter) for pre-training.

## Known stale text (fix when touching it)

- This repo's README says "2 × TF-Luna (curb ToF)": the curb sensors are 2 × VL53L1X (D-011), on the Pi (D-015).
- `cart_perception/README.md` says the LiDAR plane is 22.5 cm: it is 0.30 m.
- perception#1's body predates D-013/D-015 (Jetson I2C, USB-to-I2C bridge, 7 motors); its later comments are current.
- Org profile and `firmware` README still describe the six-wheel rocker-bogie (retired by D-013).

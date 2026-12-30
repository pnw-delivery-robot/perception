# Perception plan, December 2026 to May 2027

**Draft, 2026-12-02. Not agreed yet: Jih and Justin review it, then the live copy becomes the checklist in
[perception#1](https://github.com/pnw-delivery-robot/perception/issues/1).** Months follow the roadmap's gates
([campus-delivery-robot#18](https://github.com/pnw-delivery-robot/campus-delivery-robot/issues/18)). Facts come
from `campus-delivery-robot/log/` as of `9728048`; when they change, the log wins.

**Updated 2026-12-03** for core-repo PR #31 (open, not merged): the delivery starts under a roof (E), trucks
reverse across the route at the loading dock (F6), the campus model gained buildings and walls (F2, G, and the
scorer's wall rules in A1), and two curb ramps left the route (A4).

## What "done" means in May

1. **The cart's safety perception works on the real route.** People, furniture and curbs are stopped for with the
   Jetson switched off. This is needed for Gate 5 (ten supervised runs from SULB to Calumet Hall without a touch).
2. **The proposal's numbers come from real recordings,** per lighting preset (day, dusk, night), each against a
   camera-only and a LiDAR-only baseline:

   | Metric | Target | Today (simulation only) |
   | --- | --- | --- |
   | People and obstacles detected within 3 m | ≥ 95 % in day, dusk and dark | 98.7–100 % in day; dusk and night not run on the current cart |
   | Curbs and drop-offs detected within 2 m | ≥ 90 % | 4/4 stops, 6/6 campus curbs (too few events to give a rate) |
   | Median position error | < 10 cm | **15 cm, cause unknown** |
   | Sensor reading → detection | < 150 ms on the Jetson | not measured (simulator timing doesn't count) |
   | Localisation drift | < 1 % of distance driven | nothing localises the cart yet |

3. **A paper and a report:** fusion against both baselines, what a 2D LiDAR misses, and simulation against reality.

## Two tracks, kept apart on purpose

| | Safety track (Raspberry Pi) | Research track (Jetson, plus this repo) |
| --- | --- | --- |
| What | 2D LiDAR tracker, ToF curb detector, 3D LiDAR clearance, safety monitor | RF-DETR, camera–LiDAR fusion, depth-based curb detector, evaluation, the paper |
| Gate it serves | Gate 5: the cart drives | Gate 6: the cart is proven |
| Rule | must work with the Jetson off (D-015); can add stops, never remove one | never discard a LiDAR detection because the camera sees nothing |
| Code | `campus-delivery-robot/cart_perception` | this repo, plus `camera_fusion` in the core repo |

If time runs short, the safety track goes first: Gate 5 depends on it, and the research track needs a cart
that drives to collect its data.

## Workstreams

Owners are left blank for Jih and Justin to fill in. **A–C** are the critical path.

### A. Data and evaluation (this repo) — owner: ___
The project has no way to score real data yet, and every number for the paper depends on it.
- **A1. Rosbag eval harness** in `eval/`: input is a bag plus a ground-truth source; output is the metrics of the
  `perception-eval` skill, per lighting preset, with both baselines. Build it on simulator bags first (ground
  truth = Gazebo poses), so the same code later scores real bags. Done when: re-scoring a recorded simulator run
  gives the same numbers as `tests/campus_perception_eval.py`.
  **Status (2026-12-03): built, unit-tested, parity not checked** (`perception/eval/`, `eval/README.md`). It
  already follows PR #31's wall rules (walls behind covered walkways and free-standing walls count as real
  things), so it keeps matching the live scorer when #31 merges. Parity needs a recorded run on the Linux sim.
- **A2. Blurring pipeline** in `perception/`: faces and licence plates, run on the capture machine before data
  leaves it (IRB). Pick a face/plate detector with a permissive licence (no AGPL). Done when: a sample bag
  comes out blurred, and a person has checked it frame by frame.
  **Status (2026-12-03): built, tested on synthetic images only** (`perception/blur/`: YuNet faces, optional
  RF-DETR heads and vehicles, fail-closed, contact sheets). Not run on real footage until the IRB question is settled.
- **A3. How ground truth works on real data** (needs a team decision, see below). Gazebo can't supply it, so
  each metric needs its own reference:
  - Detection within 3 m: hand-labelled boxes on a sample of frames, plus the LiDAR clusters in those frames.
  - Position error: staged trials. People stand on tape-measured marks, and the cart drives past at set offsets.
  - Curbs: surveyed curb and ramp positions from the route survey, matched through localisation; or each curb
    approach marked by hand in the bag.
  - Drift: RTK-fixed GPS as the reference, plus the error at the end of a closed loop.
- **A4. How much data:** frames in a run are correlated, so count separate encounters, not frames.
  - People: if detection is really about 97 %, roughly **500 encounters per lighting preset** are needed before
    a 95 % confidence bound clears 95 %.
  - Curbs: at 95 % detection, roughly **150 curb approaches** clear 90 %.
  - The route has only a handful of curbs, so this means **many repeated runs**. Plan the recording sessions
    around these numbers and report confidence intervals.
  - PR #31 takes two generated ramps off the route (B2 and C1 are flush on the 2011 imagery), so each run has
    even fewer curb approaches. **Plan staged curb trials** (repeated approaches to a few real curbs and ramps
    off the route) as the main source of curb samples, with the route runs as a check.

### B. Hardware bring-up and bench checks (safety track) — owner: ___
- **B1.** Ubuntu 24.04 + ROS 2 Jazzy on the Pi 5, with `sllidar_ros2`. Run the RPLIDAR outdoors at noon (its
  datasheet limit is 40 klux, and direct sun is brighter).
- **B2. VL53L1X two-zone read** on the Pi's I2C pins: a driver that publishes the near and far ranges. Test on
  asphalt, concrete, wet ground and in sun. Done when: on the bench, a 1:12 ramp reads differently from a drop.
  **The whole curb design rests on this test.**
- **B3. Unitree L2 bench checks** (from D-017):
  - the driver runs at full rate on the Pi under Jazzy, with sane time stamps
  - a plank at 0.40–0.46 m, approached at 0.60 m/s (top speed), at noon and at night
  - a wheel stop, a scooter deck and dark wet asphalt
  - the sensor facing low sun; a cold start
  - no false stops on a curb ramp
  - measure the range noise (the 8 cm floor assumes 2 cm)
  - check the unit's size before the bracket is made

  If it fails: the Orbbec Gemini 336L (needs a team decision and money).
- **B4.** JetPack 7.2 + Jazzy on the Jetson, with `depthai-ros` for the OAK-D Lite (Jazzy support not checked).
  Pi and Jetson talking over Ethernet; time sync between them (needed for the latency figures and for fusion).
- **B5.** Run `cart_perception` on recorded bags on both computers, with `ai:=false` on the Pi alone.

### C. Recording rig (to get data before the chassis exists) — owner: ___
The cart rolls in February at the earliest (Gate 3, which depends on Mechanical, Mechatronics and Electrical).
A **hand-pushed rig** gets data sooner:
- Pi, Jetson, battery pack, RPLIDAR, OAK-D, L2 and ToF on a trolley, at the poses in `params/cart.yaml`.
- Push it along the route in day, dusk and night, starting in late January.
- Recording on the rig starts Workstream A on real data a month or more earlier.
- The ToF and LiDAR heights matter, so the rig copies the cart's mount heights, not its frame.

### D. Camera detection and fusion (research track) — owner: ___
- **D1.** RF-DETR Nano (COCO-pretrained) on a workstation: run it on public street images, then on blurred
  campus frames. Measure recall on people, bicycles and scooters at the distances that matter (≤ 8 m).
- **D2.** Decide whether to fine-tune (needs a team decision): COCO's `person` class may be enough. Fine-tuning
  needs labelled campus frames, which A3 produces anyway.
- **D3.** RF-DETR on the Jetson inside `camera_fusion` (`detector:=rfdetr`; it has never run). Measure frame
  rate and latency (publish time minus header stamp), target < 150 ms.
- **D4.** Position from camera depth for the camera-only baseline (stereo, 0.4–8 m, daylight only).
- **D5.** Fusion beyond labelling: give each LiDAR track the camera's class and use depth to refine position
  (one fix to try for the 15 cm error). The LiDAR-never-dropped rule stays.

### E. Localisation and mapping (shared with Routing; Routing is blocked on it) — owner: ___
**Every delivery starts without GPS** (PR #31, BLOCKERS): door C-2 of the Student Union opens into the covered
walkway on its north side, one bay from the open west end. So localisation must start and hold under a roof,
from wheel odometry, the IMU and the LiDAR, and pick up GPS when the cart reaches open sky. GPS alone is not enough.
- **E1.** In simulation now: `robot_localization` on `/odom`, `/imu` and `/gps/fix`, then Nav2's GPS tutorial.
  This is the largest software gap in the project (STATUS "Next up" #1). Done when the cart also starts at the
  real door under the roof, with no fix, and reaches open sky with its position still right.
- **E2.** Make the simulated GPS behave like real GPS: **no fix inside the `roofed_areas` that PR #31 writes to
  the campus `truth.json`**, float fixes beside buildings, dropouts. Today the simulated fix works everywhere.
- **E3. SLAM moves earlier.** Run slam_toolbox in the simulator over the winter break: a LiDAR map of the
  Student Union start area is what positions the cart before it has GPS, so it is part of driving (Gate 5), not
  only of the drift number. Then on rig or cart recordings: slam_toolbox against RTAB-Map, pick one, map the
  route, measure drift against RTK where there is a fix.
- **E4.** Measure whether a Pi 5 carries Nav2 at 0.55 m/s (its normal speed) (fallback: the planner on the Jetson). Include SLAM or
  map-based localisation in that load.

### F. Open problems in simulation (do now, while waiting for parts) — owner: ___
- **F1. Position error, 15 cm against a 10 cm target.**
  - Split the error into its parts: centroid of the visible leg points against the person's centre, motion
    between scans at 10 Hz, track lag.
  - Try a leg-pair model and compensating for the cart's motion during a scan.
- **F2.** Dusk, night and **full-route** runs of `tests/campus_perception_eval.py` on the current cart (only the
  first 240 s of the route has been scored so far). Run them on the campus of PR #31 once it merges (covered
  walkway, columns, walls). PR #31 did not re-run the 240 s perception run or the 20-minute furniture test.
  Record each run with `eval/record_sim.sh`: that is also A1's parity check.
- **F3.** Measure what the `possible_ground` label costs when people are on curb ramps.
- **F4.** A second curb detector from the depth image (the ground is visible from about 0.8 m), on the Jetson,
  as research. It can't be part of the stop (D-015).
- **F5.** Model OAK-D stereo depth in the simulator and finish the datasheet pass: OAK-D FOV and minimum depth,
  RPLIDAR keep-out zone and sun limit, VL53L1X cover window and range in sunlight.
- **F6. Wide moving things: trucks reversing at the loading dock** (new blocker, owners Jih and Justin; Andre for a
  way round). About 20 m from the start, trucks back into the Student Union's dock court across the walking lane.
  - The gap: `lidar_obstacles` classes any cluster wider than 1.8 m as "structure" (a wall) and never tracks it.
    A box truck is wider, so it gets no track and no velocity, and nothing warns that it is coming towards the
    lane. The safety monitor still stops for it, but only once it is inside the corridor.
  - Do: add a box truck reversing across the lane to the simulator; track wide clusters that move (a wall does
    not); decide what the cart does (stop and wait well back, or Andre's route avoids the stretch at delivery times).
  - The survey (#14) asks how often trucks come and whether there is a way round.

### G. Simulation fidelity and synthetic data (lower priority) — owner: ___
- **Largely underway in PRs #30 and #31 (Claude for Jih):** the Student Union's covered walkway with piers,
  benches and tables, Gyte's open floor on columns and its courtyard, the walls, loading dock and bell tower on
  Peregrine Path. Sizes are estimates from 2011 Street View and the 2023 aerial photo. What is left for
  perception: survey numbers into `worlds_src/` after Friday, pavers, and the walkway line near Lawshe Hall
  (about 2 m off; the lamp posts there wait for it).
- Synthetic images for pre-training RF-DETR: **probably low value.** The simulator's people are simple shapes,
  and a detector trained on real photos doesn't recognise them. Put this after real data unless D1 shows a
  specific gap synthetic images could fill.

## Timeline

| When | Gate | Perception deliverables | Waits on |
| --- | --- | --- | --- |
| **Dec 2–6** | 1 | Route survey Fri 12-04 (curb/ramp positions double as curb ground truth for A3); order list to the school; pick products for the open Perception lines (SSD, fan, cables, filament, USB-Ethernet) | Jih for the order |
| **Dec–early Jan** (winter break) | 1 | A1 parity check (A1 and A2 are built); F1 position error; F2 dusk/night/full route on the PR #31 campus; E1 localisation in simulation, starting under the roof; E2 GPS dropouts under roofs; E3 slam_toolbox in simulation; F6 reversing truck; D1 RF-DETR on a workstation; F5 datasheets; team decisions below made | nothing: no hardware needed; F2 waits for #31 to merge |
| **Jan** | 2 | B1–B5 bring-up as parts arrive; L2 and VL53L1X bench reports; time sync; rig (C) built | parts delivered (school lead time is a risk) |
| **Late Jan–Feb** | 2–3 | Rig recordings in day, dusk and night; first real-data scores; labelling starts; D3 latency on the Jetson; E3 SLAM comparison on rig bags | IRB clearance; blurring checked |
| **Mar** | 4 | Sensors on the cart, real poses into `params/cart.yaml` (Adrian reviews); localisation holds on the route; curbs and people detected on the real route, supervised; D5 fusion; F4 depth curb detector | a rolling chassis (Gate 3) |
| **Apr** | 5 | Supervised autonomous runs; **record evaluation sessions in volume (A4 numbers)**; staged position trials | Nav2 working on the cart |
| **May** | 6 | Final scores with baselines and confidence intervals; simulation against reality; report and paper figures | labelled data |

## Decisions the team has to make (open `needs-human` issues for these)

1. **How ground truth works on real data** (A3): staged trials, hand labels, or the survey as the curb map.
   This decides how many hours of labelling the paper costs.
2. **IRB:** does the current protocol cover recording people on the route with the rig and the cart? What does
   the blurring have to meet before data leaves the capture machine? This blocks all real data.
3. **What each baseline includes:** is "LiDAR-only" the 2D LiDAR alone, or 2D + L2? Is "fused" with or without
   the L2? These need to be fixed before any numbers come in.
4. **Fine-tune RF-DETR or use it as it comes** (D2), and who labels (tool and hours).
5. **Building the recording rig** (C): a few hours of work and a trolley; it takes no parts away from the cart.
6. **Who owns what** between Jih and Justin (the blanks above).
7. Later: **the rear blind spot** (slow turns on the spot, or put the $30 rear camera back) after the first drives.
8. **The loading dock** (F6, with Andre): does the cart wait for a reversing truck, or does the route avoid the
   stretch? Depends on how often trucks come (survey).

## Risks

| Risk | Effect | Mitigation |
| --- | --- | --- |
| School purchasing is slow | Gate 2 slips, so everything after it slips | Do all of the winter-break work without hardware; order the Perception lines first |
| The chassis is late (Gate 3 depends on three other teams) | No data in time for the paper | The recording rig (C) |
| Too few curb and encounter samples | Results can't be claimed | Plan sessions from the A4 numbers; repeated runs; staged trials |
| The L2 fails its bench checks or its driver doesn't run on Jazzy | The cart drives under benches again | Community Jazzy node; Gemini 336L fallback; the cart is supervised until fixed |
| The VL53L1X two-zone read fails in sun | Curb design has to change | Bench test early (B2); depth curb detector (F4) as research backup, not as the stop |
| Night camera is nearly blind (passive stereo) | Camera-only at night fails | Expected: this is the paper's argument for fusion. Report it and don't hide it |
| The position error stays at 15 cm | Misses a proposal target | F1 now; camera depth (D5); report the cause if it isn't fixed |
| No GPS at the start (under the Student Union's roof) | A GPS-only localisation fails at the first metre of every delivery | E1 starts without a fix; E2 models the dropout; E3 LiDAR map of the start area |
| A truck reverses across the lane at the loading dock | Wide clusters aren't tracked; the cart reacts only when the truck is in its path | F6: simulate it, track wide moving clusters, decide wait or route round |

## Tracking

- Tick items in perception#1. Each workstream that grows gets its own issue.
- Every change that affects the robot gets a `LOG.md` entry in the core repo.
- Every simulation result is labelled SIMULATION ONLY; reports follow the `perception-eval` format.
- Weekly: which box moved, who is blocked, which decision is still waiting.

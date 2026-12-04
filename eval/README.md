# Evaluation from recorded bags

`python -m perception.eval` scores a recorded rosbag against a ground-truth source, with the metrics and
rules of the `perception-eval` skill in campus-delivery-robot. It reads the bag in pure Python (`rosbags`), so it
runs on Windows, macOS or Linux without ROS.

Status: **in progress.** The scoring logic is ported from `campus-delivery-robot/tests/campus_perception_eval.py`
(commit `9728048`) and unit-tested on synthetic bags. It has not yet been checked against a live simulator run
(see "Parity check").

## Score a simulator run

On the Linux machine with the simulator (campus-delivery-robot built and sourced):

```bash
ros2 launch cart_bringup campus.launch.py lighting:=day      # or: python tests/campus_perception_eval.py --lighting day
bash eval/record_sim.sh /data/bags/sim_day_20261202          # in a second terminal; Ctrl-C to stop
```

Anywhere, in this repo:

```bash
python -m perception.eval /data/bags/sim_day_20261202 \
    --cart-params ../campus-delivery-robot/params/cart.yaml \
    --truth-json "$(ros2 pkg prefix cart_gazebo)/share/cart_gazebo/campus/truth.json" \
    --lighting day --max-seconds 240 --commit <core-repo commit> --out runs/sim_day_20261202
```

Use the `params/cart.yaml` and `truth.json` of the commit the bag was recorded with. Without `--truth-json`,
every track on street furniture or a wall counts as false.

Output in `--out` (`runs/` is git-ignored):
- `metrics.json`: the live scorer's keys, plus `source`, 95 % Wilson intervals for each recall, and
  `encounters_within_3m`.
- `false_tracks.json`: where each false track was, and the cart's tilt.

Simulator results are titled SIMULATION ONLY. They are never performance claims.

## Parity check (to do on the Linux sim machine)

Run `tests/campus_perception_eval.py --lighting day --sim-seconds 240` while `record_sim.sh` records. Then score
the bag here with `--max-seconds 240`. Recall, median error, precision and the `possible_ground` counts should
match the live `metrics.json` to rounding. Small differences can come from messages the recorder or the live node
dropped. Until this has been done, the harness is "in progress", not "working".

## Real recordings

Not supported yet. How real data gets ground truth is a team decision (`docs/perception-plan.md`, A3);
`perception.eval.truth.RealTruth` is the stub where it goes. Real bags are blurred first (`python -m
perception.blur`) and never committed.

## Reports

Follow the `perception-eval` skill: `docs/reports/<date>-<what>/README.md` with the setup (world, preset,
commit), a per-preset table with every metric and both baselines, plots, failure frames, and what changed
since the last report. Every number traces to a run folder.

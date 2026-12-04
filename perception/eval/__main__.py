"""Score a recorded bag.

    python -m perception.eval BAG --cart-params ../campus-delivery-robot/params/cart.yaml \
        --truth-json <cart_gazebo share>/campus/truth.json --lighting day --out runs/perception_day

Writes metrics.json and false_tracks.json to --out (runs/ is git-ignored). Simulation bags are stamped
SIMULATION ONLY. See eval/README.md for recording a bag.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

from perception.eval.bag import score_bag
from perception.eval.config import CartConfig
from perception.eval.metrics import Scorer
from perception.eval.truth import SimTruth


def main(argv=None) -> dict:
    ap = argparse.ArgumentParser(prog="python -m perception.eval", description=__doc__.split("\n\n")[0])
    ap.add_argument("bag", help="rosbag2 directory or .mcap file")
    ap.add_argument("--cart-params", required=True, help="params/cart.yaml of the core repo at the bag's commit")
    ap.add_argument("--truth", choices=["sim"], default="sim",
                    help="ground-truth source; real-data sources are not decided yet (perception-plan A3)")
    ap.add_argument("--truth-json", help="campus truth.json (street furniture, buildings) for precision")
    ap.add_argument("--lighting", default="day", choices=["day", "dusk", "night"])
    ap.add_argument("--max-seconds", type=float, default=None, help="stop at this much ground-truth time (live: 240)")
    ap.add_argument("--commit", default=None, help="core-repo commit the bag was recorded with")
    ap.add_argument("--out", default=None, help="output folder (default runs/<bag name>)")
    a = ap.parse_args(argv)

    truth = SimTruth(a.truth_json)
    scorer = Scorer(CartConfig.from_yaml(a.cart_params), truth.scene)
    counts = score_bag(a.bag, scorer, truth, max_seconds=a.max_seconds)
    source = {"bag": str(a.bag), "lighting": a.lighting, "commit": a.commit, "truth": a.truth,
              "truth_json": a.truth_json, "messages": counts}
    res = scorer.result(simulation=truth.simulation, source=source)
    out = Path(a.out or Path("runs") / Path(a.bag).stem)
    out.mkdir(parents=True, exist_ok=True)
    (out / "metrics.json").write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8")
    (out / "false_tracks.json").write_text(json.dumps(scorer.fp_log) + "\n", encoding="utf-8")
    print(json.dumps(res, indent=1))
    return res


if __name__ == "__main__":
    main()

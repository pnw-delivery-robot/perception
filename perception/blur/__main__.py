"""Blur faces and licence plates in every image topic of a bag.

    python -m perception.blur IN_BAG OUT_BAG --yunet weights/face_detection_yunet_2026may.onnx [--rfdetr]

Run it on the capture machine. OUT_BAG must be outside any git working tree. A person then checks every contact
sheet in OUT_BAG_review/ before the bag leaves the machine. Do not run it on real campus footage until the team
has confirmed the IRB protocol covers the recording (docs/perception-plan.md).
"""
from __future__ import annotations

import argparse
import json

from perception.blur.bag_blur import blur_bag


def main(argv=None) -> dict:
    ap = argparse.ArgumentParser(prog="python -m perception.blur", description=__doc__.split("\n\n")[0])
    ap.add_argument("in_bag")
    ap.add_argument("out_bag")
    ap.add_argument("--yunet", help="path to the YuNet face model (.onnx, downloaded into weights/)")
    ap.add_argument("--rfdetr", action="store_true", help="also blur head regions of people and the lower half of "
                    "vehicles with RF-DETR Nano (needs the 'detector' extra)")
    ap.add_argument("--keep-topic", action="append", default=[],
                    help="an image topic a person has checked holds nothing identifying (e.g. depth); copied as is")
    a = ap.parse_args(argv)
    detectors = []
    if a.yunet:
        from perception.blur.detectors import FaceDetector
        detectors.append(FaceDetector(a.yunet))
    if a.rfdetr:
        from perception.blur.detectors import ObjectDetector
        detectors.append(ObjectDetector())
    if not detectors:
        ap.error("give --yunet and/or --rfdetr: a bag is never passed through unblurred")
    manifest = blur_bag(a.in_bag, a.out_bag, detectors, keep_topics=a.keep_topic)
    print(json.dumps(manifest, indent=1))
    return manifest


if __name__ == "__main__":
    main()

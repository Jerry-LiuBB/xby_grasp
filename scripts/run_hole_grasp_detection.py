import argparse
import json
import os
import sys

import cv2

sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from vision.hole_keypoint_detection import HoleKeypointDetector


def main():
    parser = argparse.ArgumentParser(description="Run hole keypoint detection on an RGB image")
    parser.add_argument("--image", required=True, help="Path to RGB image")
    parser.add_argument("--depth", default=None, help="Optional depth image path in uint16 millimeters")
    parser.add_argument("--output", default=None, help="Optional annotated image output path")
    args = parser.parse_args()

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit(f"failed to read image: {args.image}")

    depth = None
    if args.depth:
        depth = cv2.imread(args.depth, cv2.IMREAD_UNCHANGED)
        if depth is None:
            raise SystemExit(f"failed to read depth image: {args.depth}")

    detector = HoleKeypointDetector()
    result = detector.detect(image, depth)
    print(json.dumps(result, ensure_ascii=False, indent=2))

    if args.output:
        annotated = detector.draw_detection(image.copy(), result)
        cv2.imwrite(args.output, annotated)


if __name__ == "__main__":
    main()


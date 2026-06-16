#!/usr/bin/env python3
# Copyright 2026 Learn Robotics with ROS
# Licensed under the Apache License, Version 2.0
"""Generate a printable ArUco marker PNG.

Examples
--------
    python3 generate_marker.py --id 0 --dict DICT_4X4_50 --output aruco_4x4_id0.png
    python3 generate_marker.py --id 7 --dict DICT_5X5_100 --size 1500 --border 1
"""

import argparse
import sys

import cv2
import cv2.aruco as aruco


DICTS = {
    "DICT_4X4_50":   aruco.DICT_4X4_50,
    "DICT_4X4_100":  aruco.DICT_4X4_100,
    "DICT_4X4_250":  aruco.DICT_4X4_250,
    "DICT_4X4_1000": aruco.DICT_4X4_1000,
    "DICT_5X5_50":   aruco.DICT_5X5_50,
    "DICT_5X5_100":  aruco.DICT_5X5_100,
    "DICT_5X5_250":  aruco.DICT_5X5_250,
    "DICT_5X5_1000": aruco.DICT_5X5_1000,
    "DICT_6X6_50":   aruco.DICT_6X6_50,
    "DICT_6X6_100":  aruco.DICT_6X6_100,
    "DICT_6X6_250":  aruco.DICT_6X6_250,
    "DICT_6X6_1000": aruco.DICT_6X6_1000,
}


def main():
    ap = argparse.ArgumentParser(description="Generate an ArUco marker PNG.")
    ap.add_argument("--id", type=int, default=0,
                    help="Marker ID (default: 0)")
    ap.add_argument("--dict", choices=sorted(DICTS.keys()),
                    default="DICT_4X4_50",
                    help="ArUco dictionary (default: DICT_4X4_50)")
    ap.add_argument("--size", type=int, default=1000,
                    help="Output PNG side length in pixels "
                         "(default: 1000 — high-res for sharp print)")
    ap.add_argument("--border", type=int, default=1,
                    help="ArUco border bits (default: 1)")
    ap.add_argument("--output", default="aruco_marker.png",
                    help="Output PNG path (default: aruco_marker.png)")
    args = ap.parse_args()

    aruco_dict = aruco.getPredefinedDictionary(DICTS[args.dict])
    img = aruco.generateImageMarker(aruco_dict, args.id, args.size, args.border)
    if not cv2.imwrite(args.output, img):
        print(f"[ERROR] Failed to write {args.output}", file=sys.stderr)
        sys.exit(1)

    print(f"Wrote {args.output} ({args.size}x{args.size}px, "
          f"dict={args.dict}, id={args.id}, border={args.border})")
    print("\nNext steps:")
    print(f"  1. Print {args.output} on A4 at the desired physical size.")
    print(f"  2. Measure the printed marker's side length with a caliper.")
    print(f"  3. Glue the print to a rigid flat board (foam-core, MDF, alu).")
    print(f"  4. Pass --ros-args -p marker_size:=<measured_meters> "
          f"-p marker_id:={args.id} \\")
    print(f"     -p aruco_dict:={args.dict} to the calibration node.")


if __name__ == "__main__":
    main()

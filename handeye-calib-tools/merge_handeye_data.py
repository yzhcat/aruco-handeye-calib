#!/usr/bin/env python3
"""
Merge robot (hand) poses and marker (eye) poses into a handeye-calib CSV.

The output CSV interleaves hand and eye rows, one pair per sample:
    hand,x,y,z,rx,ry,rz
    eye,x,y,z,rx,ry,rz
    ...

All poses use Euler angles in degrees.

Usage:
  python3 merge_handeye_data.py -H hand_poses.csv -E eye_poses.csv -o calibration_data.csv
"""

import argparse
import csv
import os
import sys


def read_pose_csv(path, tag):
    """
    Read a CSV of poses. Each row must have at least 6 numeric values (x,y,z,rx,ry,rz).
    Lines starting with 'hand' or 'eye' prefix are parsed accordingly;
    otherwise raw numeric rows are accepted.

    Returns list of (x, y, z, rx, ry, rz) tuples.
    """
    poses = []
    with open(path, "r") as f:
        reader = csv.reader(f)
        for line in reader:
            if not line:
                continue
            # Skip header-like rows
            first = line[0].strip().lower()
            if first in ("hand", "eye"):
                # Parse prefixed format: hand,x,y,z,rx,ry,rz
                if len(line) >= 7:
                    try:
                        vals = [float(v) for v in line[1:7]]
                        poses.append(tuple(vals))
                    except ValueError:
                        continue
            elif first in ("x", "rx", "tx", "pos_x", "name"):
                continue  # skip header
            else:
                # Try raw numeric format: x,y,z,rx,ry,rz
                try:
                    vals = [float(v) for v in line[:6]]
                    poses.append(tuple(vals))
                except (ValueError, IndexError):
                    continue
    return poses


def main():
    parser = argparse.ArgumentParser(
        description="Merge robot and marker poses into handeye-calib CSV"
    )
    parser.add_argument(
        "-H", "--hand-csv", required=True,
        help="Path to robot (hand) poses CSV",
    )
    parser.add_argument(
        "-E", "--eye-csv", required=True,
        help="Path to marker (eye) poses CSV",
    )
    parser.add_argument(
        "-o", "--output", default="calibration_data.csv",
        help="Output CSV file path (default: calibration_data.csv)",
    )
    args = parser.parse_args()

    for p in [args.hand_csv, args.eye_csv]:
        if not os.path.exists(p):
            print("ERROR: file not found: {}".format(p))
            sys.exit(1)

    hand_poses = read_pose_csv(args.hand_csv, "hand")
    eye_poses = read_pose_csv(args.eye_csv, "eye")

    print("Hand poses found: {}".format(len(hand_poses)))
    print("Eye poses found:  {}".format(len(eye_poses)))

    if len(hand_poses) == 0:
        print("ERROR: no hand poses parsed from {}".format(args.hand_csv))
        sys.exit(1)
    if len(eye_poses) == 0:
        print("ERROR: no eye poses parsed from {}".format(args.eye_csv))
        sys.exit(1)

    if len(hand_poses) != len(eye_poses):
        print("ERROR: hand pose count ({}) does not match eye pose count ({})!".format(
            len(hand_poses), len(eye_poses)
        ))
        print("Each hand-eye sample pair must have exactly one hand entry and one eye entry.")
        print("Please verify your input files or check the aruco detection results.")
        sys.exit(1)

    count = len(hand_poses)

    with open(args.output, "w", newline="") as f:
        writer = csv.writer(f)
        for i in range(count):
            hp = hand_poses[i]
            ep = eye_poses[i]
            writer.writerow(["hand"] + list(hp))
            writer.writerow(["eye"] + list(ep))

    print("Merged {} sample pairs to: {}".format(count, os.path.abspath(args.output)))


if __name__ == "__main__":
    main()

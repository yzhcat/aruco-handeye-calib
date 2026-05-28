#!/usr/bin/env python3
"""
Convert standalone ArUco output to handeye-calib eye-pose CSV format.

Reads the markers.csv produced by aruco_standalone (or individual _pose.txt files),
extracts the target marker's pose for each image, converts quaternion to
Euler angles (degrees), and writes eye-pose lines in handeye-calib CSV format.

Usage:
  # From markers.csv (all markers in one file):
  python3 aruco_to_handeye.py -i markers.csv -m 23 -o eye_poses.csv

  # From individual _pose.txt files in a directory:
  python3 aruco_to_handeye.py -d ./output -m 23 -o eye_poses.csv
"""

import argparse
import csv
import glob
import math
import os
import re
import sys

import numpy as np


# ---------------------------------------------------------------------------
# Quaternion → Euler (inline, no external deps)
# ---------------------------------------------------------------------------

def _quat2euler_deg(qx, qy, qz, qw):
    """Quaternion (x,y,z,w) to Euler angles (rx,ry,rz) in degrees."""
    # Convert to rotation matrix
    R = np.zeros((3, 3))
    R[0, 0] = 1 - 2*qy*qy - 2*qz*qz
    R[0, 1] = 2*qx*qy - 2*qz*qw
    R[0, 2] = 2*qx*qz + 2*qy*qw
    R[1, 0] = 2*qx*qy + 2*qz*qw
    R[1, 1] = 1 - 2*qx*qx - 2*qz*qz
    R[1, 2] = 2*qy*qz - 2*qx*qw
    R[2, 0] = 2*qx*qz - 2*qy*qw
    R[2, 1] = 2*qy*qz + 2*qx*qw
    R[2, 2] = 1 - 2*qx*qx - 2*qy*qy

    sy = math.sqrt(R[0, 0]**2 + R[1, 0]**2)
    singular = sy < 1e-6
    if not singular:
        rx = math.atan2(R[2, 1], R[2, 2])
        ry = math.atan2(-R[2, 0], sy)
        rz = math.atan2(R[1, 0], R[0, 0])
    else:
        rx = math.atan2(-R[1, 2], R[1, 1])
        ry = math.atan2(-R[2, 0], sy)
        rz = 0
    return math.degrees(rx), math.degrees(ry), math.degrees(rz)


# ---------------------------------------------------------------------------
# Parsers
# ---------------------------------------------------------------------------

def from_markers_csv(csv_path, marker_id):
    """
    Read standalone aruco markers.csv.
    Returns list of (image_name, tx, ty, tz, rx, ry, rz).
    rx,ry,rz are Euler angles in degrees.
    """
    results = []
    with open(csv_path, "r") as f:
        reader = csv.DictReader(f)
        for row in reader:
            mid = int(row["marker_id"])
            if mid != marker_id:
                continue
            image = row["image"]
            tx = float(row["tx"])
            ty = float(row["ty"])
            tz = float(row["tz"])
            qx = float(row["qx"])
            qy = float(row["qy"])
            qz = float(row["qz"])
            qw = float(row["qw"])
            rx, ry, rz = _quat2euler_deg(qx, qy, qz, qw)
            results.append((image, tx, ty, tz, rx, ry, rz))
    return results


def from_pose_files(output_dir, marker_id):
    """
    Read individual <name>_pose.txt files from standalone aruco output directory.
    Returns list of (image_name, tx, ty, tz, rx, ry, rz).
    """
    results = []
    pattern = os.path.join(output_dir, "*_pose.txt")
    for filepath in sorted(glob.glob(pattern)):
        filename = os.path.basename(filepath)
        image_name = filename.replace("_pose.txt", "")

        with open(filepath, "r") as f:
            content = f.read()

        # Parse: marker_id, translation, rotation_quat
        mid_match = re.search(r"marker_id:\s*(\d+)", content)
        if mid_match and int(mid_match.group(1)) != marker_id:
            continue

        trans_match = re.search(r"translation:\s*\[([^\]]+)\]", content)
        quat_match = re.search(r"rotation_quat:\s*\[([^\]]+)\]", content)

        if not trans_match or not quat_match:
            print("WARNING: could not parse pose from {}".format(filepath))
            continue

        tx, ty, tz = [float(v.strip()) for v in trans_match.group(1).split(",")]
        qx, qy, qz, qw = [float(v.strip()) for v in quat_match.group(1).split(",")]

        rx, ry, rz = _quat2euler_deg(qx, qy, qz, qw)
        results.append((image_name, tx, ty, tz, rx, ry, rz))

    return results


def main():
    parser = argparse.ArgumentParser(
        description="Convert standalone ArUco output to handeye-calib eye-pose CSV"
    )
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument(
        "-i", "--csv",
        help="Path to standalone aruco markers.csv (all markers in one file)",
    )
    group.add_argument(
        "-d", "--dir",
        help="Path to standalone aruco output directory (with *_pose.txt files)",
    )
    parser.add_argument(
        "-m", "--marker-id",
        type=int, required=True,
        help="Target marker ID to extract",
    )
    parser.add_argument(
        "-o", "--output",
        default="eye_poses.csv",
        help="Output CSV file path (default: eye_poses.csv)",
    )
    args = parser.parse_args()

    if args.csv:
        results = from_markers_csv(args.csv, args.marker_id)
    else:
        results = from_pose_files(args.dir, args.marker_id)

    if not results:
        print("ERROR: no data found for marker ID {}".format(args.marker_id))
        sys.exit(1)

    with open(args.output, "w", newline="") as f:
        writer = csv.writer(f)
        for image, tx, ty, tz, rx, ry, rz in results:
            writer.writerow(["eye", tx, ty, tz, rx, ry, rz])

    print("Wrote {} eye poses for marker ID {} to: {}".format(
        len(results), args.marker_id, os.path.abspath(args.output)
    ))


if __name__ == "__main__":
    main()

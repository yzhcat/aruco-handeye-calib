#!/usr/bin/env python3
"""
Standalone hand-eye calibration (no ROS, no transforms3d, no tabulate).

Uses OpenCV's cv2.calibrateHandEye() — only external dependency beyond
the Python standard library and numpy.

Usage:
  python3 handeye_calib_standalone.py <calibration_data.csv> [--mode hand_on_eye|hand_to_eye]
"""

import argparse
import csv
import math
import os
import sys
from datetime import datetime

import numpy as np

try:
    import cv2
except ImportError:
    print("ERROR: opencv-python is required. Install with: pip install opencv-python")
    sys.exit(1)

# ---------------------------------------------------------------------------
# Inline math helpers  (replace transforms3d + tabulate)
# ---------------------------------------------------------------------------

def _quat2mat(qw, qx, qy, qz):
    """Quaternion (w,x,y,z) to 3x3 rotation matrix."""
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
    return R


def _mat2euler(R):
    """3x3 rotation matrix to Euler angles (rx, ry, rz) in radians (sxyz)."""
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
    return rx, ry, rz


def _euler2mat(rx, ry, rz):
    """Euler angles (radians) to 3x3 rotation matrix (sxyz)."""
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)

    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _euler2quat(rx, ry, rz):
    """Euler angles (radians) to quaternion (w,x,y,z)."""
    cy = math.cos(rz * 0.5)
    sy = math.sin(rz * 0.5)
    cp = math.cos(ry * 0.5)
    sp = math.sin(ry * 0.5)
    cr = math.cos(rx * 0.5)
    sr = math.sin(rx * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qw, qx, qy, qz


def _quat2euler(qw, qx, qy, qz):
    """Quaternion (w,x,y,z) to Euler angles (rx, ry, rz) in radians."""
    R = _quat2mat(qw, qx, qy, qz)
    return _mat2euler(R)


def _compose_affine(T, R, Z=None):
    """Compose a 4x4 homogeneous matrix from translation T and rotation R."""
    M = np.eye(4)
    M[0:3, 0:3] = R
    M[0:3, 3] = T.ravel()
    return M


def _format_table(rows):
    """Simple column-aligned table formatter (replaces tabulate)."""
    if not rows:
        return ""
    col_widths = [0] * len(rows[0])
    for row in rows:
        for i, cell in enumerate(row):
            if isinstance(cell, float):
                s = "{:.6g}".format(cell)
            else:
                s = str(cell)
            col_widths[i] = max(col_widths[i], len(s))

    lines = []
    for row in rows:
        cells = []
        for i, cell in enumerate(row):
            if isinstance(cell, float):
                s = "{:.6g}".format(cell)
            elif isinstance(cell, int):
                s = str(cell)
            else:
                s = str(cell)
            cells.append(s.rjust(col_widths[i]))
        lines.append("  ".join(cells))
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# Hand-eye calibration backend
# ---------------------------------------------------------------------------

AVAILABLE_ALGORITHMS = {
    "Tsai-Lenz": cv2.CALIB_HAND_EYE_TSAI,
    "Park": cv2.CALIB_HAND_EYE_PARK,
    "Horaud": cv2.CALIB_HAND_EYE_HORAUD,
    "Daniilidis": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def _msg_to_opencv(transform_msg):
    cmt = transform_msg["position"]
    tr = np.array((cmt["x"], cmt["y"], cmt["z"]))
    cmq = transform_msg["orientation"]
    rot = _quat2mat(cmq["w"], cmq["x"], cmq["y"], cmq["z"])
    return rot, tr


def _test_data(data):
    row_len = len(data)
    column_len = len(data[0])
    mean_result = ["mean"]
    var_result = ["var"]
    std_result = ["std"]
    for i in range(column_len):
        temp = [data[j][i] for j in range(row_len)]
        if isinstance(temp[0], float):
            mean_result.append(np.mean(temp))
            var_result.append(np.var(temp))
            std_result.append(np.std(temp))
    return mean_result, var_result, std_result


def _get_opencv_samples(samples):
    hand_base_rot, hand_base_tr = [], []
    marker_camera_rot, marker_camera_tr = [], []

    for s in samples:
        camera_marker_msg = s["optical"]
        mcr, mct = _msg_to_opencv(camera_marker_msg)
        marker_camera_rot.append(mcr)
        marker_camera_tr.append(mct)

        base_hand_msg = s["robot"]
        hbr, hbt = _msg_to_opencv(base_hand_msg)
        hand_base_rot.append(hbr)
        hand_base_tr.append(hbt)

    return (hand_base_rot, hand_base_tr), (marker_camera_rot, marker_camera_tr)


def _distance(x, y, z):
    return math.sqrt(x * x + y * y + z * z)


def compute_calibration(samples, algorithm="Tsai-Lenz"):
    if len(samples) < 2:
        print("WARNING: need at least 2 samples, got {}".format(len(samples)))
        return None

    opencv_samples = _get_opencv_samples(samples)
    (hand_world_rot, hand_world_tr), (marker_camera_rot, marker_camera_tr) = opencv_samples

    if len(hand_world_rot) != len(marker_camera_rot):
        print("ERROR: different numbers of hand-world and camera-marker samples!")
        return None

    method = AVAILABLE_ALGORITHMS[algorithm]
    hand_camera_rot, hand_camera_tr = cv2.calibrateHandEye(
        hand_world_rot, hand_world_tr,
        marker_camera_rot, marker_camera_tr,
        method=method,
    )

    result = _compose_affine(hand_camera_tr, hand_camera_rot)

    rx, ry, rz = [math.degrees(float(i)) for i in _mat2euler(hand_camera_rot)]
    hctx, hcty, hctz = [float(i) for i in hand_camera_tr]

    final_pose = [["point", "x", "y", "z", "rx", "ry", "rz", "distance"]]
    for i in range(len(samples)):
        pose1 = _compose_affine(hand_world_tr[i], hand_world_rot[i])
        pose2 = _compose_affine(marker_camera_tr[i], marker_camera_rot[i])
        temp = np.dot(pose1, result)
        temp = np.dot(temp, pose2)
        tr = temp[0:3, 3:4].T[0]
        rot = _mat2euler(temp[0:3, 0:3])
        final_pose.append([
            "point{}".format(i),
            tr[0], tr[1], tr[2],
            rot[0], rot[1], rot[2],
            _distance(tr[0], tr[1], tr[2]),
        ])

    test_result = _test_data(final_pose[1:])
    final_pose.append(test_result[0])
    final_pose.append(test_result[1])
    final_pose.append(test_result[2])

    result_tuple = (hctx, hcty, hctz, rx, ry, rz), final_pose
    return result_tuple


# ---------------------------------------------------------------------------
# File I/O
# ---------------------------------------------------------------------------

def read_handeye_data(path):
    hand, eye = [], []
    with open(path, "r") as f:
        reader = csv.reader(f)
        for line in reader:
            if not line or len(line) < 7:
                continue
            if line[0] == "hand":
                hand.extend([float(v) for v in line[1:7]])
            elif line[0] == "eye":
                eye.extend([float(v) for v in line[1:7]])
    return np.asarray(hand, dtype=float), np.asarray(eye, dtype=float)


def save_file(path, data):
    directory = os.path.dirname(path)
    if directory and not os.path.exists(directory):
        os.makedirs(directory)
    with open(path, "w") as wf:
        wf.write(str(data))


# ---------------------------------------------------------------------------
# Pose conversion
# ---------------------------------------------------------------------------

def euler_to_msg(x, y, z, rx, ry, rz):
    qw, qx, qy, qz = _euler2quat(
        math.radians(rx), math.radians(ry), math.radians(rz)
    )
    return {
        "position": {"x": x, "y": y, "z": z},
        "orientation": {"w": qw, "x": qx, "y": qy, "z": qz},
    }


def invert_euler_pose(x, y, z, rx, ry, rz):
    """Invert a transform given as Euler angles (degrees)."""
    R = _euler2mat(math.radians(rx), math.radians(ry), math.radians(rz))
    M = _compose_affine(np.array([x, y, z]), R)
    inv = np.linalg.inv(M)
    pos = inv[0:3, 3]
    erx, ery, erz = _mat2euler(inv[0:3, 0:3])
    return pos[0], pos[1], pos[2], math.degrees(erx), math.degrees(ery), math.degrees(erz)


def build_samples(hand_arr, eye_arr, invert_eye=False):
    samples = []
    count = min(len(hand_arr) // 6, len(eye_arr) // 6)
    for i in range(count):
        hx, hy, hz, hrx, hry, hrz = hand_arr[i * 6 : i * 6 + 6]
        ex, ey, ez, erx, ery, erz = eye_arr[i * 6 : i * 6 + 6]

        if invert_eye:
            ex, ey, ez, erx, ery, erz = invert_euler_pose(ex, ey, ez, erx, ery, erz)

        hand_msg = euler_to_msg(hx, hy, hz, hrx, hry, hrz)
        optical_msg = euler_to_msg(ex, ey, ez, erx, ery, erz)
        samples.append({"robot": hand_msg, "optical": optical_msg})
    return samples


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="Standalone hand-eye calibration (no ROS required)"
    )
    parser.add_argument(
        "csv_file", help="Path to calibration data CSV (hand/eye interleaved)"
    )
    parser.add_argument(
        "--mode",
        choices=["hand_on_eye", "hand_to_eye"],
        default="hand_on_eye",
        help="Calibration mode (default: hand_on_eye)",
    )
    parser.add_argument(
        "-o", "--output",
        default=None,
        help="Output file path (default: auto-generated with timestamp)",
    )
    args = parser.parse_args()

    if not os.path.exists(args.csv_file):
        print("ERROR: file not found: {}".format(args.csv_file))
        sys.exit(1)

    hand_arr, eye_arr = read_handeye_data(args.csv_file)
    if len(hand_arr) == 0 or len(eye_arr) == 0:
        print("ERROR: no valid hand/eye data found in CSV")
        sys.exit(1)

    print("Loaded {} hand poses, {} eye poses".format(
        len(hand_arr) // 6, len(eye_arr) // 6
    ))

    invert = args.mode == "hand_to_eye"
    samples = build_samples(hand_arr, eye_arr, invert_eye=invert)
    print("Mode: {} (invert_eye={})".format(args.mode, invert))
    print("Sample pairs: {}".format(len(samples)))

    if len(samples) < 2:
        print("ERROR: need at least 2 sample pairs, got {}".format(len(samples)))
        sys.exit(1)

    save_text = ""
    header = ["algorithm", "x", "y", "z", "rx", "ry", "rz", "distance"]
    data_rows = [header]
    all_final_poses = {}

    for algo_name in AVAILABLE_ALGORITHMS:
        result = compute_calibration(samples, algorithm=algo_name)
        if result is None:
            continue
        pose, final_pose = result
        hctx, hcty, hctz, rx, ry, rz = pose
        data_rows.append([
            algo_name,
            hctx, hcty, hctz, rx, ry, rz,
            _distance(hctx, hcty, hctz),
        ])
        all_final_poses[algo_name] = final_pose

    section1 = _format_table(data_rows)
    print("\n" + section1 + "\n")
    save_text += section1 + "\n\n"

    stat_data = [["name", "x", "y", "z", "rx", "ry", "rz", "distance"]]
    stat_results = _test_data(data_rows[1:])
    for d in stat_results:
        stat_data.append(d)
    section2 = _format_table(stat_data)
    print(section2 + "\n")
    save_text += section2 + "\n\n"

    for algo_name, final_pose in all_final_poses.items():
        header_row = list(final_pose[0])
        header_row[0] = algo_name
        final_pose_display = [header_row] + final_pose[1:]
        section3 = _format_table(final_pose_display)
        print(section3 + "\n")
        save_text += section3 + "\n\n"

    output_path = args.output
    if output_path is None:
        ts = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_path = "handeye_result_{}.txt".format(ts)
    save_file(output_path, save_text)
    print("Result saved to: {}".format(os.path.abspath(output_path)))


if __name__ == "__main__":
    main()

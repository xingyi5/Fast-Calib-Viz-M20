#!/usr/bin/env python3
"""Summarize non-overlapping offline bag windows; no ROS or calibration writes."""
import argparse
import collections
import csv
import json
from pathlib import Path

import numpy as np


def summarize(path):
    with path.open() as handle:
        rows = list(csv.DictReader(handle))
    accepted = [row for row in rows if row["lidar_centers"] == "4"]
    centers = np.array([
        [[float(row[f"lidar{i}_{axis}"]) for axis in "xyz"] for i in range(4)]
        for row in accepted
    ])
    stability = None
    if len(accepted) > 1:
        # Repeatability within one recorded pose, not absolute center accuracy.
        stability = float(np.sqrt(np.mean(np.sum(
            (centers - centers.mean(axis=0)) ** 2, axis=2))) * 1000)
    return {
        "bag": path.stem + ".bag",
        "windows": len(rows),
        "frames_per_window": int(rows[0]["frames"]) if rows else None,
        "lidar_four_holes": len(accepted),
        "camera_four_centers": sum(row["qr_centers"] == "4" for row in rows),
        "joint_four_plus_four": sum(row["qr_centers"] == "4" for row in accepted),
        "center_repeatability_rms_mm": stability,
        "max_camera_record_time_offset_ms": max(
            (abs(float(row["camera_dt"])) * 1000 for row in rows), default=None),
        "failure_reasons": dict(collections.Counter(
            row["reason"] for row in rows if row["lidar_centers"] != "4")),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    modes = {}
    for directory in sorted(args.directory.iterdir()):
        if not directory.is_dir():
            continue
        files = sorted(directory.glob("calib_scene*.csv"))
        files = [path for path in files if "_candidates" not in path.name]
        if files:
            modes[directory.name] = [summarize(path) for path in files]
    report = {
        "method": "non-overlapping consecutive windows of the configured frame count; discard incomplete tail; no ROS playback",
        "limitations": [
            "Detection rate is per accumulated window, not per individual scan or point.",
            "Repeatability within a static scene does not measure absolute calibration accuracy.",
            "Original camera intrinsics were calibrated at 1920x1080; bags contain 1280x720.",
            "Camera intrinsics scaled by 2/3 in crossing and subsequent runs assume unchanged field of view.",
            "baseline uses z=[0.85,1.55] m; subsequent runs use z=[0.85,3.0] m.",
        ],
        "runs": modes,
    }
    (args.directory / "summary.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    for mode, scenes in modes.items():
        print(mode)
        for scene in scenes:
            print(" ", scene["bag"],
                  f'{scene["lidar_four_holes"]}/{scene["windows"]}',
                  "repeatability_mm=", scene["center_repeatability_rms_mm"])


if __name__ == "__main__":
    main()

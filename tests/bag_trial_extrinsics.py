#!/usr/bin/env python3
"""Provisional SVD comparison only; never writes the application's results."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def rigid_fit(lidar, camera):
    u, _, vt = np.linalg.svd((lidar - lidar.mean(0)).T @ (camera - camera.mean(0)))
    rotation = vt.T @ np.diag([1, 1, np.linalg.det(vt.T @ u.T)]) @ u.T
    translation = camera.mean(0) - rotation @ lidar.mean(0)
    rmse = np.sqrt(np.mean(np.sum((lidar @ rotation.T + translation - camera) ** 2, axis=1)))
    return rotation, translation, float(rmse)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--exclude", action="append", default=[], help="Bag filename to omit from trial")
    args = parser.parse_args()
    scenes = []
    lidar_all, camera_all = [], []
    for path in sorted(args.directory.glob("calib_scene*.csv")):
        if "_candidates" in path.name:
            continue
        if path.stem+".bag" in args.exclude:
            scenes.append({"bag":path.stem+".bag","usable_windows":0,"reason":"Excluded unstable scene"})
            continue
        lidar, camera = [], []
        with path.open() as handle:
            rows = list(csv.DictReader(handle))
        for row in rows:
            if row["lidar_centers"] != "4" or row["qr_centers"] != "4":
                continue
            a, b = [np.array([
                [float(row[f"{kind}{i}_{axis}"]) for axis in "xyz"] for i in range(4)
            ]) for kind in ["lidar", "camera"]]
            mismatch = max(abs(np.linalg.norm(a[i]-a[j])-np.linalg.norm(b[i]-b[j]))
                           for i in range(4) for j in range(i))
            if mismatch > .09:
                continue
            lidar.append(a)
            camera.append(b)
        if not lidar:
            scenes.append({"bag": path.stem + ".bag", "usable_windows": 0})
            continue
        a, b = np.mean(lidar, axis=0), np.mean(camera, axis=0)
        rotation, translation, rmse = rigid_fit(a, b)
        scenes.append({
            "bag": path.stem + ".bag", "usable_windows": len(lidar),
            "Rcl": rotation.tolist(), "Pcl": translation.tolist(),
            "camera_position_in_lidar_m": (-rotation.T @ translation).tolist(),
            "fit_rmse_mm": rmse * 1000,
        })
        lidar_all.append(a)
        camera_all.append(b)
    result = {
        "status": "PROVISIONAL: camera intrinsics rescaled from 1080p assuming unchanged field of view",
        "warning": "Recalibrate at 1280x720 and repeat before using any extrinsic operationally.",
        "weighting": "Average windows within each scene; equal weight per scene; no formal result files modified.",
        "scenes": scenes,
    }
    if lidar_all:
        a, b = np.concatenate(lidar_all), np.concatenate(camera_all)
        rotation, translation, rmse = rigid_fit(a, b)
        result["joint"] = {
            "scene_count": len(lidar_all), "Rcl": rotation.tolist(), "Pcl": translation.tolist(),
            "camera_position_in_lidar_m": (-rotation.T @ translation).tolist(),
            "translation_norm_m": float(np.linalg.norm(translation)),
            "fit_rmse_mm": rmse * 1000,
        }
    path = args.directory / "provisional_extrinsics.json"
    path.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

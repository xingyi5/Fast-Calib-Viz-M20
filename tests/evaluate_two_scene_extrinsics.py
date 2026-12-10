#!/usr/bin/env python3
"""Two-scene trial with time-split and cross-scene consistency checks."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from bag_trial_extrinsics import rigid_fit


def pair(row, kind):
    return np.array([[float(row[f"{kind}{i}_{axis}"]) for axis in "xyz"] for i in range(4)])


def fit_scenes(scenes):
    return rigid_fit(
        np.concatenate([np.mean([pair(row, "lidar") for row in scene], 0) for scene in scenes]),
        np.concatenate([np.mean([pair(row, "camera") for row in scene], 0) for scene in scenes]),
    )


def errors(rows, rotation, translation):
    return np.concatenate([
        np.linalg.norm(pair(row, "lidar") @ rotation.T + translation - pair(row, "camera"), axis=1)
        for row in rows
    ])


def describe(values):
    return {"rms_mm": float(np.sqrt(np.mean(values**2))*1000),
            "p95_mm": float(np.percentile(values, 95)*1000),
            "max_mm": float(np.max(values)*1000)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    paths = sorted(p for p in args.input.glob("calib_scene*.csv") if "_candidates" not in p.name)[:2]
    if len(paths) != 2:
        raise ValueError("Need two scene CSV files")
    scenes, train, held_out, scene_info = [], [], [], []
    for path in paths:
        with path.open() as handle:
            rows = list(csv.DictReader(handle))
        good = [row for row in rows if row["lidar_centers"] == "4" and row["qr_centers"] == "4"]
        split = len(rows) // 2 + 1
        before = [row for row in good if int(row["window"]) < split]
        after = [row for row in good if int(row["window"]) >= split]
        if not before or not after:
            raise ValueError("Each scene needs accepted windows before and after the split")
        scenes.append(good)
        train.append(before)
        held_out.extend(after)
        r, t, rmse = fit_scenes([good])
        scene_info.append({"bag": path.stem + ".bag", "accepted_windows": len(good),
                           "total_windows": len(rows), "training_windows": len(before),
                           "held_out_windows": len(after), "single_Rcl": r.tolist(),
                           "single_Pcl": t.tolist(), "single_fit_rmse_mm": rmse*1000})
    rotation, translation, rmse = fit_scenes(scenes)
    train_r, train_t, _ = fit_scenes(train)
    cross = []
    for i in range(2):
        r, t, _ = fit_scenes([scenes[i]])
        cross.append({"fit_scene": i+1, "test_scene": 2-i,
                      **describe(errors(scenes[1-i], r, t))})
    report = {
        "assumption": "1080p intrinsics scaled by 2/3; unchanged field of view assumed at user request",
        "direction": "p_camera_optical = Rcl * p_rslidar_front + Pcl; metres",
        "scenes": scene_info,
        "joint": {"Rcl": rotation.tolist(), "Pcl": translation.tolist(),
                  "camera_position_in_lidar_m": (-rotation.T @ translation).tolist(),
                  "translation_norm_m": float(np.linalg.norm(translation)),
                  "scene_mean_fit_rmse_mm": rmse*1000,
                  "all_accepted_windows": describe(errors([row for scene in scenes for row in scene], rotation, translation))},
        "time_split_validation": {"Rcl": train_r.tolist(), "Pcl": train_t.tolist(),
                                  "held_out_window_count": len(held_out),
                                  **describe(errors(held_out, train_r, train_t))},
        "cross_scene_validation": cross,
        "limits": "These errors measure consistency with camera poses from the assumed intrinsics; they do not establish absolute accuracy. Time holdout reuses the same two target poses.",
    }
    (args.output / "two_scene_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
    with (args.output / "two_scene_trial.yaml").open("w") as out:
        out.write("# TWO-SCENE TRIAL: 1080p intrinsics scaled to 720p; unchanged FOV assumed.\n")
        out.write("# Direction: rslidar_front -> camera optical; translation in metres.\n")
        out.write("cam_model: Pinhole\ncam_width: 1280\ncam_height: 720\nscale: 1.0\n")
        for key, value in {"cam_fx": 994.7806652063116*2/3, "cam_fy": 992.4225799855329*2/3,
                           "cam_cx": 955.8405780253605*2/3, "cam_cy": 498.18081137038786*2/3,
                           "cam_d0": .027395418925184507, "cam_d1": -.03921865936643877,
                           "cam_d2": -.0028926251970189834, "cam_d3": -.001614950457959687}.items():
            out.write(f"{key}: {value:.12g}\n")
        out.write("\nRcl: [" + ", ".join(f"{value:.9f}" for value in rotation.ravel()) + "]\n")
        out.write("Pcl: [" + ", ".join(f"{value:.9f}" for value in translation) + "]\n")
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

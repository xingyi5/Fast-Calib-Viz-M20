"""ROS Noetic worker for calibrate_intrinsics. Uses bag time, without playback."""
import html
import json
import sys
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import numpy as np
import rosbag
from rospy import Time
import yaml


ORDER = (1, 2, 4, 3)
SAMPLE_SECONDS = 0.4
MIN_VIEWS = 6


def board_geometry(config):
    x, y = (config[k] for k in ("delta_width_qr_center", "delta_height_qr_center"))
    half = config["marker_size"] / 2
    markers = {}
    for idx, (cx, cy) in zip(ORDER, [(-x, y), (x, y), (x, -y), (-x, -y)]):
        markers[idx] = np.float32([[cx + dx, cy + dy, 0] for dx, dy in
                                   [(-half, half), (half, half), (half, -half), (-half, -half)]])
    return markers


def sample_bag(path, topic, markers, report):
    detector = cv2.aruco.DetectorParameters_create()
    detector.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_6X6_250)
    bridge = CvBridge()
    reference = np.float32([markers[idx][i, :2] for i, idx in enumerate(ORDER)])
    views = []
    with rosbag.Bag(str(path)) as bag:
        topics = bag.get_type_and_topic_info().topics
        if topic not in topics or topics[topic].msg_type != "sensor_msgs/Image":
            raise ValueError(f"{path.name}: missing raw image topic {topic}")
        start, end = bag.get_start_time(), bag.get_end_time()
        stats = dict(file=path.name, messages=topics[topic].message_count, sampled=0, detected=0)
        report["bags"].append(stats)
        at = start
        while at <= end:
            record = next(bag.read_messages(topics=[topic], start_time=Time.from_sec(at)), None)
            if record is None:
                break
            msg, stamp = record.message, record.timestamp.to_sec()
            at = stamp + SAMPLE_SECONDS
            size = [msg.width, msg.height]
            if report.setdefault("resolution", size) != size:
                raise ValueError(f"{path.name}: image resolution changed to {size}")
            stats["sampled"] += 1
            gray = bridge.imgmsg_to_cv2(msg, "mono8")
            corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=detector)
            if ids is None:
                continue
            found = {int(i): p.reshape(4, 2) for i, p in zip(ids.ravel(), corners)}
            keys = [i for i in ORDER if i in found]
            if len(keys) < 3:
                continue
            obj = np.concatenate([markers[i] for i in keys])
            img = np.concatenate([found[i] for i in keys])
            H, _ = cv2.findHomography(obj[:, :2], img)
            if H is None:
                continue
            quad = cv2.perspectiveTransform(reference[None], H)[0]
            if not np.isfinite(quad).all():
                continue
            # Local contrast at marker edges helps choose a sharp example of repeated poses.
            sharp = []
            for i in keys:
                x, y, w, h = cv2.boundingRect(found[i])
                patch = gray[y:y+h, x:x+w]
                sharp.append(cv2.Laplacian(patch, cv2.CV_32F).var())
            views.append(dict(bag=path.name, seconds=round(stamp-start, 3), obj=obj, img=img,
                              feature=quad / size, sharp=float(np.median(sharp))))
            stats["detected"] += 1
    return views


def select_views(candidates):
    selected = []
    for view in sorted(candidates, key=lambda v: (-len(v["img"]), -v["sharp"])):
        if any(np.sqrt(np.mean(np.sum((v["feature"] - view["feature"])**2, axis=1))) < 0.035
               for v in selected):
            continue
        selected.append(view)
        if len(selected) >= 60:
            break
    return sorted(selected, key=lambda v: (v["bag"], v["seconds"]))


def fit(views, size):
    rms, K, D, _, _, std, _, per = cv2.calibrateCameraExtended(
        [v["obj"] for v in views], [v["img"] for v in views], tuple(size), None, None,
        flags=cv2.CALIB_FIX_K3 | cv2.CALIB_USE_LU)
    if not all(np.isfinite(a).all() for a in (rms, K, D, per)) or min(K[0, 0], K[1, 1]) <= 0:
        raise ValueError("non-finite or invalid camera fit")
    return rms, K, D.ravel(), std.ravel()[:8], per.ravel()


def pose_error(view, K, D):
    ok, rot, pos = cv2.solvePnP(view["obj"], view["img"], K, D)
    if not ok:
        raise ValueError("pose estimation failed on a validation view")
    points = cv2.projectPoints(view["obj"], rot, pos, K, D)[0].reshape(-1, 2)
    squared = np.sum((points - view["img"])**2, axis=1)
    return squared


def write_results(out, config, K, D, size):
    params = dict(intrinsics_width=size[0], intrinsics_height=size[1])
    params.update(zip(("fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2"),
                      map(float, [K[0, 0], K[1, 1], K[0, 2], K[1, 2], *D[:4]])))
    for name, data in [("intrinsics.yaml", params), ("qr_params.yaml", dict(config, **params))]:
        (out / name).write_text(yaml.safe_dump(data, sort_keys=False))


def calibrate(out, config, report):
    markers = board_geometry(config)
    candidates = []
    for path in report.pop("_paths"):
        candidates.extend(sample_bag(path, config["camera_topic"], markers, report))
        print(path.name, report["bags"][-1], flush=True)
    views = select_views(candidates)
    report["distinct_views"] = len(views)
    if len(views) < MIN_VIEWS:
        raise ValueError(f"only {len(views)} distinct usable views; need at least {MIN_VIEWS}")
    size = report["resolution"]
    # Reserve independent poses before outlier filtering. Final fit uses training views only.
    test = views[2::5] if len(views) >= 8 else []
    held_ids = {id(v) for v in test}
    train = [v for v in views if id(v) not in held_ids]
    _, _, _, _, errors = fit(train, size)
    median = np.median(errors)
    threshold = max(1.5, median + 3 * 1.4826 * np.median(abs(errors - median)))
    kept = [v for v, err in zip(train, errors) if err <= threshold]
    if len(kept) < MIN_VIEWS:
        raise ValueError("too few training views after reprojection filtering")
    rms, K, D, std, per = fit(kept, size)
    holdout = [pose_error(v, K, D) for v in test]
    held_rms = float(np.sqrt(np.concatenate(holdout).mean())) if holdout else None
    if test and size == [config.get("intrinsics_width"), config.get("intrinsics_height")]:
        old_K = np.float64([[config["fx"], 0, config["cx"]],
                            [0, config["fy"], config["cy"]], [0, 0, 1]])
        old_D = np.float64([config[k] for k in ("k1", "k2", "p1", "p2")])
        old_errors = [pose_error(v, old_K, old_D) for v in test]
        report["input_config_holdout_rms_px"] = float(np.sqrt(np.concatenate(old_errors).mean()))
    # Assess sensitivity to removing a block of training poses.
    split_K = []
    if len(kept) >= 8:
        for group in np.array_split(np.arange(len(kept)), 4):
            _, M, _, _, _ = fit([v for j, v in enumerate(kept) if j not in group], size)
            split_K.append([M[0, 0], M[1, 1], M[0, 2], M[1, 2]])
    pts = np.concatenate([v["img"] for v in kept])
    coverage = cv2.contourArea(cv2.convexHull(pts)) / (size[0]*size[1])
    warnings = []
    if len(kept) < 12:
        warnings.append("Fewer than 12 distinct training poses.")
    if coverage < .5:
        warnings.append("Training corners cover less than half the image (convex hull).")
    if held_rms is None or held_rms > 1.2:
        warnings.append("Independent pose validation unavailable or above 1.2 pixels.")
    if rms > 1:
        warnings.append("Training RMS exceeds 1 pixel.")
    if split_K:
        spread = np.ptp(split_K, axis=0)
        if max(spread[:2] / [K[0,0], K[1,1]]) > .03 or max(spread[2:] / size) > .02:
            warnings.append("Intrinsics vary across pose groups. Collect more tilted and off-centre views.")
    report.update(status="review" if warnings else "ok", warnings=warnings, training_views=len(kept),
                  rejected_views=len(train)-len(kept), holdout_views=len(test), rms_px=rms,
                  holdout_rms_px=held_rms, K=K.tolist(), D=D.tolist(), std=std.tolist(),
                  split_K=split_K, coverage_fraction=coverage)
    report["views"] = []
    def record(v, role, error):
        report["views"].append(dict(bag=v["bag"], seconds=v["seconds"], role=role,
                                    corners=len(v["img"]), rms_px=float(error)))
    for v, err in zip(train, errors):
        if err > threshold:
            record(v, "rejected", err)
    for v, err in zip(kept, per):
        record(v, "training", err)
    for v, sq in zip(test, holdout):
        record(v, "holdout", np.sqrt(sq.mean()))
    canvas = np.full((size[1], size[0], 3), 248, np.uint8)
    for group, color in [(kept, (184,100,14)), (test, (22,128,228))]:
        for v in group:
            for marker in np.int32(v["img"]).reshape(-1,4,2):
                cv2.polylines(canvas, [marker], True, color, 1, cv2.LINE_AA)
    if not cv2.imwrite(str(out / "coverage.png"), canvas):
        raise OSError("could not write coverage plot")
    write_results(out, config, K, D, size)


def main(source, out):
    config = yaml.safe_load((out / "input_config.yaml").read_text())
    paths = sorted(source.glob("*.bag")) if source.is_dir() else [source]
    report = dict(bags=[], _paths=paths, topic=config["camera_topic"])
    try:
        calibrate(out, config, report)
    except (ValueError, OSError, cv2.error, rosbag.ROSBagException) as exc:
        report.update(status="failed", reason=str(exc))
    report.pop("_paths", None)
    (out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    if report["status"] == "failed":
        summary = report["reason"]
        body = ""
    else:
        held = report["holdout_rms_px"]
        held_text = f"{held:.3f} px" if held is not None else "unavailable"
        summary = (f'{report["training_views"]} training views, RMS {report["rms_px"]:.3f} px. '
                   f'{report["holdout_views"]} held-out poses, RMS {held_text}.')
        body = '<ul>' + ''.join('<li>'+html.escape(w)+'</li>' for w in report["warnings"]) + '</ul>'
        K = report["K"]
        width, height = report["resolution"]
        body += (f'<p>{width} × {height} px. fx = {K[0][0]:.3f}, fy = {K[1][1]:.3f}, '
                 f'cx = {K[0][2]:.3f}, cy = {K[1][2]:.3f} px. '
                 f'Training corner hull covers {report["coverage_fraction"]:.1%} of the image.</p>')
        if "input_config_holdout_rms_px" in report:
            body += (f'<p>Input configuration on the same held-out views: '
                     f'{report["input_config_holdout_rms_px"]:.3f} px RMS.</p>')
        body += ('<p><a href="intrinsics.yaml">Intrinsics</a> · '
                 '<a href="qr_params.yaml">Configuration for calibrate_bags</a></p>'
                 '<p>Detected marker coverage. Blue = training, orange = held out.</p>'
                 '<img style="max-width:100%" src="coverage.png" alt="Marker coverage">')
    (out / "report.html").write_text('<!doctype html><meta charset="utf-8"><title>Camera intrinsics</title>'
                                    '<h1>Camera intrinsic calibration</h1><p>' + html.escape(summary) +
                                    '</p>' + body + '<p><a href="report.json">Detailed results</a></p>')
    print(report["status"], summary)
    return int(report["status"] == "failed")


if __name__ == "__main__":
    sys.exit(main(*map(Path, sys.argv[1:])))

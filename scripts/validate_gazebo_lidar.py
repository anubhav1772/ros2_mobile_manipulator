"""Validate the stationary VLP-16 in perception_test_world.sdf.

Assumes default spawn (x=y=yaw=0), unchanged LiDAR extrinsics, no obstacles
other than the test world, and a stationary robot. Run in a sourced ROS 2
Humble environment with NumPy. No dependence on point ordering or RGB fields.
"""
import argparse
import json
from pathlib import Path
import time

import numpy as np

WIDTH, HEIGHT = 720, 16
MIN_RANGE, MAX_RANGE = 0.15, 20.0
# (central azimuth in degrees, axis, expected coordinate in LiDAR frame)
PANELS = {"front": (0, 0, 2.02), "left": (90, 1, 1.90), "right": (-90, 1, -1.90)}
AZ_HALF, EL_HALF = 10.0, 8.0


def xyz_array(msg):
    """Decode XYZ respecting PointCloud2 offsets, strides and byte order."""
    fields = {f.name: f for f in msg.fields}
    if any(n not in fields for n in ("x", "y", "z")):
        raise ValueError("PointCloud2 is missing XYZ fields")
    formats = {7: "f4", 8: "f8"}  # PointField.FLOAT32 / FLOAT64
    dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [( ">" if msg.is_bigendian else "<") + formats[fields[n].datatype] for n in ("x", "y", "z")],
        "offsets": [fields[n].offset for n in ("x", "y", "z")],
        "itemsize": msg.point_step,
    })
    raw = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=bytes(msg.data), strides=(msg.row_step, msg.point_step))
    return np.stack([raw[n] for n in ("x", "y", "z")], axis=-1).reshape(-1, 3).astype(np.float64)


def sector(az, el, center):
    delta = (az - center + 180.0) % 360.0 - 180.0
    return (np.abs(delta) < AZ_HALF) & (np.abs(el) < EL_HALF)


def expected_count(center):
    az, el = np.meshgrid(np.linspace(-180, 180, WIDTH), np.linspace(-15, 15, HEIGHT))
    return int(sector(az, el, center).sum())


def analyze(points, width, height, frame, tolerance):
    finite = np.isfinite(points).all(axis=1)
    p = points[finite]
    ranges = np.linalg.norm(p, axis=1)
    valid = (ranges >= MIN_RANGE - 1e-3) & (ranges <= MAX_RANGE + 1e-3)
    p, ranges = p[valid], ranges[valid]
    az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    el = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
    panels = {}
    for name, (center, axis, plane) in PANELS.items():
        mask = sector(az, el, center)
        pts, r = p[mask], ranges[mask]
        count = len(pts)
        expected = expected_count(center)
        # Range along each measured ray to the known target plane, not merely
        # the perpendicular distance to the target. Restrict to central sectors.
        predicted = plane / (pts[:, axis] / r)
        err = np.abs(r - predicted)
        hits = int((err <= tolerance).sum())
        p95 = float(np.percentile(err, 95)) if count else None
        coverage = hits / expected
        # Expected count is nominal; allow small renderer sampling differences.
        passed = bool(coverage >= 0.90 and p95 is not None and p95 <= tolerance)
        panels[name] = dict(expected_perpendicular_distance_m=abs(plane), nominal_rays=expected,
                            observed_rays=count, matching_rays=hits, nominal_hit_coverage=coverage,
                            median_abs_range_error_m=float(np.median(err)) if count else None,
                            p95_abs_range_error_m=p95, passed=passed)
    checks = dict(shape=(width, height) == (WIDTH, HEIGHT), frame=frame == "front_lidar_link",
                  panels=all(p["passed"] for p in panels.values()))
    return dict(width=width, height=height, frame=frame, points=int(len(points)),
                finite_fraction=float(finite.mean()), in_range_fraction=float(len(p) / len(points)),
                panels=panels, checks=checks, passed=all(checks.values()))


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scans", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=60.0, help="Wall-clock seconds")
    parser.add_argument("--tolerance", type=float, default=0.03, help="Absolute range error in metres")
    parser.add_argument("--output", type=Path, default=Path("outputs/evaluations/lidar/gazebo/metrics.json"))
    args = parser.parse_args()
    if args.scans < 2 or args.timeout <= 0 or args.tolerance <= 0:
        parser.error("Require at least two scans and positive timeout/tolerance")

    reports, stamps, arrival = [], [], []
    rclpy.init()
    node = Node("validate_gazebo_lidar")

    def callback(msg):
        if len(reports) >= args.scans:
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamps and stamp <= stamps[-1]:
            return
        now = time.monotonic()
        reports.append(analyze(xyz_array(msg), msg.width, msg.height, msg.header.frame_id, args.tolerance))
        stamps.append(stamp)
        arrival.append(now)

    sub = node.create_subscription(PointCloud2, "/front_lidar/points", callback, qos_profile_sensor_data)
    error = None
    try:
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and len(reports) < args.scans and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    except Exception as exc:
        error = str(exc)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    sim_hz = (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0]) if len(stamps) > 1 else None
    wall_hz = (len(arrival) - 1) / (arrival[-1] - arrival[0]) if len(arrival) > 1 else None
    summary = {}
    for name in PANELS:
        values = [r["panels"][name] for r in reports]
        errors = [v["p95_abs_range_error_m"] for v in values if v["p95_abs_range_error_m"] is not None]
        summary[name] = dict(passed_scans=sum(v["passed"] for v in values),
                             min_nominal_hit_coverage=min((v["nominal_hit_coverage"] for v in values), default=None),
                             worst_p95_abs_range_error_m=max(errors, default=None))
    passed = error is None and len(reports) == args.scans and all(r["passed"] for r in reports)
    result = dict(passed=passed, scans_requested=args.scans, scans_received=len(reports), error=error,
                  range_tolerance_m=args.tolerance, observed_sim_hz=sim_hz, observed_wall_hz=wall_hz,
                  panel_summary=summary, scans=reports)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "scans"}, indent=2, allow_nan=False))
    print(f"Full report: {args.output}")
    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":
    main()

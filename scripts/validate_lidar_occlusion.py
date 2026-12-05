"""Compare stationary organized Gazebo LiDAR scans across sensor configurations.

Run capture in a sourced ROS 2 environment; compare needs only NumPy.
Keep world, base pose, arm pose and LiDAR configuration unchanged for camera A/B.
This measures changes in observed returns, not absolute physical occlusion.
"""
import argparse
import json
import time
import warnings
from pathlib import Path

import numpy as np
from validate_gazebo_lidar import WIDTH, HEIGHT, MIN_RANGE, MAX_RANGE, xyz_array


def summarize(scans, support=0.9):
    scans = np.asarray(scans, dtype=float)
    finite = np.isfinite(scans).all(axis=-1)
    ranges = np.linalg.norm(np.where(finite[..., None], scans, 0), axis=-1)
    valid = finite & (ranges >= MIN_RANGE - 0.001) & (ranges < MAX_RANGE - 0.001)
    fraction = valid.mean(axis=0)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        median = np.nanmedian(np.where(valid[..., None], scans, np.nan), axis=0)
        spread = np.nanmax(np.where(valid, ranges, np.nan), axis=0) - np.nanmin(np.where(valid, ranges, np.nan), axis=0)
    return median, fraction, spread


def compare(a, b, tolerance=0.03, support=0.9):
    pa, fa, sa = summarize(a, support)
    pb, fb, sb = summarize(b, support)
    ra, rb = np.linalg.norm(pa, axis=-1), np.linalg.norm(pb, axis=-1)
    va, vb = fa >= support, fb >= support
    na, nb = fa <= 1-support, fb <= 1-support
    # Discard beams fluctuating in range or validity during a stationary capture.
    stable = (va | na) & (vb | nb) & (~va | (sa <= tolerance)) & (~vb | (sb <= tolerance))
    both = stable & va & vb
    if not both.any():
        raise ValueError('No shared stable returns; verify stationary captures and scene')
    angle = np.degrees(np.arccos(np.clip(np.sum(pa[both]*pb[both], axis=-1)/(ra[both]*rb[both]), -1, 1)))
    if np.max(angle) > 0.15:
        raise ValueError('Shared ray directions disagree (>0.15 deg); scan indexing/configuration differs')
    closer = both & (rb < ra-tolerance)
    farther = both & (rb > ra+tolerance)
    lost = stable & va & nb
    gained = stable & na & vb
    unchanged = both & ~(closer | farther)
    # Use whichever capture has a stable valid return to infer azimuth.
    p = np.where(va[..., None], pa, pb)
    az = np.degrees(np.arctan2(p[..., 1], p[..., 0]))
    forward = np.abs(az) <= 45
    masks = dict(closer=closer, farther=farther, lost=lost, gained=gained,
                 unchanged=unchanged, both_no_return=stable & na & nb, unstable=~stable)
    total = WIDTH*HEIGHT
    counts = {k: int(v.sum()) for k,v in masks.items()}
    result = dict(total_nominal_rays=total, tolerance_m=tolerance, support_fraction=support,
                  shared_ray_direction_max_error_deg=float(angle.max()), counts=counts,
                  percentages_of_all_rays={k: 100*v/total for k,v in counts.items()},
                  forward_sector_detected_changes={k: int((v & forward).sum()) for k,v in masks.items() if k in ('closer','farther','lost','gained')},
                  potential_new_blockage_rays=int((closer | gained | lost).sum()),
                  note='Closer or newly finite returns may indicate added geometry; lost returns are ambiguous. Both-no-return rays are unobservable. This is a differential test, not absolute occlusion or a proof of clearance.')
    return result


def capture(args):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    scans, stamps = [], []
    rclpy.init()
    node = Node('capture_lidar_occlusion')
    def callback(msg):
        if len(scans) >= args.scans:
            return
        if (msg.width, msg.height, msg.header.frame_id) != (WIDTH, HEIGHT, 'front_lidar_link'):
            raise ValueError('Unexpected scan dimensions or frame')
        stamp = msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
        if stamps and stamp <= stamps[-1]:
            return
        scans.append(xyz_array(msg).reshape(HEIGHT, WIDTH, 3))
        stamps.append(stamp)
    sub = node.create_subscription(PointCloud2, '/front_lidar/points', callback, qos_profile_sensor_data)
    try:
        deadline = time.monotonic()+args.timeout
        while rclpy.ok() and len(scans) < args.scans and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if len(scans) != args.scans:
        raise RuntimeError(f'Captured {len(scans)}/{args.scans} scans; no file saved')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output, xyz=np.asarray(scans, dtype=np.float32), stamps_ns=np.asarray(stamps), frame='front_lidar_link')
    print(f'Saved {len(scans)} scans to {args.output}')


def load(path):
    with np.load(path, allow_pickle=False) as f:
        a = f['xyz']
        if a.ndim != 4 or a.shape[1:] != (HEIGHT, WIDTH, 3) or len(a)<2 or str(f['frame']) != 'front_lidar_link':
            raise ValueError(f'Invalid capture: {path}')
        return a


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='mode', required=True)
    c = sub.add_parser('capture')
    c.add_argument('--scans', type=int, default=20)
    c.add_argument('--timeout', type=float, default=60)
    c.add_argument('--output', type=Path, required=True)
    v = sub.add_parser('compare')
    v.add_argument('--baseline', type=Path, required=True)
    v.add_argument('--candidate', type=Path, required=True)
    v.add_argument('--tolerance', type=float, default=0.03)
    v.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    if args.mode == 'capture':
        if args.scans < 2 or args.timeout <= 0 or args.output.suffix != '.npz':
            p.error('Use at least two scans, positive timeout and .npz output')
        capture(args)
    else:
        if args.tolerance <= 0:
            p.error('Tolerance must be positive')
        result = compare(load(args.baseline), load(args.candidate), args.tolerance)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        report = json.dumps(result, indent=2, allow_nan=False)
        args.output.write_text(report+'\n')
        print(report)


if __name__ == '__main__':
    main()

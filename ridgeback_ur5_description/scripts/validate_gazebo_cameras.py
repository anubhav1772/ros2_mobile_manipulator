"""Check Gazebo RGB-D ROS topics, optical headers, calibration and TF."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener, TransformException
from camera_frames import CAMERA_NAMES, camera_intrinsics, load_config


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def image_array(msg, dtype, channels=1):
    dtype = np.dtype(dtype).newbyteorder('>' if msg.is_bigendian else '<')
    if msg.step % dtype.itemsize:
        raise ValueError('Image step is not aligned to its element size')
    row = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // dtype.itemsize)
    a = row[:, :msg.width*channels]
    return a.reshape(msg.height, msg.width, channels) if channels > 1 else a


class Validator(Node):
    def __init__(self):
        super().__init__('validate_d435i_cameras')
        self.frames = {n: {k: {} for k in ('image', 'depth_image', 'camera_info')} for n in CAMERA_NAMES}
        self.subs = []
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        for n in CAMERA_NAMES:
            for k in self.frames[n]:
                cls = CameraInfo if k == 'camera_info' else Image
                self.subs.append(self.create_subscription(cls, f'/{n}/{k}', lambda m, n=n, k=k: self.store(n, k, m), qos_profile_sensor_data))

    def store(self, n, k, msg):
        stream = self.frames[n][k]
        stream[stamp(msg)] = msg
        while len(stream) > 10:
            del stream[min(stream)]

    def sample(self, name):
        streams = self.frames[name]
        common = set.intersection(*(set(s) for s in streams.values()))
        if not common:
            return None
        t = max(common)
        return [streams[k][t] for k in ('image', 'depth_image', 'camera_info')]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--timeout', type=float, default=30.)
    p.add_argument('--output', type=Path, default=Path('outputs/evaluations/cameras/gazebo'))
    args = p.parse_args()
    cfg = load_config()
    K, _ = camera_intrinsics(cfg)
    rclpy.init()
    node = Validator()
    reports = {}
    args.output.mkdir(parents=True, exist_ok=True)
    try:
        deadline = time.monotonic() + args.timeout
        while rclpy.ok() and time.monotonic() < deadline and len(reports) < len(CAMERA_NAMES):
            rclpy.spin_once(node, timeout_sec=0.1)
            for name in CAMERA_NAMES:
                if name in reports:
                    continue
                sample = node.sample(name)
                if sample is None:
                    continue
                rgb, depth, info = sample
                frame = name+'_optical_frame'
                parent = 'base_link' if name == 'base_d435i' else 'ur_arm_tool0'
                try:
                    tf = node.buffer.lookup_transform(parent, frame, Time())
                except TransformException:
                    continue
                if rgb.encoding.lower() not in ('rgb8', 'bgr8') or depth.encoding not in ('32FC1', '16UC1'):
                    raise ValueError(f'{name}: unsupported encodings {rgb.encoding}, {depth.encoding}')
                a = image_array(rgb, 'u1', 3)
                if rgb.encoding.lower() == 'bgr8':
                    a = a[..., ::-1]
                z = image_array(depth, 'f4' if depth.encoding == '32FC1' else 'u2').astype(np.float32)
                if depth.encoding == '16UC1':
                    z *= 0.001
                valid = np.isfinite(z) & (z >= cfg['near_m']) & (z <= cfg['far_m'])
                k_actual = np.asarray(info.k).reshape(3, 3)
                # Compare focal lengths tightly, allow half-pixel principal-point convention.
                checks = dict(shape=all((m.width, m.height) == (cfg['width'], cfg['height']) for m in sample),
                              optical_headers=all(m.header.frame_id == frame for m in sample),
                              synchronized=True, focal_lengths=bool(np.allclose(k_actual.diagonal()[:2], K.diagonal()[:2], rtol=0.01)),
                              principal_point=bool(np.allclose(k_actual[:2, 2], K[:2, 2], atol=0.51, rtol=0)),
                              valid_depth=bool(valid.any()), rgb_nonconstant=bool(a.max() > a.min()))
                t, q = tf.transform.translation, tf.transform.rotation
                reports[name] = dict(frame_ids=[m.header.frame_id for m in sample], rgb_encoding=rgb.encoding, depth_encoding=depth.encoding,
                                     stamp_ns=stamp(rgb), K=k_actual.tolist(), valid_depth_fraction=float(valid.mean()),
                                     T_parent_frame=dict(parent=parent, xyz=[t.x,t.y,t.z], quaternion_xyzw=[q.x,q.y,q.z,q.w]), checks=checks, passed=all(checks.values()))
                np.savez_compressed(args.output / f'{name}.npz', rgb=a, depth_m=np.where(valid,z,np.nan), valid=valid, K=k_actual, timestamp_ns=stamp(rgb))
        for name in CAMERA_NAMES:
            if name not in reports:
                reports[name] = dict(passed=False, error='No synchronized RGB/depth/CameraInfo and optical TF within timeout', received={k: len(v) for k,v in node.frames[name].items()})
    finally:
        node.destroy_node()
        rclpy.shutdown()
    result = dict(cameras=reports, passed=all(r['passed'] for r in reports.values()))
    report = json.dumps(result, indent=2)
    print(report)
    (args.output / 'metrics.json').write_text(report+'\n')
    raise SystemExit(0 if result['passed'] else 1)


if __name__ == '__main__':
    main()

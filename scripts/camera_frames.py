"""Shared camera configuration and URDF-to-MJCF fixed-frame conversion."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

CONFIG_PATH = Path(__file__).resolve().parents[1] / 'ridgeback_ur5_description/urdf/sensors/d435i.json'
CAMERA_NAMES = ('base_d435i', 'wrist_d435i')
OPTICAL_TO_GL = np.diag([1., -1., -1.])


def load_config():
    return json.loads(CONFIG_PATH.read_text())


def origin_transform(origin):
    T = np.eye(4)
    if origin is None:
        return T
    r, p, y = np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    T[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                 [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    T[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
    return T


def fixed_transform(root, child, ancestors):
    """Find nearest surviving ancestor, accumulating fixed URDF transforms."""
    joints = {j.find('child').get('link'): j for j in root.findall('joint')}
    T = np.eye(4)
    visited = set()
    while child not in ancestors:
        if child in visited or child not in joints:
            raise ValueError(f'No surviving ancestor for {child}')
        visited.add(child)
        j = joints[child]
        if j.get('type') != 'fixed':
            raise ValueError(f'Cannot cross nonfixed joint {j.get("name")}')
        T = origin_transform(j.find('origin')) @ T
        child = j.find('parent').get('link')
    return child, T


def camera_intrinsics(cfg):
    w, h = cfg['width'], cfg['height']
    f = w / (2 * np.tan(np.deg2rad(cfg['hfov_deg']) / 2))
    K = np.array([[f, 0, (w-1)/2], [0, f, (h-1)/2], [0, 0, 1.]])
    fovy = np.rad2deg(2 * np.arctan(h / (2*f)))
    return K, fovy


def add_mjcf_cameras(urdf_root, mjcf_root):
    links = {l.get('name') for l in urdf_root.findall('link')}
    names = [n for n in CAMERA_NAMES if n+'_optical_frame' in links]
    if not names:
        return
    if len(names) != len(CAMERA_NAMES):
        raise ValueError('Expected both D435i optical frames')
    cfg = load_config()
    _, fovy = camera_intrinsics(cfg)
    bodies = {b.get('name'): b for b in mjcf_root.findall('.//worldbody//body') if b.get('name')}
    for name in names:
        parent, T = fixed_transform(urdf_root, name+'_optical_frame', bodies)
        R = T[:3, :3] @ OPTICAL_TO_GL
        fmt = lambda a: ' '.join(f'{v:.12g}' for v in a)
        ET.SubElement(bodies[parent], 'camera', name=name, mode='fixed', pos=fmt(T[:3, 3]),
                      xyaxes=fmt(np.r_[R[:, 0], R[:, 1]]), fovy=f'{fovy:.12g}')
        print(f'Added RGB-D camera {name} on {parent}')

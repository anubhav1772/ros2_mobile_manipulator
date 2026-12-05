"""URDF-derived rigid kinematics; no simulator dependencies."""
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

ARM_JOINTS = tuple(f'ur_arm_{name}_joint' for name in ('shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3'))
DEFAULT_TCP = 'ur_arm_ee_link'
DEFAULT_URDF = Path('assets/ridgeback_ur5_perception/portable/ridgeback_ur5.urdf')
WRIST = 'ur_arm_wrist_3_link'


def vector(value, n):
    result = np.asarray(value, dtype=float)
    if result.shape != (n,) or not np.isfinite(result).all():
        raise ValueError(f'Expected finite vector of shape ({n},), got {result}')
    return result


def skew(v):
    x, y, z = v
    return np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])


def rotation(axis, angle):
    K = skew(axis)
    return np.eye(3) + np.sin(angle) * K + (1. - np.cos(angle)) * (K @ K)


def transform(R, p):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T


def origin_matrix(element):
    xyz = vector([float(v) for v in element.get('xyz', '0 0 0').split()], 3) if element is not None else np.zeros(3)
    rpy = vector([float(v) for v in element.get('rpy', '0 0 0').split()], 3) if element is not None else np.zeros(3)
    roll, pitch, yaw = rpy
    R = rotation([0, 0, 1], yaw) @ rotation([0, 1, 0], pitch) @ rotation([1, 0, 0], roll)
    return transform(R, xyz)


def planar_transform(base_pose, base_z=0.):
    x, y, yaw = vector(base_pose, 3)
    if not np.isfinite(base_z):
        raise ValueError('base_z must be finite')
    return transform(rotation([0, 0, 1], yaw), [x, y, base_z])


@dataclass(frozen=True)
class Joint:
    name: str
    parent: str
    child: str
    kind: str
    origin: np.ndarray
    axis: np.ndarray
    limits: tuple


class RobotKinematics:
    """Chain from base_link to a rigid arm-attached TCP, in canonical arm order."""
    def __init__(self, urdf=DEFAULT_URDF, tcp=DEFAULT_TCP, base='base_link'):
        self.tcp, self.base = tcp, base
        root = ET.parse(urdf).getroot()
        links = {link.get('name') for link in root.findall('link')}
        if base not in links or tcp not in links:
            raise ValueError(f'Unknown base or TCP: {base}, {tcp}')
        by_child = {}
        for elem in root.findall('joint'):
            child = elem.find('child').get('link')
            if child in by_child:
                raise ValueError(f'Multiple parents for {child}')
            by_child[child] = elem
        chain, seen, link = [], set(), tcp
        while link != base:
            if link in seen or link not in by_child:
                raise ValueError(f'No acyclic chain from {base} to {tcp}')
            seen.add(link)
            elem = by_child[link]
            kind = elem.get('type')
            if kind not in ('fixed', 'revolute', 'continuous'):
                raise ValueError(f'Unsupported joint type on TCP chain: {kind}')
            if elem.find('mimic') is not None:
                raise ValueError('TCP must not depend on a mimic joint')
            axis_elem = elem.find('axis')
            axis = vector([float(v) for v in axis_elem.get('xyz', '1 0 0').split()], 3) if axis_elem is not None else np.array([1., 0., 0.])
            if np.linalg.norm(axis) == 0:
                raise ValueError('Zero joint axis')
            axis /= np.linalg.norm(axis)
            limit = elem.find('limit')
            bounds = (float(limit.get('lower')), float(limit.get('upper'))) if kind == 'revolute' else (-np.inf, np.inf)
            parent = elem.find('parent').get('link')
            chain.append(Joint(elem.get('name'), parent, link, kind, origin_matrix(elem.find('origin')), axis, bounds))
            link = parent
        self.chain = tuple(reversed(chain))
        self.joint_names = tuple(j.name for j in self.chain if j.kind != 'fixed')
        if self.joint_names != ARM_JOINTS:
            raise ValueError(f'Unexpected arm chain: {self.joint_names}')
        self.joint_limits = np.array([j.limits for j in self.chain if j.kind != 'fixed'])

    def evaluate(self, q):
        """Return base-to-TCP transform and joint origins/axes in base coordinates."""
        q = vector(q, 6)
        T, origins, axes, index = np.eye(4), [], [], 0
        for joint in self.chain:
            T = T @ joint.origin
            if joint.kind != 'fixed':
                origins.append(T[:3, 3].copy())
                axes.append(T[:3, :3] @ joint.axis)
                T = T @ transform(rotation(joint.axis, q[index]), np.zeros(3))
                index += 1
        return T, np.array(origins), np.array(axes)

    def forward(self, q, base_pose=None, base_z=0.):
        """Base-frame pose if base_pose=None; otherwise world-frame pose."""
        T, _, _ = self.evaluate(q)
        return T if base_pose is None else planar_transform(base_pose, base_z) @ T

    def wrist_to_tcp(self):
        """Fixed wrist-to-TCP transform; used to locate the corresponding MJCF point."""
        T, found = np.eye(4), False
        for joint in self.chain:
            if found:
                if joint.kind != 'fixed':
                    raise ValueError('TCP is not rigidly attached to wrist')
                T = T @ joint.origin
            if joint.child == WRIST:
                found = True
        if not found:
            raise ValueError('Wrist not found in TCP chain')
        return T

"""Read-only geometry-level collision distances for the audited MuJoCo robot."""
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .collision_audit import matches


@dataclass(frozen=True)
class DistanceResult:
    distance: float
    capped: bool
    witnesses: tuple | None


def interpret_distance(distance, fromto, cutoff):
    """A capped result is a lower bound, never an exact closest-point result."""
    distance, cutoff = float(distance), float(cutoff)
    if not np.isfinite(cutoff) or cutoff <= 0 or not np.isfinite(distance) or distance > cutoff + 1e-10:
        raise ValueError('Invalid geometry-distance result or cutoff')
    if distance >= cutoff:
        return DistanceResult(cutoff, True, None)
    points = np.asarray(fromto, dtype=float)
    if points.shape != (6,) or not np.isfinite(points).all():
        raise ValueError('Invalid closest-point segment')
    # Penetration and exact-touch witnesses can be ambiguous. Do not expose them as gradients.
    if distance <= 1e-9:
        return DistanceResult(distance, False, None)
    if not np.isclose(np.linalg.norm(points[3:] - points[:3]), distance, atol=1e-6, rtol=1e-4):
        raise ValueError('Positive-distance witness length does not match separation')
    return DistanceResult(distance, False, (tuple(points[:3]), tuple(points[3:])))


def compiled_geometry_map(model, xml_path, inventory):
    """Resolve audited IDs by body, type, mesh/size, name and collision masks, not geom order."""
    import mujoco
    mesh_files = {e.get('name'): Path(e.get('file')).stem for e in ET.parse(xml_path).getroot().findall('asset/mesh') if e.get('file')}
    kinds = {int(getattr(mujoco.mjtGeom, 'mjGEOM_' + k.upper())): k for k in ('plane', 'sphere', 'capsule', 'ellipsoid', 'cylinder', 'box', 'mesh')}
    available = {}
    for i in range(model.ngeom):
        group, ct, ca = map(int, (model.geom_group[i], model.geom_contype[i], model.geom_conaffinity[i]))
        if group == 1 and ct == ca == 0:
            continue
        kind = kinds.get(int(model.geom_type[i]))
        if kind is None:
            raise ValueError(f'Unsupported collision geometry type: {model.geom_type[i]}')
        body = int(model.geom_bodyid[i])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i)
        body_name = 'world' if body == 0 else mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body)
        if kind == 'mesh':
            mesh_id = int(model.geom_dataid[i])
            mesh_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MESH, mesh_id)
            shape = mesh_files.get(mesh_name, mesh_name)
        else:
            count = {'sphere': 1, 'capsule': 2, 'cylinder': 2}.get(kind, 3)
            shape = tuple(model.geom_size[i, :count])
        available[i] = dict(body=body_name, type=kind, shape=shape, name=name, group=group, contype=ct, conaffinity=ca)
    result = {}
    for g in inventory:
        candidates = [i for i, c in available.items() if matches(g, c) and all(g[k] == c[k] for k in ('name', 'group', 'contype', 'conaffinity'))]
        if len(candidates) != 1:
            raise ValueError(f"Cannot uniquely map {g['id']} to compiled geometry: {candidates}")
        result[g['id']] = candidates[0]
        del available[candidates[0]]
    if available:
        raise ValueError(f'Unmapped compiled collision geometries: {list(available)}')
    return result


def clearance_margin(pair, self_margin=.01, sensor_margin=.02, environment_margin=.03):
    """Review pairs have no approved margin; they must not be treated as allowed."""
    if pair['policy'] == 'allow_wheel_floor' or pair['policy'].startswith('review_'):
        return None
    cats = set(pair['categories'])
    return max(self_margin, sensor_margin if cats & {'wrist_camera', 'front_camera', 'lidar'} else 0., environment_margin if 'environment' in cats else 0.)


class CollisionDistance:
    """Queries audited geometry pairs, deliberately independent of contact filters."""
    def __init__(self, model, xml_path, audit_model, cutoff=.1):
        import mujoco
        if not np.isfinite(cutoff) or cutoff <= 0:
            raise ValueError('cutoff must be positive')
        if not hasattr(mujoco, 'mj_geomDistance'):
            raise RuntimeError('MuJoCo mj_geomDistance unavailable')
        flag = getattr(mujoco.mjtDisableBit, 'mjDSBL_NATIVECCD', None)
        if flag is None or int(model.opt.disableflags) & int(flag):
            raise RuntimeError('Native CCD must be available and enabled for reliable distance queries')
        self.model, self.cutoff = model, float(cutoff)
        self.geometry_ids = compiled_geometry_map(model, xml_path, audit_model['geometries'])
        self.id_to_key = {v: k for k, v in self.geometry_ids.items()}
        self.pairs = audit_model['pairs']
        self.pair_ids = [(self.geometry_ids[p['geom_a']], self.geometry_ids[p['geom_b']]) for p in self.pairs]
        self.pair_indices = {tuple(sorted(pair)): i for i, pair in enumerate(self.pair_ids)}

    def query(self, data, geom_a, geom_b):
        """Caller must refresh kinematics (mj_forward) after changing qpos."""
        import mujoco
        a, b = self.geometry_ids[geom_a], self.geometry_ids[geom_b]
        if a == b:
            raise ValueError('Cannot query a geometry against itself')
        fromto = np.zeros(6)
        distance = mujoco.mj_geomDistance(self.model, data, a, b, self.cutoff, fromto)
        return interpret_distance(distance, fromto, self.cutoff)

    def evaluate(self, data):
        return [self.query(data, p['geom_a'], p['geom_b']) for p in self.pairs]

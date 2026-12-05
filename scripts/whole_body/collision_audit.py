"""Read-only URDF/MJCF collision inventory and pair-policy audit for Ridgeback + UR5."""
import argparse
from collections import Counter
from itertools import combinations
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET


def numbers(value):
    return tuple(float(x) for x in value.split())


def category(link):
    if link.startswith('wrist_d435i'):
        return 'wrist_camera'
    if link.startswith('base_d435i'):
        return 'front_camera'
    if link.startswith('front_lidar'):
        return 'lidar'
    if 'wheel_link' in link:
        return 'wheel'
    if link.startswith('robotiq') or link == 'ur_arm_ft_frame':
        return 'gripper'
    if link.startswith('ur_arm'):
        return 'arm'
    return 'chassis'


def urdf_inventory(path):
    root = ET.parse(path).getroot()
    parents = {j.find('child').get('link'): (j.find('parent').get('link'), j.get('type')) for j in root.findall('joint')}
    result = []
    for link in root.findall('link'):
        name = link.get('name')
        body = name
        visited = set()
        while body in parents and parents[body][1] == 'fixed':
            if body in visited:
                raise ValueError('Cycle in URDF fixed links')
            visited.add(body)
            body = parents[body][0]
        for i, coll in enumerate(link.findall('collision')):
            g = coll.find('geometry')
            if g is None or len(g) != 1:
                raise ValueError(f'Invalid geometry on {name}')
            shape = g[0]
            if shape.tag == 'mesh':
                key = Path(shape.get('filename')).stem
            elif shape.tag == 'box':
                key = tuple(v / 2 for v in numbers(shape.get('size')))
            elif shape.tag == 'cylinder':
                key = (float(shape.get('radius')), float(shape.get('length')) / 2)
            elif shape.tag == 'sphere':
                key = (float(shape.get('radius')),)
            else:
                raise ValueError(f'Unsupported URDF shape {shape.tag}')
            result.append(dict(id=f'{name}:{i}', link=name, body=body, category=category(name), type=shape.tag, shape=key, collision_name=coll.get('name')))
    return result


def matches(a, b):
    if a['body'] != b['body'] or a['type'] != b['type']:
        return False
    if a['type'] == 'mesh':
        return a['shape'] == b['shape']
    return len(a['shape']) == len(b['shape']) and all(math.isclose(x, y, abs_tol=1e-6, rel_tol=0) for x, y in zip(a['shape'], b['shape']))


def pair_key(a, b):
    return tuple(sorted((a, b)))


def mjcf_inventory(path, source):
    root = ET.parse(path).getroot()
    if root.findall('.//include') or root.findall('.//default') or root.findall('.//replicate'):
        raise ValueError('Audit supports current standalone converter MJCF without defaults, includes or replicate')
    if root.find('worldbody') is None:
        raise ValueError('Missing worldbody')
    compiler = root.find('compiler')
    if compiler is not None and any(k in compiler.attrib for k in ('meshdir', 'assetdir')):
        raise ValueError('Unexpected asset directory override')
    option = root.find('option')
    flag = option.find('flag') if option is not None else None
    parent_filter = flag is None or flag.get('filterparent', 'enable') != 'disable'
    contacts_enabled = flag is None or flag.get('contact', 'enable') != 'disable'
    meshes = {m.get('name'): m.get('file') for m in root.findall('asset/mesh')}
    parents, body_poses, geoms, visual = {}, {}, [], []
    def walk(node, body='world', frame_path=()):
        for child in node:
            if child.tag == 'body':
                name = child.get('name')
                if not name or name in parents:
                    raise ValueError('Unnamed or duplicate body')
                parents[name] = body
                body_poses[name] = frame_path + (pose_signature(child),)
                walk(child, name, ())
            elif child.tag == 'frame':
                walk(child, body, frame_path + (pose_signature(child),))
            elif child.tag == 'geom':
                if child.get('class') is not None or child.get('childclass') is not None:
                    raise ValueError('Unexpected geom default class')
                ct, ca = int(child.get('contype', '1')), int(child.get('conaffinity', '1'))
                kind = child.get('type', 'sphere')
                mesh = child.get('mesh')
                asset = meshes.get(mesh) if mesh else None
                key = Path(asset).stem if asset else mesh if kind == 'mesh' else numbers(child.get('size', '0'))
                g = dict(body=body, type=kind, shape=key, name=child.get('name'), group=int(child.get('group', '0')), contype=ct, conaffinity=ca, frame_path=frame_path, local_pose=pose_signature(child), mesh_file=os.path.normpath(asset) if asset else None)
                if g['group'] == 1 and ct == ca == 0:
                    visual.append(g)
                else:
                    geoms.append(g)
    walk(root.find('worldbody'))
    missing, unexpected, ambiguous = [], [], []
    mapped = []
    unused = list(source)
    for g in geoms:
        if g['body'] == 'world':
            g.update(id=f"world:{g['name'] or len(mapped)}", link='world', category='environment')
            mapped.append(g)
            continue
        candidates = [s for s in unused if matches(s, g)]
        if len(candidates) != 1:
            (ambiguous if candidates else unexpected).append(dict(geom=g, candidates=[s['id'] for s in candidates]))
            continue
        s = candidates[0]
        unused.remove(s)
        g.update(id=s['id'], link=s['link'], category=s['category'])
        mapped.append(g)
    missing.extend(s['id'] for s in unused)
    excludes = {pair_key(e.get('body1'), e.get('body2')) for e in root.findall('contact/exclude')}
    explicit = {pair_key(e.get('geom1'), e.get('geom2')): int(e.get('condim', '3')) for e in root.findall('contact/pair')}
    pairs = []
    for a, b in combinations(mapped, 2):
        if a['body'] == b['body'] == 'world':
            continue
        same = a['body'] == b['body']
        adjacent = not same and 'world' not in (a['body'], b['body']) and (parents.get(a['body']) == b['body'] or parents.get(b['body']) == a['body'])
        explicit_dim = explicit.get(pair_key(a['name'], b['name'])) if a['name'] and b['name'] else None
        mask = bool((a['contype'] & b['conaffinity']) or (b['contype'] & a['conaffinity']))
        reasons = []
        if not contacts_enabled:
            reasons.append('global_contact_disabled')
        if same:
            reasons.append('same_body')
        if adjacent and parent_filter:
            reasons.append('parent_child_filter')
        if pair_key(a['body'], b['body']) in excludes:
            reasons.append('explicit_body_exclude')
        if not mask:
            reasons.append('mask_incompatible')
        # Explicit pairs bypass the normal dynamic pair filters, but not global contact disable.
        possible = contacts_enabled and (explicit_dim is not None or not reasons)
        cats = {a['category'], b['category']}
        protected = bool(cats & {'wrist_camera', 'front_camera', 'lidar'})
        floor_wheel = cats == {'wheel', 'environment'} and any(g['name'] == 'floor' for g in (a, b))
        if floor_wheel:
            policy = 'allow_wheel_floor'
        elif same:
            policy = 'review_fixed_clearance'
        elif protected:
            policy = 'check_sensor_clearance'
        elif adjacent or cats == {'gripper'} or cats == {'wheel', 'chassis'}:
            policy = 'review_mechanical_pair'
        else:
            policy = 'check_clearance'
        pairs.append(dict(geom_a=a['id'], geom_b=b['id'], body_a=a['body'], body_b=b['body'], categories=sorted(cats), policy=policy, native_filter_eligible=possible, native_filter_reasons=reasons, explicit_condim=explicit_dim))
    wheel_floor_issues = [g['id'] for g in mapped if g['category'] == 'wheel' and (not g['name'] or explicit.get(pair_key('floor', g['name'])) != 1)]
    issues = dict(wheel_floor_issues=wheel_floor_issues, missing=missing, unexpected=unexpected, ambiguous=ambiguous, masked_robot_geoms=[g['id'] for g in mapped if g['body'] != 'world' and g['contype'] == g['conaffinity'] == 0], visual_group_active=[g['id'] for g in mapped if g['group'] == 1], contacts_disabled=not contacts_enabled)
    return dict(model=str(path), geometries=mapped, visual_only_count=len(visual), body_parents=parents, body_poses=body_poses, explicit_excludes=sorted(excludes), explicit_pairs=[dict(names=k, condim=v) for k,v in sorted(explicit.items())], issues=issues, pair_counts=dict(Counter(p['policy'] for p in pairs)), sensor_filter_gaps=[p for p in pairs if p['policy'] == 'check_sensor_clearance' and not p['native_filter_eligible']], pairs=pairs)


def pose_signature(node):
    # Current converter uses pos/quaternion only. Reject alternate conventions instead of ignoring them.
    if any(k in node.attrib for k in ('euler', 'axisangle', 'xyaxes', 'zaxis', 'fromto')):
        raise ValueError('Unsupported geom/frame pose convention')
    return (numbers(node.get('pos', '0 0 0')), numbers(node.get('quat', '1 0 0 0')))


def audit(urdf, physics, visual):
    source = urdf_inventory(urdf)
    p, v = mjcf_inventory(physics, source), mjcf_inventory(visual, source)
    def indexed(report):
        return {g['id']: g for g in report['geometries']}
    a, b = indexed(p), indexed(v)
    differences = sorted(k for k in a.keys() | b.keys() if a.get(k) != b.get(k))
    body_geometry_equal = p['body_parents'] == v['body_parents'] and p['body_poses'] == v['body_poses']
    policy_equal = p['pairs'] == v['pairs'] and p['explicit_excludes'] == v['explicit_excludes'] and p['explicit_pairs'] == v['explicit_pairs']
    passed = not differences and body_geometry_equal and policy_equal and not any(value for report in (p,v) for value in report['issues'].values())
    return dict(urdf=str(urdf), urdf_collision_count=len(source), urdf_geometries=source, physics=p, visual=v, geometry_differences=differences, body_geometry_equal=body_geometry_equal, pair_policy_equal=policy_equal, inventory_passed=passed, planning_safety_validated=False, note='Static source audit only. Native eligibility is a filter approximation, not a contact/distance test. Review all mechanical/fixed pairs before excluding any; no distances or trajectory clearance established.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('urdf', 'physics', 'visual', 'output'):
        parser.add_argument(f'--{arg}', type=Path, required=True)
    args = parser.parse_args()
    report = audit(args.urdf, args.physics, args.visual)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(f"URDF collision geometries: {report['urdf_collision_count']}")
    for name in ('physics', 'visual'):
        r = report[name]
        print(f"{name}: mapped={len(r['geometries'])}, visual-only={r['visual_only_count']}, sensor filter gaps={len(r['sensor_filter_gaps'])}")
        print(f"  Pair policies: {r['pair_counts']}")
        print(f"  Issues: {r['issues']}")
        for p in r['sensor_filter_gaps']:
            print(f"  GAP: {p['geom_a']} <-> {p['geom_b']}: {', '.join(p['native_filter_reasons'])}")
    print(f"Geometry differences: {report['geometry_differences']}; body geometry equal: {report['body_geometry_equal']}; pair policy equal: {report['pair_policy_equal']}")
    print(f"Inventory: {'PASS' if report['inventory_passed'] else 'FAIL'}; planning safety NOT validated")
    print(f'Report: {args.output}')
    return 0 if report['inventory_passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""Generate a two-tone visual approximation from the installed RealSense D435 CAD mesh.

Run from the robot repository root in a sourced ROS 2 environment.
Dry run by default; --apply writes assets and updates the local camera wrapper.
No collision geometry, camera frames, or inertia is changed.
"""
import argparse
import copy
import re
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

PACKAGE = 'ridgeback_ur5_description'
def xacro_namespace(root):
    for child in root.iter():
        if isinstance(child.tag, str) and child.tag.startswith('{') and child.tag.rsplit('}', 1)[-1] in ('macro', 'include'):
            return child.tag.split('}', 1)[0] + '}'
    raise ValueError('Xacro namespace not found')


def load_mesh(source, directory):
    # Match the repository's existing DAE conversion convention: retain raw
    # URDF mesh coordinates rather than automatically rotating the up axis.
    dae = directory / 'd435.dae'
    dae.write_bytes(re.sub(rb'<up_axis>\s*[XYZ]_UP\s*</up_axis>', b'<up_axis>Y_UP</up_axis>', source.read_bytes()))
    obj = directory / 'd435.obj'
    subprocess.run(['assimp', 'export', str(dae), str(obj), '-ptv', '-tri'], check=True)
    scene = trimesh.load_scene(obj, process=False)
    parts = []
    for node in scene.graph.nodes_geometry:
        transform, name = scene.graph[node]
        part = scene.geometry[name].copy()
        if isinstance(part, trimesh.Trimesh) and len(part.faces):
            part.apply_transform(transform)
            parts.append(part)
    if not parts:
        raise ValueError('No triangle mesh recovered from D435 CAD asset')
    return trimesh.util.concatenate(parts)


def split_mesh(mesh, front_depth, rim):
    bounds = mesh.bounds
    extent = mesh.extents
    print('Mesh bounds (m):', bounds.tolist())
    print('Mesh dimensions (m):', extent.tolist())
    # In the supplied upstream Xacro the rotation Rz(pi/2)Rx(pi/2)
    # maps mesh +Z to camera +X (viewing direction), X to camera Y,
    # and Y to camera Z. Fail closed if the asset has a different convention.
    if not np.all(np.abs(extent - [0.090, 0.025, 0.02505]) < [0.008, 0.006, 0.008]):
        raise ValueError('Unexpected mesh size/axes. Do not apply; inspect CAD coordinates.')
    if abs(bounds[1, 2]) > 0.008 or bounds[0, 2] >= -0.010:
        raise ValueError('Expected front near mesh Z=0 and housing extending in -Z; inspect CAD coordinates.')
    c = mesh.triangles_center
    front = ((c[:, 2] >= bounds[1, 2] - front_depth)
             & (c[:, 0] >= bounds[0, 0] + rim) & (c[:, 0] <= bounds[1, 0] - rim)
             & (c[:, 1] >= bounds[0, 1] + rim) & (c[:, 1] <= bounds[1, 1] - rim))
    if not front.any() or front.all():
        raise ValueError('Front material selection empty or covers entire mesh')
    parts = {}
    for name, mask in [('housing', ~front), ('front', front)]:
        part = trimesh.Trimesh(vertices=mesh.vertices.copy(), faces=mesh.faces[mask].copy(), process=False)
        part.remove_unreferenced_vertices()
        if np.linalg.matrix_rank(part.vertices - part.vertices.mean(axis=0), tol=1e-7) < 3:
            raise ValueError(f'{name} selection is planar; adjust front depth or inspect mesh before MuJoCo import')
        parts[name] = part
        print(f'{name}: {len(part.faces)} triangles, bounds={part.bounds.tolist()}')
    assert sum(len(p.faces) for p in parts.values()) == len(mesh.faces)
    return parts


def xml_text(root, source):
    ET.register_namespace('xacro', xacro_namespace(root)[1:-1])
    ET.indent(root, space='  ')
    # Preserve leading copyright and license comments outside the root.
    prefix = source.read_text().split('<robot', 1)[0]
    return prefix + ET.tostring(root, encoding='unicode') + '\n'


def parse_xml(path):
    return ET.parse(path, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))).getroot()


def local_macros(share):
    # Retain the upstream copyright/license comments and the original physical
    # model; only replace the visual mesh branch of sensor_d435.
    d435_path = share / 'urdf/_d435.urdf.xacro'
    d435 = parse_xml(d435_path)
    X = xacro_namespace(d435)
    macro = d435.find(f"{X}macro[@name='sensor_d435']")
    if macro is None:
        raise ValueError('Unsupported upstream sensor_d435 macro')
    link = macro.find("link[@name='${name}_link']")
    original = link.find('visual') if link is not None else None
    branch = original.find(f"{X}if[@value='${{use_mesh}}']") if original is not None else None
    if branch is None or branch.find('origin') is None or branch.find('geometry/mesh') is None:
        raise ValueError('Unsupported upstream D435 visual structure')
    uri = branch.find('geometry/mesh').get('filename')
    if uri != 'package://realsense2_description/meshes/d435.dae':
        raise ValueError(f'Unexpected upstream mesh: {uri}')
    # Preserve the exact original visual origin for both subsets.
    origin = copy.deepcopy(branch.find('origin'))
    prefix = f'file://$(find {PACKAGE})/meshes/sensors/d435/'
    branch.find('geometry/mesh').set('filename', prefix + 'd435_housing.stl')
    material = ET.SubElement(branch, 'material', name='${name}_housing_silver')
    ET.SubElement(material, 'color', rgba='0.46 0.48 0.50 1')
    extra = ET.Element(f'{X}if', value='${use_mesh}')
    visual = ET.SubElement(extra, 'visual', name='${name}_front_visual')
    visual.append(origin)
    ET.SubElement(ET.SubElement(visual, 'geometry'), 'mesh', filename=prefix + 'd435_front.stl')
    material = ET.SubElement(visual, 'material', name='${name}_front_dark')
    ET.SubElement(material, 'color', rgba='0.055 0.065 0.075 1')
    link.insert(list(link).index(original) + 1, extra)

    d435i_path = share / 'urdf/_d435i.urdf.xacro'
    d435i = parse_xml(d435i_path)
    X = xacro_namespace(d435i)
    includes = [n for n in d435i.iter(f'{X}include') if n.get('filename', '').endswith('/_d435.urdf.xacro')]
    if len(includes) != 1:
        raise ValueError('Expected exactly one upstream D435 include in D435i macro')
    includes[0].set('filename', f'$(find {PACKAGE})/urdf/sensors/_d435_visual.urdf.xacro')
    return xml_text(d435, d435_path), xml_text(d435i, d435i_path)


def replace_once_or_already(text, old, new):
    if new in text and old not in text:
        return text
    if text.count(old) != 1:
        raise ValueError(f'Expected exactly one source match: {old!r}')
    return text.replace(old, new, 1)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo', type=Path, default=Path.cwd())
    parser.add_argument('--rs-share', type=Path)
    parser.add_argument('--front-depth-mm', type=float, default=2.5)
    parser.add_argument('--rim-mm', type=float, default=1.5)
    parser.add_argument('--apply', action='store_true')
    args = parser.parse_args()
    if not (0 < args.front_depth_mm < 12 and 0 <= args.rim_mm < 8):
        parser.error('Choose 0 < front-depth-mm < 12 and 0 <= rim-mm < 8')
    repo = args.repo.resolve()
    share = args.rs_share or Path(subprocess.check_output(['ros2', 'pkg', 'prefix', '--share', 'realsense2_description'], text=True).strip())
    pkg = repo / PACKAGE
    sensors = pkg / 'urdf/sensors'
    wrapper = sensors / 'd435i.xacro'
    cmake = pkg / 'CMakeLists.txt'
    wrapper_text = replace_once_or_already(wrapper.read_text(), '$(find realsense2_description)/urdf/_d435i.urdf.xacro', f'$(find {PACKAGE})/urdf/sensors/_d435i_visual.urdf.xacro')
    cmake_text = cmake.read_text()
    if not re.search(r'DIRECTORY\s+urdf\s+scripts\s+meshes\b', cmake_text):
        cmake_text, count = re.subn(r'DIRECTORY\s+urdf\s+scripts\b', 'DIRECTORY urdf scripts meshes', cmake_text)
        if count != 1:
            raise ValueError('Expected the existing CMake install(DIRECTORY urdf scripts ...) rule')
    d435_text, d435i_text = local_macros(share)
    ET.fromstring(wrapper_text)
    if not shutil.which('assimp'):
        raise RuntimeError('Install assimp-utils before running')
    source = share / 'meshes/d435.dae'
    with tempfile.TemporaryDirectory() as tmp:
        mesh = load_mesh(source, Path(tmp))
        parts = split_mesh(mesh, args.front_depth_mm / 1000, args.rim_mm / 1000)
        assets = pkg / 'meshes/sensors/d435'
        print('Will update:', wrapper, cmake, sep='\n  ')
        print('Will generate two STL assets in', assets)
        print('Will generate local visual-only variants of upstream Xacros in', sensors)
        if not args.apply:
            print('Dry run passed. No files modified. Repeat with --apply to write changes.')
            return
        assets.mkdir(parents=True, exist_ok=True)
        for name, part in parts.items():
            part.export(assets / f'd435_{name}.stl')
        (sensors / '_d435_visual.urdf.xacro').write_text(d435_text)
        (sensors / '_d435i_visual.urdf.xacro').write_text(d435i_text)
        (assets / 'README.md').write_text(
            '# D435 visual assets\n\nDerived from the installed RealSense ROS D435 CAD mesh. '
            'The two STL meshes partition the original triangles using an approximate front-region mask; '
            'no new physical geometry is added. See upstream RealSense ROS licensing and the retained Xacro headers.\n'
            'Source: https://github.com/realsenseai/realsense-ros/tree/ros2-master/realsense2_description\n'
            f'Front depth: {args.front_depth_mm} mm; rim: {args.rim_mm} mm.\n')
        wrapper.write_text(wrapper_text)
        cmake.write_text(cmake_text)
        print('Applied. Rebuild ridgeback_ur5_description and validate the expanded URDF and camera streams.')


if __name__ == '__main__':
    main()

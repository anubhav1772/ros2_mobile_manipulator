"""Derive actuated MJCFs without modifying validated assets or duplicating meshes."""
import argparse
import os
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from .kinematics import WHEEL_NAMES


def generate(source, output, torque_limit=20.):
    source, output = Path(source).resolve(), Path(output).resolve()
    if source == output or source.parent == output.parent:
        raise ValueError('Use a separate derivative asset directory')
    if not np.isfinite(torque_limit) or torque_limit <= 0:
        raise ValueError('Torque limit must be positive')
    tree = ET.parse(source)
    root = tree.getroot()
    compiler = root.find('compiler')
    if compiler is None or any(k in compiler.attrib for k in ('meshdir', 'texturedir', 'assetdir')):
        raise ValueError('Expected current converter output with relative asset files and no assetdir')
    if root.findall('.//include'):
        raise ValueError('Expected standalone MJCF, not XML includes')
    for asset in root.findall('asset/*'):
        if 'file' in asset.attrib:
            path = (source.parent / asset.get('file')).resolve()
            if not path.is_file():
                raise FileNotFoundError(path)
            asset.set('file', Path(os.path.relpath(path, output.parent)).as_posix())
    actuator, contact = root.find('actuator'), root.find('contact')
    if actuator is None or len(actuator) != 7:
        raise ValueError('Expected seven original actuators')
    if contact is None:
        contact = ET.SubElement(root, 'contact')
    if root.find("worldbody/geom[@name='floor']") is None:
        raise ValueError('Missing floor')
    for name in WHEEL_NAMES:
        body = root.find(f".//body[@name='{name}_link']")
        if body is None:
            raise ValueError(f'Missing wheel body: {name}')
        joint = body.find(f"joint[@name='{name}']")
        if joint is None or not np.allclose(np.fromstring(joint.get('axis', '0 0 1'), sep=' '), [0, 1, 0]):
            raise ValueError(f'Unexpected wheel axis: {name}')
        geoms = [g for g in body.findall('geom') if g.get('type') == 'cylinder']
        if len(geoms) != 1 or not np.isclose(float(geoms[0].get('size').split()[0]), 0.0759):
            raise ValueError(f'Unexpected wheel collision geometry: {name}')
        geom = geoms[0]
        geom.set('name', f'{name}_collision')
        # Keep native normal support, replace tangential wheel-floor friction only.
        ET.SubElement(contact, 'pair', name=f'{name}_floor_pair', geom1='floor', geom2=geom.get('name'), condim='1')
        ET.SubElement(actuator, 'motor', name=f'{name}_motor', joint=name, gear='1', ctrllimited='true', ctrlrange=f'{-torque_limit} {torque_limit}', forcelimited='true', forcerange=f'{-torque_limit} {torque_limit}')
    root.set('model', 'ridgeback_ur5_actuated')
    output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree, space='  ')
    tree.write(output, encoding='utf-8', xml_declaration=True)
    return output


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--torque-limit', type=float, default=20.)
    args = p.parse_args()
    output = generate(args.source, args.output, args.torque_limit)
    import mujoco
    source = mujoco.MjModel.from_xml_path(str(args.source.resolve()))
    model = mujoco.MjModel.from_xml_path(str(output))
    if (model.nq, model.nv, model.nu, model.neq, model.ncam) != (source.nq, source.nv, 11, source.neq, source.ncam):
        raise ValueError('Derivative dimensions mismatch')
    if not np.isclose(model.body_mass.sum(), source.body_mass.sum(), atol=1e-8, rtol=0):
        raise ValueError('Derivative mass mismatch')
    print(f'Generated {output}\nnq={model.nq}, nv={model.nv}, nu={model.nu}, neq={model.neq}, ncam={model.ncam}')
    print(f'Mass: {model.body_mass.sum():.9f} kg; mass preservation PASSED')
    print('IMPORTANT: use the custom traction runtime; wheel-floor contacts alone are frictionless.')


if __name__ == '__main__':
    main()

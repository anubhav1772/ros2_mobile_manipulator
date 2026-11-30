"""Check expanded camera geometry, nominal optical frames and sensor poses."""
import argparse
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from camera_frames import CAMERA_NAMES, fixed_transform, origin_transform


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path)
    parser.add_argument('--gazebo', action='store_true', help='Require RGB-D sensors')
    args = parser.parse_args()
    root = ET.parse(args.urdf).getroot()
    links = {link.get('name'): link for link in root.findall('link')}
    for name in CAMERA_NAMES:
        body = name + '_link'
        optical = name + '_optical_frame'
        color = name + '_color_optical_frame'
        for suffix in ('_mount_link', '_bottom_screw_frame', '_link', '_color_frame', '_color_optical_frame', '_depth_optical_frame', '_optical_frame'):
            if name + suffix not in links:
                raise ValueError(f'Missing link: {name + suffix}')
        meshes = [m.get('filename') for m in links[body].findall('visual/geometry/mesh')]
        if not meshes or not any('d435' in m.lower() for m in meshes):
            raise ValueError(f'{body}: expected D435 mesh, got {meshes}')
        _, alias = fixed_transform(root, optical, {color})
        np.testing.assert_allclose(alias, np.eye(4), atol=1e-8)
        _, T = fixed_transform(root, optical, {body})
        # Gazebo local camera convention: X forward, Y left, Z up.
        R_opt = origin_transform(ET.Element('origin', rpy=f'{-np.pi/2} 0 {-np.pi/2}'))
        if args.gazebo:
            sensor = root.find(f"gazebo[@reference='{body}']/sensor[@name='{name}']")
            if sensor is None or sensor.get('type') != 'rgbd_camera':
                raise ValueError(f'{name}: missing Gazebo RGB-D sensor')
            pose = np.fromstring(sensor.findtext('pose'), sep=' ')
            if pose.shape != (6,):
                raise ValueError(f'{name}: invalid pose')
            S = origin_transform(ET.Element('origin', xyz=' '.join(map(str,pose[:3])), rpy=' '.join(map(str,pose[3:]))))
            np.testing.assert_allclose(T, S @ R_opt, atol=1e-8, err_msg=f'{name}: Gazebo pose does not match optical frame')
            if sensor.findtext('ignition_frame_id') != optical:
                raise ValueError(f'{name}: unexpected sensor frame ID')
        print(f'{name}: mesh={meshes}, camera-to-optical translation={T[:3,3].tolist()}')
    print('Camera description checks PASSED (not a rendering or collision test).')


if __name__ == '__main__':
    main()

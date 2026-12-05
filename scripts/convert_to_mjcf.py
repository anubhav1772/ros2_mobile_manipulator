import argparse
import copy
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

from pathlib import Path

import mujoco
import numpy as np
import trimesh

from camera_frames import add_mjcf_cameras, fixed_transform, CAMERA_NAMES
import re

ACTUATED_JOINTS = {
    "ur_arm_shoulder_pan_joint": "shoulder_pan_motor",
    "ur_arm_shoulder_lift_joint": "shoulder_lift_motor",
    "ur_arm_elbow_joint": "elbow_motor",
    "ur_arm_wrist_1_joint": "wrist_1_motor",
    "ur_arm_wrist_2_joint": "wrist_2_motor",
    "ur_arm_wrist_3_joint": "wrist_3_motor",
    "robotiq_85_left_knuckle_joint": "gripper_motor",
}

COLLISION_EXCLUSIONS = (
    ("base_link", "front_left_wheel_link"),
    ("base_link", "front_right_wheel_link"),
    ("robotiq_85_left_finger_tip_link", "robotiq_85_left_inner_knuckle_link"),
    ("robotiq_85_right_finger_tip_link", "robotiq_85_right_inner_knuckle_link"),
)


def merge_base_links(root):

    base = root.find("link[@name='base_link']")
    chassis = root.find("link[@name='chassis_link']")
    joint = root.find("joint[@name='base_link_joint']")

    if any(element is None for element in (base, chassis, joint)):
        raise ValueError("Expected Ridgeback base structure not found")

    # This operation is valid because the fixed transform is identity.
    origin = joint.find("origin")

    xyz = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ")
    rpy = np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")

    if not (np.allclose(xyz, 0) and np.allclose(rpy, 0)):
        raise ValueError("Base and chassis frames are not identical")

    # Transfer chassis geometry and inertia to base_link.
    for element in list(chassis):
        base.append(element)

    # Update joints previously attached to chassis_link.
    for child_joint in root.findall("joint"):
        parent = child_joint.find("parent")

        if parent.get("link") == "chassis_link":
            parent.set("link", "base_link")

    root.remove(chassis)
    root.remove(joint)


def add_floating_base(root):

    ET.SubElement(root, "link", name="world")

    joint = ET.SubElement(root, "joint", name="root_joint", type="floating")

    ET.SubElement(joint, "parent", link="world")
    ET.SubElement(joint, "child", link="base_link")
    ET.SubElement(joint, "origin", xyz="0 0 0.0259", rpy="0 0 0")


def remove_visuals(root):

    count = 0

    for link in root.findall("link"):
        for visual in link.findall("visual"):
            link.remove(visual)
            count += 1

    print(f"Removed {count} visual elements")


def extract_mimic_joints(root):

    constraints = []

    for joint in root.findall("joint"):
        mimic = joint.find("mimic")

        if mimic is None:
            continue

        constraints.append({
            "joint": joint.get("name"),
            "parent": mimic.get("joint"),
            "multiplier": float(mimic.get("multiplier", "1")),
            "offset": float(mimic.get("offset", "0")),
        })

        joint.remove(mimic)

    return constraints


def add_scene_lighting(root):

    visual = root.find("visual")

    if visual is None:
        visual = ET.SubElement(root, "visual")

    headlight = visual.find("headlight")

    if headlight is None:
        headlight = ET.SubElement(visual, "headlight")

    headlight.set("ambient", "0.5 0.5 0.5")
    headlight.set("diffuse", "0.7 0.7 0.7")
    headlight.set("specular", "0.3 0.3 0.3")

    global_settings = visual.find("global")

    if global_settings is None:
        global_settings = ET.SubElement(visual, "global")

    global_settings.set("azimuth", "135")
    global_settings.set("elevation", "-20")


def add_mujoco_compiler(root, include_visuals=False):

    extension = ET.SubElement(root, "mujoco")

    ET.SubElement(
        extension,
        "compiler",
        discardvisual="false" if include_visuals else "true",
        strippath="false",
        fusestatic="true",
        inertiafromgeom="false",
    )


def add_mimic_constraints(root, constraints):

    equality = root.find("equality")

    if equality is None:
        equality = ET.SubElement(root, "equality")

    for constraint in constraints:

        offset = constraint["offset"]
        multiplier = constraint["multiplier"]

        ET.SubElement(
            equality,
            "joint",
            name=f"mimic_{constraint['joint']}",
            joint1=constraint["joint"],
            joint2=constraint["parent"],
            polycoef=f"{offset} {multiplier} 0 0 0",
            solref="0.005 1.0",
        )

def convert_dae_meshes(root, asset_dir):

    asset_dir = Path(asset_dir).resolve()

    if shutil.which("assimp") is None:
        raise RuntimeError("Assimp is not installed")

    converted_meshes = {}

    for mesh in root.iter("mesh"):

        relative_path = Path(mesh.get("filename"))

        if relative_path.suffix.lower() != ".dae":
            continue

        dae_file = asset_dir / relative_path

        if not dae_file.is_file():
            raise FileNotFoundError(dae_file)

        # Use a new filename to avoid reusing incorrectly rotated OBJ files.
        obj_file = dae_file.with_name(f"{dae_file.stem}_urdf_visual.obj")

        if dae_file not in converted_meshes:

            print(f"Converting: {dae_file.name} -> {obj_file.name}")

            dae_content = dae_file.read_bytes()

            axis_pattern = rb"<up_axis>\s*([XYZ]_UP)\s*</up_axis>"
            axis_match = re.search(axis_pattern, dae_content)

            if axis_match is not None:
                original_axis = axis_match.group(1).decode()

                print(f"  Up-axis: {original_axis} -> Y_UP")

                corrected_content = re.sub(axis_pattern, b"<up_axis>Y_UP</up_axis>", dae_content)
            else:
                print(f"  WARNING: No explicit up-axis found in {dae_file.name}")
                corrected_content = dae_content

            # Keep the temporary DAE beside the original mesh so that
            # relative material and texture paths remain valid.
            with tempfile.NamedTemporaryFile(
                suffix=".dae",
                dir=dae_file.parent,
                delete=False,
            ) as temporary:
                temporary.write(corrected_content)
                temporary_path = Path(temporary.name)

            try:
                subprocess.run(
                    ["assimp", "export", str(temporary_path), str(obj_file), "-ptv", "-tri"],
                    check=True,
                )

            finally:
                temporary_path.unlink(missing_ok=True)

            if not obj_file.is_file() or obj_file.stat().st_size == 0:
                raise RuntimeError(f"Mesh conversion failed: {dae_file}")

            converted_meshes[dae_file] = obj_file

        mesh.set("filename", obj_file.relative_to(asset_dir).as_posix())

    print(f"Processed {len(converted_meshes)} unique DAE meshes")

    return converted_meshes

def extract_actuator_specs(root):

    actuator_specs = []

    for joint_name, actuator_name in ACTUATED_JOINTS.items():

        joint = root.find(f"joint[@name='{joint_name}']")

        if joint is None:
            raise ValueError(f"Actuated joint not found: {joint_name}")

        if joint.find("mimic") is not None:
            raise ValueError(f"Cannot independently actuate mimic joint: {joint_name}")

        limit = joint.find("limit")

        if limit is None or limit.get("effort") is None:
            raise ValueError(f"Missing effort limit: {joint_name}")

        effort = float(limit.get("effort"))
        velocity = float(limit.get("velocity", "0"))

        if not np.isfinite(effort) or effort <= 0:
            raise ValueError(f"Invalid effort limit for {joint_name}: {effort}")

        actuator_specs.append({
            "name": actuator_name,
            "joint": joint_name,
            "effort": effort,
            "velocity": velocity,
        })

    return actuator_specs


def add_motor_actuators(root, actuator_specs):

    actuator = root.find("actuator")

    if actuator is None:
        actuator = ET.SubElement(root, "actuator")

    for spec in actuator_specs:

        name = spec["name"]
        joint_name = spec["joint"]
        effort = spec["effort"]

        joint = root.find(f".//worldbody//joint[@name='{joint_name}']")

        if joint is None:
            raise ValueError(f"Actuator target joint missing in MJCF: {joint_name}")

        if actuator.find(f"*[@name='{name}']") is not None:
            raise ValueError(f"Duplicate actuator: {name}")

        torque_range = f"{-effort} {effort}"

        ET.SubElement(
            actuator,
            "motor",
            name=name,
            joint=joint_name,
            gear="1",
            ctrllimited="true",
            ctrlrange=torque_range,
            forcelimited="true",
            forcerange=torque_range,
        )

        print(f"Added actuator: {name} -> {joint_name}, torque limit: {effort} Nm")

    print(f"Added {len(actuator_specs)} motor actuators")


def add_collision_exclusions(root):

    contact = root.find("contact")

    if contact is None:
        contact = ET.SubElement(root, "contact")

    body_names = {body.get("name") for body in root.iter("body")}

    existing_pairs = {
        frozenset((element.get("body1"), element.get("body2")))
        for element in contact.findall("exclude")
    }

    count = 0

    for body1, body2 in COLLISION_EXCLUSIONS:

        if body1 not in body_names:
            raise ValueError(f"Collision exclusion body not found: {body1}")

        if body2 not in body_names:
            raise ValueError(f"Collision exclusion body not found: {body2}")

        pair = frozenset((body1, body2))

        if pair in existing_pairs:
            continue

        ET.SubElement(contact, "exclude", name=f"exclude_{body1}_{body2}", body1=body1, body2=body2)

        existing_pairs.add(pair)
        count += 1

        print(f"Excluded collision: {body1} <-> {body2}")

    print(f"Added {count} collision exclusions")

def convert_camera_visual_meshes(root, asset_dir):
    """Convert high-resolution D435 visual STL meshes to OBJ."""

    asset_dir = Path(asset_dir).resolve()
    converted = {}

    for link in root.findall("link"):
        link_name = link.get("name")

        for index, visual in enumerate(link.findall("visual")):
            mesh_element = visual.find("geometry/mesh")

            if mesh_element is None:
                continue

            mesh_path = asset_dir / mesh_element.get("filename")

            if mesh_path.name not in ("d435_housing.stl", "d435_front.stl"):
                continue

            if mesh_path not in converted:
                mesh = trimesh.load(mesh_path, force="mesh")

                if not isinstance(mesh, trimesh.Trimesh) or len(mesh.faces) == 0:
                    raise ValueError(f"Invalid camera mesh: {mesh_path}")

                obj_path = mesh_path.with_suffix(".obj")

                mesh.export(obj_path, file_type="obj", include_color=False, include_texture=False)

                converted[mesh_path] = obj_path

                print(f"Converted: {mesh_path.name} -> {obj_path.name}")
                print(f"  Vertices: {len(mesh.vertices)}")
                print(f"  Faces: {len(mesh.faces)}")

            mesh_element.set("filename", converted[mesh_path].relative_to(asset_dir).as_posix())

            # Prevent duplicate MuJoCo geometry names.
            visual.set("name", f"{link_name}_camera_visual_{index}")

    print(f"Converted {len(converted)} unique camera visual meshes")


def add_mjcf_lidar_site(urdf_root, mjcf_root):
    """Restore the LiDAR scanning frame after fixed-link fusion."""

    name = "front_lidar"
    frame = f"{name}_link"

    if urdf_root.find(f"link[@name='{frame}']") is None:
        return

    bodies = {
        body.get("name"): body
        for body in mjcf_root.findall(".//worldbody//body")
        if body.get("name")
    }

    parent, T = fixed_transform(urdf_root, frame, bodies)

    R = T[:3, :3]
    fmt = lambda values: " ".join(f"{value:.12g}" for value in values)

    ET.SubElement(
        bodies[parent],
        "site",
        name=name,
        type="sphere",
        size="0.005",
        pos=fmt(T[:3, 3]),
        xyaxes=fmt(np.r_[R[:, 0], R[:, 1]]),
        rgba="0 0 0 0",
    )

    print(f"Added LiDAR scanning site {name} on {parent}")


def convert_urdf(input_file, include_visuals=False):

    input_file = Path(input_file).resolve()
    output_name = "ridgeback_ur5.xml" if include_visuals else "ridgeback_ur5_physics.xml"
    output_file = input_file.parent / output_name

    tree = ET.parse(input_file)
    root = tree.getroot()

    # Extract actuator specifications before modifying the URDF.
    actuator_specs = extract_actuator_specs(root)

    original_mass = sum(float(mass.get("value")) for mass in root.findall("link/inertial/mass"))

    print(f"Original robot mass: {original_mass:.6f} kg")
    print(f"Include visual geometries: {include_visuals}")

    # Prepare a MuJoCo-compatible URDF.
    merge_base_links(root)
    add_floating_base(root)

    # Prepare visual geometries.
    if include_visuals:
        convert_dae_meshes(root, input_file.parent)
        split_visual_meshes_by_material(root, input_file.parent)
        convert_camera_visual_meshes(root, input_file.parent)
    else:
        remove_visuals(root)

    # Extract gripper mimic relationships.
    mimic_constraints = extract_mimic_joints(root)

    # Configure the MuJoCo URDF importer.
    add_mujoco_compiler(root, include_visuals)

    print(f"Extracted {len(mimic_constraints)} mimic constraints")

    # Keep the temporary URDF beside its relative mesh directory.
    with tempfile.NamedTemporaryFile(suffix=".urdf", dir=input_file.parent, delete=False) as temporary:
        temporary_path = Path(temporary.name)

    try:
        tree.write(temporary_path, encoding="utf-8", xml_declaration=True)

        model = mujoco.MjModel.from_xml_path(str(temporary_path))

        mujoco.mj_saveLastXML(str(output_file), model)

    finally:
        temporary_path.unlink(missing_ok=True)

    # Restore mimic relationships using native MJCF constraints.
    mjcf_tree = ET.parse(output_file)
    mjcf_root = mjcf_tree.getroot()

    # Restore gripper mimic relationships.
    add_mimic_constraints(mjcf_root, mimic_constraints)

    # Add torque-controlled actuators.
    add_motor_actuators(mjcf_root, actuator_specs)

    # Exclude unintended internal collisions.
    add_collision_exclusions(mjcf_root)

    # Restore sensor frames after URDF fixed-link fusion.
    add_mjcf_cameras(root, mjcf_root)
    add_mjcf_lidar_site(root, mjcf_root)

    # Improve scene illumination.
    add_scene_lighting(mjcf_root)

    # Add a ground plane.
    worldbody = mjcf_root.find("worldbody")

    ET.SubElement(
        worldbody,
        "geom",
        name="floor",
        type="plane",
        size="5 5 0.1",
        rgba="0.8 0.8 0.8 1",
        group="2",
    )

    ET.indent(mjcf_tree, space="  ")
    mjcf_tree.write(output_file, encoding="utf-8", xml_declaration=True)

    # Reload the generated MJCF for validation.
    model = mujoco.MjModel.from_xml_path(str(output_file))

    # Validate the number of actuators.
    if model.nu != len(actuator_specs):
        raise ValueError(f"Expected {len(actuator_specs)} actuators, found {model.nu}")

    print("Actuator validation: PASSED")

    expected_cameras = {name for name in CAMERA_NAMES if root.find(f"link[@name='{name}_optical_frame']") is not None}
    actual_cameras = {model.camera(i).name for i in range(model.ncam)}
    if actual_cameras != expected_cameras:
        raise ValueError(f"Camera validation failed: {actual_cameras} != {expected_cameras}")
    print(f"Camera validation: PASSED ({model.ncam} cameras)")

    expected_lidar = root.find("link[@name='front_lidar_link']") is not None
    lidar_site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "front_lidar")
    if expected_lidar != (lidar_site_id >= 0):
        raise ValueError("LiDAR scanning site validation failed")
    if expected_lidar:
        print("LiDAR scanning site validation: PASSED")

    converted_mass = float(np.sum(model.body_mass))

    print("\nConversion completed")
    print(f"MJCF: {output_file}")
    print(f"Bodies: {model.nbody}")
    print(f"Joints: {model.njnt}")
    print(f"Geometries: {model.ngeom}")
    print(f"Meshes: {model.nmesh}")
    print(f"Materials: {model.nmat}")
    print(f"Generalized positions: {model.nq}")
    print(f"Generalized velocities: {model.nv}")
    print(f"Equality constraints: {model.neq}")
    print(f"Actuators: {model.nu}")
    print(f"Converted robot mass: {converted_mass:.6f} kg")

    if not np.isclose(original_mass, converted_mass, atol=1e-4, rtol=0):
        raise ValueError("Robot mass changed during conversion")

    print("Mass preservation: PASSED")

def split_visual_meshes_by_material(root, asset_dir):

    asset_dir = Path(asset_dir).resolve()

    total_parts = 0

    for link in root.findall("link"):

        link_name = link.get("name")

        for visual_index, visual in enumerate(link.findall("visual")):

            mesh_element = visual.find("geometry/mesh")

            if mesh_element is None:
                continue

            mesh_path = asset_dir / mesh_element.get("filename")

            if mesh_path.suffix.lower() != ".obj":
                continue

            scene = trimesh.load_scene(
                mesh_path,
                process=False,
                group_material=True,
            )

            visual_parts = []

            for index, node_name in enumerate(scene.graph.nodes_geometry):

                transform, geometry_name = scene.graph[node_name]

                geometry = scene.geometry[geometry_name].copy()

                if not isinstance(geometry, trimesh.Trimesh):
                    continue

                if len(geometry.faces) == 0:
                    continue

                geometry.apply_transform(transform)

                material = getattr(geometry.visual, "material", None)

                if material is not None and hasattr(material, "diffuse"):
                    rgba = np.asarray(material.diffuse, dtype=float) / 255.0
                else:
                    rgba = np.array([0.5, 0.5, 0.5, 1.0])

                if len(rgba) == 3:
                    rgba = np.append(rgba, 1.0)

                material_name = getattr(material, "name", "default")

                print(f"{link_name}: {material_name} -> {np.round(rgba, 4)}")

                # Unique filenames prevent MuJoCo mesh-name conflicts.
                part_name = f"{link_name}_visual_{visual_index}_{index}"
                part_path = mesh_path.parent / f"{part_name}.obj"

                geometry.export(
                    part_path,
                    file_type="obj",
                    include_color=False,
                    include_texture=False,
                )

                # Preserve the original visual origin and mesh scale.
                new_visual = copy.deepcopy(visual)

                new_visual.set("name", part_name)

                new_mesh = new_visual.find("geometry/mesh")

                new_mesh.set(
                    "filename",
                    part_path.relative_to(asset_dir).as_posix(),
                )

                old_material = new_visual.find("material")

                if old_material is not None:
                    new_visual.remove(old_material)

                new_material = ET.SubElement(
                    new_visual, "material", name=f"{part_name}_material"
                )

                ET.SubElement(
                    new_material,
                    "color",
                    rgba=" ".join(f"{value:.6f}" for value in rgba),
                )

                visual_parts.append(new_visual)
                total_parts += 1

            if not visual_parts:
                raise RuntimeError(f"No visual mesh parts extracted from {mesh_path}")

            # Replace the original visual with its coloured components.
            link.remove(visual)

            for part in visual_parts:
                link.append(part)

    print(f"Generated {total_parts} coloured visual mesh parts")


if __name__ == "__main__":

    parser = argparse.ArgumentParser()
    parser.add_argument("--input", required=True)
    parser.add_argument("--visuals", action="store_true", help="Include coloured visual geometries")

    args = parser.parse_args()

    convert_urdf(args.input, include_visuals=args.visuals)

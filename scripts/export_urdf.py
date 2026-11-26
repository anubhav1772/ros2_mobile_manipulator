import argparse
import shutil
import subprocess
import xml.etree.ElementTree as ET

from pathlib import Path
from urllib.parse import urlparse, unquote


def get_package_share(package):
    result = subprocess.check_output(
        ["ros2", "pkg", "prefix", "--share", package],
        text=True,
    )
    return Path(result.strip())


def resolve_mesh(filename):
    uri = urlparse(filename)

    if uri.scheme == "package":
        package = uri.netloc
        share = get_package_share(package)
        relative = Path(unquote(uri.path.lstrip("/")))
        return package, share, relative

    if uri.scheme == "file":
        path = Path(unquote(uri.path))
        parts = path.parts

        if "share" not in parts:
            raise ValueError(f"Cannot identify ROS package: {filename}")

        idx = parts.index("share")
        package = parts[idx + 1]
        share = Path(*parts[:idx + 2])
        relative = path.relative_to(share)

        return package, share, relative

    raise ValueError(f"Unsupported mesh path: {filename}")


def export_urdf(input_file, output_dir):
    input_file = Path(input_file)
    output_dir = Path(output_dir)

    output_dir.mkdir(parents=True, exist_ok=True)

    tree = ET.parse(input_file)
    root = tree.getroot()

    # Remove simulator-specific and ROS-specific elements.
    for tag in ("gazebo", "ros2_control", "transmission"):
        elements = root.findall(tag)

        for element in elements:
            root.remove(element)

        print(f"Removed {len(elements)} {tag} elements")

    copied_packages = set()

    # Resolve and rewrite mesh paths.
    for mesh in root.iter("mesh"):
        filename = mesh.attrib["filename"]
        package, share, relative = resolve_mesh(filename)

        source = share / relative

        if not source.is_file():
            raise FileNotFoundError(source)

        if relative.parts[0] != "meshes":
            raise ValueError(f"Unexpected mesh directory: {source}")

        mesh_path = Path("meshes") / package / Path(*relative.parts[1:])

        if package not in copied_packages:
            destination = output_dir / "meshes" / package

            shutil.copytree(share / "meshes", destination, dirs_exist_ok=True)
            copied_packages.add(package)

            print(f"Copied meshes from {package}")

        mesh.set("filename", mesh_path.as_posix())

    # Validate rewritten paths.
    for mesh in root.iter("mesh"):
        path = output_dir / mesh.attrib["filename"]

        if not path.is_file():
            raise FileNotFoundError(path)

    ET.indent(tree, space="  ")

    output_file = output_dir / input_file.name
    tree.write(output_file, encoding="utf-8", xml_declaration=True)

    print(f"\nPortable URDF saved to: {output_file}")
    print(f"Links: {len(root.findall('link'))}")
    print(f"Joints: {len(root.findall('joint'))}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    parser.add_argument("--input", required=True)
    parser.add_argument("--output-dir", required=True)

    args = parser.parse_args()

    export_urdf(args.input, args.output_dir)

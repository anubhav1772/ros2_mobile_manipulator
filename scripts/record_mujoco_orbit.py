import argparse
import subprocess
from pathlib import Path

import mujoco
import numpy as np


DEFAULT_ARM_POS = {
    "ur_arm_shoulder_pan_joint": -np.pi / 2, # 0.0
    "ur_arm_shoulder_lift_joint": -1.57,
    "ur_arm_elbow_joint": 0.0,
    "ur_arm_wrist_1_joint": -1.57,
    "ur_arm_wrist_2_joint": 0.0,
    "ur_arm_wrist_3_joint": 0.0,
}


def initialize_robot(model, data):

    mujoco.mj_resetData(model, data)

    # Floating-base configuration.
    data.joint("root_joint").qpos[:] = [0, 0, 0.0259, 1, 0, 0, 0]

    # UR5 initial joint configuration.
    for name, position in DEFAULT_ARM_POS.items():
        data.joint(name).qpos[0] = position

    # Robotiq gripper configuration.
    data.joint("robotiq_85_left_knuckle_joint").qpos[0] = 0.7929

    # Initialize dependent gripper joints using equality constraints.
    for i in range(model.neq):

        if model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT:
            continue

        joint_id = model.eq_obj1id[i]
        parent_id = model.eq_obj2id[i]

        if parent_id < 0:
            continue

        joint_adr = model.jnt_qposadr[joint_id]
        parent_adr = model.jnt_qposadr[parent_id]

        coefficients = model.eq_data[i, :5]
        parent_displacement = data.qpos[parent_adr] - model.qpos0[parent_adr]

        data.qpos[joint_adr] = model.qpos0[joint_adr] + np.polynomial.polynomial.polyval(
            parent_displacement, coefficients
        )

    mujoco.mj_forward(model, data)


def record_orbit(model_path, output_path, width, height, fps, duration, distance, elevation, target_z):

    model = mujoco.MjModel.from_xml_path(str(model_path))
    data = mujoco.MjData(model)

    initialize_robot(model, data)

    # Configure offscreen framebuffer dimensions.
    model.vis.global_.offwidth = width
    model.vis.global_.offheight = height

    # Configure orbit camera.
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE

    camera.lookat[:] = [0.0, 0.0, target_z]
    camera.distance = distance
    camera.elevation = elevation
    camera.azimuth = 135.0

    # Render visual geometries and floor only.
    scene_option = mujoco.MjvOption()
    scene_option.geomgroup[:] = 0
    scene_option.geomgroup[1] = 1
    scene_option.geomgroup[2] = 1

    num_frames = int(fps * duration)

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    print(f"Resolution: {width} x {height}")
    print(f"FPS: {fps}")
    print(f"Duration: {duration} seconds")
    print(f"Total frames: {num_frames}")

    # Encode rendered RGB frames directly using FFmpeg.
    command = [
        "ffmpeg", "-y",
        "-f", "rawvideo",
        "-pix_fmt", "rgb24",
        "-s", f"{width}x{height}",
        "-r", str(fps),
        "-i", "-",
        "-an",
        "-c:v", "libx264",
        "-preset", "medium",
        "-crf", "18",
        "-pix_fmt", "yuv420p",
        "-movflags", "+faststart",
        str(output_path),
    ]

    with mujoco.Renderer(model, height=height, width=width) as renderer:
        with subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:

            for i in range(num_frames):

                camera.azimuth = 135.0 + 360.0 * i / num_frames

                renderer.update_scene(data, camera=camera, scene_option=scene_option)

                frame = renderer.render()

                encoder.stdin.write(frame.tobytes())

                if (i + 1) % fps == 0 or i == num_frames - 1:
                    print(f"Rendered {i + 1}/{num_frames} frames")

            encoder.stdin.close()

            if encoder.wait() != 0:
                raise RuntimeError("FFmpeg video encoding failed")

    print(f"Video saved to: {output_path}")


if __name__ == "__main__":

    parser = argparse.ArgumentParser(description="Record a 360-degree MuJoCo camera orbit")

    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--output", type=Path, default=Path("docs/media/mujoco_orbit.mp4"))

    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--duration", type=float, default=10.0)

    parser.add_argument("--distance", type=float, default=2.5)
    parser.add_argument("--elevation", type=float, default=-20.0)
    parser.add_argument("--target-z", type=float, default=0.65)

    args = parser.parse_args()

    if args.width <= 0 or args.height <= 0 or args.width % 2 or args.height % 2:
        parser.error("Width and height must be positive even integers")

    if args.fps <= 0 or int(args.fps * args.duration) < 1 or args.distance <= 0:
        parser.error("Invalid FPS, duration or camera distance")

    record_orbit(
        args.model, args.output,
        args.width, args.height, args.fps, args.duration,
        args.distance, args.elevation, args.target_z
    )

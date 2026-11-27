import argparse
import math
import subprocess
import time


def euler_to_quaternion(roll, pitch, yaw):

    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)

    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def move_camera(x, y, z, target):

    dx, dy, dz = target[0] - x, target[1] - y, target[2] - z

    yaw = math.atan2(dy, dx)
    pitch = math.atan2(-dz, math.hypot(dx, dy))

    qx, qy, qz, qw = euler_to_quaternion(0.0, pitch, yaw)

    request = (
        f"pose: {{"
        f"position: {{x: {x}, y: {y}, z: {z}}}, "
        f"orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}"
        f"}}"
    )

    result = subprocess.run(
        [
            "ign", "service",
            "-s", "/gui/move_to/pose",
            "--reqtype", "ignition.msgs.GUICamera",
            "--reptype", "ignition.msgs.Boolean",
            "--timeout", "3000",
            "--req", request,
        ],
        capture_output=True,
        text=True,
        check=True,
    )

    if "data: true" not in result.stdout:
        raise RuntimeError(f"Camera request failed: {result.stdout}\n{result.stderr}")


def orbit(radius, height, target, steps, interval):

    start_angle = math.radians(45)

    def move_to_angle(theta):
        x = target[0] + radius * math.cos(theta)
        y = target[1] + radius * math.sin(theta)

        move_camera(x, y, height, target)

    # Position the camera before recording.
    move_to_angle(start_angle)

    time.sleep(1.0)

    input("Start Gazebo Video Recorder, then press Enter to begin orbit...")

    # Complete one revolution around the robot.
    for i in range(1, steps + 1):

        theta = start_angle + 2 * math.pi * i / steps

        move_to_angle(theta)

        print(f"Orbit progress: {100 * i / steps:.1f}%")

        time.sleep(interval)

    print("Orbit completed. Stop and save the Gazebo recording.")


if __name__ == "__main__":

    parser = argparse.ArgumentParser()

    parser.add_argument("--radius", type=float, default=2.5)
    parser.add_argument("--height", type=float, default=1.6)
    parser.add_argument("--target-z", type=float, default=0.65)
    parser.add_argument("--steps", type=int, default=24)
    parser.add_argument("--interval", type=float, default=0.65)

    args = parser.parse_args()

    if args.radius <= 0 or args.steps < 3 or args.interval < 0.6:
        parser.error("Use a positive radius, at least 3 steps and an interval of at least 0.6 seconds")

    orbit(args.radius, args.height, (0.0, 0.0, args.target_z), args.steps, args.interval)

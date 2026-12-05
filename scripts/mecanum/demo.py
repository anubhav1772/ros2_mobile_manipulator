"""Interactive viewer for a bounded, predefined body-twist command."""
import argparse
from pathlib import Path
import time
import mujoco
import mujoco.viewer
import numpy as np
from .controller import MecanumController
from .odometry import MecanumOdometry
from ..mujoco_controller import JointPDController
from ..record_mujoco_orbit import initialize_robot
from ..track_gripper import configure_viewer
from .validate import ground_truth, CASES


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model', type=Path, required=True)
    p.add_argument('--case', choices=list(CASES), default='left')
    args = p.parse_args()
    model = mujoco.MjModel.from_xml_path(str(args.model))
    model.opt.timestep = .0005
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    arm = JointPDController(model, gravity_compensation=True)
    drive = MecanumController(model)
    odom = MecanumOdometry(drive.kin)
    odom.reset(drive.wheel_positions(data), ground_truth(model, data))
    desired = np.asarray(CASES[args.case], dtype=float)
    dt = model.opt.timestep
    stride = round(.02/dt)
    with mujoco.viewer.launch_passive(model, data) as viewer:
        configure_viewer(model, viewer)
        while viewer.is_running() and data.time < 8.:
            wall = time.monotonic()
            for _ in range(stride):
                t = data.time-1.
                u = min(1., max(0., t), max(0., 5.-t))
                drive.step(data, desired*u*u*(3.-2.*u), arm)
                odom.update(drive.wheel_positions(data), dt)
            with viewer.lock():
                viewer.cam.lookat[:2] = ground_truth(model, data)[:2]
            viewer.sync()
            time.sleep(max(0., stride*dt-(time.monotonic()-wall)))

    # Allow the native viewer thread to finish cleanup.
    time.sleep(1.0)

    print('Ground truth:', ground_truth(model, data))
    print('Encoder odometry:', odom.pose)


if __name__ == '__main__':
    main()

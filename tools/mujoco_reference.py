#!/usr/bin/env python3
"""Reference run of a policy in MuJoCo, on Pollen's own model, scored like tools/policy_eval.py.

Same policy core (scripts/microduck_policy.py), same command schedule, same scoring; only the
body changes. Run both and compare the tables to see where the Godot simulator departs from the
upstream simulation the policies were trained in.

    pip install mujoco onnxruntime
    python3 tools/mujoco_reference.py --model <microduck_rl>/src/mjlab_microduck/robot/microduck/scene_walk.xml
    python3 tools/mujoco_reference.py --model ... --viewer       # watch it
"""
import argparse
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
import microduck_policy as mp  # noqa: E402

CONTROL_DT = 0.02


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--model", required=True, help="microduck_rl scene, e.g. scene_walk.xml")
    parser.add_argument("--policy", default="velstand")
    parser.add_argument("--revision", default=mp.HF_REVISION)
    parser.add_argument("--viewer", action="store_true", help="show the MuJoCo viewer (real time)")
    parser.add_argument("--no-joint-vel-lag", action="store_true")
    parser.add_argument("--no-lowpass", action="store_true")
    args = parser.parse_args()

    m = mujoco.MjModel.from_xml_path(args.model)
    d = mujoco.MjData(m)
    decimation = max(1, round(CONTROL_DT / m.opt.timestep))
    qadr = [m.jnt_qposadr[m.joint(j).id] for j in mp.JOINTS]
    vadr = [m.jnt_dofadr[m.joint(j).id] for j in mp.JOINTS]
    act = [m.actuator(j).id for j in mp.JOINTS]
    trunk = m.body("trunk_base").id
    imu = m.site("imu").id

    # HOME, feet on the ground
    for a, v in zip(qadr, mp.HOME):
        d.qpos[a] = v
    mujoco.mj_forward(m, d)
    for _ in range(400):
        if d.ncon > 0:
            break
        d.qpos[2] -= 0.0005
        mujoco.mj_forward(m, d)
    d.ctrl[act] = mp.HOME

    controller = mp.Controller(args.policy, revision=args.revision,
                               joint_vel_lag=not args.no_joint_vel_lag, lowpass=not args.no_lowpass)
    command = mp.Command()
    samples = []
    viewer = None
    if args.viewer:
        from mujoco import viewer as mj_viewer
        viewer = mj_viewer.launch_passive(m, d)

    t = 0.0
    while True:
        label, goal = mp.schedule_command(t)
        if label is None:
            break
        command.twist += (goal - command.twist) * min(1.0, CONTROL_DT / 0.15)  # same smoothing as the ROS runner

        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, d.site_xmat[imu])  # w, x, y, z; the imu site is the trunk frame
        gyro = _site_angvel(m, d, imu)
        gravity = mp.projected_gravity([quat[1], quat[2], quat[3], quat[0]])
        targets = controller.step(gyro=gyro, gravity=gravity, joint_pos=d.qpos[qadr], joint_vel=d.qvel[vadr],
                                  command=command, dt=CONTROL_DT)
        d.ctrl[act] = targets

        start = time.perf_counter()
        for _ in range(decimation):
            mujoco.mj_step(m, d)
        t += CONTROL_DT
        if viewer is not None:
            viewer.sync()
            time.sleep(max(0.0, CONTROL_DT - (time.perf_counter() - start)))

        body_rot = d.xmat[trunk].reshape(3, 3)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, body_rot[2, 2]))))
        yaw = math.atan2(body_rot[1, 0], body_rot[0, 0])
        samples.append((t, label, d.xpos[trunk][0], d.xpos[trunk][1], yaw, d.xpos[trunk][2], tilt))

    print("\n".join(mp.summarize(samples)))


def _site_angvel(m, d, site) -> np.ndarray:
    """Angular velocity of the site's body, in the site frame (what the IMU's gyro reads)."""
    vel6 = np.zeros(6)
    mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_SITE, site, vel6, 1)
    return vel6[:3]


if __name__ == "__main__":
    main()

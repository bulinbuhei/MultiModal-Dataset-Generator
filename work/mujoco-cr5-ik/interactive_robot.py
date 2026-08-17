"""Open an automatically imported robot and move its IK target interactively."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import mujoco
import mujoco.viewer


def main() -> None:
    parser = argparse.ArgumentParser(description="View an imported auto-IK robot")
    parser.add_argument("robot_directory", type=Path)
    args = parser.parse_args()
    directory = args.robot_directory.resolve()
    config = json.loads((directory / "robot_config.json").read_text(encoding="utf-8"))
    model = mujoco.MjModel.from_xml_path(str(directory / config["model"]))
    data = mujoco.MjData(model)
    for joint_name, value in zip(config["arm_joints"], config["home_qpos"]):
        joint_id = model.joint(joint_name).id
        data.qpos[model.jnt_qposadr[joint_id]] = value
    mujoco.mj_forward(model, data)
    tip_body_id = model.body(config["tip_link"]).id
    mocap_id = int(model.body("ik_target").mocapid[0])
    data.mocap_pos[mocap_id] = data.xpos[tip_body_id]
    data.mocap_quat[mocap_id] = data.xquat[tip_body_id]
    print("Double-click the red target, then Ctrl + right-drag to move it.")
    mujoco.viewer.launch(model, data)


if __name__ == "__main__":
    main()

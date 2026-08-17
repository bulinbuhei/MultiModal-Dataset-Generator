"""Open the CR5 + TG9801 weld-IK model in the native MuJoCo viewer."""

from __future__ import annotations

import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent

import mujoco
import mujoco.viewer
import numpy as np


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(ROOT / "cr5.xml"))
    data = mujoco.MjData(model)
    data.qpos[:8] = np.array([0.0826, 0.0862, 1.1520, 0.1617, -1.8858, 0.7736, -0.032, 0.032])
    mujoco.mj_forward(model, data)
    tcp_id = model.body("tcp_link").id
    data.mocap_pos[0] = data.xpos[tcp_id]
    data.mocap_quat[0] = data.xquat[tcp_id]
    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.lookat[:] = np.array([0.04, 0.0, 0.38])
        viewer.cam.distance = 1.48
        viewer.cam.azimuth = 142
        viewer.cam.elevation = -17
        while viewer.is_running():
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(model.opt.timestep)


if __name__ == "__main__":
    main()

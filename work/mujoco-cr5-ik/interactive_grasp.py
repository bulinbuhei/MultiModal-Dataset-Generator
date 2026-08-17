from __future__ import annotations

import argparse
import time
from pathlib import Path

import mujoco.viewer
import numpy as np

from grasp_demo import CR5GraspDemo


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--object", default="tennis")
    parser.add_argument("--asset-root", type=Path)
    parser.add_argument("--randomize", action="store_true")
    parser.add_argument("--domain-randomization", action="store_true")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--grasp-mode", choices=("physics", "hybrid"), default="hybrid")
    args = parser.parse_args()
    demo = CR5GraspDemo(
        args.object,
        asset_root=args.asset_root,
        randomize=args.randomize,
        seed=args.seed,
        grasp_mode=args.grasp_mode,
        domain_randomization=args.domain_randomization,
    )

    with mujoco.viewer.launch_passive(demo.model, demo.data) as viewer:
        viewer.cam.lookat[:] = np.array([0.14, 0.0, 0.38])
        viewer.cam.distance = 1.70
        viewer.cam.azimuth = 142
        viewer.cam.elevation = -17
        while viewer.is_running():
            if demo.data.time < 9.8:
                demo.step()
            viewer.sync()
            time.sleep(demo.model.opt.timestep)


if __name__ == "__main__":
    main()

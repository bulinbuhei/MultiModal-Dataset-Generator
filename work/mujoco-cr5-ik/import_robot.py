from __future__ import annotations

import argparse
import json
from pathlib import Path

from urdf_importer import import_urdf_robot


def main() -> None:
    parser = argparse.ArgumentParser(description="Import a URDF robot and configure MuJoCo constraint IK")
    parser.add_argument("urdf", type=Path)
    parser.add_argument("--key")
    parser.add_argument("--output-root", type=Path, default=Path("robots"))
    parser.add_argument("--base-link")
    parser.add_argument("--tip-link")
    parser.add_argument("--ik-constraint", choices=("auto", "position", "full_pose"), default="auto")
    parser.add_argument("--package-root", action="append", type=Path, default=[])
    parser.add_argument("--mesh-root", action="append", type=Path, default=[])
    parser.add_argument("--home", nargs="+", type=float)
    args = parser.parse_args()
    try:
        destination = import_urdf_robot(
            args.urdf, args.output_root, key=args.key, base_link=args.base_link,
            tip_link=args.tip_link, ik_constraint=args.ik_constraint,
            package_roots=args.package_root, mesh_roots=args.mesh_root, home_qpos=args.home,
        )
    except (FileNotFoundError, FileExistsError, ValueError) as error:
        parser.error(str(error))
    config = json.loads((destination / "robot_config.json").read_text(encoding="utf-8"))
    print(json.dumps({key: config[key] for key in (
        "key", "base_link", "tip_link", "arm_joints", "arm_dof", "ik_constraint",
        "home_qpos", "warnings", "validation",
    )}, indent=2))
    print(f"Imported robot: {destination}")


if __name__ == "__main__":
    main()

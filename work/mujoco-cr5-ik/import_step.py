from __future__ import annotations

import argparse
import json
from pathlib import Path

from step_object_pipeline import grasp_strategy_warnings, import_step_object, sample_grasp_pose


ROOT = Path(__file__).resolve().parent


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Import a STEP grasp object and derive its TG9801 configuration"
    )
    parser.add_argument("source", type=Path)
    parser.add_argument("--key")
    parser.add_argument("--name")
    parser.add_argument("--mass", type=float, default=0.10, help="Object mass in kilograms")
    parser.add_argument("--seed", type=int, default=0, help="Preview random-position seed")
    parser.add_argument("--output", type=Path, default=ROOT / "user_objects")
    args = parser.parse_args()

    imported = import_step_object(
        args.source,
        args.output,
        key=args.key,
        display_name=args.name,
        mass_kg=args.mass,
    )
    pose = sample_grasp_pose(imported.extents_m, seed=args.seed)
    result = {
        "key": imported.key,
        "display_name": imported.display_name,
        "extents_mm": [round(value * 1000, 3) for value in imported.extents_m],
        "mass_kg": imported.mass_kg,
        "grasp_width_mm": round(imported.gripper_fit.grasp_width_m * 1000, 3),
        "finger_travel_mm": round(abs(imported.gripper_fit.closed_qpos) * 1000, 3),
        "gripper_yaw_deg": round(imported.gripper_fit.gripper_yaw_rad * 180 / 3.141592653589793, 3),
        "sample_seed": args.seed,
        "sample_position_m": list(pose.object_position),
        "sample_place_position_m": list(pose.place_position),
        "warnings": list(grasp_strategy_warnings(imported.extents_m)),
        "catalog": str(args.output.resolve()),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

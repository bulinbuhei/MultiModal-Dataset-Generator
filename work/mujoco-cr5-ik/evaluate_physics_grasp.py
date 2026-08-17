from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from grasp_demo import CR5GraspDemo


def evaluate_trial(
    object_key: str,
    seed: int,
    *,
    asset_root: Path | None = None,
) -> dict[str, object]:
    demo = CR5GraspDemo(
        object_key,
        asset_root=asset_root,
        randomize=True,
        seed=seed,
        grasp_mode="physics",
    )
    checkpoints: dict[str, np.ndarray] = {}
    while demo.data.time < 9.5:
        sample = demo.step()
        for label, time_s in (("transfer", 6.0), ("placed", 8.2), ("final", 9.4)):
            if label not in checkpoints and demo.data.time >= time_s:
                checkpoints[label] = sample.object_position.copy()

    initial = demo.initial_object_position
    transfer = checkpoints["transfer"] - initial
    final = checkpoints["final"] - initial
    bilateral = demo.had_bilateral_contact
    lifted = transfer[2] >= 0.12
    transferred = transfer[1] >= 0.12
    placed = abs(final[1] - 0.18) <= 0.04 and abs(final[2]) <= 0.025
    return {
        "object": object_key,
        "seed": seed,
        "success": bool(bilateral and lifted and transferred and placed),
        "bilateral_contact": bilateral,
        "lifted": bool(lifted),
        "transferred": bool(transferred),
        "placed": bool(placed),
        "max_lift_m": round(demo.max_object_height - float(initial[2]), 4),
        "transfer_delta_m": np.round(transfer, 4).tolist(),
        "final_delta_m": np.round(final, 4).tolist(),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Evaluate contact-only MuJoCo grasps")
    parser.add_argument("--object", action="append", dest="objects")
    parser.add_argument("--asset-root", type=Path)
    parser.add_argument("--seeds", type=int, default=20)
    parser.add_argument("--output", type=Path, default=Path("physics-grasp-results.json"))
    args = parser.parse_args()
    objects = args.objects or ["tennis", "coke", "rubik"]
    trials = [
        evaluate_trial(object_key, seed, asset_root=args.asset_root)
        for object_key in objects
        for seed in range(args.seeds)
    ]
    per_object = {}
    for object_key in objects:
        selected = [trial for trial in trials if trial["object"] == object_key]
        successes = sum(bool(trial["success"]) for trial in selected)
        per_object[object_key] = {
            "successes": successes,
            "trials": len(selected),
            "success_rate": successes / len(selected),
        }
    successes = sum(bool(trial["success"]) for trial in trials)
    report = {
        "grasp_mode": "physics",
        "success_definition": "bilateral contact + lift >= 0.12 m + transfer >= 0.12 m + final placement tolerance",
        "overall": {
            "successes": successes,
            "trials": len(trials),
            "success_rate": successes / len(trials),
        },
        "per_object": per_object,
        "trials": trials,
    }
    args.output.resolve().write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({"overall": report["overall"], "per_object": per_object}, indent=2))


if __name__ == "__main__":
    main()

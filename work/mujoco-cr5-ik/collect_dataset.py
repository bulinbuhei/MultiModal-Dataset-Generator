"""Command-line entry point for CR5 multimodal dataset collection."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from dataset_capture import CAMERA_PRESETS, DatasetCapture, load_camera_configs, parse_modalities
from grasp_demo import CR5GraspDemo


def main() -> None:
    parser = argparse.ArgumentParser(description="Collect synchronized CR5 grasp datasets")
    parser.add_argument("--object", default="tennis")
    parser.add_argument("--asset-root", type=Path)
    parser.add_argument("--output", type=Path, default=Path("dataset-output"))
    parser.add_argument("--episodes", type=int, default=1)
    parser.add_argument("--seed", type=int, default=0, help="First episode seed")
    parser.add_argument("--randomize", action="store_true")
    parser.add_argument(
        "--domain-randomization",
        action="store_true",
        help="Randomize lighting, background, floor, table, and object materials",
    )
    parser.add_argument("--grasp-mode", choices=("physics", "hybrid"), default="physics")
    parser.add_argument("--duration", type=float, default=9.8)
    parser.add_argument("--fps", type=float, default=10.0)
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument(
        "--modalities", default="rgb,depth,seg,state", help="Comma-separated rgb,depth,seg,state"
    )
    parser.add_argument(
        "--camera", action="append", choices=sorted(CAMERA_PRESETS), help="Repeat for multiple presets"
    )
    parser.add_argument("--camera-config", type=Path, help="JSON file containing custom cameras")
    args = parser.parse_args()
    if args.episodes <= 0 or args.duration <= 0 or args.fps <= 0:
        parser.error("episodes, duration, and fps must be positive")

    modalities = parse_modalities(args.modalities)
    cameras = load_camera_configs(args.camera or ["front"], args.camera_config)
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    captures = []
    for episode in range(args.episodes):
        seed = args.seed + episode
        name = f"capture_{episode:06d}"
        capture_path = output / name
        if capture_path.exists() and any(capture_path.iterdir()):
            parser.error(
                f"Capture directory is not empty: {capture_path}. "
                "Choose a new --output directory to avoid mixing old and new frames."
            )
        demo = CR5GraspDemo(
            args.object,
            asset_root=args.asset_root,
            randomize=args.randomize,
            seed=seed,
            grasp_mode=args.grasp_mode,
            domain_randomization=args.domain_randomization,
        )
        sample_every = max(1, round(1.0 / (demo.model.opt.timestep * args.fps)))
        total_steps = round(args.duration / demo.model.opt.timestep)
        with DatasetCapture(
            demo,
            capture_path,
            cameras=cameras,
            modalities=modalities,
            width=args.width,
            height=args.height,
        ) as capture:
            for step in range(total_steps):
                sample = demo.step()
                if step % sample_every == 0:
                    capture.capture(sample)
        captures.append(
            {
                "name": name,
                "seed": seed if args.randomize or args.domain_randomization else None,
                "frames": capture.frame_count,
                "grasped": demo.was_grasped,
                "released": demo.was_released,
                "domain_randomization": (
                    demo.domain_randomization.as_dict()
                    if demo.domain_randomization is not None
                    else None
                ),
            }
        )
        print(f"{name}: {capture.frame_count} frames -> {capture_path}")

    manifest = {
        "format": "cr5-multimodal-dataset-v1",
        "object": args.object,
        "episodes": args.episodes,
        "randomized": args.randomize,
        "position_randomization": args.randomize,
        "domain_randomization": args.domain_randomization,
        "grasp_mode": args.grasp_mode,
        "fps": args.fps,
        "resolution": [args.width, args.height],
        "modalities": list(modalities),
        "cameras": [camera.name for camera in cameras],
        "captures": captures,
    }
    (output / "dataset.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"Dataset manifest: {output / 'dataset.json'}")


if __name__ == "__main__":
    main()

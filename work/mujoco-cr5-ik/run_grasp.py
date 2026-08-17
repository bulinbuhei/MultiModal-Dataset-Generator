from __future__ import annotations

import argparse
import json
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np

from grasp_demo import CR5GraspDemo
from grasp_objects import load_object_assets
from grasp_render import compose_grasp_frame
from render import HEIGHT, VIEW_WIDTH, make_camera


def main() -> None:
    parser = argparse.ArgumentParser(description="Render a CR5 pick-and-place sequence")
    parser.add_argument("--object", default="tennis")
    parser.add_argument("--asset-root", type=Path)
    parser.add_argument("--randomize", action="store_true")
    parser.add_argument("--domain-randomization", action="store_true")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--grasp-mode", choices=("physics", "hybrid"), default="hybrid")
    parser.add_argument("--duration", type=float, default=9.8)
    parser.add_argument("--fps", type=float, default=24.0)
    parser.add_argument("--output", type=Path, default=Path("grasp-output"))
    args = parser.parse_args()

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    demo = CR5GraspDemo(
        args.object,
        asset_root=args.asset_root,
        randomize=args.randomize,
        seed=args.seed,
        grasp_mode=args.grasp_mode,
        domain_randomization=args.domain_randomization,
    )
    assets = load_object_assets(args.object, root=args.asset_root)
    renderer = mujoco.Renderer(demo.model, height=HEIGHT, width=VIEW_WIDTH)
    camera = make_camera()
    camera.lookat[:] = np.array([0.14, 0.0, 0.38])
    camera.distance = 1.70
    sample_every = max(1, round(1.0 / (demo.model.opt.timestep * args.fps)))
    total_steps = round(args.duration / demo.model.opt.timestep)
    gif_path = output / f"cr5_grasp_{args.object}.gif"
    still_path = output / f"cr5_grasp_{args.object}.png"
    samples = []
    heights: list[float] = []
    still_saved = False
    max_contact_force_n = 0.0

    with imageio.get_writer(gif_path, mode="I", duration=1000 / args.fps, loop=0) as writer:
        for step in range(total_steps):
            sample = demo.step()
            if step % sample_every != 0:
                continue
            samples.append(sample)
            heights.append(float(sample.object_position[2]))
            max_contact_force_n = max(max_contact_force_n, sample.contact_force_n)
            renderer.update_scene(demo.data, camera=camera)
            frame = compose_grasp_frame(
                renderer.render(), sample, assets.spec.display_name, heights, args.grasp_mode
            )
            if sample.phase == "transfer" and not still_saved:
                frame.save(still_path)
                still_saved = True
            writer.append_data(np.asarray(frame))
    renderer.close()

    initial = samples[0].object_position
    final = samples[-1].object_position
    errors_mm = np.array([sample.error_m * 1000 for sample in samples])
    summary = {
        "robot": "Dobot CR5 with TG9801 gripper",
        "object": assets.spec.display_name,
        "object_source": assets.spec.source_name,
        "object_visual_parts": len(assets.parts),
        "object_extents_m": list(assets.extents_m),
        "object_mass_kg": assets.spec.mass_kg,
        "randomized": args.randomize,
        "random_seed": args.seed,
        "domain_randomization": (
            demo.domain_randomization.as_dict()
            if demo.domain_randomization is not None
            else None
        ),
        "initial_object_position_m": list(map(float, initial)),
        "grasp_mode": args.grasp_mode,
        "physics_contact_overtravel_m": (
            round(demo.spec.closed_qpos - demo.physics_grip_target, 4)
            if args.grasp_mode == "physics"
            else 0.0
        ),
        "grasp_method": (
            "position-controlled mirrored fingers + contact-triggered squeeze + physical friction"
            if args.grasp_mode == "physics"
            else "position-controlled mirrored fingers + bilateral-contact weld latch"
        ),
        "arm_ik": "mocap full-pose target + 6-DoF weld equality",
        "grasped": demo.was_grasped,
        "bilateral_contact": demo.had_bilateral_contact,
        "max_contact_force_n": round(max_contact_force_n, 4),
        "released": demo.was_released,
        "max_lift_m": round(demo.max_object_height - float(initial[2]), 4),
        "transfer_distance_m": round(float(final[1] - initial[1]), 4),
        "final_height_error_m": round(float(final[2] - initial[2]), 4),
        "median_arm_error_mm": round(float(np.median(errors_mm)), 4),
        "max_arm_error_mm": round(float(np.max(errors_mm)), 4),
        "rendered_frames": len(samples),
    }
    (output / f"cr5_grasp_{args.object}_summary.json").write_text(
        json.dumps(summary, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, indent=2))
    print(f"GIF: {gif_path}")


if __name__ == "__main__":
    main()

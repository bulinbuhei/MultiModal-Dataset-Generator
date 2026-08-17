from __future__ import annotations

import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent

import imageio.v2 as imageio
import mujoco
import numpy as np

from render import HEIGHT, VIEW_WIDTH, compose_frame, make_camera, write_error_plot
from sim import CR5ConstraintIK


def main() -> None:
    parser = argparse.ArgumentParser(description="Render CR5 constraint-driven IK")
    parser.add_argument("--duration", type=float, default=9.0)
    parser.add_argument("--fps", type=float, default=24.0)
    parser.add_argument("--output", type=Path, default=Path("output"))
    args = parser.parse_args()

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    simulation = CR5ConstraintIK(ROOT / "cr5.xml")
    renderer = mujoco.Renderer(simulation.model, height=HEIGHT, width=VIEW_WIDTH)
    camera = make_camera()

    sample_every = max(1, round(1.0 / (simulation.model.opt.timestep * args.fps)))
    total_steps = round(args.duration / simulation.model.opt.timestep)
    samples = []
    errors_mm: list[float] = []
    gif_path = output / "cr5_mujoco_constraint_ik.gif"
    still_path = output / "cr5_mujoco_scene.png"

    with imageio.get_writer(gif_path, mode="I", duration=1000 / args.fps, loop=0) as writer:
        frame_index = 0
        for step in range(total_steps):
            sample = simulation.step()
            if step % sample_every != 0:
                continue
            samples.append(sample)
            errors_mm.append(sample.error_m * 1000)
            renderer.update_scene(simulation.data, camera=camera)
            frame = compose_frame(renderer.render(), sample, errors_mm)
            if frame_index == round(args.duration * args.fps * 0.58):
                frame.save(still_path)
            writer.append_data(np.asarray(frame))
            frame_index += 1
    renderer.close()

    position = np.array([sample.error_m * 1000 for sample in samples])
    orientation = np.array([np.degrees(sample.orientation_error_rad) for sample in samples])
    joint_motion = np.ptp(np.vstack([sample.qpos for sample in samples]), axis=0)
    summary = {
        "robot": "Dobot CR5 with HKVL-75 force sensor and TG9801 gripper",
        "gripper_source": "gazebo_cr5_with_gripper.urdf",
        "wrist_stack": [
            "HKVL-75 fixed flange STEP",
            "HKVL-75 six-axis force sensor STEP",
            "CR5 adapter flange STEP",
            "TG9801 gripper",
        ],
        "method": "MuJoCo mocap full-pose target + 6-DoF weld equality",
        "joint_dofs": 6,
        "gripper_dofs": 2,
        "tracked_body": "tcp_link",
        "tcp_offset_from_gripper_base_m": 0.086,
        "tcp_alignment": "measured visual finger-tip plane; source URDF tcp is 0.173 m",
        "jacobian_or_analytic_ik": False,
        "actuators": 0,
        "duration_s": args.duration,
        "rendered_frames": len(samples),
        "median_position_error_mm": round(float(np.median(position)), 4),
        "p95_position_error_mm": round(float(np.percentile(position, 95)), 4),
        "max_position_error_mm": round(float(np.max(position)), 4),
        "max_orientation_error_deg": round(float(np.max(orientation)), 4),
        "joint_motion_range_deg": [round(float(x), 3) for x in np.degrees(joint_motion)],
    }
    write_error_plot(samples, output / "cr5_tracking_error.png")
    (output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    print(f"GIF: {gif_path}")


if __name__ == "__main__":
    main()

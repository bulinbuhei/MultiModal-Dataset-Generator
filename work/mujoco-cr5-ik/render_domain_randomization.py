"""Render a contact sheet comparing seeded visual domain randomization."""

from __future__ import annotations

import argparse
from pathlib import Path

import mujoco
from PIL import Image, ImageDraw, ImageFont

from dataset_capture import CAMERA_PRESETS
from grasp_demo import CR5GraspDemo


ROOT = Path(__file__).resolve().parent


def _font(size: int) -> ImageFont.ImageFont:
    try:
        return ImageFont.truetype("arial.ttf", size)
    except OSError:
        return ImageFont.load_default()


def render_seed(
    object_key: str,
    seed: int,
    *,
    time_s: float,
    width: int,
    height: int,
) -> Image.Image:
    demo = CR5GraspDemo(
        object_key,
        grasp_mode="physics",
        domain_randomization=True,
        seed=seed,
    )
    while demo.data.time < time_s:
        demo.step()
    camera_config = CAMERA_PRESETS["front"]
    demo.model.vis.global_.fovy = camera_config.fovy
    renderer = mujoco.Renderer(demo.model, width=width, height=height)
    try:
        renderer.update_scene(demo.data, camera=camera_config.make_mujoco_camera())
        return Image.fromarray(renderer.render())
    finally:
        renderer.close()


def compose_grid(images: list[tuple[int, Image.Image]], columns: int = 3) -> Image.Image:
    rows = (len(images) + columns - 1) // columns
    width, height = images[0][1].size
    label_height = 34
    gap = 12
    canvas = Image.new(
        "RGB",
        (
            columns * width + (columns + 1) * gap,
            rows * (height + label_height) + (rows + 1) * gap,
        ),
        (20, 25, 30),
    )
    draw = ImageDraw.Draw(canvas)
    font = _font(20)
    for index, (seed, image) in enumerate(images):
        row, column = divmod(index, columns)
        x = gap + column * (width + gap)
        y = gap + row * (height + label_height + gap)
        canvas.paste(image, (x, y + label_height))
        draw.text((x + 4, y + 5), f"seed {seed}", fill=(235, 239, 242), font=font)
    return canvas


def main() -> None:
    parser = argparse.ArgumentParser(description="Render seeded domain-randomization examples")
    parser.add_argument("--object", default="coke")
    parser.add_argument("--seeds", type=int, nargs="+", default=[3, 7, 17, 23, 42, 77])
    parser.add_argument("--time", type=float, default=4.0, help="Simulation time to render")
    parser.add_argument("--width", type=int, default=480)
    parser.add_argument("--height", type=int, default=360)
    parser.add_argument(
        "--output",
        type=Path,
        default=ROOT / "docs" / "media" / "domain-randomization",
    )
    args = parser.parse_args()
    if args.time < 0 or args.width <= 0 or args.height <= 0 or not args.seeds:
        parser.error("time must be non-negative; width, height, and seeds must be positive")

    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    images = []
    for seed in args.seeds:
        image = render_seed(
            args.object,
            seed,
            time_s=args.time,
            width=args.width,
            height=args.height,
        )
        image.save(output / f"seed-{seed:03d}.png")
        images.append((seed, image))
    grid = compose_grid(images)
    grid.save(output / "domain-randomization-grid.png")
    print(f"Rendered {len(images)} images -> {output}")


if __name__ == "__main__":
    main()

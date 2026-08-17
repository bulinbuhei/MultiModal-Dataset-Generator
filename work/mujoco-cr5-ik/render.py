"""MuJoCo rendering and verification overlays for the CR5 demo."""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from sim import Sample


VIEW_WIDTH = 900
PANEL_WIDTH = 300
HEIGHT = 640
WHITE = (242, 245, 248)
MUTED = (174, 186, 199)
GREEN = (77, 224, 151)
RED = (250, 82, 88)
BLUE = (91, 174, 238)


def _font(size: int, bold: bool = False) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        Path("C:/Windows/Fonts/arialbd.ttf" if bold else "C:/Windows/Fonts/arial.ttf"),
        Path("C:/Windows/Fonts/msyhbd.ttc" if bold else "C:/Windows/Fonts/msyh.ttc"),
    ]
    for path in candidates:
        if path.exists():
            return ImageFont.truetype(str(path), size)
    return ImageFont.load_default()


def make_camera() -> mujoco.MjvCamera:
    camera = mujoco.MjvCamera()
    camera.lookat[:] = np.array([0.03, -0.02, 0.39])
    camera.distance = 1.42
    # Align the view with the TG9801 mounting yaw so the parallel fingers read
    # as symmetric instead of appearing skewed in the showcase recording.
    camera.azimuth = 137
    camera.elevation = -18
    return camera


def compose_frame(rgb: np.ndarray, sample: Sample, errors_mm: list[float]) -> Image.Image:
    scene = Image.fromarray(rgb)
    output = Image.new("RGB", (VIEW_WIDTH + PANEL_WIDTH, HEIGHT), (25, 31, 39))
    output.paste(scene, (0, 0))
    draw = ImageDraw.Draw(output)
    title = _font(25, True)
    heading = _font(16, True)
    body = _font(16)
    small = _font(13)

    draw.rectangle((0, 0, VIEW_WIDTH, 82), fill=(18, 24, 31))
    draw.text((24, 17), "CR5 + HKVL-75 + TG9801  |  Constraint IK", font=title, fill=WHITE)
    draw.text(
        (24, 51),
        "STEP wrist stack + finger-tip TCP  |  full pose target + weld  |  no Jacobian IK",
        font=small,
        fill=MUTED,
    )

    x0 = VIEW_WIDTH
    draw.rectangle((x0, 0, x0 + PANEL_WIDTH, HEIGHT), fill=(28, 35, 44))
    draw.text((x0 + 24, 24), "LIVE SOLVER STATE", font=heading, fill=WHITE)
    draw.text((x0 + 24, 67), "TARGET POSITION", font=small, fill=RED)
    for i, (axis, value) in enumerate(zip("xyz", sample.target)):
        draw.text((x0 + 24, 91 + i * 25), f"{axis}   {value:+.3f} m", font=body, fill=WHITE)

    draw.text((x0 + 24, 183), "POSE TRACKING ERROR", font=small, fill=GREEN)
    draw.text((x0 + 24, 207), f"{sample.error_m * 1000:6.2f} mm", font=_font(29, True), fill=WHITE)
    draw.text(
        (x0 + 24, 244),
        f"orientation  {np.degrees(sample.orientation_error_rad):.3f} deg",
        font=small,
        fill=MUTED,
    )

    draw.text((x0 + 24, 280), "weld constraint", font=small, fill=MUTED)
    draw.text((x0 + 185, 280), "ACTIVE", font=heading, fill=GREEN)
    draw.text((x0 + 24, 308), "actuators", font=small, fill=MUTED)
    draw.text((x0 + 185, 308), "NONE", font=heading, fill=WHITE)
    draw.text((x0 + 24, 336), "solver", font=small, fill=MUTED)
    draw.text((x0 + 185, 336), "Newton", font=heading, fill=WHITE)

    draw.text((x0 + 24, 378), "SIX JOINT ANGLES", font=small, fill=BLUE)
    for i, angle in enumerate(np.rad2deg(sample.qpos)):
        column = i % 2
        row = i // 2
        draw.text(
            (x0 + 24 + column * 132, 402 + row * 25),
            f"J{i + 1} {angle:+6.1f} deg",
            font=small,
            fill=WHITE,
        )

    chart = (x0 + 24, 508, x0 + PANEL_WIDTH - 20, 594)
    draw.text((chart[0], chart[1] - 23), "position error (mm)", font=small, fill=MUTED)
    draw.rectangle(chart, outline=(77, 90, 105), width=1)
    if len(errors_mm) > 1:
        max_error = max(0.8, float(np.percentile(errors_mm, 99)) * 1.2)
        points = []
        for index, error in enumerate(errors_mm):
            px = chart[0] + (chart[2] - chart[0]) * index / (len(errors_mm) - 1)
            py = chart[3] - (chart[3] - chart[1]) * min(error, max_error) / max_error
            points.append((int(px), int(py)))
        draw.line(points, fill=RED, width=3)
    draw.text((x0 + 24, 610), f"simulation time  {sample.time:4.1f} s", font=small, fill=MUTED)
    return output


def _plot_band(
    draw: ImageDraw.ImageDraw,
    values: np.ndarray,
    times: np.ndarray,
    box: tuple[int, int, int, int],
    color: tuple[int, int, int],
    label: str,
    unit: str,
) -> None:
    left, top, right, bottom = box
    y_max = max(1e-4, float(np.percentile(values, 99.5)) * 1.12)
    draw.text((left, top - 27), label, font=_font(15, True), fill=(28, 35, 44))
    for fraction in np.linspace(0, 1, 4):
        y = bottom - (bottom - top) * fraction
        draw.line((left, y, right, y), fill=(220, 225, 230), width=1)
        draw.text((18, y - 8), f"{y_max * fraction:.2f}", font=_font(12), fill=(75, 85, 97))
    points = []
    for time_s, value in zip(times, values):
        x = left + (right - left) * (time_s - times[0]) / (times[-1] - times[0])
        y = bottom - (bottom - top) * min(value, y_max) / y_max
        points.append((int(x), int(y)))
    draw.line(points, fill=color, width=4)
    draw.line((left, bottom, right, bottom), fill=(28, 35, 44), width=2)
    draw.line((left, top, left, bottom), fill=(28, 35, 44), width=2)
    draw.text((20, top - 25), unit, font=_font(12), fill=(75, 85, 97))


def write_error_plot(samples: list[Sample], output: Path) -> None:
    image = Image.new("RGB", (1000, 620), (250, 251, 252))
    draw = ImageDraw.Draw(image)
    times = np.array([sample.time for sample in samples])
    position = np.array([sample.error_m * 1000 for sample in samples])
    orientation = np.array([np.degrees(sample.orientation_error_rad) for sample in samples])
    draw.text((82, 12), "CR5 full-pose tracking error", font=_font(24, True), fill=(28, 35, 44))
    stats = f"position median {np.median(position):.2f} mm   p95 {np.percentile(position, 95):.2f} mm   max {np.max(position):.2f} mm"
    draw.text((475, 22), stats, font=_font(13), fill=(75, 85, 97))
    _plot_band(draw, position, times, (82, 82, 965, 285), (224, 55, 62), "Position", "mm")
    _plot_band(draw, orientation, times, (82, 355, 965, 558), (43, 128, 190), "Orientation", "deg")
    draw.text((465, 586), "time (s)", font=_font(16), fill=(28, 35, 44))
    image.save(output)

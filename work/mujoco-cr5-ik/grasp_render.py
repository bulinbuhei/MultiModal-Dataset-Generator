"""Rendering overlay for the CR5 pick-and-place demo."""

from __future__ import annotations

from PIL import Image, ImageDraw

from grasp_demo import GraspSample
from render import HEIGHT, VIEW_WIDTH, WHITE, MUTED, GREEN, RED, BLUE, _font


PANEL_WIDTH = 320
PHASES = (
    "approach",
    "descend",
    "close",
    "lift",
    "transfer",
    "place",
    "settle",
    "release",
    "retreat",
)


def compose_grasp_frame(
    rgb,
    sample: GraspSample,
    display_name: str,
    heights: list[float],
    grasp_mode: str = "hybrid",
) -> Image.Image:
    scene = Image.fromarray(rgb)
    output = Image.new("RGB", (VIEW_WIDTH + PANEL_WIDTH, HEIGHT), (25, 31, 39))
    output.paste(scene, (0, 0))
    draw = ImageDraw.Draw(output)
    title = _font(25, True)
    heading = _font(16, True)
    body = _font(16)
    small = _font(13)

    draw.rectangle((0, 0, VIEW_WIDTH, 82), fill=(18, 24, 31))
    draw.text((24, 17), "Dobot CR5  |  Multi-Object Pick and Place", font=title, fill=WHITE)
    draw.text(
        (24, 51),
        f"{display_name}  |  controlled TG9801 gripper  |  constraint IK + {grasp_mode} grasp",
        font=small,
        fill=MUTED,
    )

    x0 = VIEW_WIDTH
    draw.rectangle((x0, 0, x0 + PANEL_WIDTH, HEIGHT), fill=(28, 35, 44))
    draw.text((x0 + 24, 24), "GRASP SEQUENCE", font=heading, fill=WHITE)
    draw.text((x0 + 24, 62), "CURRENT PHASE", font=small, fill=RED)
    draw.text((x0 + 24, 84), sample.phase.upper(), font=_font(27, True), fill=WHITE)

    draw.text((x0 + 24, 130), "OBJECT POSITION", font=small, fill=GREEN)
    for index, (axis, value) in enumerate(zip("xyz", sample.object_position)):
        draw.text((x0 + 24, 153 + index * 24), f"{axis}   {value:+.3f} m", font=body, fill=WHITE)

    draw.text((x0 + 24, 238), "GRIPPER", font=small, fill=BLUE)
    draw.text((x0 + 24, 261), f"closing travel  {abs(sample.gripper_qpos) * 1000:5.1f} mm", font=body, fill=WHITE)
    draw.text(
        (x0 + 24, 289),
        "bilateral contact" if grasp_mode == "physics" else "object latch",
        font=small,
        fill=MUTED,
    )
    draw.text(
        (x0 + 205, 286),
        (
            "ACTIVE" if sample.left_contact and sample.right_contact else "OPEN"
        ) if grasp_mode == "physics" else ("ACTIVE" if sample.grasp_active else "OPEN"),
        font=heading,
        fill=GREEN if (
            sample.left_contact and sample.right_contact
            if grasp_mode == "physics"
            else sample.grasp_active
        ) else WHITE,
    )
    draw.text((x0 + 24, 320), "arm pose error", font=small, fill=MUTED)
    draw.text((x0 + 205, 317), f"{sample.error_m * 1000:5.2f} mm", font=heading, fill=WHITE)

    draw.text((x0 + 24, 362), "SEQUENCE", font=small, fill=BLUE)
    phase_index = PHASES.index(sample.phase)
    for index, phase in enumerate(PHASES):
        row = index // 2
        column = index % 2
        color = GREEN if index < phase_index else (RED if index == phase_index else MUTED)
        marker = ">" if index == phase_index else ("+" if index < phase_index else "-")
        draw.text(
            (x0 + 24 + column * 145, 386 + row * 23),
            f"{marker} {phase}",
            font=small,
            fill=color,
        )

    chart = (x0 + 24, 510, x0 + PANEL_WIDTH - 20, 584)
    draw.text((chart[0], chart[1] - 23), "object height (m)", font=small, fill=MUTED)
    draw.rectangle(chart, outline=(77, 90, 105), width=1)
    if len(heights) > 1:
        low = min(heights) - 0.01
        high = max(heights) + 0.02
        points = []
        for index, height in enumerate(heights):
            px = chart[0] + (chart[2] - chart[0]) * index / (len(heights) - 1)
            py = chart[3] - (chart[3] - chart[1]) * (height - low) / max(1e-6, high - low)
            points.append((int(px), int(py)))
        draw.line(points, fill=GREEN, width=3)
    draw.text((x0 + 24, 610), f"simulation time  {sample.time:4.1f} s", font=small, fill=MUTED)
    return output

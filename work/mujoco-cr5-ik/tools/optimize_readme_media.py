"""Create compact README GIFs from the full-resolution MuJoCo recordings."""

from pathlib import Path

from PIL import Image, ImageSequence


ROOT = Path(__file__).resolve().parents[1]
RECORDINGS = {
    ROOT / "docs/media/ik-mujoco/magician/dobot_mujoco_constraint_ik.gif": ROOT
    / "docs/media/ik-mujoco/magician/dobot_mujoco_constraint_ik_readme.gif",
    ROOT / "docs/media/ik-mujoco/cr5/cr5_mujoco_constraint_ik.gif": ROOT
    / "docs/media/ik-mujoco/cr5/cr5_mujoco_constraint_ik_readme.gif",
    ROOT / "docs/media/ik-mujoco/panda/panda_mujoco_constraint_ik.gif": ROOT
    / "docs/media/ik-mujoco/panda/panda_mujoco_constraint_ik_readme.gif",
}


def compact_gif(source: Path, destination: Path) -> None:
    frames = []
    with Image.open(source) as gif:
        for index, frame in enumerate(ImageSequence.Iterator(gif)):
            if index % 2:
                continue
            frame = frame.convert("RGB")
            frame.thumbnail((800, 427), Image.Resampling.LANCZOS)
            frames.append(frame.quantize(colors=256, method=Image.Quantize.MEDIANCUT))

    if not frames:
        raise RuntimeError(f"No frames found in {source}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(
        destination,
        save_all=True,
        append_images=frames[1:],
        duration=125,
        loop=0,
        optimize=True,
        disposal=2,
    )
    print(f"{destination}: {destination.stat().st_size / 1_000_000:.2f} MB")


if __name__ == "__main__":
    for source, destination in RECORDINGS.items():
        compact_gif(source, destination)

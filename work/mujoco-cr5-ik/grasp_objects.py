"""Object registry for the CR5 grasping demo."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path


ROOT = Path(__file__).resolve().parent


@dataclass(frozen=True)
class GraspObjectSpec:
    key: str
    display_name: str
    source_name: str
    target_size_m: tuple[float, float, float]
    mass_kg: float
    collision_kind: str
    collision_size: tuple[float, ...]
    closed_qpos: float
    gripper_yaw_rad: float = 0.0


@dataclass(frozen=True)
class VisualPart:
    path: Path
    material: str
    rgba: tuple[float, float, float, float]


@dataclass(frozen=True)
class GraspObjectAssets:
    spec: GraspObjectSpec
    parts: tuple[VisualPart, ...]
    extents_m: tuple[float, float, float]


OBJECTS = {
    "tennis": GraspObjectSpec(
        "tennis", "Tennis Ball", "Tennis Ball.fbx", (0.067, 0.067, 0.067),
        0.057, "sphere", (0.0335,), -0.0185,
    ),
    "coke": GraspObjectSpec(
        "coke", "Coke Can", "Coke Can Assembly.fbx", (0.066, 0.066, 0.115),
        0.370, "cylinder", (0.033, 0.0575), -0.019,
    ),
    "rubik": GraspObjectSpec(
        "rubik", "Rubik Cube", "Rubik.fbx", (0.057, 0.057, 0.057),
        0.090, "box", (0.0285, 0.0285, 0.0285), -0.0235,
    ),
}


def available_objects() -> tuple[str, ...]:
    return tuple(OBJECTS)


def load_object_assets(key: str, root: Path | None = None) -> GraspObjectAssets:
    directory = (root or (ROOT / "meshes" / "grasp_objects")) / key
    metadata = json.loads((directory / "metadata.json").read_text(encoding="utf-8"))
    if key in OBJECTS and "closed_qpos" not in metadata:
        spec = OBJECTS[key]
    else:
        extents = tuple(float(value) for value in metadata["extents_m"])
        spec = GraspObjectSpec(
            key=key,
            display_name=metadata["display_name"],
            source_name=metadata["source"],
            target_size_m=extents,
            mass_kg=float(metadata["mass_kg"]),
            collision_kind=metadata["collision_kind"],
            collision_size=tuple(float(value) for value in metadata["collision_size"]),
            closed_qpos=float(metadata["closed_qpos"]),
            gripper_yaw_rad=float(metadata.get("gripper_yaw_rad", 0.0)),
        )
    parts = tuple(
        VisualPart(directory / part["file"], part["material"], tuple(part["rgba"]))
        for part in metadata["parts"]
    )
    return GraspObjectAssets(spec, parts, tuple(metadata["extents_m"]))

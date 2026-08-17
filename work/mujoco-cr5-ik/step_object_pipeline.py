"""STEP object import, gripper fitting, and grasp-pose sampling."""

from __future__ import annotations

import json
import hashlib
import os
import re
import shutil
import subprocess
import tempfile
from dataclasses import dataclass
from math import pi
from pathlib import Path

import numpy as np
import trimesh


TG9801_OPEN_GAP_M = 0.098
TG9801_MAX_TRAVEL_M = 0.049
TG9801_PRELOAD_M = 0.003
ROOT = Path(__file__).resolve().parent
REPOSITORY_ROOT = ROOT.parents[1]


class ObjectNotGraspableError(ValueError):
    """The model dimensions exceed the physical gripper range."""


class StepConversionError(RuntimeError):
    """The STEP file could not be tessellated into a simulation mesh."""


class WorkspaceSamplingError(ValueError):
    """The object does not fit inside the configured random grasp workspace."""


@dataclass(frozen=True)
class GripperFit:
    grasp_width_m: float
    contact_qpos: float
    closed_qpos: float
    gripper_yaw_rad: float


def grasp_strategy_warnings(extents_m: tuple[float, float, float]) -> tuple[str, ...]:
    """Return conservative warnings for the current vertical side-grasp strategy."""
    warnings = []
    if extents_m[2] < 0.025:
        warnings.append(
            "Object height is below 25 mm; a flat-on-table side grasp can collide "
            "with the table or lose the object during transfer. Use edge placement, "
            "a raised fixture, suction, or reorientation."
        )
    return tuple(warnings)


@dataclass(frozen=True)
class ImportedStepObject:
    key: str
    display_name: str
    source_path: Path
    mesh_path: Path
    metadata_path: Path
    extents_m: tuple[float, float, float]
    mass_kg: float
    gripper_fit: GripperFit


@dataclass(frozen=True)
class GraspWorkspace:
    x_range: tuple[float, float] = (0.40, 0.65)
    y_range: tuple[float, float] = (-0.20, 0.04)
    table_x_range: tuple[float, float] = (0.231, 0.831)
    table_y_range: tuple[float, float] = (-0.28, 0.28)
    table_top_z: float = 0.22
    transfer_y: float = 0.18
    edge_margin: float = 0.015


@dataclass(frozen=True)
class SampledGraspPose:
    object_position: tuple[float, float, float]
    place_position: tuple[float, float, float]


def compute_gripper_fit(extents_m: tuple[float, float, float]) -> GripperFit:
    """Fit the TG9801 to the narrower horizontal model dimension."""
    x_size, y_size, _ = extents_m
    grasp_width = min(x_size, y_size)
    yaw = 0.0 if x_size <= y_size else pi / 2
    contact_travel = (TG9801_OPEN_GAP_M - grasp_width) / 2
    if contact_travel < 0:
        raise ObjectNotGraspableError(
            f"Object grasp width {grasp_width * 1000:.1f} mm exceeds the "
            f"TG9801 open gap of {TG9801_OPEN_GAP_M * 1000:.1f} mm."
        )
    commanded_travel = min(contact_travel + TG9801_PRELOAD_M, TG9801_MAX_TRAVEL_M)
    if contact_travel > TG9801_MAX_TRAVEL_M:
        minimum_gap = max(0.0, TG9801_OPEN_GAP_M - 2 * TG9801_MAX_TRAVEL_M)
        raise ObjectNotGraspableError(
            f"Object grasp width {grasp_width * 1000:.1f} mm is smaller than "
            f"the TG9801 closed gap of {minimum_gap * 1000:.1f} mm."
        )
    return GripperFit(grasp_width, -contact_travel, -commanded_travel, yaw)


def sample_grasp_pose(
    extents_m: tuple[float, float, float],
    *,
    seed: int | None = None,
    workspace: GraspWorkspace = GraspWorkspace(),
) -> SampledGraspPose:
    """Sample a repeatable object position with a valid translated place pose."""
    half_x, half_y, half_z = (value / 2 for value in extents_m)
    x_low = max(workspace.x_range[0], workspace.table_x_range[0] + half_x + workspace.edge_margin)
    x_high = min(workspace.x_range[1], workspace.table_x_range[1] - half_x - workspace.edge_margin)
    y_low = max(workspace.y_range[0], workspace.table_y_range[0] + half_y + workspace.edge_margin)
    y_high = min(
        workspace.y_range[1],
        workspace.table_y_range[1] - half_y - workspace.edge_margin - workspace.transfer_y,
    )
    if x_low > x_high or y_low > y_high:
        raise WorkspaceSamplingError(
            f"Object extents {extents_m} do not fit inside the grasp workspace."
        )
    random = np.random.default_rng(seed)
    x = float(random.uniform(x_low, x_high))
    y = float(random.uniform(y_low, y_high))
    z = workspace.table_top_z + half_z
    object_position = (x, y, z)
    place_position = (x, y + workspace.transfer_y, z)
    return SampledGraspPose(object_position, place_position)


def _normalize_key(value: str) -> str:
    key = re.sub(r"[^a-z0-9_-]+", "-", value.strip().lower()).strip("-_")
    if not key:
        digest = hashlib.sha1(value.encode("utf-8")).hexdigest()[:10]
        return f"step-{digest}"
    return key


def resolve_step_python(explicit: Path | None = None) -> Path:
    candidates = [
        explicit,
        Path(os.environ["STEP_PYTHON"]) if os.environ.get("STEP_PYTHON") else None,
        REPOSITORY_ROOT / ".step-venv" / "Scripts" / "python.exe",
        REPOSITORY_ROOT / ".step-venv" / "bin" / "python",
    ]
    for candidate in candidates:
        if candidate is not None and candidate.is_file():
            return candidate.resolve()
    raise StepConversionError(
        "STEP runtime is missing. Run setup-step.cmd from the repository root."
    )


def _load_stl_as_meters(path: Path) -> trimesh.Trimesh:
    loaded = trimesh.load(path, force="mesh", process=False)
    if not isinstance(loaded, trimesh.Trimesh):
        raise StepConversionError(f"CadQuery produced an unsupported mesh: {path}")
    mesh = loaded.copy()
    mesh.vertices = np.asarray(mesh.vertices, dtype=float) * 0.001
    mesh.remove_unreferenced_vertices()
    return mesh


def tessellate_step_to_stl(
    source: Path,
    output: Path,
    *,
    step_python: Path | None = None,
) -> dict[str, object]:
    """Run the isolated CadQuery adapter and return exact CAD measurements."""
    source = source.resolve()
    output = output.resolve()
    python_executable = resolve_step_python(step_python)
    environment = os.environ.copy()
    environment["XDG_CACHE_HOME"] = str(
        Path(tempfile.gettempdir()) / "multimodal-step-cache"
    )
    result = subprocess.run(
        [
            str(python_executable),
            str(ROOT / "step_tessellate_worker.py"),
            str(source),
            str(output),
        ],
        capture_output=True,
        text=True,
        env=environment,
        check=False,
    )
    if result.returncode != 0:
        detail = result.stderr.strip() or result.stdout.strip() or "unknown error"
        raise StepConversionError(f"STEP conversion failed: {detail}")
    try:
        return json.loads(result.stdout.strip().splitlines()[-1])
    except (IndexError, json.JSONDecodeError) as error:
        raise StepConversionError("STEP worker returned invalid metadata.") from error


def import_step_object(
    source: Path,
    destination_root: Path,
    *,
    key: str | None = None,
    display_name: str | None = None,
    mass_kg: float = 0.10,
    step_python: Path | None = None,
) -> ImportedStepObject:
    """Import one STEP model and derive its MuJoCo and TG9801 configuration."""
    source = source.resolve()
    if source.suffix.lower() not in {".step", ".stp"}:
        raise ValueError(f"Only STEP files are supported, received: {source.name}")
    if not source.is_file():
        raise FileNotFoundError(source)
    if mass_kg <= 0:
        raise ValueError("Object mass must be positive.")

    object_key = _normalize_key(key or source.stem)
    object_name = display_name or source.stem
    output_directory = destination_root.resolve() / object_key
    with tempfile.TemporaryDirectory(prefix="step-object-") as temporary:
        temporary_stl = Path(temporary) / "object.stl"
        cad_metadata = tessellate_step_to_stl(
            source,
            temporary_stl,
            step_python=step_python,
        )
        mesh = _load_stl_as_meters(temporary_stl)

    extents = tuple(float(value) for value in mesh.extents)
    fit = compute_gripper_fit(extents)
    output_directory.mkdir(parents=True, exist_ok=True)
    mesh_path = output_directory / "object.obj"
    mesh.export(mesh_path)
    source_copy = output_directory / "source.step"
    shutil.copy2(source, source_copy)
    metadata_path = output_directory / "metadata.json"
    metadata = {
        "key": object_key,
        "display_name": object_name,
        "source": source.name,
        "source_format": "STEP",
        "source_units": "STEP units converted by OpenCascade to millimeters",
        "solids": cad_metadata["solids"],
        "extents_m": list(extents),
        "mass_kg": mass_kg,
        "grasp_width_m": fit.grasp_width_m,
        "contact_qpos": fit.contact_qpos,
        "closed_qpos": fit.closed_qpos,
        "gripper_yaw_rad": fit.gripper_yaw_rad,
        "grasp_strategy_warnings": list(grasp_strategy_warnings(extents)),
        "collision_kind": "box",
        "collision_size": [value / 2 for value in extents],
        "parts": [
            {
                "file": mesh_path.name,
                "material": "uploaded_step",
                "rgba": [0.70, 0.72, 0.75, 1.0],
                "vertices": int(len(mesh.vertices)),
                "triangles": int(len(mesh.faces)),
            }
        ],
    }
    metadata_path.write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    return ImportedStepObject(
        object_key,
        object_name,
        source_copy,
        mesh_path,
        metadata_path,
        extents,
        mass_kg,
        fit,
    )

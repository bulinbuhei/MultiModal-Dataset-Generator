"""Convert the three source FBX objects into normalized MuJoCo OBJ assets."""

from __future__ import annotations

import argparse
import json
from collections import defaultdict
from pathlib import Path

import assimp_py
import numpy as np
import trimesh

from grasp_objects import OBJECTS


FLAGS = (
    assimp_py.Process_Triangulate
    | assimp_py.Process_PreTransformVertices
    | assimp_py.Process_JoinIdenticalVertices
    | assimp_py.Process_GenSmoothNormals
)


def material_color(material: dict) -> tuple[float, float, float, float]:
    diffuse = material.get("COLOR_DIFFUSE", [0.72, 0.74, 0.76])
    return tuple(round(float(value), 4) for value in (*diffuse[:3], 1.0))


def convert_object(source: Path, output: Path, key: str) -> None:
    spec = OBJECTS[key]
    scene = assimp_py.import_file(str(source), FLAGS)
    meshes: list[tuple[np.ndarray, np.ndarray, str, tuple[float, float, float, float]]] = []
    all_vertices = []

    for imported in scene.meshes:
        vertices = np.asarray(imported.vertices, dtype=float).reshape(-1, 3)
        faces = np.asarray(imported.indices, dtype=np.int64).reshape(-1, 3)
        material = scene.materials[imported.material_index]
        color = material_color(material)
        meshes.append((vertices, faces, str(material.get("NAME", "material")), color))
        all_vertices.append(vertices)

    combined_vertices = np.vstack(all_vertices)
    raw_min = combined_vertices.min(axis=0)
    raw_max = combined_vertices.max(axis=0)
    raw_extents = raw_max - raw_min
    scale = min(
        target / extent
        for target, extent in zip(spec.target_size_m, raw_extents)
        if target > 0 and extent > 0
    )
    center = np.array(
        [(raw_min[0] + raw_max[0]) / 2, (raw_min[1] + raw_max[1]) / 2, raw_min[2]]
    )

    grouped: dict[tuple[float, float, float, float], list[trimesh.Trimesh]] = defaultdict(list)
    names: dict[tuple[float, float, float, float], set[str]] = defaultdict(set)
    for vertices, faces, material_name, color in meshes:
        normalized = (vertices - center) * scale
        grouped[color].append(trimesh.Trimesh(vertices=normalized, faces=faces, process=False))
        names[color].add(material_name)

    output.mkdir(parents=True, exist_ok=True)
    parts = []
    final_vertices = []
    for index, (color, material_meshes) in enumerate(grouped.items()):
        mesh = trimesh.util.concatenate(material_meshes)
        mesh.remove_unreferenced_vertices()
        file_name = f"{key}_part_{index:02d}.obj"
        mesh.export(output / file_name)
        final_vertices.append(mesh.vertices)
        parts.append(
            {
                "file": file_name,
                "material": ", ".join(sorted(names[color])),
                "rgba": list(color),
                "vertices": int(len(mesh.vertices)),
                "triangles": int(len(mesh.faces)),
            }
        )

    final = np.vstack(final_vertices)
    metadata = {
        "key": key,
        "display_name": spec.display_name,
        "source": spec.source_name,
        "scale_from_fbx": float(scale),
        "extents_m": (final.max(axis=0) - final.min(axis=0)).round(6).tolist(),
        "parts": parts,
    }
    (output / "metadata.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
    print(f"{key:7s} parts={len(parts):2d} extents={metadata['extents_m']} scale={scale:.8f}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path(__file__).resolve().parent / "meshes" / "grasp_objects",
    )
    args = parser.parse_args()
    for key, spec in OBJECTS.items():
        convert_object(args.source / spec.source_name, args.output / key, key)


if __name__ == "__main__":
    main()

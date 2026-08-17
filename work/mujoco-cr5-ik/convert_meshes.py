"""Convert the original CR5 COLLADA link scenes into MuJoCo OBJ meshes."""

from __future__ import annotations

import argparse
from pathlib import Path

import trimesh


MESH_NAMES = ("base_link", "Link1", "Link2", "Link3", "Link4", "Link5", "Link6")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)

    for name in MESH_NAMES:
        scene = trimesh.load_scene(args.source / f"{name}.dae", process=False)
        mesh = scene.to_geometry()
        mesh.remove_unreferenced_vertices()
        mesh.export(args.output / f"{name}.obj")
        print(
            f"{name:10s} vertices={len(mesh.vertices):7d} faces={len(mesh.faces):7d} "
            f"extents={mesh.extents.round(4)}"
        )


if __name__ == "__main__":
    main()

"""CadQuery worker used by the STEP object import pipeline."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import cadquery as cq


def tessellate_step(source: Path, output: Path) -> dict[str, object]:
    imported = cq.importers.importStep(str(source))
    shape = imported.val()
    bounds = shape.BoundingBox()
    translation = (
        -(bounds.xmin + bounds.xmax) / 2.0,
        -(bounds.ymin + bounds.ymax) / 2.0,
        -bounds.zmin,
    )
    normalized = shape.translate(translation)
    output.parent.mkdir(parents=True, exist_ok=True)
    cq.exporters.export(
        normalized,
        str(output),
        exportType="STL",
        tolerance=0.08,
        angularTolerance=0.10,
    )
    final = normalized.BoundingBox()
    return {
        "source_name": source.name,
        "solids": len(normalized.Solids()),
        "extents_mm": [final.xlen, final.ylen, final.zlen],
        "translation_mm": list(translation),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Tessellate one STEP file for MuJoCo")
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(tessellate_step(args.source.resolve(), args.output.resolve())))


if __name__ == "__main__":
    main()

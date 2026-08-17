"""Convert one STEP part to a centered, millimeter-scale STL mesh."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from step_object_pipeline import tessellate_step_to_stl


def convert(source: Path, output: Path) -> dict[str, object]:
    metadata = tessellate_step_to_stl(source, output)
    return {
        "source": str(source.resolve()),
        "output": str(output.resolve()),
        "solids": metadata["solids"],
        "translation_mm": metadata["translation_mm"],
        "size_mm": metadata["extents_mm"],
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(convert(args.source, args.output), indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

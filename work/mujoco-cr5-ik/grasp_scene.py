"""Build a CR5 grasping scene for one registered object."""

from __future__ import annotations

import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from grasp_objects import load_object_assets


ROOT = Path(__file__).resolve().parent
TABLE_TOP_Z = 0.22
OBJECT_XY = (0.531, -0.093)


def _numbers(values: tuple[float, ...] | list[float]) -> str:
    return " ".join(f"{value:.7g}" for value in values)


def build_grasp_scene(
    key: str,
    destination: Path | None = None,
    asset_root: Path | None = None,
) -> Path:
    assets = load_object_assets(key, root=asset_root)
    tree = ET.parse(ROOT / "cr5.xml")
    root = tree.getroot()
    compiler = root.find("compiler")
    assert compiler is not None
    compiler.set("meshdir", str((ROOT / "meshes").resolve()))

    option = root.find("option")
    assert option is not None
    option.set("gravity", "0 0 -9.81")
    option.set("cone", "elliptic")
    option.set("noslip_iterations", "10")

    asset_node = root.find("asset")
    worldbody = root.find("worldbody")
    equality = root.find("equality")
    assert asset_node is not None and worldbody is not None and equality is not None

    target_body = worldbody.find("./body[@name='target']")
    if target_body is not None:
        for geom in list(target_body):
            if geom.tag == "geom":
                target_body.remove(geom)

    for index, part in enumerate(assets.parts):
        material_name = f"object_{key}_material_{index}"
        mesh_name = f"object_{key}_mesh_{index}"
        ET.SubElement(
            asset_node,
            "material",
            name=material_name,
            rgba=_numbers(list(part.rgba)),
            specular="0.22",
            shininess="0.30",
        )
        ET.SubElement(
            asset_node,
            "mesh",
            name=mesh_name,
            file=part.path.resolve().as_posix(),
            inertia="shell",
        )

    ET.SubElement(
        worldbody,
        "geom",
        name="grasp_table",
        type="box",
        pos="0.531 0 0.20",
        size="0.30 0.28 0.02",
        rgba="0.34 0.38 0.41 1",
        friction="1.2 0.01 0.001",
        contype="1",
        conaffinity="1",
    )

    half_height = assets.extents_m[2] / 2
    object_body = ET.SubElement(
        worldbody,
        "body",
        name="grasp_object",
        pos=_numbers([OBJECT_XY[0], OBJECT_XY[1], TABLE_TOP_Z + half_height]),
    )
    ET.SubElement(object_body, "freejoint", name="object_free")
    for index, _part in enumerate(assets.parts):
        ET.SubElement(
            object_body,
            "geom",
            name=f"object_visual_{index}",
            type="mesh",
            mesh=f"object_{key}_mesh_{index}",
            material=f"object_{key}_material_{index}",
            pos=_numbers([0.0, 0.0, -half_height]),
            contype="0",
            conaffinity="0",
            density="0",
        )
    ET.SubElement(
        object_body,
        "geom",
        name="object_collision",
        type=assets.spec.collision_kind,
        size=_numbers(list(assets.spec.collision_size)),
        mass=f"{assets.spec.mass_kg:.6g}",
        rgba="0 0 0 0",
        friction="1.3 0.02 0.002",
        condim="6",
        contype="1",
        conaffinity="1",
    )

    for element in list(equality):
        if element.get("name") in {"finger_left_display_open", "finger_right_display_open"}:
            equality.remove(element)
    ET.SubElement(
        equality,
        "joint",
        name="finger_mirror",
        joint1="finger_left",
        joint2="finger_right",
        polycoef="0 -1 0 0 0",
        solref="0.004 1",
    )
    ET.SubElement(
        equality,
        "weld",
        name="object_grasp_weld",
        body1="tcp_link",
        body2="grasp_object",
        active="false",
        relpose="0 0 0 1 0 0 0",
        solref="0.006 1",
        solimp="0.97 0.997 0.001",
    )

    actuator = root.find("actuator")
    if actuator is None:
        actuator = ET.SubElement(root, "actuator")
    ET.SubElement(
        actuator,
        "position",
        name="gripper_position",
        joint="finger_left",
        kp="2000",
        kv="70",
        ctrlrange="-0.049 0",
        forcerange="-100 100",
    )

    if destination is None:
        destination = ROOT / "generated" / f"cr5_grasp_{key}.xml"
    destination.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{destination.stem}-",
        suffix=".xml",
        dir=destination.parent,
    )
    os.close(descriptor)
    temporary_path = Path(temporary_name)
    try:
        tree.write(temporary_path, encoding="utf-8", xml_declaration=True)
        os.replace(temporary_path, destination)
    finally:
        temporary_path.unlink(missing_ok=True)
    return destination

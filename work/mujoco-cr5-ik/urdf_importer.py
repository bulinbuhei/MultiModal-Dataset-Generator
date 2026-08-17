"""Import a URDF robot, infer its arm chain, and inject constraint-based IK."""

from __future__ import annotations

import hashlib
import json
import math
import re
import shutil
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Iterable

import mujoco
import numpy as np
import trimesh


MOVABLE_TYPES = {"revolute", "continuous", "prismatic"}
TCP_HINTS = (
    "grasptarget", "grasp_target", "tool0", "tool_tip", "tcp_link", "tcp",
    "ee_link", "end_effector", "flange", "wrist", "hand",
)


@dataclass(frozen=True)
class UrdfJoint:
    name: str
    kind: str
    parent: str
    child: str
    lower: float | None
    upper: float | None


@dataclass(frozen=True)
class RobotAnalysis:
    robot_name: str
    base_link: str
    tip_link: str
    chain_links: tuple[str, ...]
    chain_joints: tuple[UrdfJoint, ...]
    arm_joints: tuple[UrdfJoint, ...]
    leaf_links: tuple[str, ...]
    ik_constraint: str
    warnings: tuple[str, ...]

    def as_dict(self) -> dict:
        return {
            "robot_name": self.robot_name,
            "base_link": self.base_link,
            "tip_link": self.tip_link,
            "chain_links": list(self.chain_links),
            "chain_joints": [joint.name for joint in self.chain_joints],
            "arm_joints": [joint.name for joint in self.arm_joints],
            "arm_dof": len(self.arm_joints),
            "leaf_links": list(self.leaf_links),
            "ik_constraint": self.ik_constraint,
            "warnings": list(self.warnings),
        }


def _slug(value: str) -> str:
    normalized = re.sub(r"[^a-zA-Z0-9_-]+", "-", value.strip()).strip("-").lower()
    return normalized or "robot-" + hashlib.sha1(value.encode("utf-8")).hexdigest()[:10]


def _inertial_is_complete(link: ET.Element) -> bool:
    inertial = link.find("inertial")
    return (
        inertial is not None
        and inertial.find("mass") is not None
        and inertial.find("inertia") is not None
    )


def _ensure_dynamic_link_inertias(root: ET.Element, analysis: RobotAnalysis) -> list[str]:
    """Add a tiny fallback inertia only where MuJoCo needs one for a moving link."""
    warnings: list[str] = []
    movable_children = {joint.child for joint in analysis.arm_joints}
    for link_name in movable_children:
        link = root.find(f"link[@name='{link_name}']")
        assert link is not None
        if _inertial_is_complete(link):
            continue
        inertial = link.find("inertial")
        if inertial is not None:
            link.remove(inertial)
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "origin", xyz="0 0 0", rpy="0 0 0")
        ET.SubElement(inertial, "mass", value="0.001")
        ET.SubElement(
            inertial, "inertia", ixx="1e-6", ixy="0", ixz="0",
            iyy="1e-6", iyz="0", izz="1e-6",
        )
        warnings.append(
            f"Link '{link_name}' had no complete inertia; a 1 g placeholder was inserted. "
            "Replace it with manufacturer inertial data before trusting force/torque results."
        )
    return warnings


def _joint_from_element(element: ET.Element) -> UrdfJoint:
    parent = element.find("parent")
    child = element.find("child")
    if parent is None or child is None:
        raise ValueError(f"URDF joint '{element.get('name')}' has no parent or child link.")
    limit = element.find("limit")
    lower = float(limit.get("lower")) if limit is not None and limit.get("lower") else None
    upper = float(limit.get("upper")) if limit is not None and limit.get("upper") else None
    return UrdfJoint(
        name=element.get("name", ""),
        kind=element.get("type", "fixed"),
        parent=parent.get("link", ""),
        child=child.get("link", ""),
        lower=lower,
        upper=upper,
    )


def analyze_urdf(
    urdf_path: Path,
    *,
    base_link: str | None = None,
    tip_link: str | None = None,
    ik_constraint: str = "auto",
) -> tuple[ET.ElementTree, RobotAnalysis]:
    tree = ET.parse(urdf_path)
    root = tree.getroot()
    if root.tag != "robot":
        raise ValueError("Expected a URDF <robot> root element.")
    if root.find(".//xacro:include", {"xacro": "http://www.ros.org/wiki/xacro"}) is not None:
        raise ValueError("Unexpanded Xacro is not supported. Export it to a .urdf file first.")
    links = {element.get("name", "") for element in root.findall("link")}
    if not links:
        raise ValueError("URDF contains no links.")
    joints = [_joint_from_element(element) for element in root.findall("joint")]
    for joint in joints:
        if joint.parent not in links or joint.child not in links:
            raise ValueError(f"Joint '{joint.name}' references a missing link.")
    by_child = {joint.child: joint for joint in joints}
    children: dict[str, list[UrdfJoint]] = {link: [] for link in links}
    for joint in joints:
        if joint.child in by_child and by_child[joint.child] is not joint:
            raise ValueError(f"Link '{joint.child}' has more than one parent; URDF must be a tree.")
        children[joint.parent].append(joint)
    roots = sorted(links - set(by_child))
    if len(roots) != 1:
        raise ValueError(f"URDF must have exactly one root link; found {roots}.")
    selected_base = base_link or roots[0]
    if selected_base not in links:
        raise ValueError(f"Unknown base link '{selected_base}'.")

    def path_to(link: str) -> tuple[list[str], list[UrdfJoint]] | None:
        path_links = [link]
        path_joints: list[UrdfJoint] = []
        cursor = link
        visited = set()
        while cursor != selected_base:
            if cursor in visited or cursor not in by_child:
                return None
            visited.add(cursor)
            joint = by_child[cursor]
            path_joints.append(joint)
            cursor = joint.parent
            path_links.append(cursor)
        return list(reversed(path_links)), list(reversed(path_joints))

    leaves = sorted(link for link in links if not children[link])
    candidates = [link for link in links if path_to(link) is not None and link != selected_base]
    if not candidates:
        raise ValueError(f"No link is reachable below base link '{selected_base}'.")

    def score(link: str) -> tuple[int, int, int, int, str]:
        path = path_to(link)
        assert path is not None
        path_joints = path[1]
        movable = sum(joint.kind in MOVABLE_TYPES for joint in path_joints)
        revolute = sum(joint.kind in {"revolute", "continuous"} for joint in path_joints)
        lower = link.lower()
        hint = max((len(TCP_HINTS) - index for index, token in enumerate(TCP_HINTS) if token in lower), default=0)
        is_leaf = int(link in leaves)
        # Prefer explicit TCP names, then the deepest revolute arm. Prismatic-only
        # finger branches lose to the fixed TCP branch of the same arm.
        return hint, revolute, movable, is_leaf, link

    selected_tip = tip_link or max(candidates, key=score)
    if selected_tip not in links:
        raise ValueError(f"Unknown tip link '{selected_tip}'.")
    path = path_to(selected_tip)
    if path is None:
        raise ValueError(f"Tip link '{selected_tip}' is not below base link '{selected_base}'.")
    chain_links, chain_joints = path
    arm_joints = [joint for joint in chain_joints if joint.kind in MOVABLE_TYPES]
    if not arm_joints:
        raise ValueError("Selected base-to-tip chain has no controllable joints.")
    if ik_constraint not in {"auto", "position", "full_pose"}:
        raise ValueError("ik_constraint must be auto, position, or full_pose.")
    selected_constraint = (
        "full_pose" if len(arm_joints) >= 6 else "position"
    ) if ik_constraint == "auto" else ik_constraint
    warnings: list[str] = []
    if len(arm_joints) < 3:
        warnings.append("The selected chain has fewer than three movable joints; 3D position IK may be underactuated.")
    if selected_constraint == "full_pose" and len(arm_joints) < 6:
        warnings.append("Full-pose IK was forced on a chain with fewer than six movable joints.")
    if len(arm_joints) > 6:
        warnings.append("Redundant arm detected; passive joint springs will bias the solution toward home_qpos.")
    return tree, RobotAnalysis(
        robot_name=root.get("name", urdf_path.stem),
        base_link=selected_base,
        tip_link=selected_tip,
        chain_links=tuple(chain_links),
        chain_joints=tuple(chain_joints),
        arm_joints=tuple(arm_joints),
        leaf_links=tuple(leaves),
        ik_constraint=selected_constraint,
        warnings=tuple(warnings),
    )


def _resolve_mesh(
    reference: str,
    urdf_dir: Path,
    package_roots: Iterable[Path],
    mesh_roots: Iterable[Path],
) -> Path:
    reference = reference.replace("\\", "/")
    candidates: list[Path] = []
    if reference.startswith("package://"):
        package_path = Path(reference[len("package://"):])
        parts = package_path.parts
        for root in package_roots:
            root = root.resolve()
            candidates.extend((root / package_path, root / Path(*parts[1:])))
    elif reference.startswith("file://"):
        candidates.append(Path(reference[len("file://"):]))
    else:
        path = Path(reference)
        candidates.extend((path, urdf_dir / path))
        reference_parts = [part.lower() for part in path.parts if part not in {".", ".."}]
        for root in mesh_roots:
            root = root.resolve()
            candidates.append(root / path.name)
            for length in range(min(len(reference_parts), 5), 1, -1):
                candidates.append(root / Path(*reference_parts[-length:]))
    for candidate in candidates:
        if candidate.is_file():
            return candidate.resolve()
    basename = Path(reference).name.lower()
    matches: list[Path] = []
    for root in [urdf_dir, *package_roots, *mesh_roots]:
        if root.is_dir():
            matches.extend(path.resolve() for path in root.rglob("*") if path.is_file() and path.name.lower() == basename)
    unique = list(dict.fromkeys(matches))
    if len(unique) == 1:
        return unique[0]
    if len(unique) > 1:
        raise ValueError(f"Mesh '{reference}' is ambiguous. Supply a narrower --mesh-root or --package-root.")
    raise FileNotFoundError(
        f"Cannot resolve mesh '{reference}'. Supply --package-root or --mesh-root for its asset tree."
    )


def _copy_mesh_bundle(source: Path, destination: Path) -> Path:
    destination.mkdir(parents=True, exist_ok=True)
    if source.suffix.lower() == ".dae":
        loaded = trimesh.load(source, force="scene", process=False)
        meshes = [geometry.copy() for geometry in loaded.geometry.values()]
        if not meshes:
            raise ValueError(f"Collada mesh contains no geometry: {source}")
        combined = trimesh.util.concatenate(meshes)
        target = destination / f"{source.stem}.obj"
        combined.export(target)
        return target
    target = destination / source.name
    shutil.copy2(source, target)
    dependencies: set[Path] = set()
    if source.suffix.lower() == ".obj":
        for line in source.read_text(encoding="utf-8", errors="ignore").splitlines():
            if line.lower().startswith("mtllib "):
                dependencies.add((source.parent / line.split(maxsplit=1)[1].strip()).resolve())
    elif source.suffix.lower() == ".dae":
        try:
            dae = ET.parse(source)
            for element in dae.iter():
                if element.tag.endswith("init_from") and element.text:
                    dependency = (source.parent / element.text.strip()).resolve()
                    if dependency.is_file():
                        dependencies.add(dependency)
        except ET.ParseError:
            pass
    for dependency in list(dependencies):
        if dependency.is_file():
            shutil.copy2(dependency, destination / dependency.name)
            if dependency.suffix.lower() == ".mtl":
                for line in dependency.read_text(encoding="utf-8", errors="ignore").splitlines():
                    tokens = line.split()
                    if tokens and tokens[0].lower().startswith("map_") and len(tokens) > 1:
                        texture = (dependency.parent / tokens[-1]).resolve()
                        if texture.is_file():
                            shutil.copy2(texture, destination / texture.name)
    return target


def stage_urdf_assets(
    tree: ET.ElementTree,
    source_path: Path,
    destination: Path,
    *,
    package_roots: Iterable[Path] = (),
    mesh_roots: Iterable[Path] = (),
) -> tuple[Path, list[dict]]:
    destination.mkdir(parents=True, exist_ok=True)
    root = tree.getroot()
    assets: list[dict] = []
    staged_sources: dict[Path, Path] = {}
    for index, mesh in enumerate(root.findall(".//mesh")):
        reference = mesh.get("filename")
        if not reference:
            continue
        source = _resolve_mesh(reference, source_path.parent, package_roots, mesh_roots)
        if source not in staged_sources:
            staged_sources[source] = _copy_mesh_bundle(
                source, destination / "assets" / f"mesh_{len(staged_sources):03d}"
            )
        copied = staged_sources[source]
        relative = copied.relative_to(destination).as_posix()
        mesh.set("filename", relative)
        assets.append({"source_reference": reference, "resolved_source": str(source), "staged_path": relative})
    # MuJoCo-specific compiler settings are valid URDF extensions.
    mujoco_node = root.find("mujoco")
    if mujoco_node is None:
        mujoco_node = ET.SubElement(root, "mujoco")
    compiler = mujoco_node.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(mujoco_node, "compiler")
    compiler.set("balanceinertia", "true")
    compiler.set("discardvisual", "false")
    compiler.set("fusestatic", "false")
    staged = destination / "source.urdf"
    tree.write(staged, encoding="utf-8", xml_declaration=True)
    return staged, assets


def _home_for_joint(joint: UrdfJoint) -> float:
    if joint.kind == "continuous":
        return 0.0
    lower = joint.lower
    upper = joint.upper
    if lower is None or upper is None:
        return 0.0
    if lower <= 0.0 <= upper:
        # Avoid a singular-looking zero posture when both limits are asymmetric.
        if joint.kind == "revolute" and abs(lower + upper) > 0.5:
            return 0.5 * (lower + upper)
        return 0.0
    return 0.5 * (lower + upper)


def _find_body(root: ET.Element, name: str) -> ET.Element | None:
    return root.find(f".//body[@name='{name}']")


def compile_and_inject_ik(
    staged_urdf: Path,
    output_mjcf: Path,
    analysis: RobotAnalysis,
    *,
    home_qpos: Iterable[float] | None = None,
) -> dict:
    imported_model = mujoco.MjModel.from_xml_path(str(staged_urdf))
    raw_mjcf = output_mjcf.with_name("model.imported.xml")
    mujoco.mj_saveLastXML(str(raw_mjcf), imported_model)
    tree = ET.parse(raw_mjcf)
    root = tree.getroot()
    worldbody = root.find("worldbody")
    if worldbody is None:
        raise ValueError("Converted MJCF contains no worldbody.")
    tip_body = _find_body(root, analysis.tip_link)
    if tip_body is None:
        raise ValueError(
            f"MuJoCo fused or renamed tip body '{analysis.tip_link}'. Try another --tip-link."
        )
    ET.SubElement(tip_body, "site", name="ik_tip", pos="0 0 0", size="0.012", rgba="0.08 0.9 0.48 1")
    home_values = list(home_qpos) if home_qpos is not None else [_home_for_joint(joint) for joint in analysis.arm_joints]
    if len(home_values) != len(analysis.arm_joints):
        raise ValueError(f"Expected {len(analysis.arm_joints)} home values, got {len(home_values)}.")
    for joint, home in zip(analysis.arm_joints, home_values):
        joint_node = root.find(f".//joint[@name='{joint.name}']")
        if joint_node is None:
            raise ValueError(f"Converted MJCF is missing arm joint '{joint.name}'.")
        joint_node.set("damping", joint_node.get("damping", "0.7"))
        joint_node.set("armature", joint_node.get("armature", "0.02"))
        joint_node.set("frictionloss", joint_node.get("frictionloss", "0.01"))
        if len(analysis.arm_joints) > 6:
            joint_node.set("stiffness", joint_node.get("stiffness", "0.15"))
            joint_node.set("springref", f"{home:.9g}")
    target = ET.SubElement(worldbody, "body", name="ik_target", mocap="true", pos="0 0 0")
    ET.SubElement(target, "geom", type="sphere", size="0.025", rgba="0.95 0.16 0.12 0.45", contype="0", conaffinity="0", mass="0.001")
    equality = root.find("equality")
    if equality is None:
        equality = ET.SubElement(root, "equality")
    if analysis.ik_constraint == "full_pose":
        ET.SubElement(
            equality, "weld", name="ik_target_constraint", body1="ik_target",
            body2=analysis.tip_link, relpose="0 0 0 1 0 0 0",
            solref="0.008 1", solimp="0.95 0.99 0.001",
        )
    else:
        ET.SubElement(
            equality, "connect", name="ik_target_constraint", body1="ik_target",
            body2=analysis.tip_link, anchor="0 0 0", solref="0.008 1",
            solimp="0.95 0.99 0.001",
        )
    visual = root.find("visual")
    if visual is None:
        visual = ET.SubElement(root, "visual")
    global_node = visual.find("global")
    if global_node is None:
        global_node = ET.SubElement(visual, "global")
    global_node.set("offwidth", "1280")
    global_node.set("offheight", "720")
    output_mjcf.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output_mjcf, encoding="utf-8", xml_declaration=True)

    final_model = mujoco.MjModel.from_xml_path(str(output_mjcf))
    data = mujoco.MjData(final_model)
    for joint, value in zip(analysis.arm_joints, home_values):
        joint_id = final_model.joint(joint.name).id
        data.qpos[final_model.jnt_qposadr[joint_id]] = value
    mujoco.mj_forward(final_model, data)
    tip_body_id = final_model.body(analysis.tip_link).id
    target_mocap_id = final_model.body("ik_target").mocapid[0]
    data.mocap_pos[target_mocap_id] = data.xpos[tip_body_id]
    data.mocap_quat[target_mocap_id] = data.xquat[tip_body_id]
    mujoco.mj_forward(final_model, data)
    return {
        "model_nq": final_model.nq,
        "model_nv": final_model.nv,
        "home_qpos": home_values,
        "initial_tip_position_m": data.xpos[tip_body_id].round(8).tolist(),
        "initial_tip_quaternion_wxyz": data.xquat[tip_body_id].round(8).tolist(),
    }


def validate_generated_robot(robot_directory: Path, *, duration_s: float = 2.0) -> dict:
    config_path = robot_directory / "robot_config.json"
    config = json.loads(config_path.read_text(encoding="utf-8"))
    model = mujoco.MjModel.from_xml_path(str(robot_directory / config["model"]))
    data = mujoco.MjData(model)
    for joint_name, value in zip(config["arm_joints"], config["home_qpos"]):
        joint_id = model.joint(joint_name).id
        data.qpos[model.jnt_qposadr[joint_id]] = value
    mujoco.mj_forward(model, data)
    tip_site_id = model.site("ik_tip").id
    target_body = model.body("ik_target")
    mocap_id = int(target_body.mocapid[0])
    initial_position = data.site_xpos[tip_site_id].copy()
    initial_quaternion = data.xquat[model.body(config["tip_link"]).id].copy()
    data.mocap_pos[mocap_id] = initial_position
    data.mocap_quat[mocap_id] = initial_quaternion
    mujoco.mj_forward(model, data)

    jacobian = np.zeros((3, model.nv))
    mujoco.mj_jacSite(model, data, jacobian, None, tip_site_id)
    columns = []
    for joint_name in config["arm_joints"]:
        joint_id = model.joint(joint_name).id
        dof_address = int(model.jnt_dofadr[joint_id])
        columns.append(jacobian[:, dof_address])
    arm_jacobian = np.column_stack(columns)
    u, singular_values, _ = np.linalg.svd(arm_jacobian, full_matrices=False)
    rank = int(np.sum(singular_values > 1e-5))
    if rank == 0:
        result = {
            "status": "failed", "reason": "The translational Jacobian has zero rank at home_qpos.",
            "jacobian_rank": rank, "singular_values": singular_values.round(8).tolist(),
        }
    else:
        displacement = u[:, 0] * 0.025
        target_position = initial_position + displacement
        data.mocap_pos[mocap_id] = target_position
        steps = max(1, round(duration_s / model.opt.timestep))
        max_speed = 0.0
        for _ in range(steps):
            mujoco.mj_step(model, data)
            max_speed = max(max_speed, float(np.max(np.abs(data.qvel))))
        final_position = data.site_xpos[tip_site_id].copy()
        error = float(np.linalg.norm(target_position - final_position))
        motion = float(np.linalg.norm(final_position - initial_position))
        stable = bool(np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all())
        threshold = 0.012 if config["ik_constraint"] == "full_pose" else 0.008
        result = {
            "status": "passed" if stable and error <= threshold and motion >= 0.010 else "failed",
            "stable": stable,
            "jacobian_rank": rank,
            "singular_values": singular_values.round(8).tolist(),
            "requested_displacement_m": displacement.round(8).tolist(),
            "achieved_motion_m": round(motion, 8),
            "final_position_error_m": round(error, 8),
            "maximum_joint_speed": round(max_speed, 8),
            "duration_s": duration_s,
        }
    (robot_directory / "validation.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    config["validation"] = result["status"]
    config_path.write_text(json.dumps(config, indent=2), encoding="utf-8")
    return result


def import_urdf_robot(
    urdf_path: Path,
    output_root: Path,
    *,
    key: str | None = None,
    base_link: str | None = None,
    tip_link: str | None = None,
    ik_constraint: str = "auto",
    package_roots: Iterable[Path] = (),
    mesh_roots: Iterable[Path] = (),
    home_qpos: Iterable[float] | None = None,
) -> Path:
    urdf_path = urdf_path.resolve()
    if not urdf_path.is_file():
        raise FileNotFoundError(urdf_path)
    tree, analysis = analyze_urdf(
        urdf_path, base_link=base_link, tip_link=tip_link, ik_constraint=ik_constraint
    )
    inertia_warnings = _ensure_dynamic_link_inertias(tree.getroot(), analysis)
    if inertia_warnings:
        analysis = replace(analysis, warnings=analysis.warnings + tuple(inertia_warnings))
    robot_key = _slug(key or analysis.robot_name)
    destination = output_root.resolve() / robot_key
    if destination.exists() and any(destination.iterdir()):
        raise FileExistsError(f"Robot directory is not empty: {destination}")
    staged_urdf, assets = stage_urdf_assets(
        tree, urdf_path, destination,
        package_roots=[Path(value) for value in package_roots],
        mesh_roots=[Path(value) for value in mesh_roots],
    )
    runtime = compile_and_inject_ik(
        staged_urdf, destination / "model.xml", analysis, home_qpos=home_qpos
    )
    config = {
        "format": "mujoco-auto-ik-robot-v1",
        "key": robot_key,
        "source_urdf": str(urdf_path),
        **analysis.as_dict(),
        **runtime,
        "assets": assets,
        "model": "model.xml",
        "validation": "not_run",
    }
    (destination / "robot_config.json").write_text(json.dumps(config, indent=2), encoding="utf-8")
    validation = validate_generated_robot(destination)
    if validation["status"] != "passed":
        raise ValueError(
            f"URDF converted, but automatic IK validation failed: {validation}. "
            f"Inspect {destination / 'validation.json'} and override --tip-link/--home if needed."
        )
    return destination

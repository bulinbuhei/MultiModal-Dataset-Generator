"""Synchronized multimodal dataset capture for the CR5 grasp scene."""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import mujoco
import numpy as np
from PIL import Image

from grasp_demo import CR5GraspDemo, GraspSample


SUPPORTED_MODALITIES = frozenset({"rgb", "depth", "seg", "state"})
ARM_JOINTS = tuple(f"joint{index}" for index in range(1, 7))
GRIPPER_JOINTS = ("finger_left", "finger_right")


@dataclass(frozen=True)
class CameraConfig:
    name: str
    lookat: tuple[float, float, float]
    distance: float
    azimuth: float
    elevation: float
    fovy: float = 45.0

    def make_mujoco_camera(self) -> mujoco.MjvCamera:
        camera = mujoco.MjvCamera()
        camera.type = mujoco.mjtCamera.mjCAMERA_FREE
        camera.lookat[:] = self.lookat
        camera.distance = self.distance
        camera.azimuth = self.azimuth
        camera.elevation = self.elevation
        return camera

    def as_dict(self) -> dict:
        return {
            "name": self.name,
            "lookat_m": list(self.lookat),
            "distance_m": self.distance,
            "azimuth_deg": self.azimuth,
            "elevation_deg": self.elevation,
            "vertical_fov_deg": self.fovy,
        }


CAMERA_PRESETS = {
    "front": CameraConfig("front", (0.40, 0.04, 0.36), 1.05, 155.0, -22.0),
    "left": CameraConfig("left", (0.40, 0.02, 0.36), 1.05, 125.0, -22.0),
    "right": CameraConfig("right", (0.40, 0.02, 0.36), 1.05, 215.0, -22.0),
    "top": CameraConfig("top", (0.38, 0.00, 0.22), 1.25, 180.0, -89.0),
}


def parse_modalities(values: str | Iterable[str]) -> tuple[str, ...]:
    if isinstance(values, str):
        tokens = values.replace(",", " ").split()
    else:
        tokens = list(values)
    result = tuple(dict.fromkeys(token.strip().lower() for token in tokens if token.strip()))
    unknown = set(result) - SUPPORTED_MODALITIES
    if unknown:
        raise ValueError(f"Unsupported modalities: {', '.join(sorted(unknown))}")
    if not result:
        raise ValueError("At least one modality is required.")
    return result


def load_camera_configs(names: Iterable[str], config_path: Path | None = None) -> list[CameraConfig]:
    cameras: list[CameraConfig] = []
    for name in names:
        key = name.lower()
        if key not in CAMERA_PRESETS:
            raise ValueError(f"Unknown camera preset '{name}'. Choose from {sorted(CAMERA_PRESETS)}.")
        cameras.append(CAMERA_PRESETS[key])
    if config_path is not None:
        payload = json.loads(config_path.read_text(encoding="utf-8"))
        entries = payload.get("cameras", payload) if isinstance(payload, dict) else payload
        for entry in entries:
            cameras.append(
                CameraConfig(
                    name=str(entry["name"]),
                    lookat=tuple(map(float, entry["lookat_m"])),
                    distance=float(entry["distance_m"]),
                    azimuth=float(entry["azimuth_deg"]),
                    elevation=float(entry["elevation_deg"]),
                    fovy=float(entry.get("vertical_fov_deg", 45.0)),
                )
            )
    unique = {camera.name: camera for camera in cameras}
    if not unique:
        raise ValueError("At least one camera is required.")
    return list(unique.values())


def _matrix_pose(position: np.ndarray, quaternion: np.ndarray) -> list[list[float]]:
    rotation = np.empty(9)
    mujoco.mju_quat2Mat(rotation, quaternion)
    matrix = np.eye(4)
    matrix[:3, :3] = rotation.reshape(3, 3)
    matrix[:3, 3] = position
    return matrix.round(8).tolist()


def _camera_calibration(
    renderer: mujoco.Renderer, config: CameraConfig, width: int, height: int
) -> dict:
    scene_camera = renderer.scene.camera[0]
    # MuJoCo stores left/right GL cameras even for monoscopic rendering. The
    # rendered pinhole viewpoint is their midpoint.
    position = np.mean([renderer.scene.camera[index].pos for index in range(2)], axis=0)
    forward = np.asarray(scene_camera.forward, dtype=float)
    up = np.asarray(scene_camera.up, dtype=float)
    forward /= np.linalg.norm(forward)
    up /= np.linalg.norm(up)
    right = np.cross(forward, up)
    right /= np.linalg.norm(right)
    down = -up
    world_to_camera = np.eye(4)
    world_to_camera[:3, :3] = np.vstack((right, down, forward))
    world_to_camera[:3, 3] = -world_to_camera[:3, :3] @ position
    camera_to_world = np.linalg.inv(world_to_camera)
    focal = 0.5 * height / math.tan(math.radians(config.fovy) / 2.0)
    intrinsics = np.array(
        [[focal, 0.0, width / 2.0], [0.0, focal, height / 2.0], [0.0, 0.0, 1.0]]
    )
    return {
        **config.as_dict(),
        "width_px": width,
        "height_px": height,
        "pixel_convention": "origin top-left; camera axes +X right, +Y down, +Z forward",
        "intrinsic_matrix": intrinsics.round(8).tolist(),
        "world_to_camera": world_to_camera.round(8).tolist(),
        "camera_to_world": camera_to_world.round(8).tolist(),
        "depth_unit": "metres",
    }


class DatasetCapture:
    """Capture images and robot state from the exact same MuJoCo timestep."""

    def __init__(
        self,
        demo: CR5GraspDemo,
        output: Path,
        *,
        cameras: Iterable[CameraConfig],
        modalities: str | Iterable[str] = ("rgb", "depth", "seg", "state"),
        width: int = 640,
        height: int = 480,
    ):
        if width <= 0 or height <= 0:
            raise ValueError("Capture width and height must be positive.")
        self.demo = demo
        self.output = output.resolve()
        self.cameras = list(cameras)
        if not self.cameras:
            raise ValueError("At least one camera is required.")
        self.modalities = parse_modalities(modalities)
        self.width = width
        self.height = height
        self.renderer = mujoco.Renderer(demo.model, height=height, width=width)
        self.output.mkdir(parents=True, exist_ok=True)
        self.state_dir = self.output / "state"
        self.frames_path = self.state_dir / "frames.jsonl"
        self.trajectory_path = self.state_dir / "trajectory.csv"
        self.frame_count = 0
        self.phase_counts: dict[str, int] = {}
        self.joint_names = ARM_JOINTS + GRIPPER_JOINTS
        self.joint_qpos_addresses = [
            int(demo.model.jnt_qposadr[demo.model.joint(name).id]) for name in self.joint_names
        ]
        self.joint_dof_addresses = [
            int(demo.model.jnt_dofadr[demo.model.joint(name).id]) for name in self.joint_names
        ]
        self.object_geom_ids = {
            geom_id
            for geom_id in range(demo.model.ngeom)
            if (mujoco.mj_id2name(demo.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or "").startswith(
                "object_visual_"
            )
        }
        self.wrist_force_sensor_id = demo.model.sensor("wrist_force").id
        self.wrist_torque_sensor_id = demo.model.sensor("wrist_torque").id
        self._trajectory_file = None
        self._frames_file = None
        self._csv = None
        if "state" in self.modalities:
            self.state_dir.mkdir(exist_ok=True)
            self._trajectory_file = self.trajectory_path.open("w", newline="", encoding="utf-8")
            fields = ["frame", "time_s", "phase"]
            fields += [f"{name}_position" for name in self.joint_names]
            fields += [f"{name}_velocity" for name in self.joint_names]
            fields += ["tcp_x", "tcp_y", "tcp_z", "object_x", "object_y", "object_z"]
            fields += ["wrist_fx", "wrist_fy", "wrist_fz", "wrist_tx", "wrist_ty", "wrist_tz"]
            fields += ["gripper_contact_force_n", "left_contact", "right_contact", "grasp_active"]
            self._csv = csv.DictWriter(self._trajectory_file, fieldnames=fields)
            self._csv.writeheader()
            self._frames_file = self.frames_path.open("w", encoding="utf-8")
        self._prepare_camera_directories()
        self._write_initial_metadata()

    def _prepare_camera_directories(self) -> None:
        for config in self.cameras:
            camera_root = self.output / "cameras" / config.name
            for modality in set(self.modalities) & {"rgb", "depth", "seg"}:
                (camera_root / modality).mkdir(parents=True, exist_ok=True)

    def _write_initial_metadata(self) -> None:
        metadata = {
            "format": "cr5-multimodal-capture-v1",
            "synchronization": "All modalities sharing a frame index are rendered from one MuJoCo state.",
            "robot": "Dobot CR5 with TG9801 gripper",
            "object_key": self.demo.object_key,
            "object_name": self.demo.spec.display_name,
            "object_extents_m": list(self.demo.assets.extents_m),
            "object_mass_kg": self.demo.spec.mass_kg,
            "grasp_mode": self.demo.grasp_mode,
            "domain_randomization": (
                self.demo.domain_randomization.as_dict()
                if self.demo.domain_randomization is not None
                else None
            ),
            "physics_timestep_s": float(self.demo.model.opt.timestep),
            "modalities": list(self.modalities),
            "joint_names": list(self.joint_names),
            "camera_names": [camera.name for camera in self.cameras],
            "frame_count": 0,
        }
        (self.output / "metadata.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")

    def _state_record(self, frame: int, sample: GraspSample, camera_data: dict) -> dict:
        def sensor_values(sensor_id: int) -> list[float]:
            address = int(self.demo.model.sensor_adr[sensor_id])
            dimension = int(self.demo.model.sensor_dim[sensor_id])
            return [float(value) for value in self.demo.data.sensordata[address:address + dimension]]

        joint_position = {
            name: float(self.demo.data.qpos[address])
            for name, address in zip(self.joint_names, self.joint_qpos_addresses)
        }
        joint_velocity = {
            name: float(self.demo.data.qvel[address])
            for name, address in zip(self.joint_names, self.joint_dof_addresses)
        }
        joint_constraint_force = {
            name: float(self.demo.data.qfrc_constraint[address])
            for name, address in zip(self.joint_names, self.joint_dof_addresses)
        }
        object_position = self.demo.data.xpos[self.demo.object_body_id]
        object_quaternion = self.demo.data.xquat[self.demo.object_body_id]
        tcp_position = self.demo.data.site_xpos[self.demo.tip_site_id]
        tcp_rotation = self.demo.data.site_xmat[self.demo.tip_site_id].reshape(3, 3)
        tcp_matrix = np.eye(4)
        tcp_matrix[:3, :3] = tcp_rotation
        tcp_matrix[:3, 3] = tcp_position
        return {
            "frame": frame,
            "time_s": sample.time,
            "phase": sample.phase,
            "joint_position": joint_position,
            "joint_velocity": joint_velocity,
            "joint_constraint_force": joint_constraint_force,
            "actuator_control": [float(value) for value in self.demo.data.ctrl],
            "actuator_force": [float(value) for value in self.demo.data.actuator_force],
            "wrist_wrench_local": {
                "force_n": sensor_values(self.wrist_force_sensor_id),
                "torque_nm": sensor_values(self.wrist_torque_sensor_id),
                "frame": "wrist_ft_site",
            },
            "tcp_pose_world": tcp_matrix.round(8).tolist(),
            "target_position_world_m": sample.target.round(8).tolist(),
            "object_pose_world": _matrix_pose(object_position, object_quaternion),
            "ik_position_error_m": sample.error_m,
            "contacts": {
                "left_finger": sample.left_contact,
                "right_finger": sample.right_contact,
                "bilateral": sample.left_contact and sample.right_contact,
                "normal_force_n": sample.contact_force_n,
                "grasp_weld_active": sample.grasp_active,
            },
            "cameras": camera_data,
        }

    def _write_trajectory_row(self, record: dict) -> None:
        assert self._csv is not None
        row = {"frame": record["frame"], "time_s": record["time_s"], "phase": record["phase"]}
        for name in self.joint_names:
            row[f"{name}_position"] = record["joint_position"][name]
            row[f"{name}_velocity"] = record["joint_velocity"][name]
        tcp = record["tcp_pose_world"]
        obj = record["object_pose_world"]
        force = record["wrist_wrench_local"]["force_n"]
        torque = record["wrist_wrench_local"]["torque_nm"]
        row.update(
            tcp_x=tcp[0][3], tcp_y=tcp[1][3], tcp_z=tcp[2][3],
            object_x=obj[0][3], object_y=obj[1][3], object_z=obj[2][3],
            wrist_fx=force[0], wrist_fy=force[1], wrist_fz=force[2],
            wrist_tx=torque[0], wrist_ty=torque[1], wrist_tz=torque[2],
            gripper_contact_force_n=record["contacts"]["normal_force_n"],
            left_contact=int(record["contacts"]["left_finger"]),
            right_contact=int(record["contacts"]["right_finger"]),
            grasp_active=int(record["contacts"]["grasp_weld_active"]),
        )
        self._csv.writerow(row)

    def capture(self, sample: GraspSample) -> None:
        frame = self.frame_count
        stem = f"{frame:06d}"
        camera_records: dict[str, dict] = {}
        for config in self.cameras:
            camera_root = self.output / "cameras" / config.name
            self.demo.model.vis.global_.fovy = config.fovy
            self.renderer.update_scene(self.demo.data, camera=config.make_mujoco_camera())
            camera_record: dict = {}
            if frame == 0:
                calibration = _camera_calibration(self.renderer, config, self.width, self.height)
                (camera_root / "camera.json").write_text(
                    json.dumps(calibration, indent=2), encoding="utf-8"
                )
            if "rgb" in self.modalities:
                rgb = self.renderer.render()
                Image.fromarray(rgb).save(camera_root / "rgb" / f"{stem}.png")
                camera_record["rgb"] = f"cameras/{config.name}/rgb/{stem}.png"
            if "depth" in self.modalities:
                self.renderer.enable_depth_rendering()
                depth = self.renderer.render().astype(np.float32)
                self.renderer.disable_depth_rendering()
                np.save(camera_root / "depth" / f"{stem}.npy", depth)
                millimetres = np.clip(np.rint(depth * 1000.0), 0, 65535).astype(np.uint16)
                Image.fromarray(millimetres).save(
                    camera_root / "depth" / f"{stem}.png"
                )
                camera_record["depth_m"] = f"cameras/{config.name}/depth/{stem}.npy"
                camera_record["depth_preview_mm"] = f"cameras/{config.name}/depth/{stem}.png"
            if "seg" in self.modalities:
                self.renderer.enable_segmentation_rendering()
                raw = self.renderer.render()
                self.renderer.disable_segmentation_rendering()
                geom_ids = np.where(raw[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), raw[..., 0], -1)
                instances = np.where(geom_ids >= 0, geom_ids + 1, 0).astype(np.uint16)
                Image.fromarray(instances).save(camera_root / "seg" / f"{stem}.png")
                visible = sorted(int(value) for value in np.unique(geom_ids) if value >= 0)
                labels = {
                    str(geom_id + 1): (
                        mujoco.mj_id2name(self.demo.model, mujoco.mjtObj.mjOBJ_GEOM, geom_id)
                        or f"geom_{geom_id}"
                    )
                    for geom_id in visible
                }
                object_mask = np.isin(geom_ids, list(self.object_geom_ids))
                ys, xs = np.where(object_mask)
                bbox = None if len(xs) == 0 else [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]
                camera_record["instance_segmentation"] = f"cameras/{config.name}/seg/{stem}.png"
                camera_record["instance_labels"] = labels
                camera_record["object_bbox_xyxy_px"] = bbox
            camera_records[config.name] = camera_record
        if "state" in self.modalities:
            assert self._frames_file is not None
            record = self._state_record(frame, sample, camera_records)
            self._frames_file.write(json.dumps(record, separators=(",", ":")) + "\n")
            self._write_trajectory_row(record)
        self.phase_counts[sample.phase] = self.phase_counts.get(sample.phase, 0) + 1
        self.frame_count += 1

    def close(self) -> None:
        if self.renderer is None:
            return
        self.renderer.close()
        self.renderer = None
        if self._frames_file is not None:
            self._frames_file.close()
        if self._trajectory_file is not None:
            self._trajectory_file.close()
        metadata_path = self.output / "metadata.json"
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        metadata.update(
            frame_count=self.frame_count,
            phase_frame_counts=self.phase_counts,
            grasped=self.demo.was_grasped,
            released=self.demo.was_released,
            bilateral_contact=self.demo.had_bilateral_contact,
        )
        metadata_path.write_text(json.dumps(metadata, indent=2), encoding="utf-8")

    def __enter__(self) -> "DatasetCapture":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

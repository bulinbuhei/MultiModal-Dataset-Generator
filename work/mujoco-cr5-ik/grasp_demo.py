"""Scripted pick-and-place demo for the CR5 and TG9801 gripper."""

from __future__ import annotations

import os
import tempfile
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from domain_randomization import DomainRandomization, apply_domain_randomization
from grasp_objects import load_object_assets
from grasp_scene import build_grasp_scene
from step_object_pipeline import SampledGraspPose, sample_grasp_pose


ARM_HOME = np.array([0.0826, 0.0862, 1.1520, 0.1617, -1.8858, 0.7736])
TCP_TO_PAD_CENTER_Z_M = 0.020
PHYSICS_CONTACT_OVERTRAVEL_M = 0.0025
GRIP_PHASES = {"close", "lift", "transfer", "place", "settle"}


@dataclass(frozen=True)
class GraspSample:
    time: float
    phase: str
    target: np.ndarray
    tip: np.ndarray
    object_position: np.ndarray
    gripper_qpos: float
    grasp_active: bool
    error_m: float
    left_contact: bool
    right_contact: bool
    contact_force_n: float


def _smoothstep(value: float) -> float:
    value = float(np.clip(value, 0.0, 1.0))
    return value * value * (3.0 - 2.0 * value)


def _blend(start: np.ndarray, end: np.ndarray, time_s: float, begin: float, finish: float) -> np.ndarray:
    return start + _smoothstep((time_s - begin) / (finish - begin)) * (end - start)


def _slerp(start: np.ndarray, end: np.ndarray, amount: float) -> np.ndarray:
    amount = _smoothstep(amount)
    dot = float(np.dot(start, end))
    if dot < 0:
        end = -end
        dot = -dot
    if dot > 0.9995:
        result = start + amount * (end - start)
        return result / np.linalg.norm(result)
    angle = np.arccos(np.clip(dot, -1.0, 1.0))
    return (
        np.sin((1.0 - amount) * angle) * start + np.sin(amount * angle) * end
    ) / np.sin(angle)


def _vertical_down_quaternion(yaw_rad: float) -> np.ndarray:
    """MuJoCo wxyz quaternion with local Z down and local X at the requested yaw."""
    return np.array([0.0, np.cos(yaw_rad / 2), np.sin(yaw_rad / 2), 0.0])


class CR5GraspDemo:
    """One-command scripted grasp while MuJoCo solves the six arm joints."""

    def __init__(
        self,
        object_key: str,
        *,
        asset_root: Path | None = None,
        randomize: bool = False,
        seed: int | None = None,
        grasp_mode: str = "hybrid",
        domain_randomization: bool = False,
    ):
        if grasp_mode not in {"physics", "hybrid"}:
            raise ValueError("grasp_mode must be 'physics' or 'hybrid'.")
        self.object_key = object_key
        self.grasp_mode = grasp_mode
        self.assets = load_object_assets(object_key, root=asset_root)
        self.spec = self.assets.spec
        generated = Path(__file__).resolve().parent / "generated"
        generated.mkdir(parents=True, exist_ok=True)
        descriptor, scene_name = tempfile.mkstemp(
            prefix=f"cr5_grasp_{object_key}-",
            suffix=".xml",
            dir=generated,
        )
        os.close(descriptor)
        scene_path = Path(scene_name)
        scene_path.unlink(missing_ok=True)
        try:
            build_grasp_scene(object_key, destination=scene_path, asset_root=asset_root)
            self.model = mujoco.MjModel.from_xml_path(str(scene_path))
        finally:
            scene_path.unlink(missing_ok=True)
        self.domain_randomization: DomainRandomization | None = (
            apply_domain_randomization(self.model, seed=seed)
            if domain_randomization
            else None
        )
        self.data = mujoco.MjData(self.model)
        self.tip_body_id = self.model.body("tcp_link").id
        self.tip_site_id = self.model.site("tip").id
        self.object_body_id = self.model.body("grasp_object").id
        self.gripper_joint_id = self.model.joint("finger_left").id
        self.gripper_qpos_address = self.model.jnt_qposadr[self.gripper_joint_id]
        self.gripper_ctrl_min = float(self.model.actuator_ctrlrange[0, 0])
        self.grasp_weld_id = self.model.equality("object_grasp_weld").id
        self.object_joint_id = self.model.joint("object_free").id
        self.object_qpos_address = self.model.jnt_qposadr[self.object_joint_id]
        self.object_geom_id = self.model.geom("object_collision").id
        self.left_pad_geom_id = self.model.geom("finger_left_pad_collision").id
        self.right_pad_geom_id = self.model.geom("finger_right_pad_collision").id
        self.sampled_pose: SampledGraspPose | None = None

        self.data.qpos[:6] = ARM_HOME
        self.data.qpos[6:8] = 0.0
        self.data.ctrl[0] = 0.0
        if randomize:
            self.sampled_pose = sample_grasp_pose(self.assets.extents_m, seed=seed)
            address = self.object_qpos_address
            self.data.qpos[address:address + 3] = self.sampled_pose.object_position
            self.data.qpos[address + 3:address + 7] = np.array([1.0, 0.0, 0.0, 0.0])
        mujoco.mj_forward(self.model, self.data)
        self.data.mocap_pos[0] = self.data.xpos[self.tip_body_id]
        self.data.mocap_quat[0] = self.data.xquat[self.tip_body_id]
        self.start_target = self.data.mocap_pos[0].copy()
        self.start_orientation = self.data.mocap_quat[0].copy()
        self.orientation = _vertical_down_quaternion(self.spec.gripper_yaw_rad)
        self.initial_object_position = self.data.xpos[self.object_body_id].copy()
        self.approach = self.initial_object_position + np.array([0.0, 0.0, 0.14])
        self.grasp_pose = self.initial_object_position - np.array([0.0, 0.0, TCP_TO_PAD_CENTER_Z_M])
        self.lift_pose = self.grasp_pose + np.array([0.0, 0.0, 0.20])
        self.transfer_pose = self.lift_pose + np.array([0.0, 0.18, 0.0])
        self.place_object_position = (
            np.array(self.sampled_pose.place_position)
            if self.sampled_pose is not None
            else self.initial_object_position + np.array([0.0, 0.18, 0.0])
        )
        self.place_pose = self.place_object_position - np.array(
            [0.0, 0.0, TCP_TO_PAD_CENTER_Z_M]
        )
        self.retreat_pose = self.place_pose + np.array([0.0, 0.0, 0.15])
        self.was_grasped = False
        self.was_released = False
        self.had_bilateral_contact = False
        self.left_contact = False
        self.right_contact = False
        self.contact_force_n = 0.0
        self.max_object_height = float(self.initial_object_position[2])
        self.physics_contact_latched = False
        self.physics_grip_target = self.spec.closed_qpos

    @property
    def object_position(self) -> np.ndarray:
        return self.data.xpos[self.object_body_id].copy()

    @property
    def grasp_active(self) -> bool:
        return bool(self.data.eq_active[self.grasp_weld_id])

    @property
    def commanded_gripper_qpos(self) -> float:
        if self.grasp_mode == "physics":
            return self.physics_grip_target
        return self.spec.closed_qpos

    def _activate_grasp(self) -> None:
        inverse_position = np.zeros(3)
        inverse_quaternion = np.zeros(4)
        relative_position = np.zeros(3)
        relative_quaternion = np.zeros(4)
        mujoco.mju_negPose(
            inverse_position,
            inverse_quaternion,
            self.data.xpos[self.tip_body_id],
            self.data.xquat[self.tip_body_id],
        )
        mujoco.mju_mulPose(
            relative_position,
            relative_quaternion,
            inverse_position,
            inverse_quaternion,
            self.data.xpos[self.object_body_id],
            self.data.xquat[self.object_body_id],
        )
        self.model.eq_data[self.grasp_weld_id, 3:6] = relative_position
        self.model.eq_data[self.grasp_weld_id, 6:10] = relative_quaternion
        self.data.eq_active[self.grasp_weld_id] = 1
        self.was_grasped = True

    def _update_finger_contacts(self) -> None:
        left = False
        right = False
        total_force = 0.0
        force = np.zeros(6)
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            pair = {int(contact.geom1), int(contact.geom2)}
            if self.object_geom_id not in pair:
                continue
            pad_id = next((value for value in pair if value != self.object_geom_id), -1)
            if pad_id == self.left_pad_geom_id:
                left = True
            elif pad_id == self.right_pad_geom_id:
                right = True
            else:
                continue
            mujoco.mj_contactForce(self.model, self.data, index, force)
            total_force += max(0.0, float(force[0]))
        self.left_contact = left
        self.right_contact = right
        self.contact_force_n = total_force
        self.had_bilateral_contact = self.had_bilateral_contact or (left and right)

    def command(self, time_s: float) -> str:
        if time_s < 1.0:
            target = _blend(self.start_target, self.approach, time_s, 0.0, 1.0)
            orientation = _slerp(self.start_orientation, self.orientation, time_s)
            phase = "approach"
        elif time_s < 2.4:
            target = _blend(self.approach, self.grasp_pose, time_s, 1.0, 2.4)
            orientation = self.orientation
            phase = "descend"
        elif time_s < 3.1:
            target = self.grasp_pose
            orientation = self.orientation
            self.data.ctrl[0] = self.commanded_gripper_qpos
            phase = "close"
        elif time_s < 4.6:
            target = _blend(self.grasp_pose, self.lift_pose, time_s, 3.1, 4.6)
            orientation = self.orientation
            self.data.ctrl[0] = self.commanded_gripper_qpos
            phase = "lift"
        elif time_s < 6.2:
            target = _blend(self.lift_pose, self.transfer_pose, time_s, 4.6, 6.2)
            orientation = self.orientation
            self.data.ctrl[0] = self.commanded_gripper_qpos
            phase = "transfer"
        elif time_s < 7.5:
            target = _blend(self.transfer_pose, self.place_pose, time_s, 6.2, 7.5)
            orientation = self.orientation
            self.data.ctrl[0] = self.commanded_gripper_qpos
            phase = "place"
        elif time_s < 7.9:
            target = self.place_pose
            orientation = self.orientation
            self.data.ctrl[0] = self.commanded_gripper_qpos
            phase = "settle"
        elif time_s < 8.6:
            target = self.place_pose
            orientation = self.orientation
            self.data.ctrl[0] = 0.0
            phase = "release"
            if self.grasp_active:
                self.data.eq_active[self.grasp_weld_id] = 0
                self.was_released = True
        else:
            target = _blend(self.place_pose, self.retreat_pose, time_s, 8.6, 9.8)
            orientation = self.orientation
            self.data.ctrl[0] = 0.0
            phase = "retreat"

        self.data.mocap_pos[0] = target
        self.data.mocap_quat[0] = orientation
        return phase

    def step(self) -> GraspSample:
        phase = self.command(float(self.data.time))
        mujoco.mj_step(self.model, self.data)
        self._update_finger_contacts()
        tip = self.data.site_xpos[self.tip_site_id].copy()
        target = self.data.mocap_pos[0].copy()
        object_position = self.object_position
        if (
            self.grasp_mode == "hybrid"
            and phase == "close"
            and self.data.time >= 2.9
            and not self.was_grasped
            and self.left_contact
            and self.right_contact
            and np.linalg.norm(target - tip) <= 0.010
        ):
            self._activate_grasp()
        if (
            self.grasp_mode == "physics"
            and phase in GRIP_PHASES
            and self.left_contact
            and self.right_contact
        ):
            self.was_grasped = True
            if not self.physics_contact_latched:
                self.physics_contact_latched = True
                self.physics_grip_target = max(
                    self.gripper_ctrl_min,
                    self.spec.closed_qpos - PHYSICS_CONTACT_OVERTRAVEL_M,
                )
                self.data.ctrl[0] = self.physics_grip_target
        if (
            self.grasp_mode == "physics"
            and phase in {"release", "retreat"}
            and self.was_grasped
            and not self.left_contact
            and not self.right_contact
        ):
            self.was_released = True
        self.max_object_height = max(self.max_object_height, float(object_position[2]))
        return GraspSample(
            time=float(self.data.time),
            phase=phase,
            target=target,
            tip=tip,
            object_position=object_position,
            gripper_qpos=float(self.data.qpos[self.gripper_qpos_address]),
            grasp_active=self.grasp_active,
            error_m=float(np.linalg.norm(target - tip)),
            left_contact=self.left_contact,
            right_contact=self.right_contact,
            contact_force_n=self.contact_force_n,
        )

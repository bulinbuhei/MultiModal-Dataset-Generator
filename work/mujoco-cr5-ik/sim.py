"""Six-DoF constraint-driven IK for the Dobot CR5."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np


@dataclass(frozen=True)
class Sample:
    time: float
    target: np.ndarray
    tip: np.ndarray
    qpos: np.ndarray
    error_m: float
    orientation_error_rad: float


class CR5ConstraintIK:
    """The mocap target is the only command; the weld solves all six joints."""

    def __init__(self, model_path: Path):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.tip_body_id = self.model.body("tcp_link").id
        self.tip_site_id = self.model.site("tip").id

        # Nonsingular downward-facing display pose selected from the model Jacobian.
        self.data.qpos[:] = np.array(
            [0.0826, 0.0862, 1.1520, 0.1617, -1.8858, 0.7736, -0.032, 0.032]
        )
        mujoco.mj_forward(self.model, self.data)
        self.data.mocap_pos[0] = self.data.xpos[self.tip_body_id]
        self.data.mocap_quat[0] = self.data.xquat[self.tip_body_id]
        self.origin = self.data.mocap_pos[0].copy()
        self.orientation = self.data.mocap_quat[0].copy()
        mujoco.mj_forward(self.model, self.data)

    @staticmethod
    def _axis_angle(axis: tuple[float, float, float], angle: float) -> np.ndarray:
        quat = np.zeros(4)
        mujoco.mju_axisAngle2Quat(quat, np.asarray(axis, dtype=float), angle)
        return quat

    def command_target(self, time_s: float) -> None:
        ramp = min(1.0, time_s / 0.9)
        phase = max(0.0, time_s - 0.9)
        self.data.mocap_pos[0] = self.origin + ramp * np.array(
            [
                0.050 * np.sin(0.52 * phase),
                0.042 * np.sin(0.68 * phase + 0.25) - 0.010,
                0.038 * np.sin(0.82 * phase),
            ]
        )

        # Keep the tool close to its natural downward work orientation. Small
        # rotations still demonstrate full-pose tracking without making the
        # wrist look unnaturally tilted in the README recording.
        roll = ramp * 0.035 * np.sin(0.55 * phase)
        pitch = ramp * 0.045 * np.sin(0.46 * phase + 0.30)
        yaw = ramp * 0.055 * np.sin(0.40 * phase)
        qx = self._axis_angle((1, 0, 0), roll)
        qy = self._axis_angle((0, 1, 0), pitch)
        qz = self._axis_angle((0, 0, 1), yaw)
        delta = np.zeros(4)
        temp = np.zeros(4)
        target = np.zeros(4)
        mujoco.mju_mulQuat(temp, qz, qy)
        mujoco.mju_mulQuat(delta, temp, qx)
        mujoco.mju_mulQuat(target, delta, self.orientation)
        self.data.mocap_quat[0] = target

    def step(self) -> Sample:
        self.command_target(float(self.data.time))
        mujoco.mj_step(self.model, self.data)
        target = self.data.mocap_pos[0].copy()
        tip = self.data.site_xpos[self.tip_site_id].copy()
        tip_quat = self.data.xquat[self.tip_body_id]
        target_quat = self.data.mocap_quat[0]
        dot = min(1.0, abs(float(np.dot(tip_quat, target_quat))))
        return Sample(
            time=float(self.data.time),
            target=target,
            tip=tip,
            qpos=self.data.qpos[:6].copy(),
            error_m=float(np.linalg.norm(target - tip)),
            orientation_error_rad=float(2.0 * np.arccos(dot)),
        )

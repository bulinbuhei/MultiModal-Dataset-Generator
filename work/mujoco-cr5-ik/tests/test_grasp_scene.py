from __future__ import annotations

import sys
import unittest
from pathlib import Path

import mujoco


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class GraspSceneTest(unittest.TestCase):
    def test_generated_scene_has_controllable_gripper_and_free_object(self) -> None:
        from grasp_scene import build_grasp_scene

        scene_path = build_grasp_scene("tennis")
        model = mujoco.MjModel.from_xml_path(str(scene_path))
        self.assertEqual(model.nu, 1)
        self.assertGreaterEqual(model.body("grasp_object").id, 0)
        weld_id = model.equality("object_grasp_weld").id
        self.assertFalse(bool(model.eq_active0[weld_id]))
        self.assertGreaterEqual(model.geom("finger_left_pad_collision").id, 0)
        self.assertGreaterEqual(model.geom("finger_right_pad_collision").id, 0)

    def test_generated_scene_uses_no_slip_contact_solver(self) -> None:
        from grasp_scene import build_grasp_scene

        scene_path = build_grasp_scene("tennis")
        model = mujoco.MjModel.from_xml_path(str(scene_path))
        self.assertEqual(model.opt.cone, mujoco.mjtCone.mjCONE_ELLIPTIC)
        self.assertEqual(model.opt.noslip_iterations, 10)


if __name__ == "__main__":
    unittest.main()

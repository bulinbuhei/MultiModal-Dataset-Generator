from __future__ import annotations

import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class GraspDemoTest(unittest.TestCase):
    def test_physics_mode_never_enables_the_grasp_weld(self) -> None:
        from grasp_demo import CR5GraspDemo

        demo = CR5GraspDemo("tennis", grasp_mode="physics")
        while demo.data.time < 4.0:
            demo.step()
        self.assertFalse(demo.grasp_active)
        self.assertTrue(demo.physics_contact_latched)
        self.assertLess(demo.physics_grip_target, demo.spec.closed_qpos)

    def test_physics_contact_squeeze_is_released_at_place(self) -> None:
        from grasp_demo import CR5GraspDemo

        demo = CR5GraspDemo("tennis", grasp_mode="physics")
        while demo.data.time < 8.2:
            demo.step()
        self.assertTrue(demo.physics_contact_latched)
        self.assertAlmostEqual(float(demo.data.ctrl[0]), 0.0)
        self.assertFalse(demo.grasp_active)

    def test_physics_object_is_on_table_before_gripper_opens(self) -> None:
        from grasp_demo import CR5GraspDemo

        demo = CR5GraspDemo("tennis", grasp_mode="physics")
        while demo.data.time < 7.8:
            sample = demo.step()
        self.assertEqual(sample.phase, "settle")
        self.assertAlmostEqual(
            float(sample.object_position[2]),
            float(demo.initial_object_position[2]),
            delta=0.005,
        )
        self.assertLess(float(demo.data.ctrl[0]), 0.0)

    def test_place_tcp_uses_the_same_grasp_height_as_pickup(self) -> None:
        from grasp_demo import CR5GraspDemo

        demo = CR5GraspDemo("tennis", grasp_mode="physics")
        self.assertAlmostEqual(float(demo.place_pose[2]), float(demo.grasp_pose[2]))

    def test_tennis_ball_is_grasped_and_lifted(self) -> None:
        from grasp_demo import CR5GraspDemo

        demo = CR5GraspDemo("tennis")
        initial_z = demo.object_position[2]
        while demo.data.time < 6.0:
            demo.step()
        self.assertTrue(demo.was_grasped)
        self.assertTrue(demo.grasp_active)
        self.assertGreater(demo.max_object_height - initial_z, 0.12)

    def test_all_objects_complete_pick_and_place(self) -> None:
        from grasp_demo import CR5GraspDemo

        for key in ("tennis", "coke", "rubik"):
            demo = CR5GraspDemo(key)
            initial = demo.object_position.copy()
            while demo.data.time < 9.5:
                demo.step()
            final = demo.object_position
            self.assertTrue(demo.was_grasped, key)
            self.assertTrue(demo.was_released, key)
            self.assertFalse(demo.grasp_active, key)
            self.assertGreater(final[1] - initial[1], 0.12, key)
            self.assertLess(abs(final[2] - initial[2]), 0.04, key)


if __name__ == "__main__":
    unittest.main()

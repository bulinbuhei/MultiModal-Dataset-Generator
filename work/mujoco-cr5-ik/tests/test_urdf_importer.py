from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class UrdfImporterTest(unittest.TestCase):
    def test_detects_cr5_tcp_and_six_axis_chain(self) -> None:
        from urdf_importer import analyze_urdf

        _, analysis = analyze_urdf(ROOT / "sources" / "gazebo_cr5_with_gripper.urdf")
        self.assertEqual(analysis.base_link, "dummy_link")
        self.assertEqual(analysis.tip_link, "tcp_link")
        self.assertEqual([joint.name for joint in analysis.arm_joints], [f"joint{i}" for i in range(1, 7)])
        self.assertEqual(analysis.ik_constraint, "full_pose")

    def test_detects_seven_axis_grasp_target_and_redundancy(self) -> None:
        from urdf_importer import analyze_urdf

        _, analysis = analyze_urdf(ROOT / "tests" / "fixtures" / "seven_axis_arm.urdf")
        self.assertEqual(analysis.tip_link, "panda_grasptarget")
        self.assertEqual(len(analysis.arm_joints), 7)
        self.assertTrue(any("Redundant" in warning for warning in analysis.warnings))

    def test_three_axis_fixture_compiles_with_position_constraint(self) -> None:
        import mujoco
        from urdf_importer import analyze_urdf, compile_and_inject_ik, stage_urdf_assets

        source = ROOT / "tests" / "fixtures" / "three_axis_arm.urdf"
        tree, analysis = analyze_urdf(source)
        self.assertEqual(analysis.tip_link, "tool0")
        self.assertEqual(analysis.ik_constraint, "position")
        with tempfile.TemporaryDirectory(dir=ROOT) as temporary:
            destination = Path(temporary)
            staged, assets = stage_urdf_assets(tree, source, destination)
            runtime = compile_and_inject_ik(staged, destination / "model.xml", analysis)
            model = mujoco.MjModel.from_xml_path(str(destination / "model.xml"))
            self.assertEqual(assets, [])
            self.assertEqual(model.equality("ik_target_constraint").type[0], mujoco.mjtEq.mjEQ_CONNECT)
            self.assertEqual(runtime["model_nv"], 3)

    def test_unknown_tip_is_rejected(self) -> None:
        from urdf_importer import analyze_urdf

        with self.assertRaises(ValueError):
            analyze_urdf(ROOT / "tests" / "fixtures" / "three_axis_arm.urdf", tip_link="missing")


if __name__ == "__main__":
    unittest.main()

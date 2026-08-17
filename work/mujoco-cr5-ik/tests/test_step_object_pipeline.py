from __future__ import annotations

import sys
import tempfile
import unittest
import shutil
from math import pi
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def _step_runtime_available() -> bool:
    from step_object_pipeline import StepConversionError, resolve_step_python

    try:
        resolve_step_python()
        return True
    except StepConversionError:
        return False


STEP_RUNTIME_AVAILABLE = _step_runtime_available()
requires_step_runtime = unittest.skipUnless(
    STEP_RUNTIME_AVAILABLE,
    "optional STEP runtime is not installed; run setup-step.cmd",
)


class StepObjectPipelineTest(unittest.TestCase):
    def test_gripper_fit_uses_the_narrow_horizontal_dimension(self) -> None:
        from step_object_pipeline import compute_gripper_fit

        fit = compute_gripper_fit((0.080, 0.060, 0.100))

        self.assertAlmostEqual(fit.grasp_width_m, 0.060)
        self.assertAlmostEqual(fit.contact_qpos, -0.019)
        self.assertAlmostEqual(fit.closed_qpos, -0.022)
        self.assertAlmostEqual(fit.gripper_yaw_rad, pi / 2)

    def test_object_wider_than_open_gripper_is_rejected(self) -> None:
        from step_object_pipeline import ObjectNotGraspableError, compute_gripper_fit

        with self.assertRaisesRegex(ObjectNotGraspableError, "140.0 mm"):
            compute_gripper_fit((0.140, 0.160, 0.080))

    def test_small_object_uses_available_finger_travel(self) -> None:
        from step_object_pipeline import compute_gripper_fit

        fit = compute_gripper_fit((0.020, 0.025, 0.080))
        self.assertAlmostEqual(fit.contact_qpos, -0.039)
        self.assertAlmostEqual(fit.closed_qpos, -0.042)

    @requires_step_runtime
    def test_step_file_is_converted_measured_and_registered(self) -> None:
        from step_object_pipeline import import_step_object

        with tempfile.TemporaryDirectory() as temporary:
            imported = import_step_object(
                ROOT / "tests" / "fixtures" / "box_80x60x100.step",
                Path(temporary),
                key="fixture_box",
                mass_kg=0.25,
            )

            self.assertEqual(imported.key, "fixture_box")
            self.assertTrue(imported.mesh_path.is_file())
            self.assertTrue(imported.metadata_path.is_file())
            self.assertEqual(tuple(round(v, 3) for v in imported.extents_m), (0.08, 0.06, 0.10))
            self.assertAlmostEqual(imported.gripper_fit.closed_qpos, -0.022, places=4)

            from grasp_objects import load_object_assets

            assets = load_object_assets("fixture_box", root=Path(temporary))
            self.assertEqual(assets.spec.display_name, "box_80x60x100")
            self.assertEqual(assets.spec.mass_kg, 0.25)
            self.assertAlmostEqual(assets.spec.closed_qpos, -0.022, places=4)
            self.assertEqual(assets.spec.collision_kind, "box")

    @requires_step_runtime
    def test_chinese_step_filename_gets_a_stable_catalog_key(self) -> None:
        from step_object_pipeline import import_step_object

        with tempfile.TemporaryDirectory() as temporary:
            temporary_path = Path(temporary)
            chinese_source = temporary_path / "测试法兰.step"
            shutil.copy2(ROOT / "tests" / "fixtures" / "box_80x60x100.step", chinese_source)
            first = import_step_object(chinese_source, temporary_path / "first")
            second = import_step_object(chinese_source, temporary_path / "second")

            self.assertTrue(first.key.startswith("step-"))
            self.assertEqual(first.key, second.key)
            self.assertEqual(first.display_name, "测试法兰")

    def test_random_pose_is_reproducible_and_keeps_pick_and_place_on_table(self) -> None:
        from step_object_pipeline import sample_grasp_pose

        first = sample_grasp_pose((0.080, 0.060, 0.100), seed=2026)
        second = sample_grasp_pose((0.080, 0.060, 0.100), seed=2026)

        self.assertEqual(first, second)
        self.assertGreaterEqual(first.object_position[0], 0.40)
        self.assertLessEqual(first.object_position[0], 0.65)
        self.assertGreaterEqual(first.object_position[1], -0.20)
        self.assertLessEqual(first.object_position[1], 0.04)
        self.assertAlmostEqual(first.object_position[2], 0.27)
        self.assertAlmostEqual(first.place_position[1] - first.object_position[1], 0.18)
        self.assertLessEqual(first.place_position[1] + 0.030, 0.28)

    @requires_step_runtime
    def test_imported_step_object_runs_a_randomized_cr5_grasp(self) -> None:
        from grasp_demo import CR5GraspDemo
        from step_object_pipeline import import_step_object

        with tempfile.TemporaryDirectory() as temporary:
            catalog = Path(temporary)
            import_step_object(
                ROOT / "tests" / "fixtures" / "box_80x60x100.step",
                catalog,
                key="fixture_box",
            )
            demo = CR5GraspDemo(
                "fixture_box",
                asset_root=catalog,
                randomize=True,
                seed=7,
            )
            initial = demo.object_position.copy()
            while demo.data.time < 6.0:
                demo.step()

            self.assertGreaterEqual(initial[0], 0.40)
            self.assertLessEqual(initial[0], 0.65)
            self.assertTrue(demo.was_grasped)
            self.assertTrue(demo.grasp_active)
            self.assertGreater(demo.max_object_height - initial[2], 0.12)

    @requires_step_runtime
    def test_random_workspace_samples_are_reachable_by_cr5(self) -> None:
        from grasp_demo import CR5GraspDemo
        from step_object_pipeline import import_step_object

        with tempfile.TemporaryDirectory() as temporary:
            catalog = Path(temporary)
            import_step_object(
                ROOT / "tests" / "fixtures" / "box_80x60x100.step",
                catalog,
                key="fixture_box",
            )
            for seed in range(8):
                demo = CR5GraspDemo(
                    "fixture_box",
                    asset_root=catalog,
                    randomize=True,
                    seed=seed,
                )
                while demo.data.time < 3.2:
                    demo.step()
                self.assertTrue(demo.was_grasped, f"seed={seed}")
                self.assertLess(
                    float(((demo.data.mocap_pos[0] - demo.data.site_xpos[demo.tip_site_id]) ** 2).sum() ** 0.5),
                    0.010,
                    f"seed={seed}",
                )


if __name__ == "__main__":
    unittest.main()

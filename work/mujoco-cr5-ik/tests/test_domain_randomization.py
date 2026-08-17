from __future__ import annotations

import sys
import unittest
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class DomainRandomizationTest(unittest.TestCase):
    def test_visual_randomization_is_reproducible_and_physics_invariant(self) -> None:
        from grasp_demo import CR5GraspDemo

        baseline = CR5GraspDemo("tennis", grasp_mode="physics")
        first = CR5GraspDemo(
            "tennis",
            grasp_mode="physics",
            domain_randomization=True,
            seed=17,
        )
        second = CR5GraspDemo(
            "tennis",
            grasp_mode="physics",
            domain_randomization=True,
            seed=17,
        )
        different = CR5GraspDemo(
            "tennis",
            grasp_mode="physics",
            domain_randomization=True,
            seed=18,
        )

        self.assertIsNotNone(first.domain_randomization)
        self.assertEqual(
            first.domain_randomization.as_dict(),
            second.domain_randomization.as_dict(),
        )
        self.assertNotEqual(
            first.domain_randomization.as_dict(),
            different.domain_randomization.as_dict(),
        )
        np.testing.assert_array_equal(first.model.tex_data, second.model.tex_data)
        self.assertFalse(np.array_equal(baseline.model.tex_data, first.model.tex_data))
        np.testing.assert_allclose(first.model.geom_friction, baseline.model.geom_friction)
        np.testing.assert_allclose(first.model.body_mass, baseline.model.body_mass)
        np.testing.assert_allclose(first.model.opt.gravity, baseline.model.opt.gravity)


if __name__ == "__main__":
    unittest.main()

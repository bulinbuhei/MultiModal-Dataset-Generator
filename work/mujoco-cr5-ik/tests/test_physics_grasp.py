from __future__ import annotations

import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class PhysicsGraspTest(unittest.TestCase):
    def test_rubik_completes_contact_only_pick_and_place(self) -> None:
        from evaluate_physics_grasp import evaluate_trial

        result = evaluate_trial("rubik", seed=3)
        self.assertTrue(result["success"])
        self.assertTrue(result["bilateral_contact"])
        self.assertGreaterEqual(result["transfer_delta_m"][2], 0.12)


if __name__ == "__main__":
    unittest.main()

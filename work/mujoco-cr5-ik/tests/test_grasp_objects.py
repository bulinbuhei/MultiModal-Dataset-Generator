from __future__ import annotations

import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class GraspObjectRegistryTest(unittest.TestCase):
    def test_three_requested_objects_are_available(self) -> None:
        from grasp_objects import available_objects

        self.assertEqual(available_objects(), ("tennis", "coke", "rubik"))

    def test_registered_objects_have_normalized_visual_meshes(self) -> None:
        from grasp_objects import available_objects, load_object_assets

        for key in available_objects():
            assets = load_object_assets(key)
            self.assertGreater(len(assets.parts), 0)
            self.assertTrue(all(part.path.is_file() for part in assets.parts))
            self.assertGreater(min(assets.extents_m), 0.01)
            self.assertLess(max(assets.extents_m), 0.20)


if __name__ == "__main__":
    unittest.main()

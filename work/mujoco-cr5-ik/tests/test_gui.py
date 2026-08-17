from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class GuiHelperTest(unittest.TestCase):
    def test_catalog_discovery_finds_imported_assets(self) -> None:
        from gui import discover_objects, discover_robots

        with tempfile.TemporaryDirectory(dir=ROOT) as temporary:
            root = Path(temporary)
            object_directory = root / "user_objects" / "custom-part"
            object_directory.mkdir(parents=True)
            (object_directory / "metadata.json").write_text("{}", encoding="utf-8")
            robot_directory = root / "robots" / "custom-arm"
            robot_directory.mkdir(parents=True)
            (robot_directory / "robot_config.json").write_text("{}", encoding="utf-8")
            self.assertIn("custom-part", discover_objects(root))
            self.assertEqual(discover_robots(root), ("custom-arm",))

    def test_collect_command_contains_selected_configuration(self) -> None:
        from gui import build_collect_command

        command = build_collect_command(
            object_key="tennis",
            output=Path("dataset"),
            episodes=3,
            seed=42,
            randomize=True,
            grasp_mode="physics",
            fps=10,
            width=640,
            height=480,
            modalities=("rgb", "state"),
            cameras=("front", "left"),
            domain_randomization=True,
        )
        self.assertIn("--randomize", command)
        self.assertIn("--domain-randomization", command)
        self.assertEqual(command.count("--camera"), 2)
        self.assertIn("rgb,state", command)

    def test_camera_config_is_structured_json(self) -> None:
        from gui import write_camera_config

        with tempfile.TemporaryDirectory(dir=ROOT) as temporary:
            output = Path(temporary) / "camera.json"
            write_camera_config(
                output,
                name="custom",
                lookat=(0.4, 0.0, 0.36),
                distance=1.2,
                azimuth=145,
                elevation=-20,
                fovy=50,
            )
            payload = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(payload["cameras"][0]["vertical_fov_deg"], 50)


if __name__ == "__main__":
    unittest.main()

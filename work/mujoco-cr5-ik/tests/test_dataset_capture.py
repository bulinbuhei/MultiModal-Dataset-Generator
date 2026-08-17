from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
from PIL import Image


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class DatasetCaptureTest(unittest.TestCase):
    def test_one_timestep_exports_synchronized_modalities_and_calibration(self) -> None:
        from dataset_capture import CAMERA_PRESETS, DatasetCapture
        from grasp_demo import CR5GraspDemo

        demo = CR5GraspDemo(
            "tennis",
            grasp_mode="physics",
            domain_randomization=True,
            seed=23,
        )
        with tempfile.TemporaryDirectory(dir=ROOT) as temporary:
            output = Path(temporary) / "capture_000000"
            with DatasetCapture(
                demo,
                output,
                cameras=[CAMERA_PRESETS["front"]],
                modalities="rgb,depth,seg,state",
                width=64,
                height=48,
            ) as capture:
                capture.capture(demo.step())

            metadata = json.loads((output / "metadata.json").read_text(encoding="utf-8"))
            self.assertEqual(metadata["frame_count"], 1)
            self.assertEqual(metadata["modalities"], ["rgb", "depth", "seg", "state"])
            self.assertEqual(metadata["domain_randomization"]["seed"], 23)
            self.assertIn("lighting", metadata["domain_randomization"])
            self.assertIn("materials", metadata["domain_randomization"])
            record = json.loads((output / "state" / "frames.jsonl").read_text(encoding="utf-8"))
            self.assertEqual(record["frame"], 0)
            self.assertEqual(len(record["joint_position"]), 8)
            self.assertEqual(len(record["wrist_wrench_local"]["force_n"]), 3)
            self.assertEqual(len(record["wrist_wrench_local"]["torque_nm"]), 3)
            self.assertEqual(record["cameras"]["front"]["rgb"], "cameras/front/rgb/000000.png")

            rgb = np.asarray(Image.open(output / "cameras" / "front" / "rgb" / "000000.png"))
            depth = np.load(output / "cameras" / "front" / "depth" / "000000.npy")
            segmentation = np.asarray(
                Image.open(output / "cameras" / "front" / "seg" / "000000.png")
            )
            self.assertEqual(rgb.shape, (48, 64, 3))
            self.assertEqual(depth.shape, (48, 64))
            self.assertEqual(depth.dtype, np.float32)
            self.assertEqual(segmentation.shape, (48, 64))
            self.assertTrue(np.isfinite(depth).all())

            camera = json.loads(
                (output / "cameras" / "front" / "camera.json").read_text(encoding="utf-8")
            )
            self.assertEqual(np.asarray(camera["intrinsic_matrix"]).shape, (3, 3))
            transform = np.asarray(camera["world_to_camera"])
            inverse = np.asarray(camera["camera_to_world"])
            np.testing.assert_allclose(transform @ inverse, np.eye(4), atol=1e-6)

    def test_modality_and_camera_validation(self) -> None:
        from dataset_capture import load_camera_configs, parse_modalities

        self.assertEqual(parse_modalities("rgb,depth,rgb"), ("rgb", "depth"))
        with self.assertRaises(ValueError):
            parse_modalities("rgb,lidar")
        self.assertEqual(load_camera_configs(["front"])[0].name, "front")
        with self.assertRaises(ValueError):
            load_camera_configs(["missing"])


if __name__ == "__main__":
    unittest.main()

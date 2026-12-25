import json
import unittest
from pathlib import Path

import numpy as np

from jungle_swarm.vision_detector import detect_frame, render_synthetic_cam_frame

REPO_ROOT = Path(__file__).resolve().parents[1]
CFG = json.loads((REPO_ROOT / "config" / "jungle_config.json").read_text())


class VisionDetectorTest(unittest.TestCase):
    def test_all_10_jungle_animals_detected_from_pixels(self):
        for an in CFG["animals"]:
            ax, ay, _ = an["xyz"]
            frame = render_synthetic_cam_frame(np.array([ax - 2.6, ay, 1.15]), 0.0, [an], [], 320, 240)
            dets = detect_frame(frame)
            self.assertTrue(
                any(d["species"] == an["species"] for d in dets),
                f"Missed {an['id']}: got {dets}",
            )

    def test_tree_trunks_are_not_misclassified_as_bear(self):
        frame = render_synthetic_cam_frame(np.array([1.2, -0.4, 1.25]), -0.25, CFG["animals"], CFG["trees"], 640, 480)
        dets = detect_frame(frame)
        self.assertFalse(any(d["species"] == "bear" for d in dets), f"Tree false positive: {dets}")


if __name__ == "__main__":
    unittest.main()

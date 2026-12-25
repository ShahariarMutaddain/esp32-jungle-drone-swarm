import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
WORLD_PATH = REPO_ROOT / "worlds" / "esp32_jungle_swarm_20.sdf"


class WorldGeometryTest(unittest.TestCase):
    def test_20_drones_10_cameras_80_rotors_and_10_animals(self):
        root = ET.parse(WORLD_PATH).getroot()
        models = root.findall("./world/model")
        std_m = [m for m in models if m.attrib["name"].startswith("drone_")]
        cam_m = [m for m in models if m.attrib["name"].startswith("cam_")]
        an_m = [m for m in models if m.attrib["name"].startswith("animal_")]
        self.assertEqual(len(std_m), 10)
        self.assertEqual(len(cam_m), 10)
        self.assertEqual(len(an_m), 10)

        namespaces = set()
        cam_sensors = 0
        for m in std_m + cam_m:
            vc = [p for p in m.findall("plugin") if p.attrib["name"].endswith("MulticopterVelocityControl")]
            mm = [p for p in m.findall("plugin") if p.attrib["name"].endswith("MulticopterMotorModel")]
            self.assertEqual(len(vc), 1)
            self.assertEqual(len(mm), 4)
            namespaces.add(vc[0].findtext("robotNamespace"))
            dirs = {p.findtext("jointName"): p.findtext("turningDirection") for p in mm}
            self.assertEqual(dirs, {
                "rotor_fl_joint": "cw",
                "rotor_fr_joint": "ccw",
                "rotor_rl_joint": "ccw",
                "rotor_rr_joint": "cw",
            })
            cam_sensors += len(m.findall(".//sensor[@type='camera']"))
            for uri in m.findall(".//mesh/uri"):
                rel = uri.text.replace("model://", "models/")
                self.assertTrue((REPO_ROOT / rel).exists(), f"Missing mesh: {rel}")

        self.assertEqual(len(namespaces), 20)
        self.assertEqual(cam_sensors, 10)
        # Verify every animal sits cleanly outside the central clearing (>= 9.5 m from origin)
        for m in an_m:
            px, py, _ = [float(v) for v in m.findtext("pose").split()[:3]]
            self.assertGreaterEqual((px * px + py * py) ** 0.5, 9.5, f"{m.attrib['name']} too close!")


if __name__ == "__main__":
    unittest.main()

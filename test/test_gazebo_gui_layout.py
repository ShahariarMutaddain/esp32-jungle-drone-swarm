import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
WORLD_PATH = REPO_ROOT / "worlds" / "esp32_jungle_swarm_20.sdf"


class GazeboGuiLayoutTest(unittest.TestCase):
    def test_scene_manager_follows_minimal_scene_and_camera_panes_are_docked(self):
        root = ET.parse(WORLD_PATH).getroot()
        gui = root.find("./world/gui")
        self.assertIsNotNone(gui)
        plugins = gui.findall("plugin")
        filenames = [p.get("filename") for p in plugins]
        names = [p.get("name") for p in plugins]

        self.assertEqual(filenames.count("MinimalScene"), 1)
        self.assertIn("GzSceneManager", filenames)
        self.assertIn("InteractiveViewControl", filenames)
        self.assertLess(filenames.index("MinimalScene"), filenames.index("GzSceneManager"))
        self.assertLess(filenames.index("GzSceneManager"), filenames.index("InteractiveViewControl"))

        scene = plugins[filenames.index("MinimalScene")]
        self.assertEqual(scene.findtext("engine"), "ogre2")
        self.assertEqual(scene.findtext("scene"), "scene")

        for pane_name, expected_topic in (
            ("JungleRawCamera", "/cam_00/camera/image_raw"),
            ("JungleVision", "/jungle_swarm/cv_annotated"),
        ):
            self.assertIn(pane_name, names)
            plugin = plugins[names.index(pane_name)]
            state = plugin.find("./gz-gui/property[@key='state']")
            self.assertIsNotNone(state)
            self.assertEqual(state.text, "docked")
            self.assertEqual(plugin.findtext("topic"), expected_topic)


if __name__ == "__main__":
    unittest.main()

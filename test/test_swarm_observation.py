import json
import unittest
from pathlib import Path

import numpy as np

from jungle_swarm.swarm_core import JungleSwarmCore, rot_z, wrap_angle

REPO_ROOT = Path(__file__).resolve().parents[1]
CFG = json.loads((REPO_ROOT / "config" / "jungle_config.json").read_text())


class SwarmObservationTest(unittest.TestCase):
    def test_single_cam_dispatches_and_stays_locked_on_animal(self):
        core = JungleSwarmCore(CFG)
        dt = 0.05

        def step(seconds, mv=(0, 0, 0)):
            for _ in range(int(round(seconds / dt))):
                if any(mv):
                    core.set_manual(mv[0], mv[1], mv[2], 0.0, hold_s=0.2)
                cmds = core.compute_commands(dt)
                with core.lock:
                    for i, (vx, vy, vz, yr) in enumerate(cmds):
                        vw = rot_z(core.yaws[i]) @ np.array([vx, vy, vz])
                        core.positions[i] += vw * dt
                        core.positions[i, 2] = max(0.016, core.positions[i, 2])
                        core.yaws[i] = wrap_angle(core.yaws[i] + yr * dt)

        core.trigger_takeoff()
        step(2.6)
        self.assertAlmostEqual(core.positions[0, 2], core.hover_alt, delta=0.15)

        step(4.2, mv=(1.0, 0.0, 0.0))
        snap = core.get_snapshot()
        self.assertGreaterEqual(snap["counts"]["observing"], 1)

        obs_cam = next(c for c, a in core.assigned_animal.items() if a is not None)
        obs_aid = core.assigned_animal[obs_cam]
        step(3.5, mv=(-1.0, 0.5, 0.0))
        an_xy = np.array(core.animal_status[obs_aid]["xyz"][:2])
        cam_xy = core.positions[core.name_to_idx[obs_cam], :2]
        self.assertLess(float(np.linalg.norm(cam_xy - an_xy)), 2.2)

        core.release_all()
        self.assertIsNone(core.assigned_animal[obs_cam])


if __name__ == "__main__":
    unittest.main()

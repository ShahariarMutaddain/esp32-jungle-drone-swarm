import json
import unittest
from pathlib import Path

import numpy as np

from jungle_swarm.swarm_core import JungleSwarmCore, rot_z, wrap_angle

REPO_ROOT = Path(__file__).resolve().parents[1]
CFG = json.loads((REPO_ROOT / "config" / "jungle_config.json").read_text())


class SwarmObservationTest(unittest.TestCase):
    def test_animals_far_enough_no_premature_dispatch_and_recall_returns_physically(self):
        core = JungleSwarmCore(CFG)
        dt = 0.05
        sim_t = [1000.0]

        def step(seconds, mv=(0, 0, 0)):
            for _ in range(int(round(seconds / dt))):
                sim_t[0] += dt
                if any(mv):
                    core.set_manual(mv[0], mv[1], mv[2], 0.0, hold_s=0.2)
                cmds = core.compute_commands(dt, sim_now=sim_t[0])
                with core.lock:
                    for i, (vx, vy, vz, yr) in enumerate(cmds):
                        vw = rot_z(core.yaws[i]) @ np.array([vx, vy, vz])
                        core.positions[i] += vw * dt
                        core.positions[i, 2] = max(0.016, core.positions[i, 2])
                        core.yaws[i] = wrap_angle(core.yaws[i] + yr * dt)

        # 1. Takeoff — ALL 20 drones MUST remain in formation (animals are far at 9.6-16.8 m!)
        core.trigger_takeoff()
        step(3.0)
        self.assertAlmostEqual(core.positions[0, 2], core.hover_alt, delta=0.15)
        self.assertEqual(core.get_snapshot()["counts"]["observing"], 0,
                         "Animals too close: CAM drone detached right on takeoff!")

        # 2. Fly deep forward (+X) toward parrot/elephant/tiger (~9-10 m out)
        step(8.5, mv=(1.0, 0.0, 0.0))
        snap = core.get_snapshot()
        self.assertGreaterEqual(snap["counts"]["observing"], 1,
                                f"Expected dispatch after flying to x={snap['drones'][0]['x']:.2f}")

        # 3. Fly fleet back — observing CAM drone MUST stay near its animal!
        obs_cam = next(c for c, a in core.assigned_animal.items() if a is not None)
        obs_aid = core.assigned_animal[obs_cam]
        obs_idx = core.name_to_idx[obs_cam]
        step(4.5, mv=(-1.0, 0.0, 0.0))
        an_xy = np.array(core.animal_status[obs_aid]["xyz"][:2])
        self.assertLess(float(np.linalg.norm(core.positions[obs_idx, :2] - an_xy)), 2.3)

        # 4. Recall ALL observing CAM drones — MUST NOT re-lock & MUST physically return to slot!
        core.release_all(now=sim_t[0])
        self.assertIn(obs_cam, core.recalling_cams)
        step(4.5)  # wait several seconds while cooldown (25s) prevents immediate re-lock
        self.assertIsNone(core.assigned_animal[obs_cam],
                          "Recalled CAM drone illegally re-locked onto the same animal!")

        # Verify physical return within 0.55 m of its formation slot & state back in FORMATION
        slot_pos = core.ref_pos + rot_z(core.ref_yaw) @ core.formations[core.formation_name][obs_idx]
        err = float(np.linalg.norm(core.positions[obs_idx] - slot_pos))
        self.assertLess(err, 0.55, f"{obs_cam} failed to physically return to formation (err={err:.2f} m)")
        self.assertEqual(core.drone_states[obs_idx], "FORMATION")


if __name__ == "__main__":
    unittest.main()

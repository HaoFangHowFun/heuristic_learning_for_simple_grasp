"""Environment tests only. Synthetic contact rows do not drive the hand."""
import tempfile
import unittest
from pathlib import Path

import numpy as np

from lift import HEIGHT, MAX_STEPS, InvalidAction, support, verdict
from run import evaluate, verified_env


class EvaluationTests(unittest.TestCase):
    def test_lift_boundary(self):
        self.assertEqual(verdict(HEIGHT, False, 1, MAX_STEPS), "review")
        self.assertEqual(verdict(np.nextafter(HEIGHT, 0), False, 1, 200), "running")
        self.assertEqual(verdict(HEIGHT, False, 0, MAX_STEPS), "timeout")
        self.assertEqual(verdict(0.3, False, -1, 300), "running")
        self.assertEqual(verdict(0.3, True, 2, 300), "running")

    def test_contact_order_and_net_force(self):
        rows = np.zeros((4, 12))
        rows[:, :2] = [[1, 3], [3, 2], [1, 2], [0, 3]]
        rows[:, 8] = [1, 0.25, 42, 0.5]
        self.assertEqual(support(rows[:3], 3, 0), (0.75, False))
        self.assertEqual(support(rows, 3, 0), (0.75, True))
        rows[:, :2] = rows[:, 1::-1]
        rows[:, 8] *= -1
        self.assertEqual(support(rows, 3, 0), (0.75, True))


class PhysicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.env = verified_env()

    def setUp(self):
        self.env.reset()

    def test_reject(self):
        for bad in [np.zeros(27), np.zeros(28, complex), np.full(28, np.nan),
                    np.r_[0.4, 0.4, np.zeros(26)], np.r_[np.zeros(27), 9.0]]:
            self.env.reset()
            with self.assertRaises(InvalidAction):
                self.env.step(bad)
            self.assertEqual(self.env.steps, 0)
            self.assertEqual(self.env.status, "invalid_action")

    def test_isolated_observations_and_reset(self):
        e = self.env
        obs = e.observe()
        obs["qpos"][:] = 4
        obs["contacts"][:] = 9
        self.assertEqual(e.data.qpos[2], 0.34)
        self.assertTrue(e.on_table)
        first = e.step(np.zeros(28))
        e.reset()
        again = e.step(np.zeros(28))
        for k in first:
            np.testing.assert_array_equal(first[k], again[k])

    def test_world_twist_and_caps(self):
        e = self.env
        for i in range(3):
            e.reset()
            command = np.zeros(28)
            command[i] = 0.1
            command[i+3] = 1
            obs = e.step(command)
            self.assertAlmostEqual(obs["wrist_twist"][i], 0.04)
            self.assertAlmostEqual(obs["wrist_twist"][i+3], 0.16)
            for _ in range(24):
                obs = e.step(command)
                self.assertLessEqual(np.linalg.norm(obs["qfrc_applied"][:3]), 60.00001)
                self.assertLessEqual(np.linalg.norm(obs["qfrc_applied"][3:6]), 4.00001)
                np.testing.assert_array_equal(obs["qfrc_applied"][6:], 0)
            self.assertAlmostEqual(obs["body_velocity"][1, i], 1, delta=0.03)
            self.assertAlmostEqual(obs["body_velocity"][1, i+3], 0.1, delta=0.01)

    def test_partial_trace(self):
        with tempfile.TemporaryDirectory() as tmp:
            policy = Path(tmp) / "idle.py"
            policy.write_text("class Policy:\n    def act(self, obs): return [0.] * 28\n")
            out = Path(tmp) / "run"
            info = evaluate(self.env, policy, out, 3)
            self.assertEqual(info["status"], "partial")
            with np.load(out / "trajectory.npz", allow_pickle=False) as trace:
                self.assertEqual(trace["qpos"].shape, (31, 36))
                self.assertEqual(trace["commands"].shape, (3, 28))
                self.assertEqual(trace["offsets"][-1], len(trace["contacts"]))
                np.testing.assert_array_equal(trace["qpos"][-1], self.env.data.qpos)
                np.testing.assert_allclose(trace["metrics"][:, 0], np.arange(31) * 0.001)
                np.testing.assert_array_equal(trace["metrics"][:, 2:], np.tile([0, 1], (31, 1)))

    def test_error_record(self):
        with tempfile.TemporaryDirectory() as tmp:
            policy = Path(tmp) / "bad.py"
            policy.write_text("class Policy:\n    def act(self, obs): return [0.] * 27\n")
            out = Path(tmp) / "run"
            info = evaluate(self.env, policy, out, 3)
            self.assertEqual(info["status"], "invalid_action")
            self.assertEqual(info["steps"], 0)
            self.assertIn("rejected_action", info)


if __name__ == "__main__":
    unittest.main()

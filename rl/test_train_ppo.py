#!/usr/bin/env python3
"""Guard tests for rl/train_ppo.py eval (skipped if the RL dependencies are missing).

The registered deterministic evaluation must not change when the non-registered
stochastic diagnostic (Amendment 2) is added or run.

    rl/.venv/bin/python rl/test_train_ppo.py
"""

from pathlib import Path
import json
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

try:
    from rl import train_ppo as tp
    import stable_baselines3  # noqa: F401
except ImportError:  # CI runners without the optional RL dependencies
    tp = None


@unittest.skipIf(tp is None, "stable-baselines3/mujoco not installed")
class EvalGuardTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.tmp.name)
        tp.main(["train", "--out", str(cls.root / "run"), "--n-envs", "1",
                 "--total-timesteps", "512", "--checkpoint-freq", "256"])
        cls.ckpt = str(cls.root / "run" / "final.zip")

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def registered(self, name):
        out = self.root / name
        tp.main(["eval", "--checkpoint", self.ckpt, "--out", str(out), "--no-video",
                 "--episodes", "2", "--steps", "40"])
        return out

    def test_registered_path_unchanged_by_diagnostic(self):
        a = self.registered("a")
        before = (a / "eval.json").read_bytes()
        self.assertFalse((a / "stochastic_eval.json").exists())
        # Running the diagnostic into the same directory must not touch eval.json.
        tp.main(["eval", "--checkpoint", self.ckpt, "--out", str(a), "--stochastic",
                 "--sampling-seeds", "2", "--episodes", "2", "--steps", "40"])
        self.assertEqual((a / "eval.json").read_bytes(), before)
        # A fresh registered-path run reproduces the same bytes (deterministic).
        b = self.registered("b")
        self.assertEqual((b / "eval.json").read_bytes(), before)
        self.assertFalse((b / "stochastic_eval.json").exists())
        self.assertEqual(sorted(p.name for p in b.iterdir()), ["eval.json"])

    def test_smoke_run_not_eligible_and_not_scored(self):
        out = self.registered("elig")
        # registered protocol args are not used here (2 episodes), so also check directly
        ok, why = tp.eligibility(self.ckpt)
        self.assertFalse(ok)
        self.assertTrue(any("incomplete" in w or "target" in w for w in why))
        d = json.loads((out / "eval.json").read_text())["summary"]
        self.assertFalse(d["scoring_eligible"])
        self.assertIsNone(d["acceptance_if_registered"])
        self.assertIn("NOT ELIGIBLE", d["acceptance_note"])
        self.assertIn("forward_distance_m", d)   # descriptive metrics still reported

    def test_registered_protocol_smoke_run_still_not_scored(self):
        out = self.root / "reg"
        tp.main(["eval", "--checkpoint", self.ckpt, "--out", str(out), "--no-video"])
        d = json.loads((out / "eval.json").read_text())["summary"]
        self.assertTrue(d["registered_protocol"])
        self.assertFalse(d["scoring_eligible"])
        self.assertIsNone(d["acceptance_if_registered"])

    def test_eligibility_requires_record_and_matching_final(self):
        import shutil
        run = self.root / "fake"
        shutil.copytree(self.root / "run", run)
        final = run / "final.zip"
        (run / tp.COMPLETION_FILE).unlink()
        self.assertFalse(tp.eligibility(final)[0])           # no record
        reg = tp.REGISTERED
        tp.write_completion(run, 0, reg["n_envs"], reg["total_timesteps"],
                            reg["total_timesteps"], 0.0)
        self.assertEqual(tp.eligibility(final), (True, []))  # complete record
        self.assertFalse(tp.eligibility(run / "checkpoints" / "ckpt_256.zip")[0])
        tp.write_completion(run, 0, reg["n_envs"], reg["total_timesteps"],
                            reg["total_timesteps"] - 1, 10.0)  # wall-clock stop
        self.assertFalse(tp.eligibility(final)[0])
        tp.write_completion(run, 0, reg["n_envs"], reg["total_timesteps"],
                            reg["total_timesteps"], 0.0)
        with open(final, "ab") as f:                          # checkpoint altered
            f.write(b"x")
        self.assertFalse(tp.eligibility(final)[0])

    def test_stochastic_output(self):
        out = self.root / "s"
        tp.main(["eval", "--checkpoint", self.ckpt, "--out", str(out), "--stochastic",
                 "--sampling-seeds", "2", "--episodes", "2", "--steps", "40"])
        self.assertEqual(sorted(p.name for p in out.iterdir()), ["stochastic_eval.json"])
        d = json.loads((out / "stochastic_eval.json").read_text())
        self.assertIn("NON-REGISTERED", d["label"])
        self.assertEqual(d["sampling_seeds"], [0, 1])
        self.assertEqual(len(d["per_sampling_seed"]), 2)
        self.assertIn("mean_steps", d["mean_over_sampling_seeds"])


if __name__ == "__main__":
    unittest.main()

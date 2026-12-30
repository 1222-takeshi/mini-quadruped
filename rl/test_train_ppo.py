#!/usr/bin/env python3
"""Guard tests for rl/train_ppo.py eval (skipped if the RL dependencies are missing).

The registered deterministic evaluation must not change when the non-registered
stochastic diagnostic (Amendment 2) is added or run.

    rl/.venv/bin/python rl/test_train_ppo.py
"""

from pathlib import Path
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from rl.completion import ELIGIBILITY_RECORD, identity_problems, seed_complete, sha256_file, write_record

try:
    from rl import train_ppo as tp
    import stable_baselines3  # noqa: F401
except ImportError:  # runners without the optional RL dependencies
    if os.environ.get("REQUIRE_RL_DEPS"):  # CI installs them: a skip would hide the tests
        raise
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
                            reg["total_timesteps"], 0.0,
                            reg["total_timesteps"])
        self.assertEqual(tp.eligibility(final), (True, []))  # complete record
        self.assertFalse(tp.eligibility(run / "checkpoints" / "ckpt_256.zip")[0])
        tp.write_completion(run, 0, reg["n_envs"], reg["total_timesteps"],
                            reg["total_timesteps"] - 1, 10.0,
                            reg["total_timesteps"] - 1)  # wall-clock stop
        self.assertFalse(tp.eligibility(final)[0])
        tp.write_completion(run, 0, reg["n_envs"], reg["total_timesteps"],
                            reg["total_timesteps"], 0.0,
                            reg["total_timesteps"])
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


class SeedCompleteTest(unittest.TestCase):
    """Completion logic and the notebook skip/evaluate gate (stdlib only)."""

    def make(self, d, files=("final.zip", "final_vecnorm.pkl"), record=(512, 512), **ident):
        for n in files:
            (d / n).write_bytes(b"x")
        if record:
            rec = dict(seed=0, n_envs=16, target_timesteps=512, timesteps_done=512,
                       target_reached=True, final_checkpoint="final.zip")
            if (d / "final.zip").is_file() and (d / "final_vecnorm.pkl").is_file():
                rec.update(final_sha256=sha256_file(d / "final.zip"),
                           final_vecnorm_sha256=sha256_file(d / "final_vecnorm.pkl"))
            rec.update(ident)
            (d / ELIGIBILITY_RECORD).write_text(json.dumps(rec))
            write_record(d, *record)

    def gate(self, d, total=512, seed=0, n_envs=16):
        return seed_complete(d, total, seed, n_envs)

    def test_requires_full_set(self):
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            self.assertFalse(self.gate(d))
            self.make(d, files=("final.zip",), record=None)  # old notebook's "done"
            self.assertFalse(self.gate(d))
            self.make(d, record=None)
            self.assertFalse(self.gate(d))
            write_record(d, 512, 512)
            self.assertFalse(self.gate(d))  # no run_complete.json: not eligible
            self.make(d)
            self.assertTrue(self.gate(d))
            (d / "final_vecnorm.pkl").unlink()
            self.assertFalse(self.gate(d))

    def test_record_must_reach_target(self):
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            self.make(d, record=(256, 512))
            self.assertFalse(self.gate(d))
            self.make(d, record=(512, 512))
            self.assertFalse(self.gate(d, total=1024))  # different budget
            (d / "complete.json").write_text("{not json")
            self.assertFalse(self.gate(d))

    def test_gate_rejects_mismatched_identity_record(self):
        # Each real run_complete.json below disagrees with the run the notebook asks for.
        cases = [dict(seed=1), dict(n_envs=8), dict(target_timesteps=256),
                 dict(final_sha256="0" * 64), dict(final_vecnorm_sha256="0" * 64),
                 dict(target_reached=False), dict(timesteps_done=100)]
        for bad in cases:
            with tempfile.TemporaryDirectory() as t:
                d = Path(t)
                self.make(d, **bad)
                self.assertFalse(self.gate(d), bad)
                self.assertTrue(identity_problems(d / "final.zip", (0,), 16, 512), bad)
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            self.make(d)
            self.assertTrue(self.gate(d))
            (d / "final.zip").write_bytes(b"changed after the record")  # hash drift
            self.assertFalse(self.gate(d))

    def test_notebook_uses_gate(self):
        nb = json.loads((Path(__file__).parent / "colab_rl_gait.ipynb").read_text())
        src = "\n".join("".join(c["source"]) for c in nb["cells"])
        self.assertNotIn("os.path.exists(f'{OUT}/seed{SEED}/final.zip')", src)
        gated = [c for c in nb["cells"] if "seed_complete(" in "".join(c["source"])]
        self.assertGreaterEqual(len(gated), 3)
        for c in gated:  # each cell must run alone after a kernel restart
            self.assertIn("from rl.completion import seed_complete", "".join(c["source"]))
        self.assertGreaterEqual(src.count("seed_complete(f'{OUT}/seed{SEED}', 3000000, SEED, 16)"), 3)


@unittest.skipIf(tp is None, "stable-baselines3/mujoco not installed")
class DisconnectResumeTest(unittest.TestCase):
    def test_checkpoint_at_target_without_finals_completes(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256"]
            tp.main(base + ["--total-timesteps", "512"])
            # Simulate the disconnect: the ckpt_512 pair was saved, finals never published.
            for n in ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json"):
                (out / n).unlink()
            self.assertTrue((out / "checkpoints" / "ckpt_512.zip").exists())
            self.assertFalse(seed_complete(out, 512, 0, 1))
            ckpt_before = (out / "checkpoints" / "ckpt_512.zip").read_bytes()
            tp.main(base + ["--total-timesteps", "512", "--resume"])
            self.assertTrue(seed_complete(out, 512, 0, 1))
            rec = json.loads((out / "complete.json").read_text())
            self.assertGreaterEqual(rec["timesteps_done"], 512)
            # Published by training (from ckpt_256 + the final update), not by renaming
            # the checkpoint pair.
            self.assertNotEqual((out / "final.zip").read_bytes(), ckpt_before)
            # Rerun on a complete seed is a no-op.
            self.assertTrue((out / "run_complete.json").is_file())
            self.assertEqual(tp.eligibility(out / "final.zip")[0], False)  # smoke budget
            self.assertEqual(json.loads((out / "run_complete.json").read_text())
                             ["timesteps_done"], rec["timesteps_done"])
            stamp = (out / "complete.json").stat().st_mtime_ns
            ide = (out / "run_complete.json").stat().st_mtime_ns
            tp.main(base + ["--total-timesteps", "512", "--resume"])
            self.assertEqual((out / "complete.json").stat().st_mtime_ns, stamp)
            self.assertEqual((out / "run_complete.json").stat().st_mtime_ns, ide)

    def test_wall_clock_cutoff_discarded_rollout_not_eligible(self):
        reg = tp.REGISTERED
        with tempfile.TemporaryDirectory() as t:
            out = Path(t)
            (out / "final.zip").write_bytes(b"m")
            (out / "final_vecnorm.pkl").write_bytes(b"n")
            # Steps reached the target only through a rollout that was never optimised.
            tp.write_completion(out, 0, reg["n_envs"], reg["total_timesteps"],
                                reg["total_timesteps"], 10.0,
                                reg["total_timesteps"] - reg["n_envs"] * 2048)
            rec = json.loads((out / tp.COMPLETION_FILE).read_text())
            self.assertFalse(rec["target_reached"])
            self.assertFalse(tp.eligibility(out / "final.zip")[0])

    def test_wall_clock_cutoff_run_writes_no_completion_record(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            tp.main(["train", "--out", str(out), "--n-envs", "1", "--total-timesteps", "4096",
                     "--checkpoint-freq", "256", "--max-wall-seconds", "0.001"])
            rec = json.loads((out / tp.COMPLETION_FILE).read_text())
            self.assertFalse(rec["target_reached"])
            self.assertLess(rec["timesteps_optimised"], 4096)
            self.assertFalse((out / "complete.json").exists())

    def test_no_training_keeps_finals(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256"]
            tp.main(base + ["--total-timesteps", "512"])
            before = {n: (out / n).read_bytes() for n in
                      ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json")}
            tp.main(base + ["--total-timesteps", "0"])  # remaining <= 0: nothing trains
            for n, b in before.items():
                self.assertEqual((out / n).read_bytes(), b, n)

    def test_latest_checkpoint_below(self):
        with tempfile.TemporaryDirectory() as t:
            c = Path(t)
            for n in (256, 512):
                (c / f"ckpt_{n}.zip").write_bytes(b"x")
                (c / f"ckpt_{n}_vecnorm.pkl").write_bytes(b"x")
            self.assertEqual(tp.latest_checkpoint(c).name, "ckpt_512.zip")
            self.assertEqual(tp.latest_checkpoint(c, below=512).name, "ckpt_256.zip")
            self.assertIsNone(tp.latest_checkpoint(c, below=256))


if __name__ == "__main__":
    unittest.main()

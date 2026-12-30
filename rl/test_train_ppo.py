#!/usr/bin/env python3
"""Guard tests for rl/train_ppo.py eval (skipped if the RL dependencies are missing).

The registered deterministic evaluation must not change when the non-registered
stochastic diagnostic (Amendment 2) is added or run.

    rl/.venv/bin/python rl/test_train_ppo.py
"""

from pathlib import Path
import hashlib
import json
import os
import re
import shutil
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from rl import completion
from rl.completion import (ELIGIBILITY_RECORD, artifact_problems, eval_problems, identity_problems,
                           pair_identity, seed_complete, sha256_file, write_record)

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
        rec = tp.write_completion(run, 0, reg["n_envs"], reg["total_timesteps"],
                                  reg["total_timesteps"], 0.0, reg["total_timesteps"])
        write_record(run, reg["total_timesteps"], reg["total_timesteps"], rec["pair_id"])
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

    def test_eligibility_bound_to_evaluated_pair_when_swapped_mid_evaluation(self):
        import shutil
        from unittest import mock
        reg = tp.REGISTERED
        run = self.root / "swap" / "seed0"
        shutil.copytree(self.root / "run", run)
        # The evaluated pair (real, loadable) is NOT the publication the records describe.
        evaluated = ((run / "final.zip").read_bytes(), (run / "final_vecnorm.pkl").read_bytes())
        (run / "final.zip").write_bytes(b"published-model")
        (run / "final_vecnorm.pkl").write_bytes(b"published-norm")
        rec = tp.write_completion(run, 0, reg["n_envs"], reg["total_timesteps"],
                                  reg["total_timesteps"], 0.0, reg["total_timesteps"])
        write_record(run, reg["total_timesteps"], reg["total_timesteps"], rec["pair_id"])
        self.assertTrue(tp.eligibility(run / "final.zip")[0])   # the published pair is eligible
        (run / "final.zip").write_bytes(evaluated[0])
        (run / "final_vecnorm.pkl").write_bytes(evaluated[1])
        self.assertFalse(tp.eligibility(run / "final.zip")[0])  # the evaluated pair is not

        real_close = tp.QuadrupedEnv.close

        def swap_then_close(env):  # after load and episodes, before the eligibility decision
            (run / "final.zip").write_bytes(b"published-model")
            (run / "final_vecnorm.pkl").write_bytes(b"published-norm")
            return real_close(env)

        out = self.root / "swap_out"
        with mock.patch.object(tp.QuadrupedEnv, "close", swap_then_close):
            tp.main(["eval", "--checkpoint", str(run / "final.zip"), "--out", str(out),
                     "--episodes", "1", "--steps", "5", "--no-video"])
        self.assertTrue(tp.eligibility(run / "final.zip")[0])   # path now holds eligible pair
        d = json.loads((out / "eval.json").read_text())["summary"]
        self.assertFalse(d["scoring_eligible"])
        self.assertIsNone(d["acceptance_if_registered"])
        self.assertTrue(any("hash" in w for w in d["eligibility_reasons"]))
        self.assertEqual(d["artifacts"]["checkpoint_sha256"],
                         hashlib.sha256(evaluated[0]).hexdigest())

    def test_mid_load_swap_cannot_change_evaluated_pair(self):
        from unittest import mock
        reg = tp.REGISTERED
        run = self.root / "loadswap" / "seed0"
        shutil.copytree(self.root / "run", run)
        paths = (run / "final.zip", run / "final_vecnorm.pkl")
        evaluated = tuple(p.read_bytes() for p in paths)
        other = (b"published-model", b"published-norm")
        rec = tp.write_completion(run, 0, reg["n_envs"], reg["total_timesteps"],
                                  reg["total_timesteps"], 0.0, reg["total_timesteps"])
        write_record(run, reg["total_timesteps"], reg["total_timesteps"], rec["pair_id"])
        loaded = []

        def swapping(real, index):
            def load(path, *a, **kw):
                # The files at the original path are swapped for the duration of the load and
                # restored afterwards; record the bytes this load really reads.
                for p, o in zip(paths, other):
                    p.write_bytes(o)
                try:
                    loaded.append((index, Path(path).read_bytes()))
                    return real(path, *a, **kw)
                finally:
                    for p, b in zip(paths, evaluated):
                        p.write_bytes(b)
            return load

        from stable_baselines3 import PPO
        from stable_baselines3.common.vec_env import VecNormalize
        out = self.root / "loadswap_out"
        with mock.patch.object(PPO, "load", staticmethod(swapping(PPO.load, 0))), \
                mock.patch.object(VecNormalize, "load", staticmethod(swapping(VecNormalize.load, 1))):
            tp.main(["eval", "--checkpoint", str(paths[0]), "--out", str(out),
                     "--episodes", "1", "--steps", "5", "--no-video"])
        d = json.loads((out / "eval.json").read_text())["summary"]
        self.assertEqual(len(loaded), 2)
        for index, data in loaded:  # what was loaded is exactly what was hashed
            self.assertEqual(hashlib.sha256(data).hexdigest(),
                             list(d["artifacts"].values())[index])
            self.assertNotEqual(data, other[index])
        self.assertEqual(d["artifacts"]["checkpoint_sha256"],
                         hashlib.sha256(evaluated[0]).hexdigest())
        self.assertEqual(d["artifacts"]["vecnorm_sha256"],
                         hashlib.sha256(evaluated[1]).hexdigest())
        # Never acceptance results for artifacts other than the ones loaded.
        self.assertFalse(d["scoring_eligible"] and d["acceptance_if_registered"] is not None
                         and d["artifacts"]["checkpoint_sha256"]
                         == hashlib.sha256(other[0]).hexdigest())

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
                       timesteps_optimised=512, target_reached=True, final_checkpoint="final.zip",
                       final_vecnorm="final_vecnorm.pkl")
            if (d / "final.zip").is_file() and (d / "final_vecnorm.pkl").is_file():
                rec.update(final_sha256=sha256_file(d / "final.zip"),
                           final_vecnorm_sha256=sha256_file(d / "final_vecnorm.pkl"))
                rec["pair_id"] = pair_identity(rec["final_sha256"], rec["final_vecnorm_sha256"],
                                               rec["seed"], rec["n_envs"])
            rec.update(ident)
            (d / ELIGIBILITY_RECORD).write_text(json.dumps(rec))
            write_record(d, *record, pair_id=rec.get("pair_id"))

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
            write_record(d, 512, 512, "x")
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

    def test_legacy_record_without_optimised_count_is_incomplete(self):
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            self.make(d)
            self.assertTrue(self.gate(d))
            rec = json.loads((d / ELIGIBILITY_RECORD).read_text())
            del rec["timesteps_optimised"]   # older wall-clock-cutoff record format
            (d / ELIGIBILITY_RECORD).write_text(json.dumps(rec))
            self.assertFalse(self.gate(d))
            self.assertTrue(identity_problems(d / "final.zip", (0,), 16, 512))

    def test_gate_rejects_mismatched_identity_record(self):
        # Each real run_complete.json below disagrees with the run the notebook asks for.
        cases = [dict(seed=1), dict(n_envs=8), dict(target_timesteps=256),
                 dict(final_sha256="0" * 64), dict(final_vecnorm_sha256="0" * 64),
                 dict(target_reached=False), dict(timesteps_done=100),
                 dict(timesteps_optimised=256), dict(timesteps_optimised=None),
                 dict(timesteps_optimised=True), dict(timesteps_optimised=512.0)]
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

    def test_both_gates_share_one_validation(self):
        # mid-publish (finals + run_complete.json, no complete.json) and a seed-0 set under
        # seed 1 must be rejected by seed_complete AND identity_problems alike.
        with tempfile.TemporaryDirectory() as t:
            d = Path(t) / "seed0"
            d.mkdir()
            self.make(d)
            self.assertTrue(self.gate(d))
            self.assertEqual(identity_problems(d / "final.zip", (0,), 16, 512), [])
            (d / "complete.json").unlink()
            self.assertFalse(self.gate(d))
            self.assertTrue(identity_problems(d / "final.zip", (0,), 16, 512))
            self.assertEqual(identity_problems(d / "final.zip", (0,), 16, 512),
                             artifact_problems(d, (0,), 16, 512))
            write_record(d, 512, 512, json.loads((d / ELIGIBILITY_RECORD).read_text())["pair_id"])
            d1 = Path(t) / "seed1"
            shutil.copytree(d, d1)
            self.assertFalse(self.gate(d1, seed=1))
            self.assertTrue(identity_problems(d1 / "final.zip", (1,), 16, 512))
            self.assertTrue(self.gate(d1, seed=0))  # same bytes are fine for the seed they name

    def test_pair_binding_in_gates(self):
        cases = [dict(pair_id=None), dict(pair_id="0" * 64)]
        for bad in cases:
            with tempfile.TemporaryDirectory() as t:
                d = Path(t)
                self.make(d, **bad)
                self.assertFalse(self.gate(d), bad)
                self.assertTrue(identity_problems(d / "final.zip", (0,), 16, 512), bad)
        with tempfile.TemporaryDirectory() as t:  # complete.json from another publication
            d = Path(t)
            self.make(d)
            write_record(d, 512, 512, "1" * 64)
            self.assertFalse(self.gate(d))
        with tempfile.TemporaryDirectory() as t:  # seed/n_envs edited without recomputing the id
            d = Path(t)
            self.make(d)
            rec = json.loads((d / ELIGIBILITY_RECORD).read_text())
            rec["seed"] = 1
            (d / ELIGIBILITY_RECORD).write_text(json.dumps(rec))
            self.assertFalse(seed_complete(d, 512, 1, 16))

    def good_eval(self, d, **summary):
        s = dict(checkpoint=str(d / "final.zip"), registered_protocol=True, episodes=20,
                 seeds=[1000, 1019], episode_steps=500, n_fell=0, scoring_eligible=True,
                 artifacts=dict(checkpoint_sha256=sha256_file(d / "final.zip"),
                                vecnorm_sha256=sha256_file(d / "final_vecnorm.pkl")),
                 acceptance_if_registered={"1_finite": True, "2_upright": True,
                                           "3_forward": True, "4_heading": True, "pass": True})
        s.update(summary)
        (d / "eval.json").write_text(json.dumps(dict(summary=s, episodes=[])))
        return d / "eval.json"

    def test_eval_summary_requires_current_artifact_identities(self):
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            self.make(d)
            ev = self.good_eval(d)
            self.assertEqual(eval_problems(d, ev), (True, []))
            # finals replaced, old eval.json restored (fresh mtime would fool a timestamp check)
            (d / "final_vecnorm.pkl").write_bytes(b"other normaliser")
            self.assertFalse(eval_problems(d, ev)[0])
            self.assertTrue(eval_problems(d, ev)[1])
            self.make(d)
            (d / "final.zip").write_bytes(b"other zip")
            self.assertTrue(eval_problems(d, ev)[1])
            self.make(d)
            summary = json.loads(ev.read_text())["summary"]
            summary.pop("artifacts")  # legacy eval.json
            ev.write_text(json.dumps(dict(summary=summary)))
            self.assertTrue(eval_problems(d, ev)[1])

    def test_eval_summary_strict_types(self):
        crit = {"1_finite": True, "2_upright": True, "3_forward": True, "4_heading": True}
        cases = [dict(acceptance_if_registered=dict(crit, **{"pass": "false"})),
                 dict(acceptance_if_registered=dict(crit, **{"pass": 1})),
                 dict(acceptance_if_registered=dict(crit, **{"pass": True, "2_upright": False})),
                 dict(acceptance_if_registered=dict(crit)),
                 dict(acceptance_if_registered=[True]), dict(acceptance_if_registered="pass"),
                 dict(acceptance_if_registered=None),
                 dict(scoring_eligible="true"), dict(registered_protocol=1),
                 dict(episodes=20.0), dict(episodes="20"), dict(episode_steps=100),
                 dict(seeds=[1000, 1018]), dict(seeds="x"), dict(seeds=None),
                 dict(n_fell="0"), dict(n_fell=None), dict(artifacts="abc"),
                 dict(artifacts=dict(checkpoint_sha256=1, vecnorm_sha256=2)),
                 dict(checkpoint=None), dict(checkpoint=["a"]),
                 dict(checkpoint="/elsewhere/final.zip")]
        for bad in cases:
            with tempfile.TemporaryDirectory() as t:
                d = Path(t)
                self.make(d)
                ev = self.good_eval(d, **bad)
                ok, why = eval_problems(d, ev)  # must not raise
                self.assertFalse(ok, bad)
                self.assertTrue(why, bad)
        for text in ("[]", '{"summary": 3}', '{"summary": null}', "{bad", '{"summary": {}}'):
            with tempfile.TemporaryDirectory() as t:
                d = Path(t)
                self.make(d)
                (d / "eval.json").write_text(text)
                self.assertEqual(eval_problems(d, d / "eval.json")[0], False, text)
        with tempfile.TemporaryDirectory() as t:  # a failing seed is a clean "not passed"
            d = Path(t)
            self.make(d)
            crit = {"1_finite": True, "2_upright": False, "3_forward": True, "4_heading": True}
            ev = self.good_eval(d, acceptance_if_registered=dict(crit, **{"pass": False}))
            self.assertEqual(eval_problems(d, ev), (False, []))

    def test_notebook_summary_uses_identity_check(self):
        nb = json.loads((Path(__file__).parent / "colab_rl_gait.ipynb").read_text())
        src = "".join(nb["cells"][7]["source"])
        self.assertIn("eval_problems(", src)
        self.assertNotIn("getmtime", src)
        self.assertIn("passed += ok is True", src)

    def test_registered_eval_protocol_constants_agree(self):
        if tp is not None:
            r = tp.REGISTERED
            self.assertEqual((completion.EVAL_EPISODES, completion.EVAL_SEED0),
                             (r["eval_episodes"], r["eval_seed0"]))

    def test_strict_record_types(self):
        cases = [dict(seed=False), dict(seed=0.0), dict(seed="0"), dict(seed=True),
                 dict(final_vecnorm="other.pkl"), dict(final_vecnorm=None),
                 dict(n_envs=16.0), dict(n_envs=True), dict(timesteps_done=1e999),
                 dict(timesteps_done=512.0), dict(target_timesteps=512.0),
                 dict(max_wall_seconds=1e999), dict(max_wall_seconds="soon"),
                 dict(max_wall_seconds=True), dict(final_checkpoint="ckpt.zip")]
        for bad in cases:
            with tempfile.TemporaryDirectory() as t:
                d = Path(t)
                self.make(d, **bad)
                self.assertFalse(self.gate(d), bad)
                self.assertTrue(identity_problems(d / "final.zip", (0,), 16, 512), bad)
        with tempfile.TemporaryDirectory() as t:  # seed 1 == True in Python, must not match
            d = Path(t)
            self.make(d, seed=True)
            self.assertFalse(seed_complete(d, 512, 1, 16))
            self.assertTrue(identity_problems(d / "final.zip", (1,), 16, 512))

    def test_overflow_and_nonfinite_literals_fail_cleanly(self):
        big = "9" * 5000
        for lit in ("1e999", "NaN", "Infinity", "-Infinity", big):
            for name in ("complete.json", ELIGIBILITY_RECORD):
                with tempfile.TemporaryDirectory() as t:
                    d = Path(t)
                    self.make(d)
                    text = (d / name).read_text()
                    key = "timesteps_done"
                    patched = text.replace(f'"{key}": 512', f'"{key}": {lit}')
                    self.assertNotEqual(patched, text)
                    (d / name).write_text(patched)
                    self.assertFalse(self.gate(d), (lit, name))
                    self.assertTrue(identity_problems(d / "final.zip", (0,), 16, 512))
        with tempfile.TemporaryDirectory() as t:  # complete.json written compactly by write_record
            d = Path(t)
            self.make(d)
            (d / "complete.json").write_text('{"timesteps_done": 1e999, "total_timesteps": 512}')
            self.assertFalse(self.gate(d))
            (d / "complete.json").write_text('{"timesteps_done": true, "total_timesteps": 512}')
            self.assertFalse(self.gate(d))
            (d / "complete.json").write_text('{"timesteps_done": 512.0, "total_timesteps": 512}')
            self.assertFalse(self.gate(d))

    def test_huge_integer_fields_rejected_without_raising(self):
        for key in ("max_wall_seconds", "timesteps_done", "n_envs", "seed"):
            with tempfile.TemporaryDirectory() as t:
                d = Path(t)
                self.make(d, **{key: 10 ** 400})
                self.assertFalse(self.gate(d), key)
                self.assertTrue(identity_problems(d / "final.zip", (0,), 16, 512), key)
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            self.make(d)
            (d / "complete.json").write_text(
                '{"timesteps_done": %d, "total_timesteps": 512}' % 10 ** 400)
            self.assertFalse(self.gate(d))

    def test_records_must_agree_on_timesteps_done(self):
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            self.make(d, record=(1024, 512))  # both meet the target but disagree (512 vs 1024)
            self.assertFalse(self.gate(d))
            self.assertTrue(identity_problems(d / "final.zip", (0,), 16, 512))
            self.make(d)
            self.assertTrue(self.gate(d))

    def test_env_tests_fail_not_skip_when_deps_required(self):
        import subprocess
        code = ("import sys, runpy; sys.modules['numpy'] = None; "
                "runpy.run_path(sys.argv[1], run_name='probe')")
        script = str(Path(__file__).parent / "test_env.py")
        env = {k: v for k, v in os.environ.items() if k != "REQUIRE_RL_DEPS"}
        ok = subprocess.run([sys.executable, "-I", "-c", code, script], env=env,
                            capture_output=True, text=True)
        self.assertEqual(ok.returncode, 0, ok.stderr)  # optional deps: still a skip
        env["REQUIRE_RL_DEPS"] = "1"
        bad = subprocess.run([sys.executable, "-I", "-c", code, script], env=env,
                             capture_output=True, text=True)
        self.assertNotEqual(bad.returncode, 0)
        self.assertIn("numpy", bad.stderr)

    def test_notebook_commands_do_not_depend_on_working_directory(self):
        nb = json.loads((Path(__file__).parent / "colab_rl_gait.ipynb").read_text())
        for c in nb["cells"]:
            for line in "".join(c["source"]).splitlines():
                if line.lstrip().startswith("!") and "rl/" in line:
                    for m in re.finditer(r"rl/", line):
                        self.assertTrue(line[:m.start()].endswith("/content/mini-quadruped/"),
                                        line)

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
    def test_startup_failure_keeps_final_artifacts(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256"]
            tp.main(base + ["--total-timesteps", "512"])
            names = ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json")
            before = {n: (out / n).read_bytes() for n in names}
            # Resume that must train (target above the finished run) but whose logger cannot
            # initialise: progress.csv is a directory.
            (out / "progress.csv").unlink()
            (out / "progress.csv").mkdir()
            with self.assertRaises(OSError):
                tp.main(base + ["--total-timesteps", "768", "--resume"])
            for n in names:
                self.assertEqual((out / n).read_bytes(), before[n], n)


    def test_setup_failure_after_startup_keeps_completed_seed(self):
        from unittest import mock
        from stable_baselines3 import PPO
        names = ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json")
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256"]
            tp.main(base + ["--total-timesteps", "512"])
            before = {n: (out / n).read_bytes() for n in names}
            with mock.patch.object(PPO, "_setup_learn", side_effect=RuntimeError("setup")):
                with self.assertRaises(RuntimeError):
                    tp.main(base + ["--total-timesteps", "768", "--resume"])
            for n in names:
                self.assertEqual((out / n).read_bytes(), before[n], n)
            # a failure after training started (while republishing) also restores the set
            with mock.patch.object(tp, "write_completion", side_effect=RuntimeError("late")):
                with self.assertRaises(RuntimeError):
                    tp.main(base + ["--total-timesteps", "768", "--resume"])
            for n in names:
                self.assertEqual((out / n).read_bytes(), before[n], n)
            self.assertFalse((out / ".staged_final").exists())

    def test_rename_failure_mid_staging_keeps_completed_seed(self):
        from unittest import mock
        names = ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json")
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256"]
            tp.main(base + ["--total-timesteps", "512"])
            before = {n: (out / n).read_bytes() for n in names}
            real, calls = os.replace, []

            def flaky(src, dst):
                if ".staged_final" in str(dst):
                    calls.append(dst)
                    if len(calls) == 2:
                        raise OSError("injected rename failure")
                return real(src, dst)

            with mock.patch.object(completion.os, "replace", flaky):
                with self.assertRaises(OSError):
                    tp.main(base + ["--total-timesteps", "768", "--resume"])
            self.assertGreaterEqual(len(calls), 2)
            for n in names:
                self.assertEqual((out / n).read_bytes(), before[n], n)
            self.assertTrue(seed_complete(out, 512, 0, 1))
            self.assertFalse((out / ".staged_final").exists())

    def test_stale_stage_is_recovered_not_wiped(self):
        names = ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json")
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256"]
            tp.main(base + ["--total-timesteps", "512"])
            before = {n: (out / n).read_bytes() for n in names}
            # A killed run / failed rollback: part of the set sits only in the stale stage.
            stale = out / ".staged_final"
            stale.mkdir()
            for n in names[:2]:
                os.replace(out / n, stale / n)
            stage = completion.stage_artifacts(out)  # must recover, not wipe, the stale stage
            self.assertEqual(sorted(p.name for p in stage.iterdir()), sorted(names))
            completion.restore_artifacts(out, stage)
            for n in names:
                self.assertEqual((out / n).read_bytes(), before[n], n)
            self.assertFalse(stale.exists())
            self.assertTrue(seed_complete(out, 512, 0, 1))

    def test_stale_stage_does_not_overwrite_valid_publication(self):
        names = ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json")
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256"]
            tp.main(base + ["--total-timesteps", "512"])
            before = {n: (out / n).read_bytes() for n in names}
            # Stale stage from an earlier interrupted run holds an older record.
            stale = out / ".staged_final"
            stale.mkdir()
            old = json.loads(before["complete.json"])
            old["timesteps_done"] = 256
            (stale / "complete.json").write_text(json.dumps(old))
            stage = completion.stage_artifacts(out)
            self.assertEqual((stale / "complete.json").read_bytes(), before["complete.json"])
            completion.restore_artifacts(out, stage)
            for n in names:
                self.assertEqual((out / n).read_bytes(), before[n], n)
            self.assertTrue(seed_complete(out, 512, 0, 1))
            self.assertFalse(stale.exists())

    def test_resume_overshoot_plus_corrupt_older_pair_raises_recovery(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "299",
                    "--total-timesteps", "300"]
            tp.main(base)
            ck = out / "checkpoints"
            self.assertEqual(self._pair_meta(ck, 299)["timesteps"], 512)  # verified overshoot
            (ck / "ckpt_100.zip").write_bytes(b"corrupt")
            (ck / "ckpt_100_vecnorm.pkl").write_bytes(b"corrupt")
            for n in ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json"):
                (out / n).unlink()
            with self.assertRaisesRegex(tp.ResumeError, "Recovery:"):
                tp.main(base + ["--resume"])

    def test_restore_removes_partial_files_of_failed_run(self):
        with tempfile.TemporaryDirectory() as t:
            d = Path(t)
            (d / "complete.json").write_text("old")
            (d / "final.zip").write_text("partial")
            stage = d / ".staged_final"
            stage.mkdir()
            os.replace(d / "complete.json", stage / "complete.json")
            completion.restore_artifacts(d, stage)
            self.assertEqual((d / "complete.json").read_text(), "old")
            self.assertFalse((d / "final.zip").exists())

    def test_resume_restarts_when_verified_checkpoint_overshoots_target(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            # target 300, cadence 299: ckpt_299 is saved after the second 256-step rollout and
            # holds 512 steps, over the target.
            base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "299",
                    "--total-timesteps", "300"]
            tp.main(base)
            ck = out / "checkpoints"
            self.assertEqual(self._pair_meta(ck, 299)["timesteps"], 512)
            for n in ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json"):
                (out / n).unlink()
            for _ in range(2):  # successive reruns recover, not raise
                tp.main(base + ["--resume"])
                self.assertTrue(seed_complete(out, 300, 0, 1))
                for n in ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json"):
                    (out / n).unlink()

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

    def _train_smoke(self, out, seed=0):
        base = ["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256",
                "--total-timesteps", "512", "--seed", str(seed)]
        tp.main(base)
        for n in ("final.zip", "final_vecnorm.pkl", "complete.json", "run_complete.json"):
            (out / n).unlink()
        return base

    def test_resume_rejects_cross_seed_checkpoint(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = self._train_smoke(out, seed=0)
            args = base[:-1] + ["1", "--resume"]  # same dir, requested seed 1
            with self.assertRaisesRegex(tp.ResumeError, "seed provenance"):
                tp.main(args)
            self.assertFalse((out / "final.zip").exists())
            self.assertFalse((out / "complete.json").exists())
            self.assertFalse((out / "run_complete.json").exists())

    def test_resume_falls_back_past_truncated_normalizer(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = self._train_smoke(out)
            ck = out / "checkpoints"
            self.assertTrue((ck / "ckpt_256_vecnorm.pkl").exists())
            # Newest usable pair below the target is ckpt_256; truncate its normalizer and
            # add an older good pair so there is something to fall back to.
            for suffix in (".zip", "_vecnorm.pkl", "_pair.json"):
                shutil.copy(ck / f"ckpt_256{suffix}", ck / f"ckpt_128{suffix}")
            norm = ck / "ckpt_256_vecnorm.pkl"
            norm.write_bytes(norm.read_bytes()[:20])
            tp.main(base + ["--resume"])
            self.assertTrue(seed_complete(out, 512, 0, 1))

    def test_resume_fails_clearly_when_no_pair_loads(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = self._train_smoke(out)
            norm = out / "checkpoints" / "ckpt_256_vecnorm.pkl"
            norm.write_bytes(norm.read_bytes()[:20])
            with self.assertRaisesRegex(tp.ResumeError, "Recovery:"):
                tp.main(base + ["--resume"])
            self.assertFalse((out / "final.zip").exists())

    def _pair_meta(self, ck, n):
        return json.loads((ck / f"ckpt_{n}_pair.json").read_text())

    def test_checkpoints_publish_pair_identity(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            self._train_smoke(out)
            m = self._pair_meta(out / "checkpoints", 256)
            self.assertEqual((m["seed"], m["n_envs"], m["timesteps"]), (0, 1, 256))
            rec = json.loads((out / "checkpoints" / "ckpt_256_pair.json").read_text())
            self.assertEqual(rec["pair_id"], pair_identity(
                sha256_file(out / "checkpoints" / "ckpt_256.zip"),
                sha256_file(out / "checkpoints" / "ckpt_256_vecnorm.pkl"), 0, 1))

    def test_resume_rejects_normalizer_from_another_seed(self):
        with tempfile.TemporaryDirectory() as t:
            a, b = Path(t) / "seed0", Path(t) / "seed1"
            base = self._train_smoke(a, seed=0)
            self._train_smoke(b, seed=1)
            ck = a / "checkpoints"
            shutil.copy(b / "checkpoints" / "ckpt_256_vecnorm.pkl", ck / "ckpt_256_vecnorm.pkl")
            with self.assertRaisesRegex(tp.ResumeError, "Recovery:"):
                tp.main(base + ["--resume"])
            self.assertFalse((a / "final.zip").exists())

    def test_resume_falls_back_past_mixed_pair(self):
        with tempfile.TemporaryDirectory() as t:
            a, b = Path(t) / "seed0", Path(t) / "seed1"
            base = self._train_smoke(a, seed=0)
            self._train_smoke(b, seed=1)
            ck = a / "checkpoints"
            for suffix in (".zip", "_vecnorm.pkl", "_pair.json"):
                shutil.copy(ck / f"ckpt_256{suffix}", ck / f"ckpt_128{suffix}")
            shutil.copy(b / "checkpoints" / "ckpt_256_vecnorm.pkl", ck / "ckpt_256_vecnorm.pkl")
            # ckpt_128 is a verified copy of the 256-step pair, within the name cadence span
            self.assertEqual(self._pair_meta(ck, 128)["timesteps"], 256)
            tp.main(base + ["--resume"])  # ckpt_256's normaliser is foreign: fall back to 128
            self.assertTrue(seed_complete(a, 512, 0, 1))

    def test_resume_rejects_different_n_envs(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = self._train_smoke(out)
            args = [x if x != "1" else "2" for x in base]
            self.assertIn("2", args)
            with self.assertRaisesRegex(tp.ResumeError, "configuration mismatch"):
                tp.main(args + ["--resume"])
            self.assertFalse((out / "final.zip").exists())

    def test_resume_requires_pair_record(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = self._train_smoke(out)
            (out / "checkpoints" / "ckpt_256_pair.json").unlink()
            with self.assertRaisesRegex(tp.ResumeError, "Recovery:"):
                tp.main(base + ["--resume"])

    def test_resume_skips_checkpoint_whose_step_count_disagrees_with_name(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = self._train_smoke(out)
            ck = out / "checkpoints"
            # A loadable, correctly published pair named ckpt_384 that holds 512 steps (the
            # target): resume used to pick it and exit without publishing finals.
            tp.main(["train", "--out", str(out / "x"), "--n-envs", "1", "--checkpoint-freq", "256",
                     "--total-timesteps", "512"])
            shutil.copy(out / "x" / "final.zip", ck / "ckpt_384.zip")
            shutil.copy(out / "x" / "final_vecnorm.pkl", ck / "ckpt_384_vecnorm.pkl")
            completion.write_pair_meta(ck / "ckpt_384.zip", ck / "ckpt_384_vecnorm.pkl", 0, 1, 512, 256)
            tp.main(base + ["--resume"])  # falls back to ckpt_256 and publishes finals
            self.assertTrue(seed_complete(out, 512, 0, 1))

    def test_resume_with_only_inconsistent_checkpoints_fails_clearly_or_restarts(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            base = self._train_smoke(out)
            ck = out / "checkpoints"
            meta = self._pair_meta(ck, 256)
            meta["timesteps"] = 999  # record disagrees with the loaded count
            meta["pair_id"] = pair_identity(meta["zip_sha256"], meta["vecnorm_sha256"], 0, 1)
            (ck / "ckpt_256_pair.json").write_text(json.dumps(meta))
            with self.assertRaisesRegex(tp.ResumeError, "Recovery:"):
                tp.main(base + ["--resume"])
            shutil.rmtree(ck)  # the documented recovery: restart from scratch
            tp.main(base + ["--resume"])
            self.assertTrue(seed_complete(out, 512, 0, 1))

    def test_eval_records_artifact_identities(self):
        with tempfile.TemporaryDirectory() as t:
            out = Path(t) / "seed0"
            self._train_smoke(out)
            tp.main(["train", "--out", str(out), "--n-envs", "1", "--checkpoint-freq", "256",
                     "--total-timesteps", "512", "--resume"])
            tp.main(["eval", "--checkpoint", str(out / "final.zip"), "--out", str(out / "e"),
                     "--no-video", "--episodes", "2", "--steps", "40"])
            art = json.loads((out / "e" / "eval.json").read_text())["summary"]["artifacts"]
            self.assertEqual(art, dict(checkpoint_sha256=sha256_file(out / "final.zip"),
                                       vecnorm_sha256=sha256_file(out / "final_vecnorm.pkl")))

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

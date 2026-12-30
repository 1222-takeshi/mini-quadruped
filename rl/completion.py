"""Seed completion record for the RL study (stdlib only, so the Colab kernel can import it).

A seed is complete only when final.zip, final_vecnorm.pkl, run_complete.json (final-checkpoint identity used for
acceptance eligibility) and complete.json all exist and
complete.json says training reached the target budget. complete.json is written last, by
the normal training path, after training has finished at the target.
"""

from pathlib import Path
import hashlib
import json
import math
import os
import shutil

FINAL_FILES = ("final.zip", "final_vecnorm.pkl")
RECORD = "complete.json"
ELIGIBILITY_RECORD = "run_complete.json"  # final-checkpoint identity, scored by eval


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _reject_constant(name):
    raise ValueError(f"non-finite JSON constant {name}")


def _load_json(path):
    """Parsed JSON object, or None. NaN/Infinity constants are rejected; overflowing literals
    (1e999) parse to inf and are caught by the strict type checks below."""
    try:
        rec = json.loads(Path(path).read_text(), parse_constant=_reject_constant)
    except (OSError, ValueError, RecursionError):
        return None
    return rec if isinstance(rec, dict) else None


def _is_int(v):
    return isinstance(v, int) and not isinstance(v, bool)


def _is_finite_number(v):
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(v)
    except OverflowError:  # a JSON integer too large for a float, e.g. 10**400
        return False


def pair_identity(zip_sha256, vecnorm_sha256, seed, n_envs):
    """Identity of one checkpoint publication: the two artifact hashes plus the run config.

    Any change to either file, the seed or the environment count yields a different id."""
    blob = json.dumps(dict(zip=zip_sha256, vecnorm=vecnorm_sha256, seed=seed, n_envs=n_envs),
                      sort_keys=True).encode()
    return hashlib.sha256(blob).hexdigest()


PAIR_SUFFIX = "_pair.json"


def pair_meta_path(ckpt_zip):
    ckpt_zip = Path(ckpt_zip)
    return ckpt_zip.with_name(ckpt_zip.stem + PAIR_SUFFIX)


def write_pair_meta(ckpt_zip, vecnorm, seed, n_envs, timesteps, checkpoint_freq):
    """Bind a checkpoint zip and its normaliser to one publication; written after both files."""
    z, n = sha256_file(ckpt_zip), sha256_file(vecnorm)
    meta = dict(seed=seed, n_envs=n_envs, timesteps=int(timesteps),
                checkpoint_freq=int(checkpoint_freq), zip_sha256=z, vecnorm_sha256=n,
                pair_id=pair_identity(z, n, seed, n_envs))
    path = pair_meta_path(ckpt_zip)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(meta, indent=2) + "\n")
    os.replace(tmp, path)


def read_pair_meta(ckpt_zip, vecnorm):
    """(meta, problems): the publication record of a checkpoint pair, verified against the
    files on disk. meta is None when problems is non-empty."""
    path = pair_meta_path(ckpt_zip)
    if not path.is_file():
        return None, [f"missing {path.name} (pair provenance unknown)"]
    m = _load_json(path)
    if m is None:
        return None, [f"{path.name} unreadable or not a finite JSON object"]
    why = []
    for k in ("seed", "n_envs", "timesteps", "checkpoint_freq"):
        if not _is_int(m.get(k)):
            why.append(f"{path.name}: {k} {m.get(k)!r} is not an integer")
    if why:
        return None, why
    try:
        z, n = sha256_file(ckpt_zip), sha256_file(vecnorm)
    except OSError as exc:
        return None, [f"cannot hash checkpoint pair: {exc}"]
    if z != m.get("zip_sha256"):
        why.append("checkpoint zip does not match the recorded publication")
    if n != m.get("vecnorm_sha256"):
        why.append("normaliser does not match the recorded publication (different run or save?)")
    if m.get("pair_id") != pair_identity(m.get("zip_sha256"), m.get("vecnorm_sha256"),
                                         m["seed"], m["n_envs"]):
        why.append("pair_id does not match the recorded hashes and configuration")
    return (None, why) if why else (m, [])


def why_hashes_ok(rec):
    """pair_id of a run record matches its own hashes, seed and n_envs."""
    z, n = rec.get("final_sha256"), rec.get("final_vecnorm_sha256")
    return (isinstance(z, str) and isinstance(n, str)
            and rec.get("pair_id") == pair_identity(z, n, rec.get("seed"), rec.get("n_envs")))


def artifact_problems(seed_dir, seeds, n_envs, target, hashes=None):
    """Reasons seed_dir is not a finished, registered run (empty = ok).

    The single validation shared by eval's eligibility() and the notebook gate seed_complete():
    the whole artifact set (final.zip, final_vecnorm.pkl, run_complete.json, complete.json) must
    exist and both records must be strictly typed and agree with the run asked for.
    seeds: iterable of accepted training seeds; n_envs/target: required values.
    hashes: optional (final.zip sha256, final_vecnorm.pkl sha256) of the pair the caller actually
    loaded; judged against the records instead of re-hashing whatever is at the path now.
    """
    d = Path(seed_dir)
    why = [f"missing {n}" for n in FINAL_FILES + (ELIGIBILITY_RECORD, RECORD)
           if not (d / n).is_file()]
    if why:
        return why
    rec = _load_json(d / ELIGIBILITY_RECORD)
    if rec is None:
        return [f"{ELIGIBILITY_RECORD} unreadable or not a finite JSON object"]
    seeds = tuple(seeds)
    seed = rec.get("seed")
    if rec.get("final_checkpoint") != "final.zip":
        why.append("checkpoint is not the run's final.zip")
    if rec.get("final_vecnorm") != "final_vecnorm.pkl":
        why.append(f"final_vecnorm {rec.get('final_vecnorm')!r} is not 'final_vecnorm.pkl'")
    if not _is_int(seed) or seed not in seeds:
        why.append(f"seed {seed!r} is not an accepted integer training seed")
    if not _is_int(rec.get("n_envs")) or rec["n_envs"] != n_envs:
        why.append(f"n_envs {rec.get('n_envs')!r} != registered {n_envs}")
    if not _is_int(rec.get("target_timesteps")) or rec["target_timesteps"] != target:
        why.append(f"target {rec.get('target_timesteps')!r} timesteps != registered {target}")
    done = rec.get("timesteps_done")
    optimised = rec.get("timesteps_optimised")
    if not (rec.get("target_reached") is True and _is_int(done) and done >= target):
        why.append(f"training incomplete: {done!r} timesteps done")
    if not (_is_int(optimised) and optimised >= target):
        # Records without this field predate the optimised-step accounting and cannot show
        # that the final update covered the target (e.g. a wall-clock cutoff).
        why.append(f"training incomplete: {optimised!r} timesteps optimised, target {target}")
    if "max_wall_seconds" in rec and rec["max_wall_seconds"] is not None \
            and not _is_finite_number(rec["max_wall_seconds"]):
        why.append(f"max_wall_seconds {rec['max_wall_seconds']!r} is not a finite number")
    try:
        zsha, nsha = hashes if hashes is not None else (sha256_file(d / "final.zip"),
                                                        sha256_file(d / "final_vecnorm.pkl"))
        if zsha != rec.get("final_sha256"):
            why.append("checkpoint hash does not match the recorded final checkpoint")
        if nsha != rec.get("final_vecnorm_sha256"):
            why.append("normalisation file hash does not match the recorded one")
    except OSError as exc:
        why.append(f"cannot hash checkpoint files: {exc}")
    if not _is_int(seed) or not _is_int(rec.get("n_envs")) or not why_hashes_ok(rec):
        why.append("pair_id missing or inconsistent with the recorded hashes, seed and n_envs")
    crec = _load_json(d / RECORD)
    if crec is None:
        why.append(f"{RECORD} unreadable or not a finite JSON object")
    else:
        cdone, ctotal = crec.get("timesteps_done"), crec.get("total_timesteps")
        if not (_is_int(cdone) and _is_int(ctotal)):
            why.append(f"{RECORD} timesteps are not integers")
        elif ctotal != target or cdone < ctotal:
            why.append(f"{RECORD} says {cdone} of {ctotal} timesteps, registered target {target}")
        elif cdone != done:
            why.append(f"{RECORD} timesteps_done {cdone} disagrees with "
                       f"{ELIGIBILITY_RECORD} timesteps_done {done!r}")
        if crec.get("pair_id") != rec.get("pair_id"):
            why.append(f"{RECORD} belongs to a different publication than {ELIGIBILITY_RECORD}")
    return why


def identity_problems(model_path, seeds, n_envs, target, hashes=None):
    """artifact_problems() for the run that model_path belongs to; model_path must be its final.zip."""
    model_path = Path(model_path)
    why = []
    if model_path.name != "final.zip":
        why.append("checkpoint is not the run's final.zip")
    return why + [w for w in artifact_problems(model_path.parent, seeds, n_envs, target, hashes)
                  if w not in why]


def seed_complete(seed_dir, total_timesteps, seed, n_envs):
    """True only if artifact_problems() is empty for this seed, i.e. eval's eligibility() agrees."""
    return not artifact_problems(seed_dir, (seed,), n_envs, total_timesteps)


def clear_artifacts(seed_dir):
    """Remove any partial final set so an incomplete seed cannot look complete."""
    d = Path(seed_dir)
    for n in (RECORD, ELIGIBILITY_RECORD) + FINAL_FILES:
        (d / n).unlink(missing_ok=True)


def publication_consistent(seed_dir):
    """True if seed_dir already holds a complete, internally consistent publication.

    Same validation as seed_complete(), with seed, n_envs and target taken from the publication's
    own eligibility record (so a publication finished for an earlier target still counts)."""
    d = Path(seed_dir)
    rec = _load_json(d / ELIGIBILITY_RECORD) if (d / ELIGIBILITY_RECORD).is_file() else None
    if rec is None:
        return False
    seed, n_envs, target = rec.get("seed"), rec.get("n_envs"), rec.get("target_timesteps")
    if not (_is_int(seed) and _is_int(n_envs) and _is_int(target)):
        return False
    return seed_complete(d, target, seed, n_envs)


def stage_artifacts(seed_dir):
    """Move any published final set aside (not deleted) so a failed run can restore it.

    Returns the staging directory, or None if there was nothing to stage."""
    d = Path(seed_dir)
    stage = d / ".staged_final"
    if stage.exists() and publication_consistent(d):
        # The current publication is complete and consistent, so the stage is older than it:
        # restoring would roll files back and leave a mixed set. Keep the publication.
        shutil.rmtree(stage)
        print(f"discarded stale staging directory {stage}; current publication is complete",
              flush=True)
    if stage.exists():
        # Left by a killed run or a failed rollback: it may hold the only copies of a completed
        # seed. Never delete it; put its files back (overwriting same-named files, removing
        # nothing else), or refuse and leave it in place.
        try:
            for f in sorted(stage.iterdir()):
                os.replace(f, d / f.name)
            stage.rmdir()
        except OSError as exc:
            raise RuntimeError(
                f"stale staging directory {stage} could not be restored ({exc}); it may hold the "
                f"only copy of a completed seed. Move its files back into {d} by hand, then "
                "rerun.") from exc
        print(f"restored files from stale staging directory {stage}", flush=True)
    present = [n for n in (RECORD, ELIGIBILITY_RECORD) + FINAL_FILES if (d / n).exists()]
    if not present:
        return None
    stage.mkdir()
    moved = []
    try:
        for n in present:
            os.replace(d / n, stage / n)
            moved.append(n)
    except BaseException:
        # The caller never receives the stage, so undo here: put back exactly what was moved
        # and leave everything still in the publication directory untouched.
        left = []
        for n in moved:
            try:
                os.replace(stage / n, d / n)
            except OSError:
                left.append(n)
        if not left:  # keep the staged copies if any could not be put back
            shutil.rmtree(stage, ignore_errors=True)
        raise
    return stage


def restore_artifacts(seed_dir, stage):
    """Put a staged final set back, replacing any partial files the failed run left."""
    if stage is None:
        return
    d = Path(seed_dir)
    staged = {f.name: f for f in Path(stage).iterdir()}
    for n in (RECORD, ELIGIBILITY_RECORD) + FINAL_FILES:
        if n not in staged:  # only the failed run's partial files; staged names are replaced below
            (d / n).unlink(missing_ok=True)
    for name, f in staged.items():
        os.replace(f, d / name)
    shutil.rmtree(stage, ignore_errors=True)


def discard_staged(stage):
    if stage is not None:
        shutil.rmtree(stage, ignore_errors=True)


def write_record(seed_dir, timesteps_done, total_timesteps, pair_id=None):
    d = Path(seed_dir)
    tmp = d / (RECORD + ".tmp")
    tmp.write_text(json.dumps(dict(timesteps_done=int(timesteps_done),
                                   total_timesteps=int(total_timesteps),
                                   pair_id=pair_id), indent=2) + "\n")
    os.replace(tmp, d / RECORD)


# Registered evaluation protocol (docs/RL_GAIT_PREREGISTRATION.md); rl/train_ppo.py REGISTERED
# holds the same values (a test keeps them equal).
EVAL_EPISODES, EVAL_SEED0, EVAL_STEPS = 20, 1000, 500
CRITERIA = ("1_finite", "2_upright", "3_forward", "4_heading")


def eval_problems(seed_dir, eval_json):
    """(passed, problems): does eval_json score the *current* eligible finals of seed_dir?

    passed is True only when the problems list is empty and the recorded acceptance passed.
    The evaluation must record the sha256 of the checkpoint and normaliser it used and these must
    equal the current files; every field read is type-checked before anything is counted.
    Eligibility of the finals themselves is the caller's seed_complete() gate."""
    d = Path(seed_dir)
    rec = _load_json(eval_json)
    if rec is None or not isinstance(rec.get("summary"), dict):
        return False, ["eval.json unreadable or has no summary object"]
    s = rec["summary"]
    why = []
    art = s.get("artifacts")
    if not isinstance(art, dict):
        return False, ["eval.json does not record which artifacts it evaluated; rerun the evaluation"]
    try:
        cur = dict(checkpoint_sha256=sha256_file(d / "final.zip"),
                   vecnorm_sha256=sha256_file(d / "final_vecnorm.pkl"))
    except OSError as exc:
        return False, [f"cannot hash current finals: {exc}"]
    for k, v in cur.items():
        if art.get(k) != v:
            why.append(f"evaluated {k} {art.get(k)!r} is not the current final's")
    cp = s.get("checkpoint")
    if not isinstance(cp, str) or os.path.abspath(cp) != os.path.abspath(d / "final.zip"):
        why.append("evaluated checkpoint path is not this seed's final.zip")
    if s.get("registered_protocol") is not True:
        why.append("not the registered evaluation protocol")
    if s.get("scoring_eligible") is not True:
        why.append("evaluation did not mark the finals scoring-eligible")
    if not (_is_int(s.get("episodes")) and s["episodes"] == EVAL_EPISODES):
        why.append(f"episodes {s.get('episodes')!r} != {EVAL_EPISODES}")
    if s.get("seeds") != [EVAL_SEED0, EVAL_SEED0 + EVAL_EPISODES - 1] \
            or not all(_is_int(x) for x in s.get("seeds", [])):
        why.append(f"episode seeds {s.get('seeds')!r} are not the registered ones")
    if not (_is_int(s.get("episode_steps")) and s["episode_steps"] == EVAL_STEPS):
        why.append(f"episode_steps {s.get('episode_steps')!r} != {EVAL_STEPS}")
    n_fell = s.get("n_fell")
    if not (_is_int(n_fell) and 0 <= n_fell <= EVAL_EPISODES):
        why.append(f"n_fell {n_fell!r} is not an integer episode count")
    acc = s.get("acceptance_if_registered")
    if not isinstance(acc, dict):
        why.append("no registered acceptance result: " + str(s.get("acceptance_note")))
    else:
        flags = [acc.get(k) for k in CRITERIA + ("pass",)]
        if not all(isinstance(f, bool) for f in flags):
            why.append("acceptance fields are not all booleans")
        elif acc["pass"] != all(acc[k] for k in CRITERIA):
            why.append("acceptance pass flag disagrees with its criteria")
    if why:
        return False, why
    return acc["pass"], []

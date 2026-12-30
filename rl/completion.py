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


def artifact_problems(seed_dir, seeds, n_envs, target):
    """Reasons seed_dir is not a finished, registered run (empty = ok).

    The single validation shared by eval's eligibility() and the notebook gate seed_complete():
    the whole artifact set (final.zip, final_vecnorm.pkl, run_complete.json, complete.json) must
    exist and both records must be strictly typed and agree with the run asked for.
    seeds: iterable of accepted training seeds; n_envs/target: required values.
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
        if sha256_file(d / "final.zip") != rec.get("final_sha256"):
            why.append("checkpoint hash does not match the recorded final checkpoint")
        if sha256_file(d / "final_vecnorm.pkl") != rec.get("final_vecnorm_sha256"):
            why.append("normalisation file hash does not match the recorded one")
    except OSError as exc:
        why.append(f"cannot hash checkpoint files: {exc}")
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
    return why


def identity_problems(model_path, seeds, n_envs, target):
    """artifact_problems() for the run that model_path belongs to; model_path must be its final.zip."""
    model_path = Path(model_path)
    why = []
    if model_path.name != "final.zip":
        why.append("checkpoint is not the run's final.zip")
    return why + [w for w in artifact_problems(model_path.parent, seeds, n_envs, target)
                  if w not in why]


def seed_complete(seed_dir, total_timesteps, seed, n_envs):
    """True only if artifact_problems() is empty for this seed, i.e. eval's eligibility() agrees."""
    return not artifact_problems(seed_dir, (seed,), n_envs, total_timesteps)


def clear_artifacts(seed_dir):
    """Remove any partial final set so an incomplete seed cannot look complete."""
    d = Path(seed_dir)
    for n in (RECORD, ELIGIBILITY_RECORD) + FINAL_FILES:
        (d / n).unlink(missing_ok=True)


def stage_artifacts(seed_dir):
    """Move any published final set aside (not deleted) so a failed run can restore it.

    Returns the staging directory, or None if there was nothing to stage."""
    d = Path(seed_dir)
    present = [n for n in (RECORD, ELIGIBILITY_RECORD) + FINAL_FILES if (d / n).exists()]
    if not present:
        return None
    stage = d / ".staged_final"
    shutil.rmtree(stage, ignore_errors=True)
    stage.mkdir()
    for n in present:
        os.replace(d / n, stage / n)
    return stage


def restore_artifacts(seed_dir, stage):
    """Put a staged final set back, replacing any partial files the failed run left."""
    if stage is None:
        return
    d = Path(seed_dir)
    for n in (RECORD, ELIGIBILITY_RECORD) + FINAL_FILES:
        (d / n).unlink(missing_ok=True)
    for f in Path(stage).iterdir():
        os.replace(f, d / f.name)
    shutil.rmtree(stage, ignore_errors=True)


def discard_staged(stage):
    if stage is not None:
        shutil.rmtree(stage, ignore_errors=True)


def write_record(seed_dir, timesteps_done, total_timesteps):
    d = Path(seed_dir)
    tmp = d / (RECORD + ".tmp")
    tmp.write_text(json.dumps(dict(timesteps_done=int(timesteps_done),
                                   total_timesteps=int(total_timesteps)), indent=2) + "\n")
    os.replace(tmp, d / RECORD)

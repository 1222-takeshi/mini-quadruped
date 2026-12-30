"""Seed completion record for the RL study (stdlib only, so the Colab kernel can import it).

A seed is complete only when final.zip, final_vecnorm.pkl, run_complete.json (final-checkpoint identity used for
acceptance eligibility) and complete.json all exist and
complete.json says training reached the target budget. complete.json is written last, by
the normal training path, after training has finished at the target.
"""

from pathlib import Path
import hashlib
import json
import os

FINAL_FILES = ("final.zip", "final_vecnorm.pkl")
RECORD = "complete.json"
ELIGIBILITY_RECORD = "run_complete.json"  # final-checkpoint identity, scored by eval


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def identity_problems(model_path, seeds, n_envs, target):
    """Reasons run_complete.json does not describe model_path as a finished run (empty = ok).

    Single source of truth for eval's eligibility() and the notebook gate seed_complete().
    seeds: iterable of accepted training seeds; n_envs/target: required values.
    """
    model_path = Path(model_path)
    rec_path = model_path.parent / ELIGIBILITY_RECORD
    if not rec_path.is_file():
        return [f"no {ELIGIBILITY_RECORD} next to the checkpoint (no completed run)"]
    try:
        rec = json.loads(rec_path.read_text())
    except (OSError, ValueError):
        return [f"{ELIGIBILITY_RECORD} unreadable"]
    if not isinstance(rec, dict):
        return [f"{ELIGIBILITY_RECORD} unreadable"]
    why = []
    if model_path.name != "final.zip" or rec.get("final_checkpoint") != "final.zip":
        why.append("checkpoint is not the run's final.zip")
    if rec.get("seed") not in tuple(seeds):
        why.append(f"seed {rec.get('seed')!r} is not a registered training seed")
    if rec.get("n_envs") != n_envs:
        why.append(f"n_envs {rec.get('n_envs')!r} != registered {n_envs}")
    if rec.get("target_timesteps") != target:
        why.append(f"target {rec.get('target_timesteps')!r} timesteps != registered {target}")
    done = rec.get("timesteps_done")
    if not (rec.get("target_reached") is True and isinstance(done, int) and done >= target):
        why.append(f"training incomplete: {done!r} timesteps done")
    try:
        if sha256_file(model_path) != rec.get("final_sha256"):
            why.append("checkpoint hash does not match the recorded final checkpoint")
        norm = model_path.parent / (model_path.stem + "_vecnorm.pkl")
        if sha256_file(norm) != rec.get("final_vecnorm_sha256"):
            why.append("normalisation file hash does not match the recorded one")
    except OSError as exc:
        why.append(f"cannot hash checkpoint files: {exc}")
    return why


def seed_complete(seed_dir, total_timesteps, seed, n_envs):
    """True only if the whole artifact set exists AND run_complete.json matches this run
    (seed, n_envs, target, final.zip / vecnorm hashes), i.e. eval's eligibility() will pass."""
    d = Path(seed_dir)
    if not all((d / n).is_file() for n in FINAL_FILES + (RECORD, ELIGIBILITY_RECORD)):
        return False
    try:
        rec = json.loads((d / RECORD).read_text())
        done, target = int(rec["timesteps_done"]), int(rec["total_timesteps"])
    except (OSError, ValueError, KeyError, TypeError):
        return False
    if done < target or target != int(total_timesteps):
        return False
    return not identity_problems(d / "final.zip", (seed,), n_envs, int(total_timesteps))


def clear_artifacts(seed_dir):
    """Remove any partial final set so an incomplete seed cannot look complete."""
    d = Path(seed_dir)
    for n in (RECORD, ELIGIBILITY_RECORD) + FINAL_FILES:
        (d / n).unlink(missing_ok=True)


def write_record(seed_dir, timesteps_done, total_timesteps):
    d = Path(seed_dir)
    tmp = d / (RECORD + ".tmp")
    tmp.write_text(json.dumps(dict(timesteps_done=int(timesteps_done),
                                   total_timesteps=int(total_timesteps)), indent=2) + "\n")
    os.replace(tmp, d / RECORD)

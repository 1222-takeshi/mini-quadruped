"""Seed completion record for the RL study (stdlib only, so the Colab kernel can import it).

A seed is complete only when final.zip, final_vecnorm.pkl, run_complete.json (final-checkpoint identity used for
acceptance eligibility) and complete.json all exist and
complete.json says training reached the target budget. complete.json is written last, by
the normal training path, after training has finished at the target.
"""

from pathlib import Path
import json
import os

FINAL_FILES = ("final.zip", "final_vecnorm.pkl")
RECORD = "complete.json"
ELIGIBILITY_RECORD = "run_complete.json"  # final-checkpoint identity, scored by eval


def seed_complete(seed_dir, total_timesteps=None):
    d = Path(seed_dir)
    if not all((d / n).is_file() for n in FINAL_FILES + (RECORD, ELIGIBILITY_RECORD)):
        return False
    try:
        rec = json.loads((d / RECORD).read_text())
        done, target = int(rec["timesteps_done"]), int(rec["total_timesteps"])
    except (OSError, ValueError, KeyError, TypeError):
        return False
    if done < target:
        return False
    return total_timesteps is None or target == int(total_timesteps)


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

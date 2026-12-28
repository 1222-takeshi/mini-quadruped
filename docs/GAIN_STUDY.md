# MuJoCo standing-hold gain sensitivity

The model’s position gain `kp = 1.0 N·m/rad` and velocity gain
`kv = 0.03 N·m·s/rad` are unmeasured assumptions set by the
[MJCF generator](../tools/make_mjcf.py). This study measures how the simulated
standing hold responds to changes in those gains. The tilt crossings and final
tilt describe the subsequent gait run. The study defines no pass/fail criteria
and makes no hardware claims.

## Runs

All runs used MuJoCo 4.2.0, a 0.5 ms timestep, a 0.5 s hold of the first gait
pose, and five 1.6 s trot cycles with unclamped targets. All 17,000 steps
completed in each run without a recorded step error or non-finite position.
The variants used NumPy 2.5.5 and scaled the gains in the loaded model. The
actuator force limit was ±0.177 N·m in all four runs.

| Run | `kp` | `kv` | Summary | Time series |
|---|---:|---:|---|---|
| Recorded spawn-height-fix default | 1.0 | 0.03 | [JSON](../simulation/spawn_height_fix/default.json) | [JSONL](../simulation/spawn_height_fix/default.jsonl) |
| `kp` ×5 | 5.0 | 0.03 | [JSON](../simulation/gain_study/kp_5x.json) | [JSONL](../simulation/gain_study/kp_5x.jsonl) |
| `kp` ×20 | 20.0 | 0.03 | [JSON](../simulation/gain_study/kp_20x.json) | [JSONL](../simulation/gain_study/kp_20x.jsonl) |
| `kp` ×5 and `kv` ×10 | 5.0 | 0.30 | [JSON](../simulation/gain_study/kp_5x_kv_10x.json) | [JSONL](../simulation/gain_study/kp_5x_kv_10x.jsonl) |

The runner reproduced the recorded default summary and time series byte for
byte both with the gain flags omitted and with both scales explicitly set to 1.

## Standing hold

The hold covers zero-based steps 0–999. Contact fractions count steps with
floor contact for each foot or any non-foot geometry. Each foot’s force share
is its sum of `foot_contact_force_n` over the hold divided by the sum for all
four feet. These are magnitudes of the recorded contact forces. The time
series records only the presence and geometry names of non-foot contacts, so
the force shares describe the distribution among the four feet.

| Hold metric | Default | `kp` ×5 | `kp` ×20 | `kp` ×5, `kv` ×10 |
|---|---:|---:|---:|---:|
| FL contact fraction | 26.3% | 31.4% | 36.0% | 2.7% |
| FR contact fraction | 32.7% | 24.6% | 21.3% | 23.1% |
| RL contact fraction | 19.9% | 14.4% | 7.1% | 23.2% |
| RR contact fraction | 35.0% | 32.5% | 44.3% | 6.0% |
| Non-foot contact steps out of 1,000 | 354 | 188 | 67 | 276 |
| FL foot-force share | 17.74% | 29.62% | 32.38% | 4.11% |
| FR foot-force share | 43.77% | 27.05% | 23.07% | 42.01% |
| RL foot-force share | 18.98% | 18.01% | 8.14% | 45.38% |
| RR foot-force share | 19.51% | 25.33% | 36.41% | 8.51% |
| Peak hold tilt | 3.02° | 2.14° | 1.47° | 5.02° |
| Saturation fraction | 99.4% | 99.4% | 99.4% | 99.8% |

At `kp` ×20, non-foot contact fell from 354 to 67 steps and peak hold tilt
fell from 3.02° to 1.47°. Rear-left contact also fell from 19.9% to 7.1% of
hold steps. At `kp` ×5, the four feet’s force shares were closer together than
in the default run. Adding `kv` ×10 at that position gain raised non-foot
contact from 188 to 276 steps and concentrated 87.39% of the measured foot
force on FR and RL. At least one actuator was at its force limit on over 99%
of hold steps in every run.

## Full run

The crossing steps are the first zero-based JSONL steps with tilt strictly
above each observation angle. Saturation is the fraction of completed steps
with at least one actuator at its force limit, including the hold.

| Metric | Default | `kp` ×5 | `kp` ×20 | `kp` ×5, `kv` ×10 |
|---|---:|---:|---:|---:|
| First step above 45° | 1773 | 2439 | 2012 | 5377 |
| First step above 90° | 1930 | 2686 | 2270 | 5578 |
| Final tilt | 93.83° | 179.90° | 179.99° | 88.70° |
| Saturation fraction | 99.9647% | 99.9529% | 99.9471% | 99.9882% |

All gain variants first crossed both observation angles later than the default.
Both position-only variants ended nearly inverted.

## Reproduce the variants

From the repository root, use a Python environment with MuJoCo 4.2.0 and
NumPy 2.5.5, and `g++` on `PATH`. The snippet sends each summary directly to
its study path and replaces the corresponding study files.

```sh
python - <<'PY'
from pathlib import Path
from tools import mujoco_feasibility as runner

out = Path("simulation/gain_study")
out.mkdir(parents=True, exist_ok=True)
for name, flags in (
    ("kp_5x", ["--kp-scale", "5"]),
    ("kp_20x", ["--kp-scale", "20"]),
    ("kp_5x_kv_10x", ["--kp-scale", "5", "--kv-scale", "10"]),
):
    runner.RESULT = out / f"{name}.json"
    status = runner.main([*flags, "--timeseries", str(out / f"{name}.jsonl")])
    if status:
        raise SystemExit(status)
PY
```

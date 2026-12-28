# MuJoCo rate-limited actuator lag

The [trot diagnosis](TROT_DIAGNOSIS.md) and [gain study](GAIN_STUDY.md)
motivate a comparison between the recorded position PD model and an actuator
that requests joint velocity from the current position error. The results below
describe two simulation runs.

## Model assumptions

| Parameter | Assumption and source |
|---|---|
| Speed reference | Use the MG90S catalogue value of 60° in 0.10 s at 4.8 V as the no-load reference for all eight simulated joints. [TowerPro MG90S catalogue](https://towerpro.com.tw/product/mg90s-3/) |
| Velocity request limit | Apply the reference symmetrically as `v_max = (π/3 rad) / 0.10 s = 10.472 rad/s`. Using it as a joint-side request limit is a modeling assumption. |
| Time constant `τ` | Choose a 60° reference step and match its initial ideal exponential speed to `v_max`. The initial speed is `Δq / τ`, so `τ = (π/3 rad) / v_max = 0.10 s`. The ideal response covers `1 − exp(−1) ≈ 63.2%` of that step after one time constant. The time constant is a modeling choice derived from the reference speed. |
| Velocity feedback gain `K_v` | Choose 0.10 N·m per rad/s of velocity error for the simulated inner velocity controller. |
| Applied actuator torque cap | Reuse the existing ±0.177 N·m assumption from the [MJCF](../simulation/mini_quadruped.xml) and [dynamics parameters](../simulation/dynamics_params.json). The model has one unit-gear actuator per hinge. |

At each simulation step the runner reads the joint angle `q` and requests
`v_ref = clip((q_cmd − q) / τ, −v_max, v_max)`. MuJoCo computes actuator
torque from `K_v (v_ref − q_dot)` and applies the actuator force bounds.
If the joint follows the velocity request, the position error decays
exponentially inside the rate limit. In the simulation, inertia, contacts,
joint limits, and the torque cap affect the actual motion. The rate limit
applies to the velocity request.

`--actuator-model lag` selects this model. `--clamp-targets` applies to angle
commands before calculating the velocity request, and `--servo-limit-scale`
can scale the torque cap. Non-unit `--kp-scale` and `--kv-scale` apply to PD
only.

## Recorded comparison

Both runs used MuJoCo 4.2.0, a 0.5 ms timestep, a 0.5 s hold of the
first gait pose, and five 1.6 s trot cycles with unclamped targets. Both
completed 17,000 steps. The lag run and the byte-for-byte reproduction
of the recorded PD run used NumPy 2.5.5.

| Mode | Summary | Time series |
|---|---|---|
| Recorded PD default used in the gain study | [JSON](../simulation/spawn_height_fix/default.json) | [JSONL](../simulation/spawn_height_fix/default.jsonl) |
| Lag | [JSON](../simulation/lag_model/lag.json) | [JSONL](../simulation/lag_model/lag.jsonl) |

The hold covers zero-based steps 0–999. Contact fractions count steps with
floor contact for each foot. Non-foot contact steps count any floor contact
by a non-foot geometry. Each foot's force share divides its sum of recorded
contact force magnitudes by the sum for all four feet.

| Hold metric | PD | Lag |
|---|---:|---:|
| FL contact fraction | 26.3% | 8.7% |
| FR contact fraction | 32.7% | 15.8% |
| RL contact fraction | 19.9% | 18.7% |
| RR contact fraction | 35.0% | 13.3% |
| Non-foot contact steps out of 1,000 | 354 | 332 |
| FL foot-force share | 17.74% | 12.20% |
| FR foot-force share | 43.77% | 33.83% |
| RL foot-force share | 18.98% | 36.24% |
| RR foot-force share | 19.51% | 17.73% |
| Saturation fraction | 99.4% | 99.7% |

The maximum tracking error is the largest absolute difference between the
commanded angle for a step and the joint angle after that step, over all
joints and steps. Saturation counts steps with at least one actuator at its
torque cap. The tilt crossings are the first samples strictly above the
listed angles. Times are elapsed from the start of the simulation and
correspond to the end of the recorded step.

| Full-run metric | PD | Lag |
|---|---:|---:|
| Max tracking error | 0.2895 rad | 0.5027 rad |
| First step above 45° | 1773 (0.8870 s) | 2412 (1.2065 s) |
| First step above 90° | 1930 (0.9655 s) | 2629 (1.3150 s) |
| Final tilt | 93.83° | 179.98° |
| Saturation fraction | 99.9647% | 99.9824% |

The lag run crossed both observation angles later, ended at a larger tilt,
and had greater maximum tracking error. At least one actuator reached the
torque cap on over 99% of hold steps in both runs.

## Reproduce the lag run

From the repository root, use an environment with MuJoCo 4.2.0, NumPy
2.5.5, and `g++` on PATH. The command refreshes both lag files linked above.

```sh
python3 tools/mujoco_feasibility.py --actuator-model lag --timeseries simulation/lag_model/lag.jsonl
```

# Large quadruped desk feasibility inputs

Each record in [large_quadruped.json](large_quadruped.json) gives a value,
unit, status and repository source. Mass budget arrays are ordered minimum,
nominal, maximum and exclude payload. Torque arrays follow
`torque_sizing_masses` and use kgf·cm, the force-based unit written as kg-cm
in the source. The provisional sizing requirements use a stall-torque
comparison at the actual bus voltage. Continuous torque is still open.
The CAD servo class records the assumption behind the envelope and mass
budget, including the mismatch with the knee requirement.

CAD coordinates are body-centred, with +X forward, +Y left and +Z up.
The four legs use mirrored ±X and ±Y offsets. Axis names describe
orientation only. The #70 stance check uses centred fore/aft travel
and zero lateral displacement from the hip-pitch plane. Its reachability
check is planar and purely geometric. Unknowns remain null, with `mixed`
indicating that a model and its units are still open.

From the repository root, run:

```sh
python3 tools/check_large_sim_inputs.py
python3 tools/check_large_sim_inputs.py path/to/copy.json
```

The inputs support bounded desk feasibility. Concept approval, detailed
design, part selection and purchase decisions are outside this scope.

## Dynamics foundation

[dynamics_params.json](dynamics_params.json) and [scenarios/](scenarios/)
record URDF dynamics parameters and simulation scenarios for the small
robot, each with status and provenance. Unmeasured values stay `null`. They
define inputs only: the model is kinematics-only and there are no pass
criteria. See [docs/DYNAMICS_SIMULATION.md](../docs/DYNAMICS_SIMULATION.md).

```sh
python3 tools/check_dynamics_inputs.py
```

For the deterministic kinematic-plus-effects scenario runner (not a physics
engine), see [docs/DYNAMICS_SCENARIO_RUNNER.md](../docs/DYNAMICS_SCENARIO_RUNNER.md):

```sh
python3 tools/dynamics_scenario_runner.py
```

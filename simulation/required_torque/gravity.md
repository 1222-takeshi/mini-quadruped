# Gravity-only joint torque estimates

Regenerate from the repository root with MuJoCo, NumPy and `g++` available.

```sh
python tools/required_torque.py > simulation/required_torque/gravity.md
```

MuJoCo 4.2.0 evaluates `qfrc_bias` with an upright base and zero
velocity and acceleration in the committed `simulation/mini_quadruped.xml`.
Values are estimates based on the MJCF masses and centers of mass. They cover
gravity on the suspended legs. Floor reactions, joint-limit forces, and
acceleration loads are outside this calculation.

The C++ gait generator supplies the neutral pose (all feet at x = 0 and
z = 95 mm below the hips) and the default unclamped
trot (40 rows, 36 mm stride, duty 0.5).
The gait maximum includes row 0 (the runner's hold target) and all
3,200 command poses in one 1.6 s cycle at 0.5 ms
intervals, with cyclic linear interpolation through the wrap to row 0.
Percentages use the assumed 0.177 N·m cap per joint and torque magnitudes.

| Joint | Neutral (N·m, signed) | Neutral / cap | Gait max abs. (N·m) | Gait max / cap |
|---|---:|---:|---:|---:|
| FL_hip | -0.003165 | 1.79% | 0.004797 | 2.71% |
| FL_knee | +0.000676 | 0.38% | 0.001005 | 0.57% |
| FR_hip | -0.003165 | 1.79% | 0.004797 | 2.71% |
| FR_knee | +0.000676 | 0.38% | 0.001005 | 0.57% |
| RL_hip | -0.003165 | 1.79% | 0.004797 | 2.71% |
| RL_knee | +0.000676 | 0.38% | 0.001005 | 0.57% |
| RR_hip | -0.003165 | 1.79% | 0.004797 | 2.71% |
| RR_knee | +0.000676 | 0.38% | 0.001005 | 0.57% |

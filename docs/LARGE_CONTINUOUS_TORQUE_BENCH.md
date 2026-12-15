# Large Quadruped: Continuous Torque Bench Log (draft procedure)

**Status: draft, not executed.** No servo has been measured. Continuous
torque remains UNKNOWN and the thermal feasibility in
[LARGE_CONTINUOUS_TORQUE.md](LARGE_CONTINUOUS_TORQUE.md) section 6 stays
open. This page selects, buys or prints nothing and defines no pass/fail
criterion, no steady-state definition and no temperature limit.

It describes how to record item 2 of section 6 so the log can be summarised
with `tools/torque_thermal_log.py` (issue #86).

## Before a run (decided by the owner, not here)

- Stop conditions for the bench (temperature, current, time, smell or
  noise): **TBD**. A run does not start until they are written down.
- Acceptance criterion for continuous torque: **TBD**, decided before any
  result is seen (CONTRIBUTING.md).

## Setup to record

Write these as metadata lines at the top of the CSV:

    # source: bench            (or synthetic for test data)
    # mode: hold               (or cycle)
    # servo_class: ...
    # bus_voltage_v: ...
    # ambient_c: ...
    # torque_arm_cm: ...
    # mass_kg: ...
    # temp_sensor: ...         (servo feedback or external, and where)

## Log format

One header row, then one row per sample:

    time_s,temp_c,current_a,torque_kgcm,load_raw

- `torque_kgcm`: torque applied by the arm and weight. `load_raw`: the
  servo's own load feedback, as read. At least one of the two is required.
- Keep the units in the column names; the tool converts nothing.
- Leave a cell empty when a reading is missing; do not fill it in.

## Runs

1. **Hold**: hold the knee torques named in section 6 (26 and 20 kg-cm)
   with the arm horizontal, logging until a stop condition is met.
2. **Cycle**: repeat a load profile with the stance RMS named in section 6
   (52 and 41 kg-cm), logging the same columns.

Summarise each log with:

    python3 tools/torque_thermal_log.py LOG.csv

The summary reports gaps, missing cells, time faults, temperature rise and
torque/current statistics. It always ends with "Continuous torque: UNKNOWN";
interpreting a log against a criterion is a separate, later step.
